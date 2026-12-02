#include "cv_core.h"
#include <stdlib.h>
#include <string.h>

static void destroy_session(CvObject *o) {
    CvSession *s = (CvSession *)o;
    cv_lock_close(s);
    if (s->backend && s->backend->destroy) s->backend->destroy(s);
    free(s->pending.bytes);
    cv_mutex_destroy(&s->control_gate);
    cv_mutex_destroy(&s->write_gate);
    cv_mutex_destroy(&s->read_gate);
    cv_mutex_destroy(&s->base.mutex);
    free(s);
}

CvSession *cv_create_session(const CvResource *r,CvManager *m) {
    CvSession *s = calloc(1,sizeof *s);
    if (!s) return NULL;
    cv_object_init(&s->base,CV_OBJ_SESSION,destroy_session);
    cv_mutex_init(&s->read_gate);
    cv_mutex_init(&s->write_gate);
    cv_mutex_init(&s->control_gate);
    s->opening_rm = &m->base;
    s->resource = *r;
    cv_copy(s->identity,sizeof s->identity,r->name);
    s->timeout = 2000;
    s->read_buffer = s->write_buffer = 4096;
    s->termchar = '\n';
    s->send_end = VI_TRUE;
    s->serial_end_in = VI_ASRL_END_TERMCHAR;
    atomic_init(&s->epoch,0);
    return s;
}

CvOperation cv_operation(CvSession *s,ViUInt32 timeout,bool override_timeout) {
    CvOperation op = {0};
    cv_mutex_lock(&s->base.mutex);
    op.session = s;
    op.deadline = cv_deadline(override_timeout ? timeout : s->timeout);
    op.epoch = atomic_load(&s->epoch);
    op.termchar = s->termchar;
    op.term_enabled = s->term_enabled;
    op.send_end = s->send_end;
    op.serial_end_in = s->serial_end_in;
    op.serial_end_out = s->serial_end_out;
    cv_mutex_unlock(&s->base.mutex);
    return op;
}

ViStatus cv_interrupted(const CvOperation *op) {
    if (op->cleanup) return VI_SUCCESS;
    CvSession *s = op->session;
    if (atomic_load(&s->base.closed) || op->epoch != atomic_load(&s->epoch) ||
        (s->opening_rm && atomic_load(&s->opening_rm->closed))) return VI_ERROR_ABORT;
    return VI_SUCCESS;
}

ViStatus cv_gate(CvMutex *m,const CvOperation *op) {
    for (;;) {
        ViStatus status = cv_interrupted(op);
        if (status < 0) return status;
        if (cv_mutex_try(m)) return VI_SUCCESS;
        uint32_t left = cv_remaining(op->deadline);
        if (!left) return VI_ERROR_TMO;
        cv_sleep(left < 2 ? left : 2);
    }
}

ViStatus cv_queue_append(CvQueue *q,const void *bytes,size_t n) {
    if (!n) return VI_SUCCESS;
    if (n > SIZE_MAX-q->used) return VI_ERROR_ALLOC;
    if (q->offset && n > q->allocated-q->offset-q->used) {
        memmove(q->bytes,q->bytes+q->offset,q->used);
        q->offset = 0;
    }
    if (n > q->allocated-q->offset-q->used) {
        size_t cap = q->allocated <= SIZE_MAX/2 ? q->allocated*2 : 0;
        if (cap < q->used+n) cap = q->used+n;
        unsigned char *p = realloc(q->bytes,cap);
        if (!p) return VI_ERROR_ALLOC;
        q->bytes = p;
        q->allocated = cap;
    }
    memcpy(q->bytes+q->offset+q->used,bytes,n);
    q->used += n;
    return VI_SUCCESS;
}
size_t cv_queue_read(CvQueue *q,void *destination,size_t max) {
    size_t n = q->used < max ? q->used : max;
    if (n) memcpy(destination,q->bytes+q->offset,n);
    q->used -= n;
    q->offset = q->used ? q->offset+n : 0;
    return n;
}
void cv_queue_clear(CvQueue *q) { q->used = q->offset = 0; }
