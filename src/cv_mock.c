#include "cv_core.h"
#include <stdlib.h>
#include <string.h>

/* This transport is reachable only through the explicit WRVISA resource name. */
typedef struct { CvMutex mutex; CvQueue response; } Mock;
static ViStatus read_mock(CvSession *s,CvOperation *op,ViByte *buf,ViUInt32 count,ViUInt32 *done) {
    Mock *m=s->transport;
    for (;;) {
        ViStatus st=cv_interrupted(op);
        if (st<0) return st;
        cv_mutex_lock(&m->mutex);
        if (m->response.used) {
            size_t n=m->response.used<count?m->response.used:count;
            const ViByte *p=m->response.bytes+m->response.offset;
            const ViByte *end=op->term_enabled?memchr(p,op->termchar,n):NULL;
            if (end) n=(size_t)(end-p)+1;
            *done=(ViUInt32)cv_queue_read(&m->response,buf,n);
            cv_mutex_unlock(&m->mutex);
            return end?VI_SUCCESS_TERM_CHAR:n==count?VI_SUCCESS_MAX_CNT:VI_SUCCESS;
        }
        cv_mutex_unlock(&m->mutex);
        if (!cv_remaining(op->deadline)) return VI_ERROR_TMO;
        cv_sleep(1);
    }
}
static ViStatus write_mock(CvSession *s,CvOperation *op,const ViByte *buf,ViUInt32 count,ViUInt32 *done) {
    (void)op;
    Mock *m=s->transport;
    size_t req=count;
    while (req && (buf[req-1]=='\r' || buf[req-1]=='\n')) --req;
    size_t n=count;
    if (req==5 && !memcmp(buf,"*IDN?",5)) {
        buf=(const ViByte *)"WEBREAL,WRVISA-MOCK,0001,0.7\n";
        n=strlen((const char *)buf);
    }
    cv_mutex_lock(&m->mutex);
    ViStatus st=cv_queue_append(&m->response,buf,n);
    cv_mutex_unlock(&m->mutex);
    if (st>=0) *done=count;
    return st;
}
static ViStatus clear(CvSession *s,CvOperation *op) {
    (void)op;
    Mock *m=s->transport;
    cv_mutex_lock(&m->mutex); cv_queue_clear(&m->response); cv_mutex_unlock(&m->mutex);
    return VI_SUCCESS;
}
static ViStatus flush(CvSession *s,CvOperation *op,ViUInt16 mask) {
    return mask&(VI_READ_BUF_DISCARD|VI_IO_IN_BUF_DISCARD)?clear(s,op):VI_SUCCESS;
}
static ViStatus stb(CvSession *s,CvOperation *op,ViUInt16 *v) { (void)s; (void)op; *v=0; return VI_SUCCESS; }
static ViStatus trigger(CvSession *s,CvOperation *op) { (void)s; (void)op; return VI_SUCCESS; }
static void destroy(CvSession *s) {
    Mock *m=s->transport;
    cv_mutex_destroy(&m->mutex); free(m->response.bytes); free(m);
}
static const CvBackend backend={.destroy=destroy,.read=read_mock,.write=write_mock,.clear=clear,
    .flush=flush,.stb=stb,.trigger=trigger};
ViStatus cv_mock_open(CvSession *s) {
    Mock *m=calloc(1,sizeof *m);
    if (!m) return VI_ERROR_ALLOC;
    cv_mutex_init(&m->mutex); s->transport=m; s->backend=&backend;
    return VI_SUCCESS;
}
