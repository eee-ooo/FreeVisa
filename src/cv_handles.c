#include "cv_core.h"
#include <stdlib.h>
#include <string.h>

/* A slot retires permanently on generation exhaustion. A stale handle must
   never regain access to a different session, even after prolonged churn. */
typedef struct { CvObject *object; uint16_t generation; } Slot;
static CvMutex table_mutex = CV_MUTEX_INITIAL;
static CvCondition released = CV_COND_INITIAL;
static Slot *slots;
static size_t capacity, hint;

void cv_object_init(CvObject *o,CvObjectType type,void (*dispose)(CvObject *)) {
    o->type = type;
    o->references = 1;
    o->max_queue = 50;
    o->dispose = dispose;
    atomic_init(&o->closed,false);
    cv_mutex_init(&o->mutex);
}

void cv_abandon(CvObject *o) {
    o->dispose(o);
}

static CvObject *lookup(ViObject id) {
    unsigned low = id & UINT16_MAX;
    if (!low || low > capacity) return NULL;
    Slot *slot = &slots[low-1];
    return slot->generation == id >> 16 ? slot->object : NULL;
}

static bool grow_table(void) {
    size_t next = capacity ? capacity*2 : 32;
    if (next > UINT16_MAX) next = UINT16_MAX;
    if (next == capacity) return false;
    Slot *p = realloc(slots,next*sizeof *p);
    if (!p) return false;
    memset(p+capacity,0,(next-capacity)*sizeof *p);
    slots = p;
    hint = capacity;
    capacity = next;
    return true;
}

ViStatus cv_publish(CvObject *o,CvObject *parent,ViObject *out) {
    cv_mutex_lock(&table_mutex);
    if (parent && lookup(parent->handle) != parent) {
        cv_mutex_unlock(&table_mutex);
        return VI_ERROR_INV_OBJECT;
    }
    size_t index = hint;
    while (index < capacity && (slots[index].object || slots[index].generation == UINT16_MAX)) ++index;
    if (index == capacity && !grow_table()) {
        cv_mutex_unlock(&table_mutex);
        return VI_ERROR_ALLOC;
    }
    Slot *slot = &slots[index];
    ++slot->generation;
    slot->object = o;
    o->handle = (uint32_t)slot->generation << 16 | (uint32_t)(index+1);
    o->parent = parent ? parent->handle : VI_NULL;
    o->owner = parent;
    if (parent) ++parent->references;
    *out = o->handle;
    hint = index+1;
    cv_mutex_unlock(&table_mutex);
    return VI_SUCCESS;
}

ViStatus cv_acquire(ViObject id,CvObjectType type,CvObject **out) {
    cv_mutex_lock(&table_mutex);
    CvObject *o = lookup(id);
    ViStatus status = VI_ERROR_INV_OBJECT;
    if (o) {
        status = VI_ERROR_NSUP_OPER;
        if (!type || o->type == type) {
            ++o->references;
            *out = o;
            status = VI_SUCCESS;
        }
    }
    cv_mutex_unlock(&table_mutex);
    return status;
}

void cv_release(CvObject *o) {
    cv_mutex_lock(&table_mutex);
    --o->references;
    if (atomic_load(&o->closed)) cv_cond_wake(&released);
    cv_mutex_unlock(&table_mutex);
}

static void detach(CvObject *o) {
    size_t index = (o->handle & UINT16_MAX)-1;
    atomic_store(&o->closed,true);
    slots[index].object = NULL;
    if (index < hint) hint = index;
}

static void close_detached(CvObject *o) {
    if (o->type == CV_OBJ_SESSION) {
        CvSession *s = (CvSession *)o;
        atomic_fetch_add(&s->epoch,1);
        if (s->backend && s->backend->cancel) s->backend->cancel(s);
    }
    cv_mutex_lock(&table_mutex);
    while (o->references != 1) cv_cond_wait(&released,&table_mutex);
    cv_mutex_unlock(&table_mutex);
    CvObject *owner = o->owner;
    cv_abandon(o);
    if (owner) cv_release(owner);
}

ViStatus cv_close(ViObject id) {
    if (!id) return VI_WARN_NULL_OBJECT;
    cv_mutex_lock(&table_mutex);
    CvObject *o = lookup(id);
    if (!o) {
        cv_mutex_unlock(&table_mutex);
        return VI_ERROR_INV_OBJECT;
    }
    detach(o);
    CvObject *closing=NULL;
    if (o->type == CV_OBJ_RM) {
        /* Invalidate the entire family before waiting for any blocking I/O. */
        for (size_t i=0; i<capacity; ++i) {
            CvObject *child = slots[i].object;
            if (!child || child->parent != id) continue;
            detach(child);
            child->closing_next=closing;
            closing=child;
        }
    }
    cv_mutex_unlock(&table_mutex);
    while (closing) {
        CvObject *next=closing->closing_next;
        close_detached(closing);
        closing=next;
    }
    close_detached(o);
    return VI_SUCCESS;
}
