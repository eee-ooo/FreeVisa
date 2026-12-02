#include "cv_wire.h"
#include <stdlib.h>
#include <string.h>
void cv_wire_drop(CvWire *w) {
    cv_net_close(w->fd); w->fd=CV_INVALID_SOCKET;
    free(w->incoming.bytes); w->incoming=(CvQueue){0};
}
ViStatus cv_wire_fill(CvWire *w,CvOperation *op,size_t need) {
    if (w->broken) return VI_ERROR_CONN_LOST;
    while (w->incoming.used<need) {
        ViByte chunk[8192];
        size_t n=0;
        ViStatus st=cv_net_read(w->fd,op,chunk,sizeof chunk,&n);
        if (n) {
            ViStatus saved=cv_queue_append(&w->incoming,chunk,n);
            if (saved<0) { w->broken=true; return saved; }
        }
        if (st<0) { if (st==VI_ERROR_CONN_LOST) w->broken=true; return st; }
    }
    return VI_SUCCESS;
}
ViStatus cv_wire_send(CvWire *w,CvOperation *op,const void *buf,size_t size) {
    if (w->broken) return VI_ERROR_CONN_LOST;
    size_t n;
    ViStatus st=cv_net_write(w->fd,op,buf,size,&n);
    /* A truncated outgoing frame cannot be safely followed by a new header. */
    if (st<0 && (n || st==VI_ERROR_CONN_LOST)) w->broken=true;
    return st;
}
void cv_wire_consume(CvWire *w,size_t n) {
    w->incoming.used-=n;
    w->incoming.offset=w->incoming.used?w->incoming.offset+n:0;
}
bool cv_message_copy(CvQueue *q,unsigned *boundary,CvOperation *op,ViByte *buf,
                     ViUInt32 count,ViUInt32 *done,ViStatus *status) {
    size_t n=count-*done;
    if (n>q->used) n=q->used;
    const ViByte *p=n?q->bytes+q->offset:NULL;
    const ViByte *term=n && op->term_enabled?memchr(p,op->termchar,n):NULL;
    if (term) n=(size_t)(term-p)+1;
    *done+=(ViUInt32)cv_queue_read(q,buf+*done,n);
    unsigned reason=q->used ? 0 : *boundary;
    if (!q->used) *boundary=0;
    if (reason&4) *status=VI_SUCCESS;
    else if (term || ((reason&2) && op->term_enabled)) *status=VI_SUCCESS_TERM_CHAR;
    else if (*done==count) *status=VI_SUCCESS_MAX_CNT;
    else return false;
    return true;
}
