#include "cv_wire.h"
#include <stdlib.h>
#include <string.h>

enum { INITIALIZE=0, INITIALIZED=1, FATAL=2, ERROR_FRAME=3, LOCK=4, LOCKED=5, DATA=6, END=7,
       CLEAR_COMPLETE=8, CLEAR_ACK=9, TRIGGER=12, INTERRUPTED=13, ASYNC_INTERRUPTED=14, MAX_SIZE=15,
       MAX_SIZE_REPLY=16, ASYNC_INIT=17, ASYNC_READY=18, CLEAR=19, SRQ=20, STATUS=21, STATUS_REPLY=22,
       ASYNC_CLEAR_ACK=23, LIMIT=16*1024*1024 };
typedef struct { unsigned type,ctrl; uint32_t id; const ViByte *data; size_t size; } Frame;
typedef struct {
    CvWire sync,async;
    CvMutex gate;
    uint32_t next,last,delivered,incoming;
    unsigned boundary;
    bool overlap,rmt,dead,sync_interrupted,async_interrupted;
    size_t maximum;
    ViUInt16 port;
    char address[VI_FIND_BUFLEN];
} Hi;

static ViStatus send_frame(CvWire *w,CvOperation *op,unsigned type,unsigned ctrl,uint32_t id,
                           const void *data,size_t length) {
    ViByte *p=malloc(16+length);
    if (!p) return VI_ERROR_ALLOC;
    p[0]='H'; p[1]='S'; p[2]=(ViByte)type; p[3]=(ViByte)ctrl;
    cv_put32(p+4,id); cv_put32(p+8,0); cv_put32(p+12,(uint32_t)length);
    if (length) memcpy(p+16,data,length);
    ViStatus st=cv_wire_send(w,op,p,16+length);
    free(p); return st;
}
static ViStatus frame(CvWire *w,CvOperation *op,Frame *f) {
    ViStatus st=cv_wire_fill(w,op,16);
    if (st<0) return st;
    const ViByte *p=w->incoming.bytes+w->incoming.offset;
    if (p[0]!='H' || p[1]!='S' || cv_be32(p+8) || cv_be32(p+12)>LIMIT) { w->broken=true; return VI_ERROR_IO; }
    size_t n=cv_be32(p+12);
    st=cv_wire_fill(w,op,16+n);
    if (st<0) return st;
    p=w->incoming.bytes+w->incoming.offset;
    *f=(Frame){p[2],p[3],cv_be32(p+4),p+16,n};
    cv_wire_consume(w,16+n);
    if (f->type==FATAL) { w->broken=true; return VI_ERROR_CONN_LOST; }
    return f->type==ERROR_FRAME ? VI_ERROR_IO : VI_SUCCESS;
}
static ViStatus expect(Hi *h,CvWire *w,CvOperation *op,unsigned type,Frame *f) {
    for (;;) {
        ViStatus st=frame(w,op,f);
        if (st<0) return st;
        if (f->type==type) return VI_SUCCESS;
        if (f->type==ASYNC_INTERRUPTED) h->async_interrupted=true;
        else if (f->type==INTERRUPTED) h->sync_interrupted=true;
        else if (f->type!=SRQ && f->type!=DATA && f->type!=END) return VI_ERROR_IO;
        if (!cv_remaining(op->deadline)) return VI_ERROR_TMO;
    }
}
static ViStatus request(Hi *h,CvWire *w,CvOperation *op,unsigned type,unsigned ctrl,uint32_t id,
                        const void *data,size_t size,unsigned answer,Frame *f) {
    ViStatus st=send_frame(w,op,type,ctrl,id,data,size);
    return st<0 ? st : expect(h,w,op,answer,f);
}
static void reset(Hi *h,CvSession *s) {
    h->next=UINT32_C(0xffffff00);
    h->last=h->delivered=h->next-2;
    h->rmt=false; h->boundary=0; h->sync_interrupted=false; h->async_interrupted=false;
    cv_queue_clear(&s->pending);
}
static ViStatus device_clear(CvSession *s,CvOperation *op) {
    Hi *h=s->transport; Frame f;
    ViStatus st=request(h,&h->async,op,CLEAR,0,0,NULL,0,ASYNC_CLEAR_ACK,&f);
    if (st>=0) st=request(h,&h->sync,op,CLEAR_COMPLETE,f.ctrl&1,0,NULL,0,CLEAR_ACK,&f);
    if (st>=0) { h->overlap=(f.ctrl&1)!=0; reset(h,s); }
    return st;
}
/* Keep partially received frames for passive reads. If a command/response was
   interrupted, complete the protocol clear before releasing the shared channel. */
static ViStatus recover(CvSession *s,ViStatus st) {
    Hi *h=s->transport;
    if (st==VI_ERROR_TMO || st==VI_ERROR_ABORT) {
        if (atomic_load(&s->base.closed)) return st;
        CvOperation cleanup=cv_operation(s,2000,true); cleanup.cleanup=true;
        if (device_clear(s,&cleanup)<0) { h->dead=true; return VI_ERROR_CONN_LOST; }
    } else if (st==VI_ERROR_CONN_LOST) h->dead=true;
    return st;
}
static ViStatus enter(Hi *h,CvOperation *op) {
    ViStatus st=cv_gate(&h->gate,op);
    if (st>=0 && h->dead) { cv_mutex_unlock(&h->gate); return VI_ERROR_CONN_LOST; }
    return st;
}
static ViStatus send_data(CvSession *s,CvOperation *op,const ViByte *buf,ViUInt32 n,ViUInt32 *done) {
    if (!n) return VI_SUCCESS;
    Hi *h=s->transport;
    ViStatus st=enter(h,op);
    if (st<0) return st;
    if (!h->overlap) { cv_queue_clear(&s->pending); h->boundary=0; }
    while (*done<n) {
        size_t size=n-*done;
        if (size>h->maximum) size=h->maximum;
        unsigned type=(op->send_end && size==n-*done) ? END : DATA;
        st=send_frame(&h->sync,op,type,h->rmt,h->next,buf+*done,size);
        if (st<0) { st=recover(s,st); break; }
        h->rmt=false; h->last=h->next; h->next+=2; *done+=(ViUInt32)size;
    }
    cv_mutex_unlock(&h->gate); return st;
}
static ViStatus read_data(CvSession *s,CvOperation *op,ViByte *buf,ViUInt32 n,ViUInt32 *done) {
    Hi *h=s->transport;
    ViStatus st=enter(h,op);
    if (st<0) return st;
    for (;;) {
        bool finished=cv_message_copy(&s->pending,&h->boundary,op,buf,n,done,&st);
        if (!s->pending.used && h->incoming!=UINT32_MAX) h->delivered=h->incoming;
        if (finished) { if (st==VI_SUCCESS) h->rmt=true; break; }
        Frame f;
        st=frame(&h->sync,op,&f);
        if (st<0) {
            if (!op->some && st==VI_ERROR_TMO && h->sync.incoming.used) {
                /* A truncated header/payload is not a completed instrument message. */
                h->dead=true;
                st=VI_ERROR_CONN_LOST;
            } else if (!op->some || st!=VI_ERROR_TMO) st=recover(s,st);
            break;
        }
        if (f.type==INTERRUPTED) {
            h->sync_interrupted=true;
            if (!h->async_interrupted) st=expect(h,&h->async,op,ASYNC_INTERRUPTED,&f);
            h->sync_interrupted=h->async_interrupted=false; h->boundary=0; cv_queue_clear(&s->pending);
            if (st<0) break;
            continue;
        }
        if (f.type!=DATA && f.type!=END) { st=VI_ERROR_IO; break; }
        if (!h->overlap && f.id!=UINT32_MAX && f.id!=h->last) continue;
        h->incoming=f.id;
        h->boundary=f.type==END ? 4u : 0u;
        st=cv_queue_append(&s->pending,f.data,f.size);
        if (st<0) { h->dead=true; break; }
    }
    cv_mutex_unlock(&h->gate); return st;
}
static ViStatus clear(CvSession *s,CvOperation *op) {
    Hi *h=s->transport;
    ViStatus st=enter(h,op);
    if (st>=0) { st=device_clear(s,op); cv_mutex_unlock(&h->gate); }
    return st;
}
static ViStatus stb(CvSession *s,CvOperation *op,ViUInt16 *value) {
    Hi *h=s->transport; Frame f;
    ViStatus st=enter(h,op);
    if (st>=0) {
        st=request(h,&h->async,op,STATUS,h->rmt,h->overlap?h->delivered:h->last,NULL,0,STATUS_REPLY,&f);
        if (st>=0) { h->rmt=false; *value=(ViUInt16)f.ctrl; }
        else st=recover(s,st);
        cv_mutex_unlock(&h->gate);
    }
    return st;
}
static ViStatus trigger(CvSession *s,CvOperation *op) {
    Hi *h=s->transport;
    ViStatus st=enter(h,op);
    if (st>=0) {
        st=send_frame(&h->sync,op,TRIGGER,h->rmt,h->next,NULL,0);
        if (st>=0) {
            h->rmt=false; h->last=h->next; h->next+=2;
            if (!h->overlap) { cv_queue_clear(&s->pending); h->boundary=0; }
        } else st=recover(s,st);
        cv_mutex_unlock(&h->gate);
    }
    return st;
}
static ViStatus remote(CvSession *s,CvOperation *op,bool acquire,ViAccessMode mode,const char *key) {
    Hi *h=s->transport;
    ViStatus st=enter(h,op);
    if (st<0) return st;
    uint32_t timeout=cv_remaining(op->deadline);
    CvOperation net=*op;
    if (!timeout) net.deadline=cv_deadline(2000);
    size_t n=acquire && mode==VI_SHARED_LOCK ? strlen(key) : 0;
    Frame f;
    st=request(h,&h->async,&net,LOCK,acquire?1:0,acquire?timeout:h->last,key,n,LOCKED,&f);
    if (st>=0 && f.ctrl!=1 && (acquire || f.ctrl!=2)) st=acquire?VI_ERROR_RSRC_LOCKED:VI_ERROR_SESN_NLOCKED;
    cv_mutex_unlock(&h->gate);
    return st;
}
static ViStatus lock(CvSession *s,CvOperation *op,ViAccessMode mode,const char *key) {
    return remote(s,op,true,mode,key);
}
static ViStatus unlock(CvSession *s,CvOperation *op) { return remote(s,op,false,0,""); }
static ViStatus flush(CvSession *s,CvOperation *op,ViUInt16 mask) {
    Hi *h=s->transport;
    ViStatus st=enter(h,op);
    if (st>=0) {
        if (mask&(VI_READ_BUF|VI_READ_BUF_DISCARD|VI_IO_IN_BUF|VI_IO_IN_BUF_DISCARD)) {
            cv_queue_clear(&s->pending); h->boundary=0;
        }
        cv_mutex_unlock(&h->gate);
    }
    return st;
}
static ViStatus get(CvSession *s,ViAttr a,void *out) {
    Hi *h=s->transport;
    switch (a) {
    case VI_ATTR_TCPIP_ADDR: cv_copy(out,VI_FIND_BUFLEN,h->address); break;
    case VI_ATTR_TCPIP_HOSTNAME: cv_copy(out,VI_FIND_BUFLEN,s->resource.host); break;
    case VI_ATTR_TCPIP_DEVICE_NAME: cv_copy(out,VI_FIND_BUFLEN,s->resource.device); break;
    case VI_ATTR_TCPIP_NODELAY: case VI_ATTR_TCPIP_KEEPALIVE: return cv_net_option(h->sync.fd,a,out,false);
    default:return VI_ERROR_NSUP_ATTR;
    }
    return VI_SUCCESS;
}
static ViStatus set(CvSession *s,ViAttr a,ViAttrState val) {
    Hi *h=s->transport;
    if (a==VI_ATTR_TCPIP_ADDR || a==VI_ATTR_TCPIP_HOSTNAME || a==VI_ATTR_TCPIP_DEVICE_NAME) return VI_ERROR_ATTR_READONLY;
    if (a!=VI_ATTR_TCPIP_NODELAY && a!=VI_ATTR_TCPIP_KEEPALIVE) return VI_ERROR_NSUP_ATTR;
    if (val>1) return VI_ERROR_NSUP_ATTR_STATE;
    ViBoolean v=(ViBoolean)val,prior;
    ViStatus st=cv_net_option(h->sync.fd,a,&prior,false);
    if (st>=0) st=cv_net_option(h->sync.fd,a,&v,true);
    if (st>=0) {
        st=cv_net_option(h->async.fd,a,&v,true);
        if (st<0) cv_net_option(h->sync.fd,a,&prior,true);
    }
    return st;
}
static void destroy(CvSession *s) {
    Hi *h=s->transport;
    cv_wire_drop(&h->sync); cv_wire_drop(&h->async);
    cv_mutex_destroy(&h->gate); free(h);
}
static const CvBackend backend={.destroy=destroy,.read=read_data,.write=send_data,.clear=clear,.flush=flush,
    .stb=stb,.trigger=trigger,.get=get,.set=set,.remote_lock=lock,.remote_unlock=unlock};
ViStatus cv_hislip_open(CvSession *s,const CvOpenConfig *cfg,CvOperation *op) {
    Hi *h=calloc(1,sizeof *h);
    if (!h) return VI_ERROR_ALLOC;
    cv_mutex_init(&h->gate);
    h->sync.fd=h->async.fd=CV_INVALID_SOCKET; h->port=cfg->service_port;
    s->transport=h; s->backend=&backend; reset(h,s); h->incoming=UINT32_MAX;
    ViStatus st=cv_net_connect(s->resource.host,h->port,op,&h->sync.fd);
    if (st>=0) st=cv_net_peer(h->sync.fd,h->address);
    if (st>=0) cv_net_identity(s,h->address,h->port);
    Frame f;
    if (st>=0) st=request(h,&h->sync,op,INITIALIZE,0,UINT32_C(0x01005752),
                         s->resource.device,strlen(s->resource.device),INITIALIZED,&f);
    if (st<0) return st;
    if ((f.id>>16)!=0x100 || (f.ctrl&0xfe)) return VI_ERROR_NSUP_OPER;
    uint16_t id=(uint16_t)f.id; h->overlap=(f.ctrl&1)!=0;
    st=cv_net_connect(s->resource.host,h->port,op,&h->async.fd);
    if (st>=0) st=set(s,VI_ATTR_TCPIP_NODELAY,1);
    if (st>=0) st=request(h,&h->async,op,ASYNC_INIT,0,id,NULL,0,ASYNC_READY,&f);
    ViByte max[8]={0}; cv_put32(max+4,LIMIT);
    if (st>=0) st=request(h,&h->async,op,MAX_SIZE,0,0,max,8,MAX_SIZE_REPLY,&f);
    if (st>=0) {
        if (f.size!=8) return VI_ERROR_IO;
        uint64_t peer=(uint64_t)cv_be32(f.data)<<32 | cv_be32(f.data+4);
        if (peer<=16) return VI_ERROR_IO;
        /* The maximum is the whole synchronous message, including its header. */
        h->maximum=(size_t)(peer>LIMIT ? LIMIT-16 : peer-16);
    }
    return st;
}
