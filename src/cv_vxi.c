#include "cv_wire.h"
#include <stdlib.h>
#include <string.h>

enum { PMAP=100000, CORE=0x0607af, ABORT_PROGRAM=0x0607b0, LIMIT=16*1024*1024 };
typedef struct {
    CvWire core,abort;
    CvMutex gate,abort_gate;
    atomic_bool outstanding;
    uint32_t link,max_recv;
    bool linked,remote_exclusive;
    unsigned boundary;
    char address[VI_FIND_BUFLEN];
} Vxi;
static atomic_uint sequence=1000;
static ViStatus device_error(uint32_t error) {
    switch (error) {
    case 0:return VI_SUCCESS;
    case 3:case 4:case 6:return VI_ERROR_CONN_LOST;
    case 5:case 21:return VI_ERROR_INV_PARAMETER;
    case 8:return VI_ERROR_NSUP_OPER; case 9:return VI_ERROR_ALLOC;
    case 11:return VI_ERROR_RSRC_LOCKED; case 12:return VI_ERROR_SESN_NLOCKED;
    case 15:return VI_ERROR_TMO; case 23:return VI_ERROR_ABORT;
    case 29:return VI_ERROR_RSRC_BUSY; default:return VI_ERROR_IO;
    }
}

static ViStatus rpc(CvWire *w,CvOperation *op,unsigned program,unsigned proc,
                    const uint32_t *args,size_t words,const ViByte *opaque,size_t len,CvQueue *reply) {
    size_t pad=(len+3)&~(size_t)3, size=44+4*words+(opaque ? 4+pad : 0);
    ViByte *packet=calloc(1,size);
    if (!packet) return VI_ERROR_ALLOC;
    uint32_t xid=atomic_fetch_add(&sequence,1);
    uint32_t header[]={UINT32_C(0x80000000)|(uint32_t)(size-4),xid,0,2,program,program==PMAP?2u:1u,proc,0,0,0,0};
    for (size_t i=0;i<11;++i) cv_put32(packet+i*4,header[i]);
    for (size_t i=0;i<words;++i) cv_put32(packet+44+i*4,args[i]);
    if (opaque) { cv_put32(packet+44+4*words,(uint32_t)len); memcpy(packet+48+4*words,opaque,len); }
    ViStatus st=cv_wire_send(w,op,packet,size);
    free(packet);
    if (st<0) return st;
    for (;;) {
        /* Do not consume a partial record. Aborted operations may leave a late
           reply which the next call discards by XID, including fragmented replies. */
        size_t pos=0,total=0; unsigned fragments=0; bool last=false;
        while (!last) {
            st=cv_wire_fill(w,op,pos+4);
            if (st<0) return st;
            uint32_t tag=cv_be32(w->incoming.bytes+w->incoming.offset+pos);
            size_t n=tag&INT32_MAX; last=(tag>>31)!=0;
            if (++fragments>4096 || n>LIMIT+128-total) { w->broken=true; return VI_ERROR_IO; }
            total+=n; pos+=4+n;
            st=cv_wire_fill(w,op,pos);
            if (st<0) return st;
        }
        cv_queue_clear(reply);
        const ViByte *p=w->incoming.bytes+w->incoming.offset;
        size_t at=0;
        while (at<pos) {
            size_t n=cv_be32(p+at)&INT32_MAX;
            st=cv_queue_append(reply,p+at+4,n);
            if (st<0) return st;
            at+=n+4;
        }
        cv_wire_consume(w,pos);
        if (total<24) return VI_ERROR_IO;
        p=reply->bytes;
        if (cv_be32(p)!=xid) { if (!cv_remaining(op->deadline)) return VI_ERROR_TMO; continue; }
        if (cv_be32(p+4)!=1 || cv_be32(p+8)!=0) return VI_ERROR_IO;
        size_t verifier=cv_be32(p+16);
        if (verifier>total-24) return VI_ERROR_IO;
        size_t offset=20+((verifier+3)&~(size_t)3);
        if (offset+4>total || cv_be32(p+offset)!=0) return VI_ERROR_IO;
        reply->offset=offset+4;
        reply->used=total-reply->offset;
        return VI_SUCCESS;
    }
}
static const ViByte *result(const CvQueue *q) { return q->bytes+q->offset; }
static ViStatus enter(Vxi *v,CvOperation *op) {
    ViStatus st=cv_gate(&v->gate,op);
    if (st>=0) atomic_store(&v->outstanding,true);
    return st;
}
static void leave(Vxi *v) {
    atomic_store(&v->outstanding,false);
    cv_mutex_unlock(&v->gate);
}
static void abort_call(CvSession *s) {
    Vxi *v=s->transport;
    if (!v->linked || v->abort.fd==CV_INVALID_SOCKET || !atomic_load(&v->outstanding)) return;
    if (!cv_mutex_try(&v->abort_gate)) return;
    CvOperation op=cv_operation(s,350,true); op.cleanup=true;
    CvQueue reply={0};
    rpc(&v->abort,&op,ABORT_PROGRAM,1,&v->link,1,NULL,0,&reply);
    free(reply.bytes);
    cv_mutex_unlock(&v->abort_gate);
}
static ViStatus core_rpc(CvSession *s,CvOperation *op,unsigned proc,const uint32_t *args,size_t words,
                         const ViByte *data,size_t n,CvQueue *reply) {
    Vxi *v=s->transport;
    ViStatus st=rpc(&v->core,op,CORE,proc,args,words,data,n,reply);
    if (st==VI_ERROR_TMO) abort_call(s);
    return st;
}
static ViStatus read_vxi(CvSession *s,CvOperation *op,ViByte *buf,ViUInt32 n,ViUInt32 *done) {
    Vxi *v=s->transport;
    ViStatus st=enter(v,op);
    if (st<0) return st;
    CvQueue reply={0};
    while (!cv_message_copy(&s->pending,&v->boundary,op,buf,n,done,&st)) {
        uint32_t count=n-*done;
        if (count>v->max_recv) count=v->max_recv;
        uint32_t t=cv_remaining(op->deadline);
        const uint32_t args[]={v->link,count,t,t,op->term_enabled?128u:0u,op->termchar};
        st=core_rpc(s,op,12,args,6,NULL,0,&reply);
        if (st<0) break;
        const ViByte *r=result(&reply);
        if (reply.used<12) { st=VI_ERROR_IO; break; }
        uint32_t error=cv_be32(r),reason=cv_be32(r+4),size=cv_be32(r+8);
        /* Only successful device_read replies confirm payload delivery. Earlier
           successful fragments already copied into this read remain visible. */
        if (error) { st=device_error(error); break; }
        if (size>count || size>reply.used-12 || (reason&~7u)) { st=VI_ERROR_IO; break; }
        st=cv_queue_append(&s->pending,r+12,size);
        if (st<0) break;
        v->boundary=reason&6;
        if (!size && !v->boundary) { st=VI_ERROR_IO; break; }
    }
    free(reply.bytes); leave(v);
    return st;
}
static ViStatus write_vxi(CvSession *s,CvOperation *op,const ViByte *buf,ViUInt32 n,ViUInt32 *done) {
    Vxi *v=s->transport;
    if (!n) return VI_SUCCESS;
    ViStatus st=enter(v,op);
    if (st<0) return st;
    CvQueue reply={0};
    while (*done<n) {
        uint32_t chunk=n-*done, t=cv_remaining(op->deadline);
        if (chunk>v->max_recv) chunk=v->max_recv;
        const uint32_t args[]={v->link,t,t,op->send_end && chunk==n-*done?8u:0u};
        st=core_rpc(s,op,11,args,4,buf+*done,chunk,&reply);
        if (st<0) break;
        const ViByte *r=result(&reply);
        if (reply.used<8 || cv_be32(r+4)>chunk) { st=VI_ERROR_IO; break; }
        uint32_t wrote=cv_be32(r+4);
        *done+=wrote; st=device_error(cv_be32(r));
        if (st<0) break;
        if (wrote!=chunk) { st=VI_ERROR_IO; break; }
    }
    free(reply.bytes); leave(v); return st;
}
static ViStatus command(CvSession *s,CvOperation *op,unsigned proc,ViUInt16 *value,bool immediate) {
    Vxi *v=s->transport;
    ViStatus st=enter(v,op);
    if (st<0) return st;
    uint32_t t=cv_remaining(op->deadline);
    uint32_t args[]={v->link,t?1u:0u,t,t};
    size_t words=4;
    if (proc==18) { words=3; if (immediate) args[1]=args[2]=0; }
    if (proc==19) words=1;
    CvQueue reply={0};
    /* A zero remote queue timeout still needs time to receive the response over TCP. */
    CvOperation wire=*op;
    if (immediate) wire.deadline=cv_deadline(2000);
    st=core_rpc(s,&wire,proc,args,words,NULL,0,&reply);
    if (st>=0) {
        if (reply.used<4) st=VI_ERROR_IO;
        else st=device_error(cv_be32(result(&reply)));
        if (st>=0 && value) {
            if (reply.used<8 || cv_be32(result(&reply)+4)>255) st=VI_ERROR_IO;
            else *value=(ViUInt16)cv_be32(result(&reply)+4);
        }
    }
    if (st>=0 && proc==15) { cv_queue_clear(&s->pending); v->boundary=0; }
    if (st>=0 && proc==18) v->remote_exclusive=true;
    if (st>=0 && proc==19) v->remote_exclusive=false;
    free(reply.bytes); leave(v); return st;
}
static ViStatus clear(CvSession *s,CvOperation *op) { return command(s,op,15,NULL,false); }
static ViStatus trigger(CvSession *s,CvOperation *op) { return command(s,op,14,NULL,false); }
static ViStatus stb(CvSession *s,CvOperation *op,ViUInt16 *val) { return command(s,op,13,val,false); }
static ViStatus lock(CvSession *s,CvOperation *op,ViAccessMode type,const char *key) {
    (void)key;
    return type==VI_SHARED_LOCK ? VI_SUCCESS : command(s,op,18,NULL,!cv_remaining(op->deadline));
}
static ViStatus unlock(CvSession *s,CvOperation *op) {
    return ((Vxi *)s->transport)->remote_exclusive ? command(s,op,19,NULL,false) : VI_SUCCESS;
}
static ViStatus flush(CvSession *s,CvOperation *op,ViUInt16 mask) {
    Vxi *v=s->transport;
    ViStatus st=cv_gate(&v->gate,op);
    if (st>=0) {
        if (mask&(VI_READ_BUF|VI_READ_BUF_DISCARD|VI_IO_IN_BUF|VI_IO_IN_BUF_DISCARD)) {
            cv_queue_clear(&s->pending); v->boundary=0;
        }
        cv_mutex_unlock(&v->gate);
    }
    return st;
}
static ViStatus get(CvSession *s,ViAttr a,void *out) {
    Vxi *v=s->transport;
    const char *p;
    if (a==VI_ATTR_TCPIP_ADDR) p=v->address;
    else if (a==VI_ATTR_TCPIP_HOSTNAME) p=s->resource.host;
    else if (a==VI_ATTR_TCPIP_DEVICE_NAME) p=s->resource.device;
    else return VI_ERROR_NSUP_ATTR;
    cv_copy(out,VI_FIND_BUFLEN,p); return VI_SUCCESS;
}
static ViStatus set(CvSession *s,ViAttr a,ViAttrState value) {
    (void)s; (void)value;
    return a==VI_ATTR_TCPIP_ADDR || a==VI_ATTR_TCPIP_HOSTNAME || a==VI_ATTR_TCPIP_DEVICE_NAME ?
           VI_ERROR_ATTR_READONLY : VI_ERROR_NSUP_ATTR;
}
static void destroy(CvSession *s) {
    Vxi *v=s->transport;
    if (v->linked && !v->core.broken) {
        CvOperation op=cv_operation(s,250,true); op.cleanup=true;
        CvQueue reply={0};
        rpc(&v->core,&op,CORE,23,&v->link,1,NULL,0,&reply);
        free(reply.bytes);
    }
    cv_wire_drop(&v->abort); cv_wire_drop(&v->core);
    cv_mutex_destroy(&v->gate); cv_mutex_destroy(&v->abort_gate); free(v);
}
static const CvBackend backend={.destroy=destroy,.read=read_vxi,.write=write_vxi,.clear=clear,.flush=flush,
    .stb=stb,.trigger=trigger,.get=get,.set=set,.remote_lock=lock,.remote_unlock=unlock,.cancel=abort_call};
ViStatus cv_vxi_open(CvSession *s,const CvOpenConfig *cfg,CvOperation *op) {
    Vxi *v=calloc(1,sizeof *v);
    if (!v) return VI_ERROR_ALLOC;
    v->core.fd=v->abort.fd=CV_INVALID_SOCKET; v->max_recv=1024;
    cv_mutex_init(&v->gate); cv_mutex_init(&v->abort_gate); atomic_init(&v->outstanding,false);
    s->transport=v; s->backend=&backend;
    CvWire mapper={.fd=CV_INVALID_SOCKET}; CvQueue reply={0};
    ViStatus st=cv_net_connect(s->resource.host,cfg->service_port,op,&mapper.fd);
    const uint32_t lookup[]={CORE,1,6,0};
    if (st>=0) st=rpc(&mapper,op,PMAP,3,lookup,4,NULL,0,&reply);
    cv_wire_drop(&mapper);
    uint32_t port=0,abort_port=0;
    if (st>=0) {
        if (reply.used!=4 || !(port=cv_be32(result(&reply))) || port>65535) st=VI_ERROR_RSRC_NFOUND;
        else st=cv_net_connect(s->resource.host,(ViUInt16)port,op,&v->core.fd);
    }
    if (st>=0) st=cv_net_peer(v->core.fd,v->address);
    if (st>=0) cv_net_identity(s,v->address,(ViUInt16)port);
    if (st>=0) {
        const uint32_t create[]={atomic_fetch_add(&sequence,1),0,cv_remaining(op->deadline)};
        const char *name=s->resource.device;
        st=rpc(&v->core,op,CORE,10,create,3,(const ViByte *)name,strlen(name),&reply);
    }
    if (st>=0) {
        const ViByte *r=result(&reply);
        if (reply.used<16) st=VI_ERROR_IO;
        else if ((st=device_error(cv_be32(r)))>=0) {
            v->link=cv_be32(r+4); v->linked=true;
            abort_port=cv_be32(r+8); uint32_t max=cv_be32(r+12);
            if (!abort_port || abort_port>65535) st=VI_ERROR_IO;
            if (max) v->max_recv=max>LIMIT?LIMIT:max;
        }
    }
    if (st>=0) st=cv_net_connect(s->resource.host,(ViUInt16)abort_port,op,&v->abort.fd);
    free(reply.bytes); return st;
}
