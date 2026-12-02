#include "cv_core.h"
#include <stdlib.h>
#include <string.h>

static ViStatus open_session(ViSession rm,ViConstRsrc name,ViAccessMode mode,ViUInt32 timeout,
                             ViPSession out,bool listener) {
    if (!out) return VI_ERROR_USER_BUF;
    *out=VI_NULL;
    if (!name) return VI_ERROR_INV_PARAMETER;
    if (mode & ~(ViAccessMode)(VI_EXCLUSIVE_LOCK|VI_LOAD_CONFIG)) return VI_ERROR_INV_ACC_MODE;
    CvObject *manager;
    ViStatus st=cv_acquire(rm,CV_OBJ_RM,&manager);
    if (st<0) return st;
    CvResource r;
    CvManager *m=(CvManager *)manager;
    CvSession *s=NULL;
    CvOpenConfig cfg={0};
    if (!cv_resolve(m,name,&r,NULL)) st=VI_ERROR_INV_RSRC_NAME;
    else if (r.secure) st=VI_ERROR_INV_PROT;
    else if (listener && r.kind!=CV_TCP) st=VI_ERROR_NSUP_OPER;
    else st=cv_open_config(m,&r,&cfg);
    if (st>=0 && !(s=cv_create_session(&r,m))) st=VI_ERROR_ALLOC;
    if (st>=0) {
        CvOperation op=cv_operation(s,timeout ? timeout : 2000,true);
        switch (r.kind) {
        case CV_TCP: case CV_ASRL: st=cv_stream_open(s,&cfg,&op,listener); break;
        case CV_HISLIP: st=cv_hislip_open(s,&cfg,&op); break;
        case CV_VXI11: st=cv_vxi_open(s,&cfg,&op); break;
        case CV_USBTMC: case CV_USBRAW: st=cv_usb_open(s,&cfg,&op); break;
        case CV_GPIB: st=cv_gpib_open(s,&cfg,&op); break;
        case CV_MOCK: st=cv_mock_open(s); break;
        default: st=VI_ERROR_NSUP_OPER; break;
        }
    }
    if (st>=0 && (mode&VI_EXCLUSIVE_LOCK)) st=cv_lock_take(s,VI_EXCLUSIVE_LOCK,timeout,NULL,NULL);
    if (st>=0) {
        s->opening_rm=NULL;
        st=cv_publish(&s->base,manager,out);
        if (st>=0) {
            s=NULL;
            if (mode&VI_LOAD_CONFIG) st=VI_WARN_CONFIG_NLOADED;
        }
    }
    if (s) cv_abandon(&s->base);
    cv_config_free(&cfg);
    cv_release(manager);
    return st;
}
ViStatus viOpen(ViSession rm,ViConstRsrc name,ViAccessMode mode,ViUInt32 timeout,ViPSession out) {
    return open_session(rm,name,mode,timeout,out,false);
}
ViStatus wrvisaOpenTcpListener(ViSession rm,ViConstRsrc name,ViPSession out) {
    return open_session(rm,name,VI_NO_LOCK,0,out,true);
}

typedef enum { IO_READ,IO_WRITE,IO_SOME,IO_CLEAR,IO_FLUSH,IO_STB,IO_TRIGGER,IO_USB } Action;
static ViStatus read_some(CvSession *s,CvOperation *op,ViBuf buf,ViUInt32 capacity,ViUInt32 *done) {
    ViByte *temporary=malloc(capacity);
    if (!temporary) return VI_ERROR_ALLOC;
    ViStatus st=s->backend->read(s,op,temporary,capacity,done);
    if (st>=0) memcpy(buf,temporary,*done);
    else if (*done) {
        /* Move the tentative bytes back ahead of any unused bytes in read-ahead. */
        CvQueue restored={.bytes=temporary,.used=*done,.allocated=capacity};
        CvQueue *pending=&s->pending;
        ViStatus saved=cv_queue_append(&restored,pending->used?pending->bytes+pending->offset:NULL,pending->used);
        if (saved>=0) { free(pending->bytes); *pending=restored; temporary=NULL; }
        else st=saved;
        *done=0;
    }
    free(temporary);
    return st;
}
static ViStatus flush_buffers(CvSession *s,CvOperation *op,ViUInt32 mask) {
    if (!mask || mask>255 || (mask & (mask>>2) & (VI_READ_BUF|VI_WRITE_BUF|VI_IO_IN_BUF|VI_IO_OUT_BUF)))
        return VI_ERROR_INV_MASK;
    if (s->resource.kind==CV_ASRL) {
        if (mask&(VI_READ_BUF|VI_READ_BUF_DISCARD)) mask|=VI_IO_IN_BUF_DISCARD;
        if (mask&VI_WRITE_BUF_DISCARD) mask|=VI_IO_OUT_BUF_DISCARD;
        if (mask&VI_WRITE_BUF) mask|=VI_IO_OUT_BUF;
    }
    /* The public ABI has no formatted I/O calls. Its empty formatting
       buffers must never consume unformatted instrument replies. */
    mask&=VI_IO_IN_BUF|VI_IO_IN_BUF_DISCARD|VI_IO_OUT_BUF|VI_IO_OUT_BUF_DISCARD;
    if (!mask) return VI_SUCCESS;
    return s->backend->flush ? s->backend->flush(s,op,(ViUInt16)mask) : VI_WARN_NSUP_BUF;
}
static ViStatus perform(CvSession *s,Action a,ViBuf buf,ViUInt32 n,ViUInt32 *done,ViUInt32 arg,
                        const wrvisa_usb_control_request_v1 *usb) {
    ViStatus st=cv_lock_access(s);
    if (st<0) return st;
    CvOperation op=cv_operation(s,arg,a==IO_SOME);
    op.some=a==IO_SOME;
    const CvBackend *b=s->backend;
    CvMutex *gate;
    switch (a) {
    case IO_READ: case IO_SOME: case IO_CLEAR: case IO_FLUSH: gate=&s->read_gate; break;
    case IO_WRITE: gate=&s->write_gate; break;
    default: gate=&s->control_gate; break;
    }
    st=cv_gate(gate,&op);
    if (st<0) return st;
    bool second=a==IO_CLEAR || a==IO_FLUSH;
    if (second) {
        st=cv_gate(&s->write_gate,&op);
        if (st<0) { cv_mutex_unlock(gate); return st; }
    }
    switch (a) {
    case IO_SOME: st=read_some(s,&op,buf,n,done); break;
    case IO_READ:
        st= !n ? VI_SUCCESS_MAX_CNT : b->read(s,&op,buf,n,done); break;
    case IO_WRITE: st=b->write(s,&op,buf,n,done); break;
    case IO_CLEAR: st=b->clear ? b->clear(s,&op) : VI_ERROR_NSUP_OPER; break;
    case IO_FLUSH: st=flush_buffers(s,&op,arg); break;
    case IO_STB: st=b->stb ? b->stb(s,&op,(ViUInt16 *)buf) : VI_ERROR_NSUP_OPER; break;
    case IO_TRIGGER: st=arg!=VI_TRIG_PROT_DEFAULT ? VI_ERROR_INV_PROT : b->trigger ? b->trigger(s,&op) : VI_ERROR_NSUP_OPER; break;
    case IO_USB:
        if (!b->control || (arg && s->resource.kind!=CV_USBRAW)) st=VI_ERROR_NSUP_OPER;
        else st=b->control(s,&op,usb,buf,n,done);
        break;
    }
    if (second) cv_mutex_unlock(&s->write_gate);
    cv_mutex_unlock(gate);
    return st;
}
static ViStatus action(ViSession h,Action a,ViBuf buf,ViUInt32 n,ViPUInt32 actual,ViUInt32 arg,
                       const wrvisa_usb_control_request_v1 *usb) {
    ViUInt32 discarded=0;
    if (!actual) actual=&discarded;
    *actual=0;
    if (!buf && n) return VI_ERROR_USER_BUF;
    CvObject *o;
    if (cv_acquire(h,CV_OBJ_SESSION,&o)<0) return VI_ERROR_INV_OBJECT;
    ViByte dummy=0;
    ViStatus st=perform((CvSession *)o,a,buf ? buf : &dummy,n,actual,arg,usb);
    cv_release(o);
    return st;
}
ViStatus viRead(ViSession h,ViPBuf p,ViUInt32 n,ViPUInt32 done) {
    return action(h,IO_READ,p,n,done,0,NULL);
}
ViStatus wrvisaReadSome(ViSession h,ViPBuf p,ViUInt32 n,ViUInt32 timeout,ViPUInt32 done) {
    if (!p || !n || !done) return VI_ERROR_INV_PARAMETER;
    return action(h,IO_SOME,p,n,done,timeout,NULL);
}
ViStatus viWrite(ViSession h,ViConstBuf p,ViUInt32 n,ViPUInt32 done) {
    return action(h,IO_WRITE,(ViBuf)p,n,done,0,NULL);
}
ViStatus viClear(ViSession h) { return action(h,IO_CLEAR,NULL,0,NULL,0,NULL); }
ViStatus viFlush(ViSession h,ViUInt16 mask) { return action(h,IO_FLUSH,NULL,0,NULL,mask,NULL); }
ViStatus viReadSTB(ViSession h,ViPUInt16 out) {
    if (!out) return VI_ERROR_USER_BUF;
    *out=0;
    return action(h,IO_STB,(ViBuf)out,0,NULL,0,NULL);
}
ViStatus viAssertTrigger(ViSession h,ViUInt16 protocol) {
    return action(h,IO_TRIGGER,NULL,0,NULL,protocol,NULL);
}
ViStatus viSetBuf(ViSession h,ViUInt16 mask,ViUInt32 size) {
    CvObject *o;
    if (cv_acquire(h,CV_OBJ_SESSION,&o)<0) return VI_ERROR_INV_OBJECT;
    CvSession *s=(CvSession *)o;
    ViStatus st;
    if (!mask || (mask&~(VI_READ_BUF|VI_WRITE_BUF|VI_IO_IN_BUF|VI_IO_OUT_BUF))) st=VI_ERROR_INV_MASK;
    else if (!size) st=VI_ERROR_INV_SIZE;
    else {
        ViUInt32 ignored;
        st=perform(s,IO_FLUSH,NULL,0,&ignored,mask,NULL);
        if (st>=0) {
            cv_mutex_lock(&o->mutex);
            if (mask&VI_READ_BUF) s->read_buffer=size;
            if (mask&VI_WRITE_BUF) s->write_buffer=size;
            cv_mutex_unlock(&o->mutex);
            if (mask&(VI_IO_IN_BUF|VI_IO_OUT_BUF)) st=VI_WARN_NSUP_BUF;
        }
    }
    cv_release(o);
    return st;
}
ViStatus viTerminate(ViObject h,ViUInt16 degree,ViJobId job) {
    if (degree!=VI_NULL) return VI_ERROR_INV_DEGREE;
    if (job!=VI_NULL) return VI_ERROR_INV_JOB_ID;
    CvObject *o;
    if (cv_acquire(h,CV_OBJ_SESSION,&o)<0) return VI_ERROR_INV_OBJECT;
    CvSession *s=(CvSession *)o;
    atomic_fetch_add(&s->epoch,1);
    if (s->backend->cancel) s->backend->cancel(s);
    cv_release(o);
    return VI_SUCCESS;
}
ViStatus viLock(ViSession h,ViAccessMode type,ViUInt32 timeout,ViConstKeyId key,ViChar granted[]) {
    CvObject *o;
    if (cv_acquire(h,CV_OBJ_SESSION,&o)<0) return VI_ERROR_INV_OBJECT;
    ViStatus st=cv_lock_take((CvSession *)o,type,timeout,key,granted);
    cv_release(o);
    return st;
}
ViStatus viUnlock(ViSession h) {
    CvObject *o;
    if (cv_acquire(h,CV_OBJ_SESSION,&o)<0) return VI_ERROR_INV_OBJECT;
    ViStatus st=cv_lock_drop((CvSession *)o);
    cv_release(o);
    return st;
}
ViStatus cv_session_available(CvSession *s,ViPUInt32 count) {
    if (!s->backend->available) return VI_ERROR_NSUP_OPER;
    ViStatus st=cv_lock_access(s);
    if (st<0) return st;
    if (!cv_mutex_try(&s->read_gate)) return VI_ERROR_RSRC_BUSY;
    st=s->backend->available(s,count);
    cv_mutex_unlock(&s->read_gate);
    return st;
}
ViStatus wrvisaGetAvailableBytes(ViSession h,ViPUInt32 count) {
    if (!count) return VI_ERROR_INV_PARAMETER;
    CvObject *o;
    if (cv_acquire(h,CV_OBJ_SESSION,&o)<0) return VI_ERROR_INV_OBJECT;
    ViStatus st=cv_session_available((CvSession *)o,count);
    cv_release(o);
    return st;
}
ViStatus wrvisaGetTcpListenerPeer(ViSession h,ViBoolean *connected,ViChar host[],ViPUInt16 port) {
    if (!connected || !port || !host) return VI_ERROR_INV_PARAMETER;
    CvObject *o;
    if (cv_acquire(h,CV_OBJ_SESSION,&o)<0) return VI_ERROR_INV_OBJECT;
    CvSession *s=(CvSession *)o;
    ViStatus st=s->backend->peer?s->backend->peer(s,connected,host,port):VI_ERROR_NSUP_OPER;
    cv_release(o);
    return st;
}
ViStatus wrvisaUsbControlTransfer(ViSession h,const wrvisa_usb_control_request_v1 *v,ViBuf data,
                                 ViUInt32 count,ViPUInt32 actual) {
    if (!v) return VI_ERROR_INV_PARAMETER;
    if (v->struct_size<sizeof *v) return VI_ERROR_INV_SIZE;
    if (v->abi_major!=1 || v->abi_minor!=0) return VI_ERROR_NSUP_OPER;
    if (count>UINT16_MAX) return VI_ERROR_INV_SIZE;
    if (v->flags || v->reserved16 || v->reserved[0] || v->reserved[1] || v->reserved[2]) return VI_ERROR_INV_PARAMETER;
    return action(h,IO_USB,data,count,actual,1,v);
}
static ViStatus usb_standard(ViSession h,ViInt16 type,ViInt16 request,ViUInt16 value,ViUInt16 index,
                            ViUInt16 length,ViBuf buf,ViPUInt16 actual,bool in) {
    if (actual) *actual=0;
    if (type<0 || type>255 || request<0 || request>255) return VI_ERROR_INV_PARAMETER;
    if (((type&0x80)!=0)!=in) return VI_ERROR_INV_MASK;
    wrvisa_usb_control_request_v1 v={.struct_size=sizeof v,.abi_major=1,
        .request_type=(ViUInt8)type,.request=(ViUInt8)request,.value=value,.index=index};
    ViUInt32 n=0;
    ViStatus st=action(h,IO_USB,buf,length,&n,0,&v);
    if (actual) *actual=(ViUInt16)n;
    return st;
}
ViStatus viUsbControlIn(ViSession h,ViInt16 type,ViInt16 request,ViUInt16 value,ViUInt16 index,
                        ViUInt16 length,ViPBuf buf,ViPUInt16 actual) {
    return usb_standard(h,type,request,value,index,length,buf,actual,true);
}
ViStatus viUsbControlOut(ViSession h,ViInt16 type,ViInt16 request,ViUInt16 value,ViUInt16 index,
                         ViUInt16 length,ViConstBuf buf) {
    return usb_standard(h,type,request,value,index,length,(ViBuf)buf,NULL,false);
}
