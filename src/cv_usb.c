#include "cv_usb.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    CvUsbIo io;
    ViByte tag,status_tag;
    bool raw,loaded,trigger,term_cap,dead;
    unsigned boundary;
} Usb;
static uint32_t little(const ViByte *p) { return p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24; }
static void header(ViByte *p,unsigned id,ViByte tag,uint32_t n) {
    memset(p,0,12); p[0]=(ViByte)id; p[1]=tag; p[2]=(ViByte)~tag;
    for (unsigned i=0;i<4;++i) p[4+i]=(ViByte)(n>>(8*i));
}
static ViByte tag(Usb *u) { if (!++u->tag) ++u->tag; return u->tag; }
static ViStatus enter(Usb *u,CvOperation *op) {
    ViStatus st=cv_gate(u->io.gate,op);
    if (st>=0 && u->dead) { cv_mutex_unlock(u->io.gate); return VI_ERROR_CONN_LOST; }
    return st;
}
static ViStatus ctrl(Usb *u,CvOperation *op,unsigned type,unsigned req,unsigned v,unsigned idx,void *buf,unsigned len) {
    size_t n=0;
    ViStatus st=u->io.control(&u->io,op,(ViByte)type,(ViByte)req,(ViUInt16)v,(ViUInt16)idx,buf,(ViUInt16)len,&n);
    return st>=0 && n!=len ? VI_ERROR_IO : st;
}
static ViStatus caps(Usb *u,CvOperation *op) {
    if (u->loaded) return VI_SUCCESS;
    ViByte b[24];
    ViStatus st=ctrl(u,op,0xa1,7,0,u->io.info.iface,b,sizeof b);
    if (st<0) return st;
    if (b[0]!=1 || b[1] || b[3]<1 || (b[4]&0xf8) || (b[5]&0xfe)) return VI_ERROR_IO;
    for (unsigned i=6;i<12;++i) if (b[i]) return VI_ERROR_IO;
    u->term_cap=(b[5]&1)!=0;
    if (u->io.info.protocol==1) {
        if (b[13]<1 || (b[14]&0xf8) || (b[15]&0xf0) ||
            ((b[15]&3)&~b[14]) || ((b[15]&4) && !u->io.info.interrupt)) return VI_ERROR_IO;
        for (unsigned i=16;i<24;++i) if (b[i]) return VI_ERROR_IO;
        u->trigger=(b[14]&b[15]&1)!=0;
    } else for (unsigned i=12;i<24;++i) if (b[i]) return VI_ERROR_IO;
    u->loaded=true; return VI_SUCCESS;
}
static ViStatus drain(Usb *u,CvOperation *op) {
    unsigned m=u->io.info.packet;
    if (!m || m>2048) return VI_ERROR_IO;
    ViByte data[2048]; size_t n;
    do {
        if (!cv_remaining(op->deadline)) return VI_ERROR_TMO;
        ViStatus st=u->io.transfer(&u->io,op,u->io.info.input,1,data,m,&n);
        if (st<0) return st;
        if (n>m) return VI_ERROR_IO;
    } while (n==m);
    return VI_SUCCESS;
}
/* The device signals completion separately from the initial class request. */
static ViStatus split_operation(Usb *u,CvOperation *op,bool clearing,bool input,ViByte active) {
    ViByte b[8]={0};
    unsigned type=clearing?0xa1:0xa2, req=clearing?5:input?3:1;
    unsigned index=clearing?u->io.info.iface:input?u->io.info.input:u->io.info.output;
    ViStatus st=ctrl(u,op,type,req,clearing?0:active,index,b,clearing?1:2);
    if (st<0) return st;
    if (b[0]!=1 || (!clearing && b[1]!=active)) return VI_ERROR_IO;
    if (!clearing && input) { st=drain(u,op); if (st<0) return st; }
    for (;;) {
        st=ctrl(u,op,type,req+1,0,index,b,clearing?2:8);
        if (st<0) return st;
        if ((b[1]&0xfe) || (!clearing && (b[2] || b[3]))) return VI_ERROR_IO;
        if (b[0]==1) {
            if (b[1]) return VI_ERROR_IO;
            return clearing || !input ? u->io.halt(&u->io,u->io.info.output) : VI_SUCCESS;
        }
        if (b[0]!=2) return VI_ERROR_IO;
        if (b[1]&1) { st=drain(u,op); if (st<0) return st; }
        st=cv_interrupted(op);
        if (st<0) return st;
        if (!cv_remaining(op->deadline)) return VI_ERROR_TMO;
        cv_sleep(1);
    }
}
static void recover(CvSession *s,CvOperation *op,bool input,ViByte active,ViStatus failure) {
    Usb *u=s->transport;
    if (failure==VI_ERROR_CONN_LOST) { u->dead=true; return; }
    if ((failure!=VI_ERROR_ABORT && failure!=VI_ERROR_TMO) || atomic_load(&s->base.closed)) return;
    CvOperation cleanup=*op; cleanup.cleanup=true; cleanup.deadline=cv_deadline(500);
    ViStatus st=split_operation(u,&cleanup,false,input,active);
    if (st<0) { cleanup.deadline=cv_deadline(500); st=split_operation(u,&cleanup,true,false,0); }
    if (st<0) u->dead=true;
    cv_queue_clear(&s->pending); u->boundary=0;
}
static ViStatus read_usb(CvSession *s,CvOperation *op,ViByte *data,ViUInt32 size,ViUInt32 *done) {
    Usb *u=s->transport;
    if (!u->io.info.input) return VI_ERROR_NSUP_OPER;
    ViStatus st=enter(u,op);
    if (st<0) return st;
    while (!cv_message_copy(&s->pending,&u->boundary,op,data,size,done,&st)) {
        uint32_t n=size-*done;
        if (n>1024*1024) n=1024*1024;
        ViByte request[12],active=0;
        size_t cap=n,got=0;
        if (!u->raw) {
            active=tag(u); header(request,2,active,n);
            if (op->term_enabled) {
                st=caps(u,op);
                if (st<0) break;
                if (u->term_cap) { request[8]=2; request[9]=op->termchar; }
            }
            st=u->io.transfer(&u->io,op,u->io.info.output,1,request,12,&got);
            if (st<0 || got!=12) { if (st>=0) st=VI_ERROR_IO; recover(s,op,false,active,st); break; }
            unsigned packet=u->io.info.packet;
            cap=((12u+n+3u)&~(size_t)3);
            if (packet) cap=(cap+packet-1)/packet*packet;
        }
        ViByte *buf=malloc(cap);
        if (!buf) { st=VI_ERROR_ALLOC; break; }
        st=u->io.transfer(&u->io,op,u->io.info.input,u->io.info.in_type,buf,cap,&got);
        size_t bytes=got; ViByte *payload=buf;
        if (got>cap) { st=VI_ERROR_IO; bytes=0; }
        else if (!u->raw) {
            if (got>=12 && buf[0]==2 && buf[1]==active && (unsigned)(buf[2]^active)==255 &&
                !buf[3] && !(buf[8]&0xfe) && !buf[9] && !buf[10] && !buf[11] && little(buf+4)<=n) {
                uint32_t declared=little(buf+4);
                if (st>=0 && declared>got-12) { st=VI_ERROR_IO; bytes=0; }
                else {
                    bytes=declared<got-12?declared:got-12; payload=buf+12;
                    u->boundary=bytes==declared && (buf[8]&1) ? 4u : 0u;
                }
            } else { if (st>=0) st=VI_ERROR_IO; bytes=0; }
        } else if (st>=0 && got<n) u->boundary=4;
        ViStatus saved=cv_queue_append(&s->pending,payload,bytes);
        free(buf);
        if (saved<0) { st=saved; break; }
        if (st<0) {
            ViStatus ignored;
            cv_message_copy(&s->pending,&u->boundary,op,data,size,done,&ignored);
            if (!u->raw) recover(s,op,true,active,st);
            break;
        }
        if (!bytes && !u->boundary) { st=VI_ERROR_IO; break; }
    }
    cv_mutex_unlock(u->io.gate); return st;
}
static ViStatus write_usb(CvSession *s,CvOperation *op,const ViByte *data,ViUInt32 n,ViUInt32 *done) {
    Usb *u=s->transport;
    if (!u->io.info.output) return VI_ERROR_NSUP_OPER;
    ViStatus st=enter(u,op);
    if (st<0) return st;
    if (u->raw) {
        size_t moved=0;
        st=u->io.transfer(&u->io,op,u->io.info.output,u->io.info.out_type,(void *)data,n,&moved);
        if (moved<=n) *done=(ViUInt32)moved; else st=VI_ERROR_IO;
        if (st>=0 && moved!=n) st=VI_ERROR_IO;
    } else while (*done<n) {
        uint32_t chunk=n-*done; if (chunk>1024*1024) chunk=1024*1024;
        size_t len=12+((chunk+3u)&~3u),moved=0;
        ViByte *buf=calloc(1,len);
        if (!buf) { st=VI_ERROR_ALLOC; break; }
        ViByte active=tag(u);
        header(buf,1,active,chunk);
        buf[8]=(ViByte)(op->send_end && chunk==n-*done);
        memcpy(buf+12,data+*done,chunk);
        st=u->io.transfer(&u->io,op,u->io.info.output,1,buf,len,&moved);
        free(buf);
        if (st>=0 && moved!=len) st=VI_ERROR_IO;
        if (st<0) { recover(s,op,false,active,st); break; }
        *done+=chunk;
    }
    cv_mutex_unlock(u->io.gate); return st;
}
static ViStatus clear(CvSession *s,CvOperation *op) {
    Usb *u=s->transport; ViStatus st=enter(u,op);
    if (st<0) return st;
    if (!u->raw) st=split_operation(u,op,true,false,0);
    else {
        if (!u->io.info.input && !u->io.info.output) st=VI_ERROR_NSUP_OPER;
        if (u->io.info.input) st=u->io.halt(&u->io,u->io.info.input);
        if (st>=0 && u->io.info.output) st=u->io.halt(&u->io,u->io.info.output);
    }
    if (st>=0) { cv_queue_clear(&s->pending); u->boundary=0; }
    cv_mutex_unlock(u->io.gate); return st;
}
static ViStatus flush(CvSession *s,CvOperation *op,ViUInt16 mask) {
    Usb *u=s->transport; ViStatus st=enter(u,op);
    if (st>=0) {
        if (mask&(VI_READ_BUF|VI_READ_BUF_DISCARD|VI_IO_IN_BUF|VI_IO_IN_BUF_DISCARD)) {
            cv_queue_clear(&s->pending); u->boundary=0;
        }
        cv_mutex_unlock(u->io.gate);
    }
    return st;
}
static ViStatus stb(CvSession *s,CvOperation *op,ViUInt16 *value) {
    Usb *u=s->transport;
    if (u->raw) return VI_ERROR_NSUP_OPER;
    if (u->io.info.protocol!=1) return VI_ERROR_INV_SETUP;
    ViStatus st=enter(u,op);
    if (st<0) return st;
    CvUsbStatus *notification=u->io.notification;
    if (notification->valid) {
        *value=notification->value;
        *notification=(CvUsbStatus){0};
        cv_mutex_unlock(u->io.gate);
        return VI_SUCCESS;
    }
    st=caps(u,op);
    ViByte b[3], t=++u->status_tag;
    if (t<2 || t>127) t=u->status_tag=2;
    if (st>=0) st=ctrl(u,op,0xa1,128,t,u->io.info.iface,b,3);
    if (st>=0) {
        if (b[0]==0x20) st=VI_ERROR_RSRC_BUSY;
        else if (b[0]!=1 || b[1]!=t || (u->io.info.interrupt && b[2])) st=VI_ERROR_IO;
        else if (!u->io.info.interrupt) *value=b[2];
        else for (;;) {
            size_t n=0;
            st=u->io.transfer(&u->io,op,u->io.info.interrupt,2,b,2,&n);
            if (st<0) break;
            if (n!=2 || !(b[0]&0x80) || !(b[0]&127)) { st=VI_ERROR_IO; break; }
            if ((b[0]&127)==t) { *value=b[1]; break; }
            if ((b[0]&127)==1) {
                notification->value|=b[1];
                notification->valid=true;
            }
            if (!cv_remaining(op->deadline)) { st=VI_ERROR_TMO; break; }
        }
    }
    cv_mutex_unlock(u->io.gate); return st;
}
static ViStatus trigger(CvSession *s,CvOperation *op) {
    Usb *u=s->transport;
    if (u->raw) return VI_ERROR_NSUP_OPER;
    if (u->io.info.protocol!=1) return VI_ERROR_INV_SETUP;
    ViStatus st=enter(u,op);
    if (st>=0) {
        st=caps(u,op);
        if (st>=0 && !u->trigger) st=VI_ERROR_NSUP_OPER;
        if (st>=0) {
            ViByte frame[12]; size_t n=0;
            header(frame,128,tag(u),0);
            st=u->io.transfer(&u->io,op,u->io.info.output,1,frame,12,&n);
            if (st>=0 && n!=12) st=VI_ERROR_IO;
        }
        cv_mutex_unlock(u->io.gate);
    }
    return st;
}
static ViStatus control(CvSession *s,CvOperation *op,const wrvisa_usb_control_request_v1 *r,ViBuf data,
                        ViUInt32 n,ViUInt32 *done) {
    Usb *u=s->transport; size_t moved=0;
    ViStatus st=enter(u,op);
    if (st>=0) {
        st=u->io.control(&u->io,op,r->request_type,r->request,r->value,r->index,data,(ViUInt16)n,&moved);
        if (moved<=n) *done=(ViUInt32)moved; else st=VI_ERROR_IO;
        if (st>=0 && !(r->request_type&0x80) && moved!=n) st=VI_ERROR_IO;
        cv_mutex_unlock(u->io.gate);
    }
    return st;
}
static ViStatus get(CvSession *s,ViAttr a,void *out) {
    CvUsbInfo *i=&((Usb *)s->transport)->io.info;
    if (a==VI_ATTR_USB_SERIAL_NUM) cv_copy(out,VI_FIND_BUFLEN,i->serial);
    else if (a==VI_ATTR_USB_INTFC_NUM) *(ViUInt16 *)out=i->iface;
    else if (a==VI_ATTR_USB_PROTOCOL) *(ViInt16 *)out=i->protocol;
    else return VI_ERROR_NSUP_ATTR;
    return VI_SUCCESS;
}
static ViStatus set(CvSession *s,ViAttr a,ViAttrState value) {
    (void)s; (void)value;
    return a==VI_ATTR_USB_SERIAL_NUM || a==VI_ATTR_USB_INTFC_NUM || a==VI_ATTR_USB_PROTOCOL ?
           VI_ERROR_ATTR_READONLY : VI_ERROR_NSUP_ATTR;
}
static void destroy(CvSession *s) { Usb *u=s->transport; u->io.close(&u->io); free(u); }
static const CvBackend backend={.destroy=destroy,.read=read_usb,.write=write_usb,.clear=clear,.flush=flush,
    .stb=stb,.trigger=trigger,.get=get,.set=set,.control=control};
ViStatus cv_usb_attach(CvSession *s,CvUsbIo *io) {
    Usb *u=calloc(1,sizeof *u);
    if (!u) { io->close(io); return VI_ERROR_ALLOC; }
    u->io=*io; u->raw=s->resource.kind==CV_USBRAW;
    int length=snprintf(s->resource.name,sizeof s->resource.name,"USB%u::0x%04X::0x%04X::%s::%u::%s",
           s->resource.board,s->resource.vid,s->resource.pid,io->info.serial,io->info.iface,
           u->raw?"RAW":"INSTR");
    s->transport=u; s->backend=&backend;
    if (length<0 || (size_t)length>=sizeof s->resource.name) return VI_ERROR_INV_SIZE;
    s->resource.iface=io->info.iface; cv_copy(s->resource.serial,sizeof s->resource.serial,io->info.serial);
    return VI_SUCCESS;
}
ViStatus cv_usb_open(CvSession *s,const CvOpenConfig *cfg,CvOperation *op) {
    CvUsbIo io={0};
    (void)op;
    ViStatus st=cv_usb_claim(&s->resource,cfg,&io,s->identity,sizeof s->identity);
    return st<0 ? st : cv_usb_attach(s,&io);
}
