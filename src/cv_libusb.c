#include "cv_usb.h"
#include "libusb.h"
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct Connection {
    struct Connection *next;
    libusb_device_handle *handle;
    CvMutex io;
    CvUsbStatus notification;
    ViByte iface,alt;
    unsigned refs;
} Connection;
static CvMutex registry=CV_MUTEX_INITIAL;
static libusb_context *context;
static unsigned users;
static Connection *connections;

static ViStatus error(int code,bool open) {
    switch (code) {
    case 0:return VI_SUCCESS;
    case LIBUSB_ERROR_TIMEOUT:return VI_ERROR_TMO;
    case LIBUSB_ERROR_NO_DEVICE:case LIBUSB_ERROR_NOT_FOUND:return open?VI_ERROR_RSRC_NFOUND:VI_ERROR_CONN_LOST;
    case LIBUSB_ERROR_ACCESS:return VI_ERROR_NPERMISSION;
    case LIBUSB_ERROR_BUSY:return VI_ERROR_RSRC_BUSY;
    case LIBUSB_ERROR_NO_MEM:return VI_ERROR_ALLOC;
    case LIBUSB_ERROR_NOT_SUPPORTED:return VI_ERROR_NSUP_OPER;
    case LIBUSB_ERROR_INVALID_PARAM:return VI_ERROR_INV_PARAMETER;
    default:return VI_ERROR_IO;
    }
}
static ViStatus start(void) {
    cv_mutex_lock(&registry);
    int rc=users?0:libusb_init_context(&context,NULL,0);
    if (!rc) ++users;
    cv_mutex_unlock(&registry);
    return error(rc,true);
}
static void finish(void) {
    cv_mutex_lock(&registry);
    if (--users==0) { libusb_exit(context); context=NULL; }
    cv_mutex_unlock(&registry);
}
static ViStatus serial_number(libusb_device *dev,const struct libusb_device_descriptor *desc,char *serial) {
    if (!desc->iSerialNumber) return VI_ERROR_RSRC_NFOUND;
    char text[LIBUSB_DEVICE_STRING_BYTES_MAX]={0};
    int n=libusb_get_device_string(dev,LIBUSB_DEVICE_STRING_SERIAL_NUMBER,text,sizeof text);
    if (n>1 && *text) return cv_copy(serial,VI_FIND_BUFLEN,text)?VI_SUCCESS:VI_ERROR_INV_SIZE;
    libusb_device_handle *h=NULL;
    int rc=libusb_open(dev,&h);
    if (rc<0) return error(rc,true);
    n=libusb_get_string_descriptor_ascii(h,desc->iSerialNumber,(unsigned char *)serial,VI_FIND_BUFLEN-1);
    libusb_close(h);
    if (n<=0) return n<0?error(n,true):VI_ERROR_RSRC_NFOUND;
    serial[n]=0; return VI_SUCCESS;
}
static bool endpoint(const struct libusb_interface_descriptor *d,ViByte address,ViByte type) {
    if (!type) return !address;
    unsigned expected=type==WRVISA_USB_TRANSFER_BULK?LIBUSB_TRANSFER_TYPE_BULK:LIBUSB_TRANSFER_TYPE_INTERRUPT;
    for (unsigned i=0;i<d->bNumEndpoints;++i) {
        const struct libusb_endpoint_descriptor *e=&d->endpoint[i];
        if (e->bEndpointAddress==address && (e->bmAttributes&3)==expected && e->wMaxPacketSize) return true;
    }
    return false;
}
static bool inspect(const struct libusb_interface_descriptor *d,const wrvisa_usb_raw_config_v1 *raw,CvUsbInfo *i) {
    *i=(CvUsbInfo){.iface=d->bInterfaceNumber,.alt=d->bAlternateSetting,.protocol=d->bInterfaceProtocol};
    if (raw) {
        if (i->alt!=raw->alternate_setting || !endpoint(d,raw->read_endpoint,raw->read_transfer_type) ||
            !endpoint(d,raw->write_endpoint,raw->write_transfer_type)) return false;
        i->input=raw->read_endpoint; i->output=raw->write_endpoint;
        i->in_type=raw->read_transfer_type; i->out_type=raw->write_transfer_type;
        return true;
    }
    if (d->bInterfaceClass!=0xfe || d->bInterfaceSubClass!=3 || i->protocol>1) return false;
    for (unsigned n=0;n<d->bNumEndpoints;++n) {
        const struct libusb_endpoint_descriptor *e=&d->endpoint[n];
        unsigned kind=e->bmAttributes&3;
        if (!e->wMaxPacketSize || !(e->bEndpointAddress&15)) continue;
        bool in=(e->bEndpointAddress&0x80)!=0;
        if (kind==LIBUSB_TRANSFER_TYPE_BULK && in && !i->input) {
            i->input=e->bEndpointAddress; i->packet=e->wMaxPacketSize&0x7ff;
        } else if (kind==LIBUSB_TRANSFER_TYPE_BULK && !in && !i->output) i->output=e->bEndpointAddress;
        else if (kind==LIBUSB_TRANSFER_TYPE_INTERRUPT && in && !i->interrupt) i->interrupt=e->bEndpointAddress;
    }
    i->in_type=i->out_type=WRVISA_USB_TRANSFER_BULK;
    return i->input && i->output && i->packet;
}
static bool name_of(char *out,size_t capacity,unsigned vid,unsigned pid,const char *sn,unsigned iface,bool raw) {
    int n=snprintf(out,capacity,"USB0::0x%04X::0x%04X::%s::%u::%s",vid,pid,sn,iface,raw?"RAW":"INSTR");
    return n>=0 && (size_t)n<capacity;
}
ViStatus cv_usb_names(CvNames *names) {
    ViStatus st=start();
    if (st<0) return st;
    libusb_device **devices=NULL;
    ssize_t n=libusb_get_device_list(context,&devices);
    if (n<0) st=error((int)n,true);
    for (ssize_t k=0;st>=0 && k<n;++k) {
        struct libusb_device_descriptor desc;
        if (libusb_get_device_descriptor(devices[k],&desc)<0) continue;
        char sn[VI_FIND_BUFLEN],name[VI_FIND_BUFLEN];
        if (serial_number(devices[k],&desc,sn)<0) continue;
        struct libusb_config_descriptor *cfg=NULL;
        if (libusb_get_active_config_descriptor(devices[k],&cfg)<0) continue;
        for (unsigned j=0;st>=0 && j<cfg->bNumInterfaces;++j) {
            const struct libusb_interface *it=&cfg->interface[j];
            for (int a=0;st>=0 && a<it->num_altsetting;++a) {
                const struct libusb_interface_descriptor *d=&it->altsetting[a];
                CvUsbInfo i;
                if (name_of(name,sizeof name,desc.idVendor,desc.idProduct,sn,d->bInterfaceNumber,true) &&
                    !cv_names_add(names,name)) st=VI_ERROR_ALLOC;
                if (inspect(d,NULL,&i) && name_of(name,sizeof name,desc.idVendor,desc.idProduct,sn,i.iface,false) &&
                    !cv_names_add(names,name)) st=VI_ERROR_ALLOC;
            }
        }
        libusb_free_config_descriptor(cfg);
    }
    if (n>=0) libusb_free_device_list(devices,1);
    finish(); return st;
}
typedef struct { atomic_bool done; int status,actual; } Completion;
static void LIBUSB_CALL callback(struct libusb_transfer *t) {
    Completion *c=t->user_data; c->actual=t->actual_length; c->status=t->status;
    atomic_store(&c->done,true);
}
static ViStatus run(struct libusb_transfer *t,CvOperation *op,size_t *done) {
    *done=0;
    Completion c={0}; atomic_init(&c.done,false);
    t->user_data=&c; t->callback=callback;
    ViStatus st=cv_interrupted(op);
    if (st<0) return st;
    /* libusb encodes infinite timeout as zero. VISA's immediate timeout gets
       one poll and a cancellation, with callback completion before buffer release. */
    uint32_t left=cv_remaining(op->deadline);
    t->timeout=left==UINT32_MAX?0:left?left:1;
    int rc=libusb_submit_transfer(t);
    if (rc<0) return error(rc,false);
    while (!atomic_load(&c.done)) {
        left=cv_remaining(op->deadline);
        struct timeval interval={0,(long)(left>10?10000:left*1000)};
        rc=libusb_handle_events_timeout(context,&interval);
        if (atomic_load(&c.done)) break;
        if (st>=0) {
            st=cv_interrupted(op);
            if (st>=0 && !cv_remaining(op->deadline)) st=VI_ERROR_TMO;
            if (st>=0 && rc<0 && rc!=LIBUSB_ERROR_INTERRUPTED) st=error(rc,false);
            if (st<0) libusb_cancel_transfer(t);
        } else cv_sleep(1);
    }
    if (c.actual>0) *done=(size_t)c.actual;
    if (c.status==LIBUSB_TRANSFER_COMPLETED) return VI_SUCCESS;
    if (c.status==LIBUSB_TRANSFER_NO_DEVICE) return VI_ERROR_CONN_LOST;
    if (st<0) return st;
    if (c.status==LIBUSB_TRANSFER_CANCELLED) return VI_ERROR_ABORT;
    return c.status==LIBUSB_TRANSFER_TIMED_OUT ? VI_ERROR_TMO : VI_ERROR_IO;
}
static ViStatus transfer(CvUsbIo *io,CvOperation *op,ViByte address,ViByte type,void *buf,size_t n,size_t *done) {
    if (n>INT_MAX) return VI_ERROR_INV_SIZE;
    Connection *c=io->connection;
    struct libusb_transfer *t=libusb_alloc_transfer(0);
    if (!t) return VI_ERROR_ALLOC;
    if (type==WRVISA_USB_TRANSFER_INTERRUPT) libusb_fill_interrupt_transfer(t,c->handle,address,buf,(int)n,NULL,NULL,0);
    else libusb_fill_bulk_transfer(t,c->handle,address,buf,(int)n,NULL,NULL,0);
    ViStatus st=run(t,op,done);
    libusb_free_transfer(t); return st;
}
static ViStatus control(CvUsbIo *io,CvOperation *op,ViByte type,ViByte request,ViUInt16 value,ViUInt16 index,
                        void *buf,ViUInt16 len,size_t *done) {
    unsigned char *bytes=malloc(8u+len);
    if (!bytes) return VI_ERROR_ALLOC;
    struct libusb_transfer *t=libusb_alloc_transfer(0);
    if (!t) { free(bytes); return VI_ERROR_ALLOC; }
    libusb_fill_control_setup(bytes,type,request,value,index,len);
    if (!(type&0x80) && len) memcpy(bytes+8,buf,len);
    Connection *c=io->connection;
    libusb_fill_control_transfer(t,c->handle,bytes,NULL,NULL,0);
    ViStatus st=run(t,op,done);
    if (*done>len) { *done=0; st=VI_ERROR_IO; }
    if ((type&0x80) && *done) memcpy(buf,bytes+8,*done);
    libusb_free_transfer(t); free(bytes); return st;
}
static ViStatus halt(CvUsbIo *io,ViByte ep) {
    return error(libusb_clear_halt(((Connection *)io->connection)->handle,ep),false);
}
static void close_io(CvUsbIo *io) {
    Connection *c=io->connection;
    cv_mutex_lock(&registry);
    if (--c->refs==0) {
        Connection **p=&connections;
        while (*p!=c) p=&(*p)->next;
        *p=c->next;
        libusb_release_interface(c->handle,c->iface); libusb_close(c->handle);
        cv_mutex_destroy(&c->io); free(c);
    }
    cv_mutex_unlock(&registry); finish();
}
static ViStatus attach(libusb_device *dev,CvUsbInfo *i,CvUsbIo *io) {
    cv_mutex_lock(&registry);
    Connection *c=connections;
    while (c && (libusb_get_device(c->handle)!=dev || c->iface!=i->iface)) c=c->next;
    ViStatus st=VI_SUCCESS;
    if (c) { if (c->alt!=i->alt) st=VI_ERROR_RSRC_BUSY; else ++c->refs; }
    else if (!(c=calloc(1,sizeof *c))) st=VI_ERROR_ALLOC;
    else {
        int rc=libusb_open(dev,&c->handle);
        bool claimed=false;
        if (!rc) {
            libusb_set_auto_detach_kernel_driver(c->handle,1);
            rc=libusb_claim_interface(c->handle,i->iface); claimed=rc==0;
        }
        if (!rc && i->alt) rc=libusb_set_interface_alt_setting(c->handle,i->iface,i->alt);
        if (rc<0) {
            st=error(rc,true);
            if (claimed) libusb_release_interface(c->handle,i->iface);
            if (c->handle) libusb_close(c->handle);
            free(c);
        } else {
            c->iface=i->iface; c->alt=i->alt; c->refs=1; cv_mutex_init(&c->io);
            c->next=connections; connections=c;
        }
    }
    if (st>=0) *io=(CvUsbIo){.connection=c,.info=*i,.gate=&c->io,.notification=&c->notification,
                             .transfer=transfer,.control=control,.halt=halt,.close=close_io};
    cv_mutex_unlock(&registry); return st;
}
static ViStatus find_interface(const CvResource *r,const CvOpenConfig *cfg,CvUsbIo *out,
                               char *identity,size_t cap,ViUInt16 *iface) {
    if (r->board!=0 || (r->kind==CV_USBRAW && !cfg->has_raw)) return VI_ERROR_INTF_NUM_NCONFIG;
    ViStatus st=start();
    if (st<0) return st;
    libusb_device **devices=NULL,*chosen=NULL;
    ssize_t n=libusb_get_device_list(context,&devices);
    st=n<0 ? error((int)n,true) : VI_ERROR_RSRC_NFOUND;
    CvUsbInfo best={0}; bool exact=false,ambiguous=false;
    for (ssize_t k=0;k<n;++k) {
        struct libusb_device_descriptor d;
        if (libusb_get_device_descriptor(devices[k],&d)<0 || d.idVendor!=r->vid || d.idProduct!=r->pid) continue;
        char sn[VI_FIND_BUFLEN];
        ViStatus serial=serial_number(devices[k],&d,sn);
        if (serial<0) { if (serial==VI_ERROR_NPERMISSION) st=serial; continue; }
        if (!cv_iequal(sn,r->serial)) continue;
        bool identical=!strcmp(sn,r->serial);
        if (chosen && exact && !identical) continue;
        struct libusb_config_descriptor *config=NULL;
        if (libusb_get_active_config_descriptor(devices[k],&config)<0) continue;
        for (unsigned j=0;j<config->bNumInterfaces;++j) {
            const struct libusb_interface *it=&config->interface[j];
            for (int a=0;a<it->num_altsetting;++a) {
                CvUsbInfo i;
                if (!inspect(&it->altsetting[a],cfg->has_raw?&cfg->raw:NULL,&i) ||
                    (!r->implicit_iface && i.iface!=r->iface)) continue;
                if (chosen && exact==identical && chosen!=devices[k]) { ambiguous=true; continue; }
                if (chosen==devices[k] && (best.iface<i.iface || (best.iface==i.iface && best.alt<=i.alt))) continue;
                if (!chosen || identical!=exact) ambiguous=false;
                chosen=devices[k]; best=i; exact=identical; cv_copy(best.serial,sizeof best.serial,sn);
            }
        }
        libusb_free_config_descriptor(config);
    }
    if (chosen) {
        if (ambiguous) st=VI_ERROR_RSRC_BUSY;
        else if (iface) { *iface=best.iface; st=VI_SUCCESS; }
        else if (!name_of(identity,cap,r->vid,r->pid,best.serial,best.iface,false)) st=VI_ERROR_INV_SIZE;
        else st=attach(chosen,&best,out);
    }
    if (n>=0) libusb_free_device_list(devices,1);
    if (iface || st<0) finish();
    return st;
}
ViStatus cv_usb_claim(const CvResource *r,const CvOpenConfig *cfg,CvUsbIo *out,char *identity,size_t cap) {
    return find_interface(r,cfg,out,identity,cap,NULL);
}
ViUInt16 cv_usb_default_iface(const CvResource *r) {
    CvOpenConfig cfg={0};
    ViUInt16 iface=0;
    find_interface(r,&cfg,NULL,NULL,0,&iface);
    return iface;
}
