#include "cv_net.h"
#include "cv_serial.h"
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <process.h>
#endif

typedef struct {
    CvSocket socket,listener;
    CvSerial *serial;
    bool listening;
    char peer[VI_FIND_BUFLEN];
    ViUInt16 port;
    CvMutex mutex;
    ViStatus accept_error;
    atomic_bool stop;
#ifdef _WIN32
    HANDLE worker;
#else
    pthread_t worker;
#endif
    bool has_worker;
} Stream;

static ViStatus set_socket_defaults(CvSocket fd) {
    ViBoolean on=VI_TRUE;
    return cv_net_option(fd,VI_ATTR_TCPIP_NODELAY,&on,true);
}
static ViStatus accept_peer(Stream *p) {
    if (p->socket!=CV_INVALID_SOCKET) return VI_SUCCESS;
    if (p->accept_error<0) return p->accept_error;
    CvSocket fd;
    ViStatus st=cv_net_accept(p->listener,&fd,p->peer,&p->port);
    if (st==VI_ERROR_RSRC_BUSY) return st;
    cv_net_close(p->listener);
    p->listener=CV_INVALID_SOCKET;
    if (st>=0) {
        st=set_socket_defaults(fd);
        if (st>=0) p->socket=fd;
        else cv_net_close(fd);
    }
    p->accept_error=st;
    return st;
}
static ViStatus ready(Stream *p) {
    if (!p->listening) return VI_SUCCESS;
    cv_mutex_lock(&p->mutex);
    ViStatus st=accept_peer(p);
    cv_mutex_unlock(&p->mutex);
    return st;
}
#ifdef _WIN32
static unsigned __stdcall background_accept(void *arg) {
#else
static void *background_accept(void *arg) {
#endif
    Stream *p=arg;
    while (!atomic_load(&p->stop) && ready(p)==VI_ERROR_RSRC_BUSY) cv_sleep(3);
    return 0;
}
static void destroy(CvSession *s) {
    Stream *p=s->transport;
    atomic_store(&p->stop,true);
    if (p->has_worker) {
#ifdef _WIN32
        WaitForSingleObject(p->worker,INFINITE);
        CloseHandle(p->worker);
#else
        pthread_join(p->worker,NULL);
#endif
    }
    cv_net_close(p->socket);
    cv_net_close(p->listener);
    if (p->serial) cv_serial_close(p->serial);
    cv_mutex_destroy(&p->mutex);
    free(p);
}

static ViStatus read_stream(CvSession *s,CvOperation *op,ViByte *data,ViUInt32 count,ViUInt32 *done) {
    Stream *p=s->transport;
    ViStatus st=ready(p);
    if (st<0) return st;
    ViUInt16 bits=0;
    if (p->serial && op->serial_end_in==VI_ASRL_END_LAST_BIT) {
        st=cv_serial_attr(p->serial,VI_ATTR_ASRL_DATA_BITS,&bits,0,false);
        if (st<0) return st;
    }
    while (*done<count) {
        if (!s->pending.used) {
            if (!s->pending.bytes) {
                s->pending.bytes=malloc(4096);
                if (!s->pending.bytes) return VI_ERROR_ALLOC;
                s->pending.allocated=4096;
            }
            size_t n=0;
            st=p->serial ? cv_serial_read(p->serial,op,s->pending.bytes,s->pending.allocated,&n) :
                           cv_net_read(p->socket,op,s->pending.bytes,s->pending.allocated,&n);
            s->pending.offset=0;
            s->pending.used=n;
            if (!n && st<0) return st;
        }
        size_t limit=count-*done;
        if (limit>s->pending.used) limit=s->pending.used;
        const ViByte *start=s->pending.bytes+s->pending.offset;
        ViStatus terminal=VI_SUCCESS_MAX_CNT;
        bool stop=false;
        for (size_t i=0;i<limit;++i) {
            bool term=start[i]==op->termchar;
            bool end=p->serial && ((bits && (start[i] & (1u<<(bits-1)))) ||
                                   (op->serial_end_in==VI_ASRL_END_TERMCHAR && term));
            if (end || (term && op->term_enabled)) {
                terminal=end ? VI_SUCCESS : VI_SUCCESS_TERM_CHAR;
                limit=i+1; stop=true; break;
            }
        }
        *done+=(ViUInt32)cv_queue_read(&s->pending,data+*done,limit);
        if (st<0) return st;
        if (stop) return terminal;
        if (*done==count) return VI_SUCCESS_MAX_CNT;
        if (op->some && *done) return VI_SUCCESS;
        if (!cv_remaining(op->deadline)) return VI_ERROR_TMO;
    }
    return VI_SUCCESS_MAX_CNT;
}

static ViStatus write_stream(CvSession *s,CvOperation *op,const ViByte *data,ViUInt32 count,ViUInt32 *done) {
    Stream *p=s->transport;
    ViStatus st=ready(p);
    if (st<0) return st;
    size_t n=0;
    if (!p->serial) {
        st=cv_net_write(p->socket,op,data,count,&n);
        *done=(ViUInt32)n;
        return st;
    }
    if (!op->send_end || op->serial_end_out!=VI_ASRL_END_LAST_BIT) {
        st=cv_serial_write(p->serial,op,data,count,&n);
        *done=(ViUInt32)n;
        if (st<0 || !op->send_end) return st;
        if (op->serial_end_out==VI_ASRL_END_TERMCHAR)
            return cv_serial_write(p->serial,op,&op->termchar,1,&n);
        if (op->serial_end_out==VI_ASRL_END_BREAK) return cv_serial_break(p->serial,op);
        return st;
    }
    ViUInt16 bits;
    st=cv_serial_attr(p->serial,VI_ATTR_ASRL_DATA_BITS,&bits,0,false);
    if (st<0) return st;
    unsigned mask=1u<<(bits-1);
    ViByte chunk[1024];
    while (*done<count) {
        size_t len=count-*done;
        if (len>sizeof chunk) len=sizeof chunk;
        for (size_t i=0;i<len;++i) chunk[i]=(ViByte)(data[*done+i] & ~mask);
        if (*done+len==count) chunk[len-1]|=(ViByte)mask;
        st=cv_serial_write(p->serial,op,chunk,len,&n);
        *done+=(ViUInt32)n;
        if (st<0) return st;
    }
    return VI_SUCCESS;
}

static ViStatus flush_stream(CvSession *s,CvOperation *op,ViUInt16 mask) {
    Stream *p=s->transport;
    ViStatus st=ready(p);
    if (st<0) return st;
    if (mask&(VI_READ_BUF|VI_READ_BUF_DISCARD|VI_IO_IN_BUF|VI_IO_IN_BUF_DISCARD)) cv_queue_clear(&s->pending);
    if (p->serial) return cv_serial_flush(p->serial,mask,op);
    return mask&(VI_IO_IN_BUF|VI_IO_IN_BUF_DISCARD) ? cv_net_drain(p->socket,op) : VI_SUCCESS;
}
static ViStatus clear_stream(CvSession *s,CvOperation *op) {
    Stream *p=s->transport;
    if (!p->serial) return flush_stream(s,op,VI_IO_IN_BUF_DISCARD|VI_IO_OUT_BUF_DISCARD);
    ViStatus st=cv_serial_flush(p->serial,VI_IO_OUT_BUF_DISCARD,op);
    if (st>=0) st=cv_serial_break(p->serial,op);
    if (st>=0) st=flush_stream(s,op,VI_IO_IN_BUF_DISCARD);
    return st;
}
static ViStatus available(CvSession *s,ViUInt32 *out) {
    Stream *p=s->transport;
    ViStatus st=ready(p);
    if (st<0) return st;
    ViUInt32 n;
    st=p->serial ? cv_serial_count(p->serial,&n) : cv_net_available(p->socket,&n);
    if (st>=0) *out=s->pending.used>UINT32_MAX-n ? UINT32_MAX : n+(ViUInt32)s->pending.used;
    return st;
}
static ViStatus get(CvSession *s,ViAttr a,void *out) {
    Stream *p=s->transport;
    if (p->serial) return cv_serial_attr(p->serial,a,out,0,false);
    if (a==VI_ATTR_TCPIP_PORT) { *(ViUInt16 *)out=s->resource.port; return VI_SUCCESS; }
    if (a==VI_ATTR_TCPIP_HOSTNAME) { cv_copy(out,VI_FIND_BUFLEN,s->resource.host); return VI_SUCCESS; }
    if (a!=VI_ATTR_TCPIP_ADDR && a!=VI_ATTR_TCPIP_NODELAY && a!=VI_ATTR_TCPIP_KEEPALIVE) return VI_ERROR_NSUP_ATTR;
    ViStatus st=ready(p);
    if (st<0) return st;
    if (a==VI_ATTR_TCPIP_ADDR) return cv_net_peer(p->socket,out);
    return cv_net_option(p->socket,a,out,false);
}
static ViStatus set(CvSession *s,ViAttr a,ViAttrState value) {
    Stream *p=s->transport;
    if (p->serial) return cv_serial_attr(p->serial,a,NULL,value,true);
    if (a==VI_ATTR_TCPIP_PORT || a==VI_ATTR_TCPIP_ADDR || a==VI_ATTR_TCPIP_HOSTNAME) return VI_ERROR_ATTR_READONLY;
    if (a!=VI_ATTR_TCPIP_NODELAY && a!=VI_ATTR_TCPIP_KEEPALIVE) return VI_ERROR_NSUP_ATTR;
    if (value>1) return VI_ERROR_NSUP_ATTR_STATE;
    ViStatus st=ready(p);
    if (st<0) return st;
    ViBoolean v=(ViBoolean)value;
    return cv_net_option(p->socket,a,&v,true);
}
static ViStatus peer(CvSession *s,ViBoolean *connected,char *address,ViUInt16 *port) {
    Stream *p=s->transport;
    if (!p->listening) return VI_ERROR_NSUP_OPER;
    ViStatus st=ready(p);
    if (st==VI_ERROR_RSRC_BUSY) { *connected=VI_FALSE; *port=0; *address=0; return VI_SUCCESS; }
    if (st>=0) { *connected=VI_TRUE; *port=p->port; cv_copy(address,VI_FIND_BUFLEN,p->peer); }
    return st;
}
static ViStatus no_488_status(CvSession *s,CvOperation *op,ViUInt16 *value) {
    (void)s; (void)op; (void)value;
    return VI_ERROR_INV_SETUP;
}
static ViStatus no_488_trigger(CvSession *s,CvOperation *op) {
    (void)s; (void)op; return VI_ERROR_INV_SETUP;
}
static const CvBackend backend={.destroy=destroy,.read=read_stream,.write=write_stream,.clear=clear_stream,
    .flush=flush_stream,.available=available,.get=get,.set=set,.peer=peer,
    .stb=no_488_status,.trigger=no_488_trigger};
ViStatus cv_stream_open(CvSession *s,const CvOpenConfig *cfg,CvOperation *op,bool listen) {
    Stream *p=calloc(1,sizeof *p);
    if (!p) return VI_ERROR_ALLOC;
    p->socket=p->listener=CV_INVALID_SOCKET;
    atomic_init(&p->stop,false);
    cv_mutex_init(&p->mutex);
    s->backend=&backend; s->transport=p;
    if (s->resource.kind==CV_ASRL) return cv_serial_open(cfg->serial_path,&p->serial,s->identity,sizeof s->identity);
    if (!s->resource.port && listen) return VI_ERROR_INV_RSRC_NAME;
    if (!listen) {
        ViStatus st=cv_net_connect(s->resource.host,s->resource.port,op,&p->socket);
        if (st>=0) st=set_socket_defaults(p->socket);
        if (st>=0) st=cv_net_peer(p->socket,p->peer);
        if (st>=0) cv_net_identity(s,p->peer,s->resource.port);
        return st;
    }
    p->listening=true;
    ViStatus st=cv_net_listen(s->resource.host,s->resource.port,&p->listener);
    if (st<0) return st;
#ifdef _WIN32
    p->worker=(HANDLE)_beginthreadex(NULL,0,background_accept,p,0,NULL);
    p->has_worker=p->worker!=NULL;
#else
    p->has_worker=pthread_create(&p->worker,NULL,background_accept,p)==0;
#endif
    return p->has_worker ? VI_SUCCESS : VI_ERROR_SYSTEM_ERROR;
}
