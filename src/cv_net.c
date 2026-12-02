#include "cv_net.h"
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void cv_net_identity(CvSession *s,const char *peer,ViUInt16 port) {
    snprintf(s->identity,sizeof s->identity,"TCPIP:[%s]:%u:%s:%s",
             peer,port,cv_resource_class(s->resource.kind),s->resource.device);
}
#ifdef _WIN32
#include <process.h>
typedef int CvSocklen;
typedef WSAPOLLFD CvPollfd;
#define LAST_ERR WSAGetLastError()
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
typedef socklen_t CvSocklen;
typedef struct pollfd CvPollfd;
#define LAST_ERR errno
#endif

static ViStatus net_init(void) {
#ifdef _WIN32
    static CvMutex mutex=CV_MUTEX_INITIAL;
    static bool ready;
    cv_mutex_lock(&mutex);
    if (!ready) { WSADATA data; ready=WSAStartup(MAKEWORD(2,2),&data)==0; }
    bool ok=ready;
    cv_mutex_unlock(&mutex);
    if (!ok) return VI_ERROR_SYSTEM_ERROR;
#endif
    return VI_SUCCESS;
}

void cv_net_close(CvSocket fd) {
    if (fd==CV_INVALID_SOCKET) return;
#ifdef _WIN32
    closesocket(fd);
#else
    close(fd);
#endif
}

static bool nonblock(CvSocket fd) {
#ifdef _WIN32
    u_long on=1;
    return ioctlsocket(fd,FIONBIO,&on)==0;
#else
    int flags=fcntl(fd,F_GETFL);
    return flags>=0 && fcntl(fd,F_SETFL,flags|O_NONBLOCK)==0 && fcntl(fd,F_SETFD,FD_CLOEXEC)==0;
#endif
}
static bool again(int e) {
#ifdef _WIN32
    return e==WSAEWOULDBLOCK || e==WSAEINPROGRESS || e==WSAEINTR;
#else
    return e==EAGAIN || e==EWOULDBLOCK || e==EINPROGRESS || e==EINTR;
#endif
}
static ViStatus wait_socket(CvSocket fd,bool writing,CvOperation *op) {
    for (;;) {
        ViStatus st=cv_interrupted(op);
        if (st<0) return st;
        uint32_t left=cv_remaining(op->deadline);
        int ms=(int)(left>20 ? 20 : left);
#ifdef _WIN32
        WSAPOLLFD p={fd,writing ? POLLWRNORM : POLLRDNORM,0};
        int n=WSAPoll(&p,1,ms);
#else
        struct pollfd p={fd,writing ? POLLOUT : POLLIN,0};
        int n=poll(&p,1,ms);
#endif
        if (n>0) return VI_SUCCESS;
        if (n<0 && !again(LAST_ERR)) return VI_ERROR_CONN_LOST;
        if (!cv_remaining(op->deadline)) return VI_ERROR_TMO;
    }
}

typedef struct {
    char host[VI_FIND_BUFLEN], service[8];
    struct addrinfo hints,*addresses;
    atomic_uint refs;
    atomic_bool done;
    int result;
} Resolver;

static void resolver_drop(Resolver *r) {
    if (atomic_fetch_sub(&r->refs,1)==1) {
        if (r->addresses) freeaddrinfo(r->addresses);
        free(r);
    }
}
#ifdef _WIN32
static unsigned __stdcall resolve_thread(void *arg) {
#else
static void *resolve_thread(void *arg) {
#endif
    Resolver *r=arg;
    r->result=getaddrinfo(r->host,r->service,&r->hints,&r->addresses);
    atomic_store(&r->done,true);
    resolver_drop(r);
    return 0;
}
static ViStatus addresses(const char *host,ViUInt16 port,CvOperation *op,Resolver **out) {
    Resolver *r=calloc(1,sizeof *r);
    if (!r) return VI_ERROR_ALLOC;
    if (!cv_copy(r->host,sizeof r->host,host)) { free(r); return VI_ERROR_INV_RSRC_NAME; }
    snprintf(r->service,sizeof r->service,"%u",port);
    r->hints.ai_family=AF_UNSPEC;
    r->hints.ai_socktype=SOCK_STREAM;
    r->hints.ai_flags=AI_NUMERICHOST;
    atomic_init(&r->refs,1);
    atomic_init(&r->done,false);
    if (getaddrinfo(host,r->service,&r->hints,&r->addresses)==0) { *out=r; return VI_SUCCESS; }
    r->hints.ai_flags=0;
    atomic_store(&r->refs,2);
#ifdef _WIN32
    uintptr_t thread=_beginthreadex(NULL,0,resolve_thread,r,0,NULL);
    if (!thread) { free(r); return VI_ERROR_SYSTEM_ERROR; }
    CloseHandle((HANDLE)thread);
#else
    pthread_t thread;
    if (pthread_create(&thread,NULL,resolve_thread,r)!=0) { free(r); return VI_ERROR_SYSTEM_ERROR; }
    pthread_detach(thread);
#endif
    ViStatus st=VI_SUCCESS;
    while (!atomic_load(&r->done)) {
        st=cv_interrupted(op);
        if (st<0) break;
        if (!cv_remaining(op->deadline)) { st=VI_ERROR_TMO; break; }
        cv_sleep(1);
    }
    if (st>=0 && r->result!=0) st=VI_ERROR_RSRC_NFOUND;
    if (st<0) resolver_drop(r);
    else *out=r;
    return st;
}

ViStatus cv_net_connect(const char *host,ViUInt16 port,CvOperation *op,CvSocket *out) {
    *out=CV_INVALID_SOCKET;
    ViStatus st=net_init();
    if (st<0) return st;
    Resolver *r;
    st=addresses(host,port,op,&r);
    if (st<0) return st;
    size_t candidates=0, pending=0;
    for (struct addrinfo *a=r->addresses;a;a=a->ai_next) ++candidates;
    CvPollfd *fds=calloc(candidates?candidates:1,sizeof *fds);
    if (!fds) { resolver_drop(r); return VI_ERROR_ALLOC; }
    struct addrinfo *next=r->addresses;
    uint64_t launch=0;
    /* One unreachable DNS address must not spend the entire open timeout.
       Keep earlier attempts alive while trying the remaining addresses. */
    while ((st=cv_interrupted(op))>=0) {
        uint32_t left=cv_remaining(op->deadline);
        if (next && (!pending || cv_now()>=launch || left<100)) {
            struct addrinfo *a=next; next=a->ai_next;
            CvSocket fd=socket(a->ai_family,SOCK_STREAM,IPPROTO_TCP);
            if (fd==CV_INVALID_SOCKET) continue;
            if (!nonblock(fd)) { cv_net_close(fd); continue; }
            if (connect(fd,a->ai_addr,(CvSocklen)a->ai_addrlen)==0) { *out=fd; break; }
            if (!again(LAST_ERR)) { cv_net_close(fd); continue; }
            fds[pending++]=(CvPollfd){fd,POLLWRNORM,0};
            launch=cv_now()+100;
        }
        if (!pending) { st=VI_ERROR_RSRC_NFOUND; break; }
        int milliseconds=(int)(left>20?20:left);
#ifdef _WIN32
        int ready=WSAPoll(fds,(ULONG)pending,milliseconds);
#else
        int ready=poll(fds,pending,milliseconds);
#endif
        if (ready<0 && !again(LAST_ERR)) { st=VI_ERROR_IO; break; }
        for (size_t i=0;ready>0 && i<pending;) {
            if (!fds[i].revents) { ++i; continue; }
            --ready;
            CvSocket fd=fds[i].fd;
            int error=0; CvSocklen size=sizeof error;
            bool connected=getsockopt(fd,SOL_SOCKET,SO_ERROR,(char *)&error,&size)==0 && !error;
            fds[i]=fds[--pending];
            if (connected) { *out=fd; break; }
            cv_net_close(fd);
        }
        if (*out!=CV_INVALID_SOCKET) break;
        if (!next && !pending) { st=VI_ERROR_RSRC_NFOUND; break; }
        if (!cv_remaining(op->deadline)) { st=VI_ERROR_TMO; break; }
    }
    for (size_t i=0;i<pending;++i) cv_net_close(fds[i].fd);
    free(fds);
    resolver_drop(r);
    return st;
}

ViStatus cv_net_listen(const char *host,ViUInt16 port,CvSocket *out) {
    *out=CV_INVALID_SOCKET;
    if (net_init()<0) return VI_ERROR_SYSTEM_ERROR;
    struct sockaddr_in a={0};
    a.sin_family=AF_INET;
    a.sin_port=htons(port);
    if (inet_pton(AF_INET,host,&a.sin_addr)!=1) return VI_ERROR_INV_RSRC_NAME;
    CvSocket fd=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if (fd==CV_INVALID_SOCKET) return VI_ERROR_IO;
#ifdef _WIN32
    int on=1;
    setsockopt(fd,SOL_SOCKET,SO_EXCLUSIVEADDRUSE,(const char *)&on,sizeof on);
#endif
    if (!nonblock(fd) || bind(fd,(struct sockaddr *)&a,sizeof a)!=0 || listen(fd,1)!=0) {
        cv_net_close(fd); return VI_ERROR_RSRC_BUSY;
    }
    *out=fd;
    return VI_SUCCESS;
}

ViStatus cv_net_accept(CvSocket listener,CvSocket *out,char *address,ViUInt16 *port) {
    struct sockaddr_in peer={0}; CvSocklen len=sizeof peer;
    CvSocket fd=accept(listener,(struct sockaddr *)&peer,&len);
    if (fd==CV_INVALID_SOCKET) return again(LAST_ERR) ? VI_ERROR_RSRC_BUSY : VI_ERROR_IO;
    if (!nonblock(fd) || !inet_ntop(AF_INET,&peer.sin_addr,address,VI_FIND_BUFLEN)) {
        cv_net_close(fd); return VI_ERROR_IO;
    }
    *port=ntohs(peer.sin_port);
    *out=fd;
    return VI_SUCCESS;
}

ViStatus cv_net_read(CvSocket fd,CvOperation *op,void *data,size_t cap,size_t *amount) {
    *amount=0;
    if (!cap) return VI_SUCCESS;
    int request=(int)(cap>INT_MAX ? INT_MAX : cap);
    for (;;) {
        ViStatus st=cv_interrupted(op);
        if (st<0) return st;
        int n=(int)recv(fd,(char *)data,request,0);
        if (n>0) { *amount=(size_t)n; return VI_SUCCESS; }
        if (!n || !again(LAST_ERR)) return VI_ERROR_CONN_LOST;
        st=wait_socket(fd,false,op);
        if (st<0) return st;
    }
}

ViStatus cv_net_exact(CvSocket fd,CvOperation *op,void *data,size_t length) {
    size_t done=0;
    while (done<length) {
        size_t n;
        ViStatus st=cv_net_read(fd,op,(char *)data+done,length-done,&n);
        if (st<0) return st;
        done+=n;
    }
    return VI_SUCCESS;
}

ViStatus cv_net_write(CvSocket fd,CvOperation *op,const void *data,size_t length,size_t *written) {
    *written=0;
    while (*written<length) {
        ViStatus st=cv_interrupted(op);
        if (st<0) return st;
        size_t left=length-*written;
        int chunk=(int)(left>65536?65536:left);
#ifdef _WIN32
        int flags=0;
#else
        int flags=MSG_NOSIGNAL;
#endif
        int n=(int)send(fd,(const char *)data+*written,chunk,flags);
        if (n>0) {
            *written+=(size_t)n;
            if (*written!=length && !cv_remaining(op->deadline)) return VI_ERROR_TMO;
            continue;
        }
        if (n==0 || !again(LAST_ERR)) return VI_ERROR_CONN_LOST;
        st=wait_socket(fd,true,op);
        if (st<0) return st;
    }
    return VI_SUCCESS;
}

ViStatus cv_net_available(CvSocket fd,ViUInt32 *amount) {
#ifdef _WIN32
    u_long bytes;
    if (ioctlsocket(fd,FIONREAD,&bytes)!=0) return VI_ERROR_IO;
#else
    int bytes;
    if (ioctl(fd,FIONREAD,&bytes)!=0) return VI_ERROR_IO;
#endif
    *amount=(ViUInt32)bytes;
    return VI_SUCCESS;
}
ViStatus cv_net_option(CvSocket fd,ViAttr attr,ViBoolean *value,bool set) {
    int opt,level;
    if (attr==VI_ATTR_TCPIP_NODELAY) { opt=TCP_NODELAY; level=IPPROTO_TCP; }
    else if (attr==VI_ATTR_TCPIP_KEEPALIVE) { opt=SO_KEEPALIVE; level=SOL_SOCKET; }
    else return VI_ERROR_NSUP_ATTR;
    int n=set ? *value : 0;
    if (set) return setsockopt(fd,level,opt,(const char *)&n,sizeof n)==0 ? VI_SUCCESS : VI_ERROR_IO;
    CvSocklen size=sizeof n;
    if (getsockopt(fd,level,opt,(char *)&n,&size)!=0) return VI_ERROR_IO;
    *value=n!=0;
    return VI_SUCCESS;
}
ViStatus cv_net_peer(CvSocket fd,char *host) {
    struct sockaddr_storage peer; CvSocklen len=sizeof peer;
    if (getpeername(fd,(struct sockaddr *)&peer,&len)!=0 ||
        getnameinfo((struct sockaddr *)&peer,len,host,VI_FIND_BUFLEN,NULL,0,NI_NUMERICHOST)!=0) return VI_ERROR_IO;
    return VI_SUCCESS;
}
ViStatus cv_net_drain(CvSocket fd,CvOperation *op) {
    ViUInt32 remain;
    ViStatus st=cv_net_available(fd,&remain);
    if (st<0) return st;
    char buf[4096];
    while (remain) {
        size_t n;
        st=cv_net_read(fd,op,buf,remain>sizeof buf?sizeof buf:remain,&n);
        if (st<0) return st;
        remain-=(ViUInt32)n;
    }
    return VI_SUCCESS;
}
