#include "cv_serial.h"
#include <ctype.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef _WIN32
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>
#endif

struct CvSerial {
    struct CvSerial *next;
    char identity[1024];
    unsigned refs;
    CvMutex config;
#ifdef _WIN32
    HANDLE fd;
#else
    int fd;
#endif
};
static CvMutex registry=CV_MUTEX_INITIAL;
static CvSerial *ports;

bool cv_serial_identity(const char *path,char *out,size_t cap) {
#ifdef _WIN32
    if (cv_iprefix(path,"\\\\.\\")) path+=4;
    if (snprintf(out,cap,"ASRL:%s",path)>=(int)cap) return false;
    for (char *p=out;*p;++p) *p=(char)toupper((unsigned char)*p);
#else
    char *actual=realpath(path,NULL);
    int n=snprintf(out,cap,"ASRL:%s",actual ? actual : path);
    free(actual);
    if (n<0 || (size_t)n>=cap) return false;
#endif
    return true;
}

#ifndef _WIN32
typedef struct { unsigned baud; speed_t speed; } Baud;
static const Baud rates[]={
    {50,B50},{75,B75},{110,B110},{134,B134},{150,B150},{200,B200},{300,B300},
    {600,B600},{1200,B1200},{1800,B1800},{2400,B2400},{4800,B4800},{9600,B9600},
    {19200,B19200},{38400,B38400},{57600,B57600},{115200,B115200},{230400,B230400},
#ifdef B460800
    {460800,B460800},{500000,B500000},{576000,B576000},{921600,B921600},{1000000,B1000000},
    {1152000,B1152000},{1500000,B1500000},{2000000,B2000000},{2500000,B2500000},
    {3000000,B3000000},{3500000,B3500000},{4000000,B4000000},
#endif
};
static ViStatus line(int fd,ViAttr attr,void *out,ViAttrState value,bool set) {
    struct termios t;
    if (tcgetattr(fd,&t)!=0) return VI_ERROR_IO;
    tcflag_t flags=t.c_cflag;
    ViUInt32 result=0;
    switch (attr) {
    case VI_ATTR_ASRL_BAUD: {
        bool ok=false;
        for (size_t i=0;i<sizeof rates/sizeof rates[0];++i) {
            if (set ? rates[i].baud==value : rates[i].speed==cfgetospeed(&t)) {
                if (set) { cfsetispeed(&t,rates[i].speed); cfsetospeed(&t,rates[i].speed); }
                result=rates[i].baud; ok=true; break;
            }
        }
        if (!ok) return set ? VI_ERROR_NSUP_ATTR_STATE : VI_ERROR_IO;
        break;
    }
    case VI_ATTR_ASRL_DATA_BITS: {
        const tcflag_t bits[]={CS5,CS6,CS7,CS8};
        if (set) {
            if (value<5 || value>8) return VI_ERROR_NSUP_ATTR_STATE;
            t.c_cflag=(flags & ~CSIZE)|bits[value-5];
        } else for (unsigned i=0;i<4;++i) if ((flags&CSIZE)==bits[i]) result=5+i;
        break;
    }
    case VI_ATTR_ASRL_PARITY:
        if (set) {
            if (value>VI_ASRL_PAR_SPACE) return VI_ERROR_NSUP_ATTR_STATE;
            t.c_cflag &= ~(PARENB|PARODD);
#ifdef CMSPAR
            t.c_cflag &= ~CMSPAR;
            if (value>=VI_ASRL_PAR_MARK) t.c_cflag|=CMSPAR;
#else
            if (value>=VI_ASRL_PAR_MARK) return VI_ERROR_NSUP_ATTR_STATE;
#endif
            if (value!=VI_ASRL_PAR_NONE) t.c_cflag |= PARENB;
            if (value==VI_ASRL_PAR_ODD || value==VI_ASRL_PAR_MARK) t.c_cflag |= PARODD;
        } else if (flags&PARENB) {
            result=(flags&PARODD)?VI_ASRL_PAR_ODD:VI_ASRL_PAR_EVEN;
#ifdef CMSPAR
            if (flags&CMSPAR) result=(flags&PARODD)?VI_ASRL_PAR_MARK:VI_ASRL_PAR_SPACE;
#endif
        }
        break;
    case VI_ATTR_ASRL_STOP_BITS:
        if (set) {
            bool five=(flags&CSIZE)==CS5;
            if (value!=VI_ASRL_STOP_ONE && value!=(five?VI_ASRL_STOP_ONE5:VI_ASRL_STOP_TWO))
                return VI_ERROR_NSUP_ATTR_STATE;
            if (value==VI_ASRL_STOP_ONE) t.c_cflag &= ~CSTOPB; else t.c_cflag |= CSTOPB;
        } else result=(flags&CSTOPB)?((flags&CSIZE)==CS5?VI_ASRL_STOP_ONE5:VI_ASRL_STOP_TWO):VI_ASRL_STOP_ONE;
        break;
    case VI_ATTR_ASRL_FLOW_CNTRL:
        if (set) {
            if (value&~(ViAttrState)(VI_ASRL_FLOW_XON_XOFF|VI_ASRL_FLOW_RTS_CTS)) return VI_ERROR_NSUP_ATTR_STATE;
            t.c_iflag &= ~(IXON|IXOFF|IXANY);
            if (value&VI_ASRL_FLOW_XON_XOFF) t.c_iflag |= IXON|IXOFF;
            if (value&VI_ASRL_FLOW_RTS_CTS) t.c_cflag |= CRTSCTS; else t.c_cflag &= ~CRTSCTS;
        } else result=((t.c_iflag&(IXON|IXOFF))?VI_ASRL_FLOW_XON_XOFF:0) |
                     ((flags&CRTSCTS)?VI_ASRL_FLOW_RTS_CTS:0);
        break;
    default: return VI_ERROR_NSUP_ATTR;
    }
    if (set) {
        if (tcsetattr(fd,TCSANOW,&t)!=0) return VI_ERROR_NSUP_ATTR_STATE;
        /* Some tty drivers accept tcsetattr but silently coerce a setting. */
        ViUInt32 actual=0;
        ViUInt16 narrow=0;
        ViStatus st=line(fd,attr,attr==VI_ATTR_ASRL_BAUD ? (void *)&actual : (void *)&narrow,0,false);
        if (attr!=VI_ATTR_ASRL_BAUD) actual=narrow;
        return st<0 ? st : actual==value ? VI_SUCCESS : VI_ERROR_NSUP_ATTR_STATE;
    }
    if (attr==VI_ATTR_ASRL_BAUD) *(ViUInt32 *)out=result; else *(ViUInt16 *)out=(ViUInt16)result;
    return VI_SUCCESS;
}
#else
static ViStatus line(HANDLE fd,ViAttr attr,void *out,ViAttrState v,bool set) {
    DCB d={0}; d.DCBlength=sizeof d;
    if (!GetCommState(fd,&d)) return VI_ERROR_IO;
    ViUInt32 result;
    switch (attr) {
    case VI_ATTR_ASRL_BAUD:
        if (set && (!v || v>UINT32_MAX)) return VI_ERROR_NSUP_ATTR_STATE;
        result=d.BaudRate; if (set) d.BaudRate=(DWORD)v;
        break;
    case VI_ATTR_ASRL_DATA_BITS:
        if (set && (v<5 || v>8)) return VI_ERROR_NSUP_ATTR_STATE;
        result=d.ByteSize; if (set) d.ByteSize=(BYTE)v;
        break;
    case VI_ATTR_ASRL_PARITY:
        if (set && v>VI_ASRL_PAR_SPACE) return VI_ERROR_NSUP_ATTR_STATE;
        result=d.Parity; if (set) { d.Parity=(BYTE)v; d.fParity=v!=0; }
        break;
    case VI_ATTR_ASRL_STOP_BITS:
        if (set && v!=10 && v!=15 && v!=20) return VI_ERROR_NSUP_ATTR_STATE;
        result=d.StopBits==ONESTOPBIT ? 10 : d.StopBits==ONE5STOPBITS ? 15 : 20;
        if (set) d.StopBits=v==10 ? ONESTOPBIT : v==15 ? ONE5STOPBITS : TWOSTOPBITS;
        break;
    case VI_ATTR_ASRL_FLOW_CNTRL:
        if (set && v>7) return VI_ERROR_NSUP_ATTR_STATE;
        result=((d.fInX || d.fOutX)?1:0)|(d.fOutxCtsFlow?2:0)|(d.fOutxDsrFlow?4:0);
        if (set) {
            d.fInX=d.fOutX=(v&1)!=0;
            d.fOutxCtsFlow=(v&2)!=0; d.fRtsControl=(v&2)?RTS_CONTROL_HANDSHAKE:RTS_CONTROL_ENABLE;
            d.fOutxDsrFlow=(v&4)!=0; d.fDtrControl=(v&4)?DTR_CONTROL_HANDSHAKE:DTR_CONTROL_ENABLE;
        }
        break;
    default: return VI_ERROR_NSUP_ATTR;
    }
    if (set) return SetCommState(fd,&d) ? VI_SUCCESS : VI_ERROR_NSUP_ATTR_STATE;
    if (attr==VI_ATTR_ASRL_BAUD) *(ViUInt32 *)out=result; else *(ViUInt16 *)out=(ViUInt16)result;
    return VI_SUCCESS;
}
#endif

static ViStatus open_port(CvSerial *p,const char *path) {
#ifdef _WIN32
    char native[1024];
    if (!cv_iprefix(path,"\\\\.\\") && cv_iprefix(path,"COM")) {
        if (snprintf(native,sizeof native,"\\\\.\\%s",path)>=(int)sizeof native) return VI_ERROR_INV_RSRC_NAME;
        path=native;
    }
    p->fd=CreateFileA(path,GENERIC_READ|GENERIC_WRITE,0,NULL,OPEN_EXISTING,FILE_FLAG_OVERLAPPED,NULL);
    if (p->fd==INVALID_HANDLE_VALUE) {
        DWORD e=GetLastError();
        if (e==ERROR_ACCESS_DENIED || e==ERROR_SHARING_VIOLATION) return VI_ERROR_RSRC_BUSY;
        return e==ERROR_FILE_NOT_FOUND || e==ERROR_PATH_NOT_FOUND ? VI_ERROR_RSRC_NFOUND : VI_ERROR_IO;
    }
    DCB d={0}; d.DCBlength=sizeof d;
    COMMTIMEOUTS t={.ReadIntervalTimeout=MAXDWORD};
    if (GetCommState(p->fd,&d)) {
        d.fBinary=TRUE; d.fAbortOnError=FALSE; d.fNull=FALSE;
        if (SetCommState(p->fd,&d) && SetCommTimeouts(p->fd,&t)) return VI_SUCCESS;
    }
    CloseHandle(p->fd);
#else
    p->fd=open(path,O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
    if (p->fd<0) {
        if (errno==ENOENT || errno==ENODEV) return VI_ERROR_RSRC_NFOUND;
        if (errno==EACCES) return VI_ERROR_NPERMISSION;
        return errno==EBUSY ? VI_ERROR_RSRC_BUSY : VI_ERROR_IO;
    }
    struct termios t;
    if (tcgetattr(p->fd,&t)==0) {
        /* Leave the physical baud, framing and flow settings intact on open. */
        t.c_iflag &= ~(IGNBRK|BRKINT|PARMRK|ISTRIP|INLCR|IGNCR|ICRNL);
        t.c_oflag &= ~OPOST;
        t.c_lflag &= ~(ECHO|ECHONL|ICANON|ISIG|IEXTEN);
        t.c_cflag |= CLOCAL|CREAD;
        t.c_cc[VMIN]=0; t.c_cc[VTIME]=0;
        if (tcsetattr(p->fd,TCSANOW,&t)==0) return VI_SUCCESS;
    }
    close(p->fd);
#endif
    return VI_ERROR_IO;
}

ViStatus cv_serial_open(const char *path,CvSerial **out,char *identity,size_t cap) {
    if (!cv_serial_identity(path,identity,cap)) return VI_ERROR_INV_RSRC_NAME;
    cv_mutex_lock(&registry);
    for (CvSerial *p=ports;p;p=p->next) {
        if (!strcmp(identity,p->identity)) { ++p->refs; *out=p; cv_mutex_unlock(&registry); return VI_SUCCESS; }
    }
    CvSerial *p=calloc(1,sizeof *p);
    ViStatus st=p ? open_port(p,path) : VI_ERROR_ALLOC;
    if (st>=0) {
        cv_copy(p->identity,sizeof p->identity,identity);
        cv_mutex_init(&p->config);
        p->refs=1; p->next=ports; ports=p; *out=p;
    } else free(p);
    cv_mutex_unlock(&registry);
    return st;
}
void cv_serial_close(CvSerial *p) {
    cv_mutex_lock(&registry);
    if (--p->refs==0) {
        CvSerial **link=&ports;
        while (*link!=p) link=&(*link)->next;
        *link=p->next;
#ifdef _WIN32
        CloseHandle(p->fd);
#else
        close(p->fd);
#endif
        cv_mutex_destroy(&p->config);
        free(p);
    }
    cv_mutex_unlock(&registry);
}
ViStatus cv_serial_attr(CvSerial *p,ViAttr attr,void *out,ViAttrState v,bool set) {
    cv_mutex_lock(&p->config);
    ViStatus st=line(p->fd,attr,out,v,set);
    cv_mutex_unlock(&p->config);
    return st;
}
bool cv_serial_inspect(const char *path,ViAttr attr,ViUInt32 *out) {
    char identity[1024]; ViUInt16 narrow=0;
    void *target=attr==VI_ATTR_ASRL_BAUD ? (void *)out : (void *)&narrow;
    if (!cv_serial_identity(path,identity,sizeof identity)) return false;
    ViStatus st=VI_ERROR_IO;
    cv_mutex_lock(&registry);
    CvSerial *p=ports;
    while (p && strcmp(identity,p->identity)) p=p->next;
    if (p) st=cv_serial_attr(p,attr,target,0,false);
#ifdef _WIN32
    else {
        char name[1024];
        if (cv_iprefix(path,"COM") && snprintf(name,sizeof name,"\\\\.\\%s",path)<(int)sizeof name) path=name;
        HANDLE fd=CreateFileA(path,GENERIC_READ,0,NULL,OPEN_EXISTING,0,NULL);
        if (fd!=INVALID_HANDLE_VALUE) { st=line(fd,attr,target,0,false); CloseHandle(fd); }
    }
#else
    else {
        int fd=open(path,O_RDONLY|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
        if (fd>=0) { st=line(fd,attr,target,0,false); close(fd); }
    }
#endif
    cv_mutex_unlock(&registry);
    if (st>=0 && attr!=VI_ATTR_ASRL_BAUD) *out=narrow;
    return st>=0;
}
ViStatus cv_serial_count(CvSerial *p,ViUInt32 *n) {
#ifdef _WIN32
    DWORD errors; COMSTAT state;
    if (!ClearCommError(p->fd,&errors,&state)) return VI_ERROR_IO;
    *n=state.cbInQue;
#else
    int value;
    if (ioctl(p->fd,FIONREAD,&value)!=0) return VI_ERROR_IO;
    *n=(ViUInt32)value;
#endif
    return VI_SUCCESS;
}
static ViStatus transfer(CvSerial *p,CvOperation *op,void *data,size_t len,bool write_op,size_t *done) {
    *done=0;
    for (;;) {
        ViStatus st=cv_interrupted(op);
        if (st<0) return st;
        size_t left=len-*done, n=left>65536?65536:left;
        if (!n) return VI_SUCCESS;
#ifdef _WIN32
        DWORD moved=0;
        OVERLAPPED ov={0};
        ov.hEvent=CreateEventW(NULL,TRUE,FALSE,NULL);
        if (!ov.hEvent) return VI_ERROR_ALLOC;
        BOOL ok=write_op ? WriteFile(p->fd,(char *)data+*done,(DWORD)n,&moved,&ov)
                         : ReadFile(p->fd,(char *)data+*done,(DWORD)n,&moved,&ov);
        if (!ok && GetLastError()==ERROR_IO_PENDING) {
            for (;;) {
                DWORD left_ms=cv_remaining(op->deadline);
                DWORD wait=WaitForSingleObject(ov.hEvent,left_ms>15 ? 15 : left_ms);
                if (wait==WAIT_OBJECT_0) break;
                st=cv_interrupted(op);
                if (wait==WAIT_FAILED) st=VI_ERROR_IO;
                if (st>=0 && !cv_remaining(op->deadline)) st=VI_ERROR_TMO;
                if (st<0) { CancelIoEx(p->fd,&ov); break; }
            }
            ok=GetOverlappedResult(p->fd,&ov,&moved,TRUE);
        }
        CloseHandle(ov.hEvent);
        *done+=moved;
        if (st<0) return st;
        if (!ok) return VI_ERROR_IO;
#else
        ssize_t moved=write_op ? write(p->fd,(char *)data+*done,n) : read(p->fd,(char *)data+*done,n);
        if (moved>0) *done+=(size_t)moved;
        else if (moved<0 && errno!=EINTR && errno!=EAGAIN && errno!=EWOULDBLOCK) return VI_ERROR_IO;
#endif
        if (*done==len || (!write_op && *done)) return VI_SUCCESS;
        uint32_t ms=cv_remaining(op->deadline);
        if (!ms) return VI_ERROR_TMO;
#ifdef _WIN32
        if (!moved) cv_sleep(ms>2 ? 2 : ms);
#else
        if (moved<=0) {
            struct pollfd f={p->fd,write_op ? POLLOUT : POLLIN,0};
            int ready=poll(&f,1,(int)(ms>20 ? 20 : ms));
            if (ready<0 && errno!=EINTR) return VI_ERROR_IO;
            if (ready>0 && (f.revents&(POLLHUP|POLLERR)) && !(f.revents&POLLIN)) return VI_ERROR_CONN_LOST;
        }
#endif
    }
}
ViStatus cv_serial_read(CvSerial *p,CvOperation *op,void *data,size_t cap,size_t *n) {
    return transfer(p,op,data,cap,false,n);
}
ViStatus cv_serial_write(CvSerial *p,CvOperation *op,const void *data,size_t len,size_t *n) {
    return transfer(p,op,(void *)data,len,true,n);
}
ViStatus cv_serial_flush(CvSerial *p,ViUInt16 mask,CvOperation *op) {
    if ((mask&VI_IO_OUT_BUF) && !(mask&VI_IO_OUT_BUF_DISCARD)) {
        for (;;) {
#ifdef _WIN32
            DWORD errors; COMSTAT info;
            if (!ClearCommError(p->fd,&errors,&info)) return VI_ERROR_IO;
            if (!info.cbOutQue) break;
#else
            int waiting=0;
            if (ioctl(p->fd,TIOCOUTQ,&waiting)<0) return VI_ERROR_IO;
            if (!waiting) break;
#endif
            ViStatus st=cv_interrupted(op);
            if (st<0) return st;
            if (!cv_remaining(op->deadline)) return VI_ERROR_TMO;
            cv_sleep(1);
        }
    }
    bool input=(mask&(VI_IO_IN_BUF|VI_IO_IN_BUF_DISCARD))!=0;
    bool output=(mask&VI_IO_OUT_BUF_DISCARD)!=0;
    if (!input && !output) return VI_SUCCESS;
#ifdef _WIN32
    DWORD flags=(input ? PURGE_RXCLEAR : 0)|(output ? PURGE_TXCLEAR : 0);
    return PurgeComm(p->fd,flags) ? VI_SUCCESS : VI_ERROR_IO;
#else
    return tcflush(p->fd,input && output ? TCIOFLUSH : input ? TCIFLUSH : TCOFLUSH)==0 ? VI_SUCCESS : VI_ERROR_IO;
#endif
}
ViStatus cv_serial_break(CvSerial *p,CvOperation *op) {
#ifdef _WIN32
    if (!SetCommBreak(p->fd)) return VI_ERROR_IO;
#else
    if (ioctl(p->fd,TIOCSBRK)!=0) return VI_ERROR_IO;
#endif
    uint64_t until=cv_now()+250;
    ViStatus st=VI_SUCCESS;
    while (cv_now()<until) {
        st=cv_interrupted(op);
        if (st<0) break;
        if (!cv_remaining(op->deadline)) { st=VI_ERROR_TMO; break; }
        cv_sleep(1);
    }
#ifdef _WIN32
    if (!ClearCommBreak(p->fd)) return VI_ERROR_IO;
#else
    if (ioctl(p->fd,TIOCCBRK)!=0) return VI_ERROR_IO;
#endif
    return st;
}
