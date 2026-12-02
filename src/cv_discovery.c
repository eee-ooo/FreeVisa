#include "cv_serial.h"
#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef _WIN32
#include <dirent.h>
#endif

static bool add_number(CvNames *list,unsigned n) {
    char name[32];
    snprintf(name,sizeof name,"ASRL%u::INSTR",n);
    return cv_names_add(list,name);
}

#ifdef _WIN32
static bool com_number(const char *name,unsigned *value) {
    if (!cv_iprefix(name,"COM") || !isdigit((unsigned char)name[3])) return false;
    char *end;
    unsigned long n=strtoul(name+3,&end,10);
    if (*end || n>65535) return false;
    *value=(unsigned)n;
    return true;
}
ViStatus cv_serial_names(CvNames *list) {
    DWORD cap=8192;
    for (;;) {
        char *buf=malloc(cap);
        if (!buf) return VI_ERROR_ALLOC;
        if (QueryDosDeviceA(NULL,buf,cap)) {
            ViStatus st=VI_SUCCESS;
            for (const char *s=buf;*s;s+=strlen(s)+1) {
                unsigned n;
                if (com_number(s,&n) && !add_number(list,n)) { st=VI_ERROR_ALLOC; break; }
            }
            free(buf);
            return st;
        }
        DWORD err=GetLastError();
        free(buf);
        if (err!=ERROR_INSUFFICIENT_BUFFER || cap>1024*1024) return VI_ERROR_IO;
        cap*=2;
    }
}
ViStatus cv_serial_path(ViUInt16 board,char **out) {
    char name[16], target[32768];
    snprintf(name,sizeof name,"COM%u",board);
    if (!QueryDosDeviceA(name,target,sizeof target)) return VI_ERROR_INTF_NUM_NCONFIG;
    *out=cv_strdup(name);
    return *out ? VI_SUCCESS : VI_ERROR_ALLOC;
}
#else
/* Reserve numbers for the life of the process, including while a port is absent. */
typedef struct Number { struct Number *next; unsigned board; char *path; } Number;
static CvMutex mutex=CV_MUTEX_INITIAL;
static Number *numbers;
static unsigned char reserved[65536/8];
static bool taken(unsigned n) { return (reserved[n/8] & (1u<<(n%8)))!=0; }
static Number *known(const char *path) {
    for (Number *p=numbers;p;p=p->next) if (!strcmp(path,p->path)) return p;
    return NULL;
}
static bool assign(const char *path,unsigned n) {
    Number *p=malloc(sizeof *p);
    if (!p) return false;
    if (!(p->path=cv_strdup(path))) { free(p); return false; }
    p->board=n; p->next=numbers; numbers=p;
    reserved[n/8]|=(unsigned char)(1u<<(n%8));
    return true;
}
static ViStatus scan(CvNames *out,int wanted,char **path) {
    CvNames found={0};
    ViStatus st=VI_SUCCESS;
    cv_mutex_lock(&mutex);
    DIR *dir=opendir("/dev");
    if (!dir) { cv_mutex_unlock(&mutex); return VI_ERROR_IO; }
    for (;;) {
        errno=0;
        struct dirent *entry=readdir(dir);
        if (!entry) { if (errno) st=VI_ERROR_IO; break; }
        const char *s=entry->d_name;
        if (strncmp(s,"ttyS",4) && strncmp(s,"ttyUSB",6) && strncmp(s,"ttyACM",6) &&
            strncmp(s,"ttyAMA",6) && strncmp(s,"rfcomm",6)) continue;
        char buf[512];
        snprintf(buf,sizeof buf,"/dev/%s",s);
        if (!cv_names_add(&found,buf)) { st=VI_ERROR_ALLOC; break; }
    }
    closedir(dir);
    cv_names_sort_unique(&found);
    unsigned next=0;
    for (unsigned pass=0;st>=0 && pass<2;++pass) {
        for (size_t i=0;i<found.count;++i) {
            const char *s=found.items[i];
            if (known(s)) continue;
            char *end;
            if (!pass) {
                if (strncmp(s,"/dev/ttyS",9) || !isdigit((unsigned char)s[9])) continue;
                unsigned long n=strtoul(s+9,&end,10);
                if (n>65535 || *end || taken((unsigned)n)) continue;
                if (!assign(s,(unsigned)n)) st=VI_ERROR_ALLOC;
            } else {
                while (next<=65535 && taken(next)) ++next;
                if (next<=65535 && !assign(s,next)) st=VI_ERROR_ALLOC;
            }
            if (st<0) break;
        }
    }
    for (size_t i=0;st>=0 && i<found.count;++i) {
        Number *p=known(found.items[i]);
        if (!p) continue;
        if (out && !add_number(out,p->board)) st=VI_ERROR_ALLOC;
        if (path && wanted==(int)p->board && !(*path=cv_strdup(p->path))) st=VI_ERROR_ALLOC;
    }
    cv_names_free(&found);
    cv_mutex_unlock(&mutex);
    if (st>=0 && path && !*path) st=VI_ERROR_INTF_NUM_NCONFIG;
    return st;
}
ViStatus cv_serial_names(CvNames *list) { return scan(list,-1,NULL); }
ViStatus cv_serial_path(ViUInt16 board,char **out) { *out=NULL; return scan(NULL,board,out); }
#endif
