#include "cv_core.h"
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <bcrypt.h>
#include <shlobj.h>
#include <wchar.h>
typedef HANDLE File;
#define BAD_FILE INVALID_HANDLE_VALUE
typedef wchar_t PathChar;
#define PATH_LITERAL(s) L##s
#else
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
typedef int File;
#define BAD_FILE (-1)
typedef char PathChar;
#define PATH_LITERAL(s) s
#endif

/* The directory encoding and lease/key layout are shared with the previous
   release. The kernel drops the leases even if the owning process crashes. */
typedef struct { File shared,exclusive; unsigned sd,ed; char key[VI_FIND_BUFLEN]; } Lease;
static CvMutex local=CV_MUTEX_INITIAL;
static const char hex[]="0123456789abcdef";

#ifdef _WIN32
typedef struct { PathChar text[8192]; size_t used; } LockPath;

static bool append(LockPath *p,const PathChar *s) {
    while (*s) {
        if (p->used+1>=sizeof p->text/sizeof p->text[0]) return false;
        p->text[p->used++]=*s++;
    }
    p->text[p->used]=0;
    return true;
}
static bool make_dir(const PathChar *p) {
    if (CreateDirectoryW(p,NULL)) return true;
    if (GetLastError()!=ERROR_ALREADY_EXISTS) return false;
    DWORD attributes=GetFileAttributesW(p);
    return attributes!=INVALID_FILE_ATTRIBUTES && (attributes&FILE_ATTRIBUTE_DIRECTORY)!=0;
}
static bool open_root(LockPath *p,bool create) {
    p->used=0; p->text[0]=0;
    const wchar_t *root=_wgetenv(L"WRVISA_LOCK_DIR");
    bool shared=root && *root;
    if (!shared) root=_wgetenv(L"LOCALAPPDATA");
    wchar_t profile[MAX_PATH];
    if (!root || !*root) {
        if (FAILED(SHGetFolderPathW(NULL,CSIDL_LOCAL_APPDATA,NULL,SHGFP_TYPE_CURRENT,profile))) return false;
        root=profile;
    }
    if (root[0]==L'\\' && root[1]==L'\\') {
        if (!append(p,L"\\\\?\\UNC\\") || !append(p,root+2)) return false;
    } else {
        if (!root[1] || root[1]!=L':' || (root[2]!=L'\\' && root[2]!=L'/')) return false;
        if (!append(p,L"\\\\?\\") || !append(p,root)) return false;
    }
    if (!shared) {
        if (!append(p,L"\\WebrealVISA") || (create && !make_dir(p->text))) return false;
        if (!append(p,L"\\locks-v1") || (create && !make_dir(p->text))) return false;
    }
    return true;
}
static bool descend(LockPath *p,const PathChar *name,bool create) {
    return append(p,L"\\") && append(p,name) && (!create || make_dir(p->text));
}
static void close_directory(LockPath *p) { (void)p; }

static File open_file(LockPath *path,const PathChar *name,bool create,ViStatus *st) {
    size_t cut=path->used;
    File f=BAD_FILE;
    if (append(path,L"\\") && append(path,name)) {
        f=CreateFileW(path->text,GENERIC_READ|GENERIC_WRITE,FILE_SHARE_READ|FILE_SHARE_WRITE,NULL,
                      create?OPEN_ALWAYS:OPEN_EXISTING,FILE_ATTRIBUTE_NORMAL,NULL);
        DWORD err=GetLastError();
        if (f==BAD_FILE && (create || (err!=ERROR_FILE_NOT_FOUND && err!=ERROR_PATH_NOT_FOUND))) *st=VI_ERROR_SYSTEM_ERROR;
    } else *st=VI_ERROR_SYSTEM_ERROR;
    path->text[cut]=0; path->used=cut;
    return f;
}
#else
typedef struct { int fd; bool group_access; gid_t group; } LockPath;

static void close_directory(LockPath *p) {
    if (p->fd>=0) close(p->fd);
    p->fd=-1;
}

static bool open_root(LockPath *p,bool create) {
    const char *root=getenv("WRVISA_LOCK_DIR");
    bool configured=root && *root;
    char fallback[96];
    *p=(LockPath){.fd=-1};
    if (!configured) {
        snprintf(fallback,sizeof fallback,"/tmp/webreal-visa-locks-%lu-v1",(unsigned long)geteuid());
        root=fallback;
        if (create && mkdir(root,0700)<0 && errno!=EEXIST) return false;
    }
    if (*root!='/') return false;
    int flags=O_DIRECTORY|O_CLOEXEC|O_NOFOLLOW;
    p->fd=open(root,O_RDONLY|flags);
    if (p->fd<0 && errno==EACCES) p->fd=open(root,O_PATH|flags);
    if (p->fd<0) return !configured && !create && errno==ENOENT;
    struct stat st;
    if (fstat(p->fd,&st)<0 || (st.st_mode&S_IWOTH) ||
        (!configured && (st.st_uid!=geteuid() || (st.st_mode&077)))) {
        close_directory(p);
        return false;
    }
    p->group_access=configured && (st.st_mode&S_IRWXG)==S_IRWXG;
    p->group=st.st_gid;
    return true;
}

/* In an explicitly group-writable namespace the lock record must stay on the
   same inode during a rolling upgrade: older processes may still hold flock. */
static bool prepare_entry(const LockPath *parent,int fd,bool dir) {
    struct stat st;
    if (fstat(fd,&st)<0) return false;
    if (dir ? !S_ISDIR(st.st_mode) : (!S_ISREG(st.st_mode) || st.st_nlink!=1)) {
        errno=EINVAL;
        return false;
    }
    if (!parent->group_access || st.st_gid!=parent->group) return true;
    mode_t needed=dir ? S_IRWXG : (S_IRGRP|S_IWGRP);
    if ((st.st_mode&needed)==needed) return true;
    if (st.st_uid!=geteuid() && geteuid()!=0) return true;
    if ((st.st_mode&S_IWOTH) || (!dir && (st.st_mode&(S_ISUID|S_ISGID)))) {
        errno=EPERM;
        return false;
    }
    return fchmod(fd,(st.st_mode&07777)|needed)==0;
}

/* Only first creation or an access race needs this directory guard. Publish
   permissions before another account retries an entry created under umask 077.
   The guard is released before taking any VISA lease or waiting for a peer. */
static int open_entry(const LockPath *parent,const char *name,bool dir,bool create) {
    int flags=O_CLOEXEC|O_NOFOLLOW|(dir ? O_DIRECTORY|(parent->group_access?O_RDONLY:O_PATH) : O_RDWR|O_NONBLOCK);
    int fd;
    do { fd=openat(parent->fd,name,flags); } while (fd<0 && errno==EINTR);
    bool guarded=false;
    if (fd<0 && ((create && errno==ENOENT) || (parent->group_access && errno==EACCES))) {
        if (parent->group_access) {
            int rc;
            do { rc=flock(parent->fd,LOCK_EX); } while (rc<0 && errno==EINTR);
            if (rc<0) return -1;
            guarded=true;
        }
        if (!dir || !create || mkdirat(parent->fd,name,parent->group_access?0770:0700)==0 || errno==EEXIST) {
            int how=flags|(!dir && create ? O_CREAT : 0);
            do { fd=openat(parent->fd,name,how,0660); } while (fd<0 && errno==EINTR);
        }
    }
    if (fd>=0 && !prepare_entry(parent,fd,dir)) {
        int error=errno;
        close(fd); fd=-1; errno=error;
    }
    if (guarded) {
        int error=errno;
        flock(parent->fd,LOCK_UN);
        errno=error;
    }
    return fd;
}
static bool descend(LockPath *p,const PathChar *name,bool create) {
    if (p->fd<0) return true;
    int child=open_entry(p,name,true,create);
    if (child<0 && (create || errno!=ENOENT)) return false;
    close_directory(p);
    p->fd=child;
    return true;
}
static File open_file(LockPath *path,const PathChar *name,bool create,ViStatus *st) {
    if (path->fd<0) return BAD_FILE;
    int fd=open_entry(path,name,false,create);
    if (fd<0 && (create || errno!=ENOENT)) *st=VI_ERROR_SYSTEM_ERROR;
    return fd;
}
#endif

static bool directory(const char *identity,bool create,LockPath *path) {
    if (!open_root(path,create)) return false;
    PathChar component[81];
    size_t used=0;
    for (const unsigned char *p=(const unsigned char *)identity;*p;++p) {
        component[used++]=hex[*p>>4]; component[used++]=hex[*p&15];
        if (used==80 || !p[1]) {
            component[used]=0;
            if (!descend(path,component,create)) {
                close_directory(path);
                return false;
            }
            used=0;
        }
    }
    return true;
}
static void release_file(File f) {
    if (f==BAD_FILE) return;
#ifdef _WIN32
    CloseHandle(f);
#else
    close(f);
#endif
}
static ViStatus claim(File f,bool exclusive,bool wait) {
#ifdef _WIN32
    OVERLAPPED ov={0};
    DWORD options=(exclusive?LOCKFILE_EXCLUSIVE_LOCK:0)|(wait?0:LOCKFILE_FAIL_IMMEDIATELY);
    if (LockFileEx(f,options,0,1,0,&ov)) return VI_SUCCESS;
    return GetLastError()==ERROR_LOCK_VIOLATION ? VI_ERROR_RSRC_LOCKED : VI_ERROR_SYSTEM_ERROR;
#else
    int r;
    do { r=flock(f,(exclusive?LOCK_EX:LOCK_SH)|(wait?0:LOCK_NB)); } while (r<0 && errno==EINTR);
    return r==0 ? VI_SUCCESS : errno==EWOULDBLOCK ? VI_ERROR_RSRC_LOCKED : VI_ERROR_SYSTEM_ERROR;
#endif
}
static bool occupied(File f,ViStatus *st) {
    if (f==BAD_FILE) return false;
    ViStatus result=claim(f,true,false);
    if (result==VI_ERROR_RSRC_LOCKED) return true;
    if (result<0) { *st=result; return false; }
#ifdef _WIN32
    OVERLAPPED ov={0};
    if (!UnlockFileEx(f,0,1,0,&ov)) *st=VI_ERROR_SYSTEM_ERROR;
#else
    if (flock(f,LOCK_UN)!=0) *st=VI_ERROR_SYSTEM_ERROR;
#endif
    return false;
}
static bool transfer_key(File f,unsigned char buf[256],bool write_key) {
#ifdef _WIN32
    LARGE_INTEGER pos; pos.QuadPart=1;
    DWORD n=0;
    return SetFilePointerEx(f,pos,NULL,FILE_BEGIN) &&
           (write_key?WriteFile(f,buf,256,&n,NULL):ReadFile(f,buf,256,&n,NULL)) && n==256;
#else
    ssize_t n;
    do { n=write_key?pwrite(f,buf,256,1):pread(f,buf,256,1); } while (n<0 && errno==EINTR);
    return n==256;
#endif
}
static bool new_key(char *out) {
    unsigned char random[16];
#ifdef _WIN32
    if (BCryptGenRandom(NULL,random,sizeof random,BCRYPT_USE_SYSTEM_PREFERRED_RNG)!=0) return false;
#else
    int fd=open("/dev/urandom",O_RDONLY|O_CLOEXEC);
    if (fd<0) return false;
    size_t got=0;
    while (got<sizeof random) {
        ssize_t n=read(fd,random+got,sizeof random-got);
        if (n<0 && errno==EINTR) continue;
        if (n<=0) break;
        got+=(size_t)n;
    }
    close(fd);
    if (got!=sizeof random) return false;
#endif
    memcpy(out,"WRVISA-",7);
    for (size_t i=0;i<16;++i) { out[7+i*2]=hex[random[i]>>4]; out[8+i*2]=hex[random[i]&15]; }
    out[39]=0; return true;
}
ViStatus cv_lock_state(const char *identity,ViAccessMode *mode) {
    LockPath path;
    if (!directory(identity,false,&path)) return VI_ERROR_SYSTEM_ERROR;
    ViStatus st=VI_SUCCESS;
    File gate=open_file(&path,PATH_LITERAL("gate"),false,&st);
    *mode=VI_NO_LOCK;
    if (gate==BAD_FILE) { close_directory(&path); return st; }
    st=claim(gate,true,true);
    if (st>=0) {
        File exclusive=open_file(&path,PATH_LITERAL("exclusive"),false,&st);
        File shared=open_file(&path,PATH_LITERAL("shared"),false,&st);
        if (occupied(exclusive,&st)) *mode=VI_EXCLUSIVE_LOCK;
        else if (occupied(shared,&st)) *mode=VI_SHARED_LOCK;
        release_file(shared); release_file(exclusive);
    }
    close_directory(&path);
    release_file(gate);
    return st;
}
static ViStatus os_take(CvSession *s,Lease *l,ViAccessMode type,const char *requested) {
    LockPath path;
    if (!directory(s->identity,true,&path)) return VI_ERROR_SYSTEM_ERROR;
    ViStatus st=VI_SUCCESS;
    File gate=open_file(&path,PATH_LITERAL("gate"),true,&st), x=BAD_FILE, sh=BAD_FILE;
    if (st>=0) st=claim(gate,true,false);
    if (st>=0) {
        x=open_file(&path,PATH_LITERAL("exclusive"),true,&st);
        sh=open_file(&path,PATH_LITERAL("shared"),true,&st);
    }
    close_directory(&path);
    bool has_x=false, group=false;
    if (st>=0) { has_x=occupied(x,&st); group=occupied(sh,&st); }
    if (st>=0 && type==VI_EXCLUSIVE_LOCK) {
        st=has_x || (group && !l->sd) ? VI_ERROR_RSRC_LOCKED : claim(x,true,false);
        if (st>=0) { l->exclusive=x; x=BAD_FILE; }
    } else if (st>=0) {
        unsigned char key[256]={0};
        if (group) {
            if (!transfer_key(sh,key,false)) st=VI_ERROR_SYSTEM_ERROR;
            else if (!requested || strlen(requested)!=key[0] || memcmp(requested,key+1,key[0])) st=VI_ERROR_RSRC_LOCKED;
        } else if (has_x) st=VI_ERROR_RSRC_LOCKED;
        else {
            char chosen[256];
            if (requested) cv_copy(chosen,sizeof chosen,requested);
            else if (!new_key(chosen)) st=VI_ERROR_SYSTEM_ERROR;
            if (st>=0) {
                key[0]=(unsigned char)strlen(chosen); memcpy(key+1,chosen,key[0]);
                if (!transfer_key(sh,key,true)) st=VI_ERROR_SYSTEM_ERROR;
            }
        }
        if (st>=0) st=claim(sh,false,false);
        if (st>=0) {
            memcpy(l->key,key+1,key[0]); l->key[key[0]]=0;
            l->shared=sh; sh=BAD_FILE;
        }
    }
    release_file(sh); release_file(x); release_file(gate);
    return st;
}
ViStatus cv_lock_access(CvSession *s) {
    cv_mutex_lock(&local);
    ViAccessMode mode;
    ViStatus st=cv_lock_state(s->identity,&mode);
    Lease *l=s->lock;
    if (st>=0 && mode!=VI_NO_LOCK && (!l || !(mode==VI_EXCLUSIVE_LOCK?l->ed:l->sd))) st=VI_ERROR_RSRC_LOCKED;
    cv_mutex_unlock(&local);
    return st;
}
ViStatus cv_lock_take(CvSession *s,ViAccessMode mode,ViUInt32 timeout,const char *key,char *result) {
    if (mode!=VI_EXCLUSIVE_LOCK && mode!=VI_SHARED_LOCK) return VI_ERROR_INV_LOCK_TYPE;
    if (mode==VI_SHARED_LOCK && key && strlen(key)>=VI_FIND_BUFLEN) return VI_ERROR_INV_ACCESS_KEY;
    CvOperation op=cv_operation(s,timeout,true);
    ViStatus st=cv_gate(&s->control_gate,&op);
    if (st<0) return st==VI_ERROR_TMO ? VI_ERROR_RSRC_LOCKED : st;
    cv_mutex_lock(&local);
    Lease *l=s->lock;
    if (!l) {
        l=calloc(1,sizeof *l);
        if (!l) st=VI_ERROR_ALLOC;
        else { l->exclusive=l->shared=BAD_FILE; s->lock=l; }
    }
    if (st>=0 && mode==VI_SHARED_LOCK && l->ed) st=VI_ERROR_RSRC_LOCKED;
    if (st>=0 && mode==VI_SHARED_LOCK && l->sd && key && strcmp(l->key,key)) st=VI_ERROR_INV_ACCESS_KEY;
    unsigned *depth=l ? (mode==VI_EXCLUSIVE_LOCK ? &l->ed : &l->sd) : NULL;
    if (st>=0 && *depth==UINT_MAX) st=VI_ERROR_SYSTEM_ERROR;
    if (st>=0 && *depth) { ++*depth; st=mode==VI_EXCLUSIVE_LOCK?VI_SUCCESS_NESTED_EXCLUSIVE:VI_SUCCESS_NESTED_SHARED; }
    else if (st>=0) {
        for (;;) {
            st=cv_interrupted(&op);
            if (st<0) break;
            st=os_take(s,l,mode,key);
            if (st!=VI_ERROR_RSRC_LOCKED || !cv_remaining(op.deadline)) break;
            cv_mutex_unlock(&local); cv_sleep(2); cv_mutex_lock(&local);
        }
        if (st>=0) {
            ++*depth;
            if (s->backend && s->backend->remote_lock) {
                cv_mutex_unlock(&local);
                st=s->backend->remote_lock(s,&op,mode,l->key);
                cv_mutex_lock(&local);
                if (st<0) {
                    --*depth;
                    File *lease=mode==VI_EXCLUSIVE_LOCK?&l->exclusive:&l->shared;
                    release_file(*lease); *lease=BAD_FILE;
                }
            }
        }
    }
    if (st>=0 && result) cv_copy(result,VI_FIND_BUFLEN,mode==VI_SHARED_LOCK?l->key:"");
    cv_mutex_unlock(&local);
    cv_mutex_unlock(&s->control_gate);
    return st;
}
ViStatus cv_lock_drop(CvSession *s) {
    CvOperation op=cv_operation(s,0,false);
    ViStatus st=cv_gate(&s->control_gate,&op);
    if (st<0) return st;
    cv_mutex_lock(&local);
    Lease *l=s->lock;
    if (!l || (!l->ed && !l->sd)) st=VI_ERROR_SESN_NLOCKED;
    else {
        bool x=l->ed!=0;
        unsigned *depth=x?&l->ed:&l->sd;
        if (*depth==1 && s->backend && s->backend->remote_unlock) {
            cv_mutex_unlock(&local);
            st=s->backend->remote_unlock(s,&op);
            cv_mutex_lock(&local);
        }
        if (st>=0 && --*depth==0) {
            File *lease=x?&l->exclusive:&l->shared;
            release_file(*lease); *lease=BAD_FILE;
        }
        if (st>=0) st=l->ed?VI_SUCCESS_NESTED_EXCLUSIVE:l->sd?VI_SUCCESS_NESTED_SHARED:VI_SUCCESS;
    }
    cv_mutex_unlock(&local); cv_mutex_unlock(&s->control_gate);
    return st;
}
void cv_lock_close(CvSession *s) {
    Lease *l=s->lock;
    if (!l) return;
    cv_mutex_lock(&local);
    release_file(l->exclusive); release_file(l->shared); free(l); s->lock=NULL;
    cv_mutex_unlock(&local);
}
