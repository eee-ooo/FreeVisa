#include "cv_core.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void free_setting(CvSetting *e) {
    free(e->key);
    free(e->value);
    free(e);
}

static void destroy_manager(CvObject *o) {
    CvSetting *e = ((CvManager *)o)->settings;
    while (e) {
        CvSetting *next = e->next;
        free_setting(e);
        e = next;
    }
    cv_mutex_destroy(&o->mutex);
    free(o);
}

ViStatus viOpenDefaultRM(ViPSession out) {
    if (!out) return VI_ERROR_USER_BUF;
    *out = VI_NULL;
    CvManager *m = calloc(1,sizeof *m);
    if (!m) return VI_ERROR_ALLOC;
    cv_object_init(&m->base,CV_OBJ_RM,destroy_manager);
    ViStatus st = cv_publish(&m->base,NULL,out);
    if (st < 0) cv_abandon(&m->base);
    return st;
}
ViStatus viGetDefaultRM(ViPSession out) { return viOpenDefaultRM(out); }
ViStatus viClose(ViObject vi) { return cv_close(vi); }

/* USB serial numbers identify physical devices and may differ only by case. */
static bool key_equal(CvSettingKind kind,const char *a,const char *b) {
    if (kind == CV_RAW_CONFIG) return strcmp(a,b) == 0;
    return cv_iequal(a,b);
}
static bool same_resource(const char *a,const char *b) {
    return cv_iprefix(a,"USB") ? strcmp(a,b) == 0 : cv_iequal(a,b);
}

static CvSetting *lookup(CvManager *m,CvSettingKind kind,const char *key) {
    for (CvSetting *e=m->settings; e; e=e->next)
        if (e->kind == kind && key_equal(kind,key,e->key)) return e;
    return NULL;
}

/* Allocate the full replacement before dropping an existing mapping. */
static ViStatus store(CvManager *m,CvSettingKind kind,const char *key,const char *value,
                      ViUInt16 port,const wrvisa_usb_raw_config_v1 *raw,
                      const wrvisa_prologix_controller_config_v1 *gpib) {
    CvSetting *e = calloc(1,sizeof *e);
    if (!e) return VI_ERROR_ALLOC;
    e->kind = kind;
    e->key = cv_strdup(key);
    if (value) e->value = cv_strdup(value);
    if (!e->key || (value && !e->value)) {
        free_setting(e);
        return VI_ERROR_ALLOC;
    }
    if (raw) e->detail.raw = *raw;
    else if (gpib) e->detail.gpib = *gpib;
    else e->detail.port = port;
    cv_mutex_lock(&m->base.mutex);
    for (CvSetting **p=&m->settings; *p;) {
        CvSetting *old = *p;
        if (old->kind == kind && (key_equal(kind,old->key,key) ||
            (kind == CV_ALIAS && same_resource(old->value,value)))) {
            *p = old->next;
            free_setting(old);
        } else p = &old->next;
    }
    e->next = m->settings;
    m->settings = e;
    cv_mutex_unlock(&m->base.mutex);
    return VI_SUCCESS;
}

bool cv_resolve(CvManager *m,const char *name,CvResource *r,char *alias) {
    if (alias) alias[0] = 0;
    bool ok = cv_parse(name,r);
    cv_mutex_lock(&m->base.mutex);
    if (!ok) {
        CvSetting *e = lookup(m,CV_ALIAS,name);
        ok = e && cv_parse(e->value,r);
        if (ok && alias) cv_copy(alias,VI_FIND_BUFLEN,e->key);
    } else if (alias) {
        for (CvSetting *e=m->settings; e; e=e->next) {
            if (e->kind == CV_ALIAS && same_resource(e->value,r->name)) {
                cv_copy(alias,VI_FIND_BUFLEN,e->key);
                break;
            }
        }
    }
    cv_mutex_unlock(&m->base.mutex);
    return ok;
}

ViStatus viParseRsrcEx(ViSession rm,ViConstRsrc name,ViPUInt16 type,ViPUInt16 board,
                       ViChar cls[],ViChar expanded[],ViChar alias[]) {
    if (!name) return VI_ERROR_INV_PARAMETER;
    if (!type || !board) return VI_ERROR_USER_BUF;
    CvObject *o;
    ViStatus st = cv_acquire(rm,CV_OBJ_RM,&o);
    if (st < 0) return st;
    CvResource r;
    if (!cv_resolve((CvManager *)o,name,&r,alias)) st = VI_ERROR_INV_RSRC_NAME;
    else {
        *type = r.type;
        *board = r.board;
        if (cls) cv_copy(cls,VI_FIND_BUFLEN,cv_resource_class(r.kind));
        if (expanded && r.implicit_iface) {
            int n=snprintf(expanded,VI_FIND_BUFLEN,"USB%u::0x%04X::0x%04X::%s::%u::INSTR",
                           r.board,r.vid,r.pid,r.serial,cv_usb_default_iface(&r));
            if (n<0 || n>=VI_FIND_BUFLEN) st=VI_ERROR_INV_RSRC_NAME;
        } else if (expanded) cv_copy(expanded,VI_FIND_BUFLEN,r.name);
    }
    cv_release(o);
    return st;
}
ViStatus viParseRsrc(ViSession rm,ViConstRsrc name,ViPUInt16 type,ViPUInt16 board) {
    return viParseRsrcEx(rm,name,type,board,NULL,NULL,NULL);
}

ViStatus wrvisaSetResourceAlias(ViSession rm,ViConstString alias,ViConstRsrc name) {
    if (!alias || !*alias || strlen(alias)>=VI_FIND_BUFLEN || !name || !*name) return VI_ERROR_INV_PARAMETER;
    CvResource r;
    if (cv_parse(alias,&r)) return VI_ERROR_INV_PARAMETER;
    for (const char *p=alias; *p; ++p)
        if (!isalnum((unsigned char)*p) && !strchr("_.-",*p)) return VI_ERROR_INV_PARAMETER;
    if (!cv_parse(name,&r)) return VI_ERROR_INV_RSRC_NAME;
    CvObject *o;
    if (cv_acquire(rm,CV_OBJ_RM,&o)<0) return VI_ERROR_INV_OBJECT;
    ViStatus st = store((CvManager *)o,CV_ALIAS,alias,r.name,0,NULL,NULL);
    cv_release(o);
    return st;
}

ViStatus wrvisaSetSerialPath(ViSession rm,ViUInt16 board,ViConstString path) {
    if (!path || !*path) return VI_ERROR_INV_PARAMETER;
    CvObject *o;
    if (cv_acquire(rm,CV_OBJ_RM,&o)<0) return VI_ERROR_INV_OBJECT;
    char key[16];
    snprintf(key,sizeof key,"%u",board);
    ViStatus st = store((CvManager *)o,CV_SERIAL_PATH,key,path,0,NULL,NULL);
    cv_release(o);
    return st;
}

ViStatus wrvisaSetTcpipServicePort(ViSession rm,ViConstString host,ViUInt16 proto,ViUInt16 port) {
    if (!host || !*host || strlen(host)>=VI_FIND_BUFLEN || !port) return VI_ERROR_INV_PARAMETER;
    if (proto!=WRVISA_TCPIP_PROTOCOL_VXI11 && proto!=WRVISA_TCPIP_PROTOCOL_HISLIP) return VI_ERROR_INV_PROT;
    CvObject *o;
    if (cv_acquire(rm,CV_OBJ_RM,&o)<0) return VI_ERROR_INV_OBJECT;
    char key[VI_FIND_BUFLEN+8];
    snprintf(key,sizeof key,"%u/%s",proto,host);
    ViStatus st = store((CvManager *)o,CV_TCP_PORT,key,NULL,port,NULL,NULL);
    cv_release(o);
    return st;
}

static bool endpoint_ok(unsigned type,unsigned ep,bool in) {
    if (type == WRVISA_USB_TRANSFER_NONE) return !ep;
    return type <= WRVISA_USB_TRANSFER_INTERRUPT && !(ep&0x70) && (ep&15) && ((ep&0x80)!=0)==in;
}

ViStatus wrvisaSetUsbRawConfig(ViSession rm,ViConstRsrc name,const wrvisa_usb_raw_config_v1 *v) {
    if (!v || !name || !*name) return VI_ERROR_INV_PARAMETER;
    if (v->struct_size < sizeof *v) return VI_ERROR_INV_SIZE;
    if (v->abi_major!=1 || v->abi_minor!=0) return VI_ERROR_NSUP_OPER;
    if (v->flags || v->reserved[0] || v->reserved[1] || v->reserved[2] ||
        v->reserved8[0] || v->reserved8[1] || v->reserved8[2] ||
        !endpoint_ok(v->read_transfer_type,v->read_endpoint,true) ||
        !endpoint_ok(v->write_transfer_type,v->write_endpoint,false)) return VI_ERROR_INV_PARAMETER;
    CvObject *o;
    if (cv_acquire(rm,CV_OBJ_RM,&o)<0) return VI_ERROR_INV_OBJECT;
    CvResource r;
    ViStatus st = VI_ERROR_INV_RSRC_NAME;
    if (cv_resolve((CvManager *)o,name,&r,NULL)) {
        st = r.kind == CV_USBRAW ? store((CvManager *)o,CV_RAW_CONFIG,r.name,NULL,0,v,NULL) : VI_ERROR_NSUP_OPER;
    }
    cv_release(o);
    return st;
}

ViStatus wrvisaSetPrologixController(ViSession rm,ViUInt16 board,ViConstString endpoint,
                                    const wrvisa_prologix_controller_config_v1 *v) {
    if (!v || !endpoint || !*endpoint) return VI_ERROR_INV_PARAMETER;
    if (v->struct_size < sizeof *v) return VI_ERROR_INV_SIZE;
    if (v->abi_major!=1 || v->abi_minor!=0) return VI_ERROR_NSUP_OPER;
    if (v->flags || v->reserved[0] || v->reserved[1] || v->reserved[2] ||
        v->reserved8[0] || v->reserved8[1] || v->reserved8[2] ||
        (v->connection_type!=1 && v->connection_type!=2) ||
        ((v->connection_type==2)!=(v->tcp_port!=0)) || !v->read_timeout_ms || v->read_timeout_ms>3000 ||
        !v->maximum_response_size || v->maximum_response_size>WRVISA_PROLOGIX_MAX_RESPONSE_SIZE)
        return VI_ERROR_INV_PARAMETER;
    CvObject *o;
    if (cv_acquire(rm,CV_OBJ_RM,&o)<0) return VI_ERROR_INV_OBJECT;
    char key[16];
    snprintf(key,sizeof key,"%u",board);
    ViStatus st = store((CvManager *)o,CV_CONTROLLER,key,endpoint,0,NULL,v);
    cv_release(o);
    return st;
}

ViStatus cv_open_config(CvManager *m,const CvResource *r,CvOpenConfig *cfg) {
    memset(cfg,0,sizeof *cfg);
    char key[VI_FIND_BUFLEN+8];
    snprintf(key,sizeof key,"%u",r->board);
    cv_mutex_lock(&m->base.mutex);
    CvSetting *e;
    ViStatus st = VI_SUCCESS;
    switch (r->kind) {
    case CV_ASRL:
        e = lookup(m,CV_SERIAL_PATH,key);
        if (e && !(cfg->serial_path = cv_strdup(e->value))) st = VI_ERROR_ALLOC;
        break;
    case CV_GPIB:
        e = lookup(m,CV_CONTROLLER,key);
        if (e) {
            cfg->has_controller = true;
            cfg->controller = e->detail.gpib;
            if (!(cfg->endpoint = cv_strdup(e->value))) st = VI_ERROR_ALLOC;
        }
        break;
    case CV_USBRAW:
        e = lookup(m,CV_RAW_CONFIG,r->name);
        if (e) { cfg->has_raw = true; cfg->raw = e->detail.raw; }
        break;
    case CV_HISLIP: case CV_VXI11:
        snprintf(key,sizeof key,"%u/%s",r->kind==CV_HISLIP?2:1,r->host);
        e = lookup(m,CV_TCP_PORT,key);
        cfg->service_port = r->port ? r->port : e ? e->detail.port : r->kind==CV_HISLIP ? 4880 : 111;
        break;
    default: break;
    }
    cv_mutex_unlock(&m->base.mutex);
    if (r->kind == CV_ASRL && !cfg->serial_path && st>=0) st = cv_serial_path(r->board,&cfg->serial_path);
    return st;
}
void cv_config_free(CvOpenConfig *cfg) { free(cfg->serial_path); free(cfg->endpoint); }

static void destroy_find(CvObject *o) {
    cv_names_free(&((CvFind *)o)->names);
    cv_mutex_destroy(&o->mutex);
    free(o);
}

ViStatus viFindRsrc(ViSession rm,ViConstString expr,ViPFindList list,ViPUInt32 count,ViChar desc[]) {
    if (list) *list = VI_NULL;
    if (count) *count = 0;
    if (!desc) return VI_ERROR_USER_BUF;
    if (!expr) return VI_ERROR_INV_PARAMETER;
    CvObject *o;
    ViStatus st = cv_acquire(rm,CV_OBJ_RM,&o);
    if (st<0) return st;
    CvFind *f = calloc(1,sizeof *f);
    if (!f) { cv_release(o); return VI_ERROR_ALLOC; }
    cv_object_init(&f->base,CV_OBJ_FIND,destroy_find);
    st = cv_find_resources((CvManager *)o,expr,&f->names);
    if (st>=0 && !f->names.count) st = VI_ERROR_RSRC_NFOUND;
    if (st>=0) {
        ViObject published = VI_NULL;
        /* Publication transfers ownership. Copy the immutable first result before it. */
        char first[VI_FIND_BUFLEN];
        cv_copy(first,sizeof first,f->names.items[0]);
        ViUInt32 total = (ViUInt32)f->names.count;
        f->next = 1;
        if (list) st = cv_publish(&f->base,o,&published);
        if (st>=0) {
            if (published) { *list = published; f = NULL; }
            if (count) *count = total;
            cv_copy(desc,VI_FIND_BUFLEN,first);
        }
    }
    if (f) cv_abandon(&f->base);
    cv_release(o);
    return st;
}
ViStatus viFindNext(ViFindList list,ViChar desc[]) {
    if (!desc) return VI_ERROR_USER_BUF;
    CvObject *o;
    ViStatus st = cv_acquire(list,CV_OBJ_FIND,&o);
    if (st<0) return st;
    CvFind *f = (CvFind *)o;
    cv_mutex_lock(&o->mutex);
    if (f->next == f->names.count) st = VI_ERROR_RSRC_NFOUND;
    else cv_copy(desc,VI_FIND_BUFLEN,f->names.items[f->next++]);
    cv_mutex_unlock(&o->mutex);
    cv_release(o);
    return st;
}
