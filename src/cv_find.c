#include "cv_core.h"
#include "cv_pattern.h"
#include "cv_serial.h"
#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef enum { REL, AND, OR, NOT } Logic;
typedef enum { EQ, NE, LE, GE, LT, GT } Compare;
typedef struct {
    Logic kind;
    int left,right;
    ViAttr attr;
    Compare cmp;
    int64_t number;
    const char *str;
    size_t length;
} Predicate;
typedef struct { Predicate nodes[128]; int count; const char *at; bool bad; } Filter;
#define ATTR(a) {#a,a}
static const struct { const char *name; ViAttr attr; } globals[]={
    ATTR(VI_ATTR_INTF_TYPE),ATTR(VI_ATTR_INTF_NUM),ATTR(VI_ATTR_RSRC_NAME),ATTR(VI_ATTR_RSRC_CLASS),
    ATTR(VI_ATTR_RSRC_SPEC_VERSION),ATTR(VI_ATTR_RSRC_IMPL_VERSION),ATTR(VI_ATTR_RSRC_LOCK_STATE),
    ATTR(VI_ATTR_RSRC_MANF_NAME),ATTR(VI_ATTR_TCPIP_PORT),ATTR(VI_ATTR_TCPIP_ADDR),ATTR(VI_ATTR_TCPIP_HOSTNAME),
    ATTR(VI_ATTR_ASRL_BAUD),ATTR(VI_ATTR_ASRL_DATA_BITS),ATTR(VI_ATTR_ASRL_PARITY),ATTR(VI_ATTR_ASRL_STOP_BITS),
    ATTR(VI_ATTR_ASRL_FLOW_CNTRL)
};
static void whitespace(Filter *f) { while (isspace((unsigned char)*f->at)) ++f->at; }
static bool eat(Filter *f,const char *token) {
    whitespace(f);
    size_t n=strlen(token);
    if (strncmp(f->at,token,n)) return false;
    f->at+=n;
    return true;
}
static int node(Filter *f,Logic kind,int a,int b) {
    if (f->count==128) { f->bad=true; return 0; }
    int i=f->count++;
    f->nodes[i]=(Predicate){.kind=kind,.left=a,.right=b};
    return i;
}
static int parse_or(Filter *,unsigned);
static int factor(Filter *f,unsigned depth) {
    if (depth>32) { f->bad=true; return 0; }
    if (eat(f,"!")) { int a=factor(f,depth+1); return node(f,NOT,a,0); }
    if (eat(f,"(")) {
        int a=parse_or(f,depth+1);
        if (!eat(f,")")) f->bad=true;
        return a;
    }
    const char *s=f->at;
    while (isalnum((unsigned char)*f->at) || *f->at=='_') ++f->at;
    size_t n=(size_t)(f->at-s);
    int i=node(f,REL,0,0);
    Predicate *p=&f->nodes[i];
    for (size_t j=0;j<sizeof globals/sizeof globals[0];++j)
        if (strlen(globals[j].name)==n && !memcmp(globals[j].name,s,n)) p->attr=globals[j].attr;
    if (!p->attr) { f->bad=true; return 0; }
    const char *operators[]={"==","!=","<=",">=","<",">"};
    unsigned j=0;
    while (j<6 && !eat(f,operators[j])) ++j;
    if (j==6) { f->bad=true; return 0; }
    p->cmp=(Compare)j;
    whitespace(f);
    if (p->attr&UINT32_C(0x80000000)) {
        if (j>NE || *f->at!='"') { f->bad=true; return 0; }
        p->str=++f->at;
        while (*f->at && *f->at!='"') ++f->at;
        p->length=(size_t)(f->at-p->str);
        if (*f->at!='"') f->bad=true;
        else ++f->at;
    } else {
        char *end;
        errno=0;
        bool hex=cv_iprefix(f->at,"0x");
        p->number=strtoll(f->at,&end,hex?16:10);
        if (end==f->at || errno==ERANGE || *f->at=='+') f->bad=true;
        f->at=end;
    }
    return i;
}
static int parse_and(Filter *f,unsigned depth) {
    int a=factor(f,depth);
    while (!f->bad && eat(f,"&&")) { int b=factor(f,depth); a=node(f,AND,a,b); }
    return a;
}
static int parse_or(Filter *f,unsigned depth) {
    int a=parse_and(f,depth);
    while (!f->bad && eat(f,"||")) { int b=parse_and(f,depth); a=node(f,OR,a,b); }
    return a;
}
static bool compare(int64_t a,Compare op,int64_t b) {
    switch (op) {
    case EQ:return a==b; case NE:return a!=b; case LE:return a<=b;
    case GE:return a>=b; case LT:return a<b; case GT:return a>b;
    }
    return false;
}
/* A partial evaluation with only the interface type is sufficient to avoid
   probing hardware when a broad name pattern has a restrictive predicate. */
typedef enum { NO,YES,UNKNOWN } Truth;
static Truth matches(const Filter *f,int i,CvManager *m,const CvResource *r,bool partial) {
    if (i<0) return YES;
    const Predicate *p=&f->nodes[i];
    if (p->kind!=REL) {
        Truth a=matches(f,p->left,m,r,partial);
        if (p->kind==NOT) return a==UNKNOWN?UNKNOWN:a==YES?NO:YES;
        if (p->kind==AND && a==NO) return NO;
        if (p->kind==OR && a==YES) return YES;
        Truth b=matches(f,p->right,m,r,partial);
        if (p->kind==AND) return b==NO ? NO : (a==UNKNOWN||b==UNKNOWN)?UNKNOWN:YES;
        return b==YES ? YES : (a==UNKNOWN||b==UNKNOWN)?UNKNOWN:NO;
    }
    int64_t number=0;
    const char *string=NULL;
    switch (p->attr) {
    case VI_ATTR_INTF_TYPE:number=r->type; break;
    case VI_ATTR_RSRC_MANF_NAME:string="Webreal"; break;
    case VI_ATTR_RSRC_SPEC_VERSION:number=VI_SPEC_VERSION; break;
    case VI_ATTR_RSRC_IMPL_VERSION:number=WRVISA_IMPL_VERSION; break;
    default:
        if (partial) return UNKNOWN;
        switch (p->attr) {
        case VI_ATTR_INTF_NUM:number=r->board; break;
        case VI_ATTR_RSRC_NAME:string=r->name; break;
        case VI_ATTR_RSRC_CLASS:string=cv_resource_class(r->kind); break;
        case VI_ATTR_TCPIP_PORT:if (r->kind!=CV_TCP) return NO; number=r->port; break;
        case VI_ATTR_TCPIP_ADDR: case VI_ATTR_TCPIP_HOSTNAME:
            if (r->type!=VI_INTF_TCPIP) return NO;
            string=r->host; break;
        case VI_ATTR_RSRC_LOCK_STATE: {
            char id[1024];
            cv_copy(id,sizeof id,r->name);
            if (r->kind==CV_ASRL) {
                CvOpenConfig cfg;
                if (cv_open_config(m,r,&cfg)>=0) cv_serial_identity(cfg.serial_path,id,sizeof id);
                cv_config_free(&cfg);
            }
            ViAccessMode mode=VI_NO_LOCK;
            if (cv_lock_state(id,&mode)<0) return UNKNOWN;
            number=mode; break;
        }
        default: {
            if (r->kind!=CV_ASRL) return NO;
            CvOpenConfig cfg;
            ViUInt32 value;
            bool ok=cv_open_config(m,r,&cfg)>=0 && cv_serial_inspect(cfg.serial_path,p->attr,&value);
            cv_config_free(&cfg);
            if (!ok) return NO;
            number=value; break;
        }
        }
    }
    if (string) {
        bool equal=strlen(string)==p->length && !memcmp(p->str,string,p->length);
        return (p->cmp==EQ)==equal ? YES:NO;
    }
    return compare(number,p->cmp,p->number)?YES:NO;
}
ViStatus cv_find_resources(CvManager *m,const char *expr,CvNames *out) {
    char copy[VI_FIND_BUFLEN];
    if (!cv_copy(copy,sizeof copy,expr) || !copy[0]) return VI_ERROR_INV_EXPR;
    char *bracket=strchr(copy,'{');
    Filter filter={0}; int root=-1;
    if (bracket) {
        char *end=copy+strlen(copy)-1;
        if (*end!='}' || end==bracket) return VI_ERROR_INV_EXPR;
        *end=0; *bracket++=0;
        filter.at=bracket; root=parse_or(&filter,0);
        whitespace(&filter);
        if (filter.bad || *filter.at) return VI_ERROR_INV_EXPR;
    }
    CvPattern pattern;
    if (!cv_pattern_compile(&pattern,copy)) return VI_ERROR_INV_EXPR;
    CvNames candidates={0}; ViStatus st=VI_SUCCESS;
    CvResource type={.type=VI_INTF_ASRL};
    if (cv_pattern_match(&pattern,"ASRL",true) && matches(&filter,root,m,&type,true)!=NO) {
        st=cv_serial_names(&candidates);
        if (st>=0) {
            cv_mutex_lock(&m->base.mutex);
            for (CvSetting *e=m->settings;e;e=e->next) if (e->kind==CV_SERIAL_PATH) {
                char name[32]; snprintf(name,sizeof name,"ASRL%s::INSTR",e->key);
                if (!cv_names_add(&candidates,name)) { st=VI_ERROR_ALLOC; break; }
            }
            cv_mutex_unlock(&m->base.mutex);
        }
    }
    type.type=VI_INTF_USB;
    if (st>=0 && cv_pattern_match(&pattern,"USB",true) && matches(&filter,root,m,&type,true)!=NO) {
        ViStatus usb=cv_usb_names(&candidates);
        /* A disabled/absent USB host does not invalidate available serial resources. */
        if (usb==VI_ERROR_ALLOC || (usb<0 && !candidates.count && cv_iprefix(copy,"USB"))) st=usb;
    }
    if (st>=0 && cv_iequal(copy,WRVISA_MOCK_FIND_EXPRESSION) && !cv_names_add(&candidates,WRVISA_MOCK_RESOURCE))
        st=VI_ERROR_ALLOC;
    cv_names_sort_unique(&candidates);
    for (size_t i=0;st>=0 && i<candidates.count;++i) {
        CvResource r;
        if (cv_pattern_match(&pattern,candidates.items[i],false) && cv_parse(candidates.items[i],&r) &&
            matches(&filter,root,m,&r,false)==YES && !cv_names_add(out,r.name)) st=VI_ERROR_ALLOC;
    }
    cv_names_free(&candidates);
    return st;
}
