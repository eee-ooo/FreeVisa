#include "cv_wire.h"
#include "cv_serial.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* A Prologix controller has one current bus address. Sessions that share the
   controller must serialize the selection with the following bus transaction. */
typedef struct Controller {
    struct Controller *next;
    char *endpoint;
    wrvisa_prologix_controller_config_v1 cfg;
    unsigned refs;
    CvMutex gate;
    CvSocket fd;
    CvSerial *serial;
    CvQueue input;
    bool ready;
    char address[16];
    int eoi;
} Controller;
typedef struct { Controller *c; char addr[16]; unsigned boundary; } Gpib;
static CvMutex registry=CV_MUTEX_INITIAL;
static Controller *controllers;
static void disconnect(Controller *c) {
    cv_net_close(c->fd); c->fd=CV_INVALID_SOCKET;
    if (c->serial) { cv_serial_close(c->serial); c->serial=NULL; }
    cv_queue_clear(&c->input); c->ready=false; c->address[0]=0; c->eoi=-1;
}
static ViStatus output(Controller *c,CvOperation *op,const void *buf,size_t n) {
    size_t moved=0;
    return c->serial ? cv_serial_write(c->serial,op,buf,n,&moved) : cv_net_write(c->fd,op,buf,n,&moved);
}
static ViStatus command(Controller *c,CvOperation *op,const char *cmd) { return output(c,op,cmd,strlen(cmd)); }
static ViStatus until(Controller *c,CvOperation *op,ViByte sep,size_t max,CvQueue *result) {
    for (;;) {
        if (!c->input.used) {
            ViByte tmp[2048]; size_t got=0;
            ViStatus st=c->serial ? cv_serial_read(c->serial,op,tmp,sizeof tmp,&got) :
                                    cv_net_read(c->fd,op,tmp,sizeof tmp,&got);
            if (st<0) return st;
            st=cv_queue_append(&c->input,tmp,got);
            if (st<0) return st;
        }
        const ViByte *start=c->input.bytes+c->input.offset;
        const ViByte *end=memchr(start,sep,c->input.used);
        size_t n=end?(size_t)(end-start):c->input.used;
        if (n>max-result->used) return VI_ERROR_INV_SIZE;
        ViStatus st=cv_queue_append(result,start,n);
        if (st<0) return st;
        size_t consume=n+(end?1:0);
        c->input.used-=consume; c->input.offset=c->input.used?c->input.offset+consume:0;
        if (end) return VI_SUCCESS;
    }
}
static ViStatus connect_controller(Controller *c,CvOperation *op) {
    if (c->ready) return VI_SUCCESS;
    ViStatus st;
    if (c->cfg.connection_type==WRVISA_PROLOGIX_CONNECTION_SERIAL) {
        char identity[1024];
        st=cv_serial_open(c->endpoint,&c->serial,identity,sizeof identity);
        if (st>=0) st=cv_serial_attr(c->serial,VI_ATTR_ASRL_BAUD,NULL,115200,true);
        if (st>=0) st=cv_serial_attr(c->serial,VI_ATTR_ASRL_DATA_BITS,NULL,8,true);
        if (st>=0) st=cv_serial_attr(c->serial,VI_ATTR_ASRL_PARITY,NULL,0,true);
        if (st>=0) st=cv_serial_attr(c->serial,VI_ATTR_ASRL_STOP_BITS,NULL,10,true);
        if (st>=0) st=cv_serial_attr(c->serial,VI_ATTR_ASRL_FLOW_CNTRL,NULL,0,true);
    } else st=cv_net_connect(c->endpoint,c->cfg.tcp_port,op,&c->fd);
    char cmd[160];
    snprintf(cmd,sizeof cmd,"++savecfg 0\n++mode 1\n++auto 0\n++eos 3\n++eot_char %u\n++eot_enable 1\n++read_tmo_ms %u\n++ver\n",
             c->cfg.eot_char,c->cfg.read_timeout_ms);
    if (st>=0) st=command(c,op,cmd);
    CvQueue version={0};
    if (st>=0) st=until(c,op,'\n',512,&version);
    if (st>=0 && (!version.used || cv_queue_append(&version,"",1)<0)) st=VI_ERROR_IO;
    if (st>=0 && (!strstr((char *)version.bytes,"Prologix") || !strstr((char *)version.bytes,"GPIB")))
        st=VI_ERROR_INV_SETUP;
    free(version.bytes);
    if (st<0) disconnect(c); else c->ready=true;
    return st;
}
static ViStatus enter(Gpib *g,CvOperation *op,bool select_address) {
    Controller *c=g->c;
    ViStatus st=cv_gate(&c->gate,op);
    if (st<0) return st;
    st=connect_controller(c,op);
    if (st>=0 && select_address && strcmp(c->address,g->addr)) {
        char cmd[40]; snprintf(cmd,sizeof cmd,"++addr %s\n",g->addr);
        st=command(c,op,cmd);
        if (st>=0) cv_copy(c->address,sizeof c->address,g->addr);
    }
    if (st<0) { disconnect(c); cv_mutex_unlock(&c->gate); }
    return st;
}
static ViStatus leave(Gpib *g,ViStatus st) {
    if (st<0) disconnect(g->c);
    cv_mutex_unlock(&g->c->gate); return st;
}
static ViStatus read_gpib(CvSession *s,CvOperation *op,ViByte *buf,ViUInt32 n,ViUInt32 *done) {
    Gpib *g=s->transport;
    ViStatus st=enter(g,op,true);
    if (st<0) return st;
    if (!cv_message_copy(&s->pending,&g->boundary,op,buf,n,done,&st)) {
        st=command(g->c,op,"++read eoi\n");
        CvQueue response={0};
        if (st>=0) st=until(g->c,op,g->c->cfg.eot_char,g->c->cfg.maximum_response_size,&response);
        ViStatus saved=cv_queue_append(&s->pending,response.bytes,response.used);
        free(response.bytes);
        if (saved<0) st=saved;
        g->boundary=st>=0?4u:0u;
        ViStatus end;
        if (cv_message_copy(&s->pending,&g->boundary,op,buf,n,done,&end) && st>=0) st=end;
    }
    return leave(g,st);
}
static ViStatus write_gpib(CvSession *s,CvOperation *op,const ViByte *buf,ViUInt32 n,ViUInt32 *done) {
    Gpib *g=s->transport; Controller *c=g->c;
    ViStatus st=enter(g,op,true);
    if (st<0) return st;
    if (c->eoi!=(int)op->send_end) {
        st=command(c,op,op->send_end?"++eoi 1\n":"++eoi 0\n");
        if (st>=0) c->eoi=op->send_end;
    }
    ViByte frame[2048]; size_t at=0;
    for (size_t i=0;st>=0 && i<n;++i) {
        if (at+3>sizeof frame) { st=output(c,op,frame,at); at=0; }
        ViByte ch=buf[i];
        if (ch=='+' || ch=='\n' || ch=='\r' || ch==27) frame[at++]=27;
        frame[at++]=ch;
    }
    if (st>=0) { frame[at++]='\n'; st=output(c,op,frame,at); }
    if (st>=0) *done=n;
    return leave(g,st);
}
static ViStatus signal_gpib(CvSession *s,CvOperation *op,int action,ViUInt16 *value) {
    Gpib *g=s->transport; Controller *c=g->c;
    ViStatus st=enter(g,op,action==0);
    if (st<0) return st;
    char cmd[48];
    if (!action) cv_copy(cmd,sizeof cmd,"++clr\n");
    else snprintf(cmd,sizeof cmd,action==1?"++trg %s\n":"++spoll %s\n",g->addr);
    st=command(c,op,cmd);
    if (st>=0 && value) {
        CvQueue line={0}; st=until(c,op,'\n',32,&line);
        if (st>=0) st=cv_queue_append(&line,"",1);
        if (st>=0) {
            char *end,*start=(char *)line.bytes; unsigned long n=strtoul(start,&end,10);
            if (end==start) st=VI_ERROR_IO;
            while (isspace((unsigned char)*end)) ++end;
            if (*end || n>255) st=VI_ERROR_IO;
            if (st>=0) *value=(ViUInt16)n;
        }
        free(line.bytes);
    }
    if (st>=0 && action==0) { cv_queue_clear(&s->pending); g->boundary=0; }
    return leave(g,st);
}
static ViStatus clear(CvSession *s,CvOperation *op) { return signal_gpib(s,op,0,NULL); }
static ViStatus trigger(CvSession *s,CvOperation *op) { return signal_gpib(s,op,1,NULL); }
static ViStatus stb(CvSession *s,CvOperation *op,ViUInt16 *val) { return signal_gpib(s,op,2,val); }
static void destroy(CvSession *s) {
    Gpib *g=s->transport; Controller *c=g->c;
    cv_mutex_lock(&registry);
    if (--c->refs==0) {
        Controller **p=&controllers;
        while (*p!=c) p=&(*p)->next;
        *p=c->next; disconnect(c); cv_mutex_destroy(&c->gate);
        free(c->input.bytes); free(c->endpoint); free(c);
    }
    cv_mutex_unlock(&registry); free(g);
}
static const CvBackend backend={.destroy=destroy,.read=read_gpib,.write=write_gpib,
    .clear=clear,.stb=stb,.trigger=trigger};
ViStatus cv_gpib_open(CvSession *s,const CvOpenConfig *cfg,CvOperation *op) {
    if (!cfg->has_controller) return VI_ERROR_RSRC_NFOUND;
    Gpib *g=calloc(1,sizeof *g);
    if (!g) return VI_ERROR_ALLOC;
    cv_mutex_lock(&registry);
    Controller *c=controllers;
    while (c && (strcmp(c->endpoint,cfg->endpoint) || cfg->controller.connection_type!=c->cfg.connection_type ||
           cfg->controller.tcp_port!=c->cfg.tcp_port)) c=c->next;
    ViStatus st=VI_SUCCESS;
    if (!c) {
        c=calloc(1,sizeof *c);
        if (!c || !(c->endpoint=cv_strdup(cfg->endpoint))) { free(c); st=VI_ERROR_ALLOC; }
        else {
            c->cfg=cfg->controller; c->fd=CV_INVALID_SOCKET; c->eoi=-1; cv_mutex_init(&c->gate);
            c->next=controllers; controllers=c;
        }
    } else if (c->cfg.eot_char!=cfg->controller.eot_char || c->cfg.read_timeout_ms!=cfg->controller.read_timeout_ms ||
               c->cfg.maximum_response_size!=cfg->controller.maximum_response_size) st=VI_ERROR_RSRC_BUSY;
    if (st>=0) { ++c->refs; g->c=c; }
    cv_mutex_unlock(&registry);
    if (st<0) { free(g); return st; }
    if (s->resource.has_secondary) snprintf(g->addr,sizeof g->addr,"%u %u",s->resource.primary,96u+s->resource.secondary);
    else snprintf(g->addr,sizeof g->addr,"%u",s->resource.primary);
    snprintf(s->identity,sizeof s->identity,"GPIB:%u:%s:%u:%s",c->cfg.connection_type,c->endpoint,c->cfg.tcp_port,g->addr);
    s->transport=g; s->backend=&backend;
    st=enter(g,op,false);
    if (st>=0) cv_mutex_unlock(&c->gate);
    return st;
}
