#ifndef CV_NET_H
#define CV_NET_H
#include "cv_core.h"
ViStatus cv_net_connect(const char *host,ViUInt16 port,CvOperation *op,CvSocket *out);
ViStatus cv_net_listen(const char *host,ViUInt16 port,CvSocket *out);
ViStatus cv_net_accept(CvSocket listener,CvSocket *out,char *address,ViUInt16 *port);
ViStatus cv_net_read(CvSocket fd,CvOperation *op,void *data,size_t cap,size_t *amount);
ViStatus cv_net_exact(CvSocket fd,CvOperation *op,void *data,size_t length);
ViStatus cv_net_write(CvSocket fd,CvOperation *op,const void *data,size_t len,size_t *written);
ViStatus cv_net_available(CvSocket fd,ViUInt32 *amount);
ViStatus cv_net_option(CvSocket fd,ViAttr attr,ViBoolean *value,bool set);
ViStatus cv_net_peer(CvSocket fd,char *host);
void cv_net_identity(CvSession *session,const char *peer,ViUInt16 port);
ViStatus cv_net_drain(CvSocket fd,CvOperation *op);
void cv_net_close(CvSocket fd);
#endif
