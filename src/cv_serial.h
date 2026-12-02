#ifndef CV_SERIAL_H
#define CV_SERIAL_H
#include "cv_core.h"
typedef struct CvSerial CvSerial;
ViStatus cv_serial_open(const char *path,CvSerial **out,char *identity,size_t capacity);
void cv_serial_close(CvSerial *p);
ViStatus cv_serial_read(CvSerial *p,CvOperation *op,void *data,size_t capacity,size_t *n);
ViStatus cv_serial_write(CvSerial *p,CvOperation *op,const void *data,size_t length,size_t *n);
ViStatus cv_serial_count(CvSerial *p,ViUInt32 *n);
ViStatus cv_serial_flush(CvSerial *p,ViUInt16 mask,CvOperation *op);
ViStatus cv_serial_break(CvSerial *p,CvOperation *op);
ViStatus cv_serial_attr(CvSerial *p,ViAttr attr,void *out,ViAttrState value,bool set);
bool cv_serial_inspect(const char *path,ViAttr attr,ViUInt32 *out);
bool cv_serial_identity(const char *path,char *out,size_t capacity);
#endif
