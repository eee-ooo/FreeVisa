#ifndef CV_WIRE_H
#define CV_WIRE_H
#include "cv_net.h"

static inline uint32_t cv_be32(const unsigned char *p) {
    return (uint32_t)p[0]<<24 | (uint32_t)p[1]<<16 | (uint32_t)p[2]<<8 | p[3];
}
static inline void cv_put32(unsigned char *p,uint32_t n) {
    p[0]=(unsigned char)(n>>24); p[1]=(unsigned char)(n>>16);
    p[2]=(unsigned char)(n>>8); p[3]=(unsigned char)n;
}
typedef struct { CvSocket fd; CvQueue incoming; bool broken; } CvWire;
ViStatus cv_wire_fill(CvWire *w,CvOperation *op,size_t need);
ViStatus cv_wire_send(CvWire *w,CvOperation *op,const void *buf,size_t size);
void cv_wire_drop(CvWire *wire);
void cv_wire_consume(CvWire *w,size_t n);
/* Consume one complete protocol chunk in order. END takes precedence over
   termchar, then the requested count. Leave the suffix available to the next call. */
bool cv_message_copy(CvQueue *q,unsigned *boundary,CvOperation *op,ViByte *buf,
                     ViUInt32 count,ViUInt32 *done,ViStatus *status);
#endif
