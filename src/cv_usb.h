#ifndef CV_USB_H
#define CV_USB_H
#include "cv_wire.h"
typedef struct {
    ViByte iface,alt,protocol,input,output,interrupt,in_type,out_type;
    ViUInt16 packet;
    char serial[VI_FIND_BUFLEN];
} CvUsbInfo;
typedef struct CvUsbIo CvUsbIo;
typedef struct { ViByte value; bool valid; } CvUsbStatus;
struct CvUsbIo {
    void *connection;
    CvUsbStatus *notification; /* Protected by the shared interface gate. */
    CvUsbInfo info;
    CvMutex *gate;
    ViStatus (*transfer)(CvUsbIo *,CvOperation *,ViByte,ViByte,void *,size_t,size_t *);
    ViStatus (*control)(CvUsbIo *,CvOperation *,ViByte,ViByte,ViUInt16,ViUInt16,void *,ViUInt16,size_t *);
    ViStatus (*halt)(CvUsbIo *,ViByte);
    void (*close)(CvUsbIo *);
};
ViStatus cv_usb_claim(const CvResource *r,const CvOpenConfig *cfg,CvUsbIo *out,char *identity,size_t cap);
ViStatus cv_usb_attach(CvSession *s,CvUsbIo *io);
#endif
