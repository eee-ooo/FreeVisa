#ifndef CV_RESOURCE_H
#define CV_RESOURCE_H
#include "cv_platform.h"
#include "webreal_visa_ext.h"

typedef enum {
    CV_ASRL, CV_TCP, CV_VXI11, CV_HISLIP, CV_OTHER_INSTR,
    CV_USBTMC, CV_USBRAW, CV_GPIB, CV_GPIB_INTF, CV_MOCK
} CvKind;

typedef struct {
    CvKind kind;
    ViUInt16 type, board, port, vid, pid, iface, primary, secondary;
    bool implicit_iface, has_secondary, secure;
    char name[VI_FIND_BUFLEN], host[VI_FIND_BUFLEN], device[VI_FIND_BUFLEN];
    char serial[VI_FIND_BUFLEN];
} CvResource;

bool cv_parse(const char *text, CvResource *resource);
const char *cv_resource_class(CvKind kind);

typedef struct {
    char **items;
    size_t count, capacity;
} CvNames;
bool cv_names_add(CvNames *list, const char *name);
void cv_names_sort_unique(CvNames *list);
void cv_names_free(CvNames *list);
#endif
