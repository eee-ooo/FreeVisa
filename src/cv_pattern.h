#ifndef CV_PATTERN_H
#define CV_PATTERN_H
#include "cv_platform.h"
/* Thompson NFA: each pattern byte adds at most two states plus the accept state. */
#define CV_PATTERN_STATES 514
typedef struct {
    int next, branch;
    unsigned char bits[32];
    enum { CV_BYTE, CV_SPLIT, CV_ACCEPT } kind;
} CvState;
typedef struct {
    CvState states[CV_PATTERN_STATES];
    int entry, count;
} CvPattern;
bool cv_pattern_compile(CvPattern *p,const char *pattern);
bool cv_pattern_match(const CvPattern *p,const char *value,bool prefix_only);
#endif
