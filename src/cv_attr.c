#include "cv_core.h"
#include <string.h>

static ViStatus attr(CvObject *o,ViAttr a,void *out,ViAttrState value,bool set) {
    if (o->type==CV_OBJ_FIND) return VI_ERROR_NSUP_ATTR;
    CvSession *s=o->type==CV_OBJ_SESSION?(CvSession *)o:NULL;
    /* Call backend and lock services without holding the session-attribute mutex.
       A read may snapshot its timeout while the application changes a different attribute. */
    if (a==VI_ATTR_ASRL_AVAIL_NUM) {
        if (!s || s->resource.kind!=CV_ASRL) return VI_ERROR_NSUP_ATTR;
        return set ? VI_ERROR_ATTR_READONLY : cv_session_available(s,out);
    }
    if (a==VI_ATTR_RSRC_LOCK_STATE) {
        if (set) return VI_ERROR_ATTR_READONLY;
        ViAccessMode mode=VI_NO_LOCK;
        ViStatus st=s?cv_lock_state(s->identity,&mode):VI_SUCCESS;
        if (st>=0) *(ViAccessMode *)out=mode;
        return st;
    }
    cv_mutex_lock(&o->mutex);
    ViStatus st=VI_SUCCESS;
    switch (a) {
    case VI_ATTR_USER_DATA_32:
        if (!set) { ViUInt32 n=(ViUInt32)o->user_data; memcpy(out,&n,sizeof n); }
        else if (value>UINT32_MAX) st=VI_ERROR_NSUP_ATTR_STATE; else o->user_data=value;
        break;
    case VI_ATTR_USER_DATA_64:
        if (!set) memcpy(out,&o->user_data,sizeof o->user_data); else o->user_data=value;
        break;
    case VI_ATTR_MAX_QUEUE_LENGTH:
        if (!set) *(ViUInt32 *)out=o->max_queue;
        else if (!value || value>UINT32_MAX) st=VI_ERROR_NSUP_ATTR_STATE;
        else o->max_queue=(ViUInt32)value;
        break;
    case VI_ATTR_RSRC_CLASS: case VI_ATTR_RSRC_NAME: case VI_ATTR_RSRC_MANF_NAME:
        if (set) st=VI_ERROR_ATTR_READONLY;
        else {
            const char *str="Webreal";
            if (a==VI_ATTR_RSRC_CLASS) str=s?cv_resource_class(s->resource.kind):"RM";
            if (a==VI_ATTR_RSRC_NAME) str=s?s->resource.name:"";
            cv_copy(out,VI_FIND_BUFLEN,str);
        }
        break;
    case VI_ATTR_RM_SESSION:
        if (set) st=VI_ERROR_ATTR_READONLY; else *(ViSession *)out=o->parent;
        break;
    case VI_ATTR_RSRC_IMPL_VERSION: case VI_ATTR_RSRC_SPEC_VERSION:
        if (set) st=VI_ERROR_ATTR_READONLY;
        else *(ViVersion *)out=a==VI_ATTR_RSRC_IMPL_VERSION ? WRVISA_IMPL_VERSION : VI_SPEC_VERSION;
        break;
    default:
        if (!s) { st=VI_ERROR_NSUP_ATTR; break; }
        switch (a) {
        case VI_ATTR_INTF_NUM: case VI_ATTR_INTF_TYPE:
            if (set) st=VI_ERROR_ATTR_READONLY;
            else *(ViUInt16 *)out=a==VI_ATTR_INTF_NUM?s->resource.board:s->resource.type;
            break;
        case VI_ATTR_TERMCHAR:
            if (!set) *(ViUInt8 *)out=s->termchar;
            else if (value>255) st=VI_ERROR_NSUP_ATTR_STATE; else s->termchar=(ViByte)value;
            break;
        case VI_ATTR_TERMCHAR_EN: case VI_ATTR_SEND_END_EN: {
            ViBoolean *target=a==VI_ATTR_TERMCHAR_EN?&s->term_enabled:&s->send_end;
            if (!set) *(ViBoolean *)out=*target;
            else if (value>1) st=VI_ERROR_NSUP_ATTR_STATE; else *target=(ViBoolean)value;
            break;
        }
        case VI_ATTR_ASRL_END_IN: case VI_ATTR_ASRL_END_OUT: {
            if (s->resource.kind!=CV_ASRL) { st=VI_ERROR_NSUP_ATTR; break; }
            bool input=a==VI_ATTR_ASRL_END_IN;
            ViUInt16 *target=input ? &s->serial_end_in : &s->serial_end_out;
            if (!set) *(ViUInt16 *)out=*target;
            else if (value>(input?VI_ASRL_END_TERMCHAR:VI_ASRL_END_BREAK)) st=VI_ERROR_NSUP_ATTR_STATE;
            else *target=(ViUInt16)value;
            break;
        }
        case VI_ATTR_TMO_VALUE:
            if (!set) *(ViUInt32 *)out=s->timeout;
            else if (value>UINT32_MAX) st=VI_ERROR_NSUP_ATTR_STATE; else s->timeout=(ViUInt32)value;
            break;
        case VI_ATTR_RD_BUF_SIZE: case VI_ATTR_WR_BUF_SIZE:
            if (set) st=VI_ERROR_ATTR_READONLY;
            else *(ViUInt32 *)out=a==VI_ATTR_RD_BUF_SIZE ? s->read_buffer : s->write_buffer;
            break;
        default:
            cv_mutex_unlock(&o->mutex);
            if (set) {
                if (!s->backend->set) return VI_ERROR_NSUP_ATTR;
                st=cv_lock_access(s);
                return st<0 ? st : s->backend->set(s,a,value);
            }
            return s->backend->get ? s->backend->get(s,a,out) : VI_ERROR_NSUP_ATTR;
        }
    }
    cv_mutex_unlock(&o->mutex);
    return st;
}
ViStatus viGetAttribute(ViObject h,ViAttr a,void *out) {
    if (!out) return VI_ERROR_USER_BUF;
    CvObject *o;
    ViStatus st=cv_acquire(h,0,&o);
    if (st>=0) { st=attr(o,a,out,0,false); cv_release(o); }
    return st;
}
ViStatus viSetAttribute(ViObject h,ViAttr a,ViAttrState value) {
    CvObject *o;
    ViStatus st=cv_acquire(h,0,&o);
    if (st>=0) { st=attr(o,a,NULL,value,true); cv_release(o); }
    return st;
}
