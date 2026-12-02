#include "cv_core.h"
#include <inttypes.h>
#include <stdio.h>

static const char *description(ViStatus status) {
    switch (status) {
        case VI_SUCCESS:
            return "Operation completed successfully.";
        case VI_SUCCESS_TERM_CHAR:
            return "The termination character was read.";
        case VI_SUCCESS_MAX_CNT:
            return "The requested byte count was read.";
        case VI_SUCCESS_NESTED_SHARED:
            return "The session already held a shared lock.";
        case VI_SUCCESS_NESTED_EXCLUSIVE:
            return "The session already held an exclusive lock.";
        case VI_WARN_CONFIG_NLOADED:
            return "The resource opened without loading the requested configuration.";
        case VI_WARN_UNKNOWN_STATUS:
            return "The status code is unknown.";
        case VI_WARN_NULL_OBJECT:
            return "The null object had no resources to close.";
        case VI_WARN_NSUP_BUF:
            return "One or more requested buffers are not supported.";
        case VI_ERROR_SYSTEM_ERROR:
            return "An internal system error occurred.";
        case VI_ERROR_INV_OBJECT:
            return "The session or object handle is invalid.";
        case VI_ERROR_RSRC_LOCKED:
            return "The resource is locked by another session.";
        case VI_ERROR_INV_EXPR:
            return "The resource expression is invalid or unsupported.";
        case VI_ERROR_RSRC_NFOUND:
            return "No resource matched the request.";
        case VI_ERROR_INV_RSRC_NAME:
            return "The resource name is invalid.";
        case VI_ERROR_INV_ACC_MODE:
            return "The access mode is invalid.";
        case VI_ERROR_TMO:
            return "The operation timed out.";
        case VI_ERROR_INV_DEGREE:
            return "The termination degree is invalid.";
        case VI_ERROR_INV_JOB_ID:
            return "The job identifier is invalid.";
        case VI_ERROR_NSUP_ATTR:
            return "The attribute is not supported.";
        case VI_ERROR_NSUP_ATTR_STATE:
            return "The attribute value is not supported.";
        case VI_ERROR_ATTR_READONLY:
            return "The attribute is read-only.";
        case VI_ERROR_INV_LOCK_TYPE:
            return "The lock type is invalid.";
        case VI_ERROR_INV_ACCESS_KEY:
            return "The lock access key is invalid.";
        case VI_ERROR_ABORT:
            return "The operation was aborted.";
        case VI_ERROR_ALLOC:
            return "Memory allocation failed.";
        case VI_ERROR_INV_SETUP:
            return "The current interface configuration does not support the operation.";
        case VI_ERROR_INV_MASK:
            return "The buffer mask is invalid.";
        case VI_ERROR_IO:
            return "An I/O error occurred.";
        case VI_ERROR_NSUP_OPER:
            return "The operation is not supported by this implementation or backend.";
        case VI_ERROR_RSRC_BUSY:
            return "The resource is busy.";
        case VI_ERROR_INV_PARAMETER:
            return "A parameter is invalid.";
        case VI_ERROR_INV_PROT:
            return "The protocol is invalid.";
        case VI_ERROR_INV_SIZE:
            return "The requested size is invalid.";
        case VI_ERROR_SESN_NLOCKED:
            return "The session does not own a lock.";
        case VI_ERROR_INTF_NUM_NCONFIG:
            return "The interface number has no platform resource mapping.";
        case VI_ERROR_CONN_LOST:
            return "The connection to the resource was lost.";
        case VI_ERROR_NPERMISSION:
            return "Permission to access the resource was denied.";
        case VI_ERROR_USER_BUF: return "The caller did not provide a valid output buffer.";
        default:
            return NULL;
    }
}

ViStatus viStatusDesc(ViObject handle,ViStatus code,ViChar out[]) {
    if (!out) return VI_ERROR_USER_BUF;
    if (handle) {
        CvObject *o;
        if (cv_acquire(handle,0,&o)<0) {
            cv_copy(out,VI_FIND_BUFLEN,description(VI_ERROR_INV_OBJECT));
            return VI_ERROR_INV_OBJECT;
        }
        cv_release(o);
    }
    const char *d=description(code);
    if (d) { cv_copy(out,VI_FIND_BUFLEN,d); return VI_SUCCESS; }
    snprintf(out,VI_FIND_BUFLEN,"Unknown VISA status 0x%08" PRIX32 ".",(uint32_t)code);
    return VI_WARN_UNKNOWN_STATUS;
}
