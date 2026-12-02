#ifndef CV_CORE_H
#define CV_CORE_H
#include "cv_resource.h"

typedef enum { CV_OBJ_RM=1, CV_OBJ_SESSION, CV_OBJ_FIND } CvObjectType;

typedef struct CvObject {
    CvObjectType type;
    ViObject handle, parent;
    struct CvObject *owner; /* Held until the child's transport has been released. */
    struct CvObject *closing_next; /* Private to the thread that detached this handle. */
    atomic_bool closed;
    unsigned references; /* Protected by the handle table. */
    CvMutex mutex;
    ViAttrState user_data;
    ViUInt32 max_queue;
    void (*dispose)(struct CvObject *);
} CvObject;

void cv_object_init(CvObject *object, CvObjectType type, void (*dispose)(CvObject *));
ViStatus cv_publish(CvObject *object, CvObject *parent, ViObject *handle);
ViStatus cv_acquire(ViObject handle, CvObjectType type, CvObject **out);
void cv_release(CvObject *object);
void cv_abandon(CvObject *object);
ViStatus cv_close(ViObject handle);

typedef enum { CV_ALIAS, CV_SERIAL_PATH, CV_TCP_PORT, CV_RAW_CONFIG, CV_CONTROLLER } CvSettingKind;
typedef struct CvSetting {
    struct CvSetting *next;
    CvSettingKind kind;
    char *key;
    char *value;
    union {
        ViUInt16 port;
        wrvisa_usb_raw_config_v1 raw;
        wrvisa_prologix_controller_config_v1 gpib;
    } detail;
} CvSetting;

typedef struct { CvObject base; CvSetting *settings; } CvManager;
typedef struct { CvObject base; CvNames names; size_t next; } CvFind;

typedef struct {
    char *serial_path, *endpoint;
    ViUInt16 service_port;
    bool has_raw, has_controller;
    wrvisa_usb_raw_config_v1 raw;
    wrvisa_prologix_controller_config_v1 controller;
} CvOpenConfig;

typedef struct CvSession CvSession;
typedef struct {
    CvSession *session;
    uint64_t deadline;
    unsigned epoch;
    ViByte termchar;
    bool term_enabled, send_end, some, cleanup;
    ViUInt16 serial_end_in, serial_end_out;
} CvOperation;

typedef struct {
    void (*destroy)(CvSession *);
    ViStatus (*read)(CvSession *,CvOperation *,ViByte *,ViUInt32,ViUInt32 *);
    ViStatus (*write)(CvSession *,CvOperation *,const ViByte *,ViUInt32,ViUInt32 *);
    ViStatus (*clear)(CvSession *,CvOperation *);
    ViStatus (*flush)(CvSession *,CvOperation *,ViUInt16);
    ViStatus (*stb)(CvSession *,CvOperation *,ViUInt16 *);
    ViStatus (*trigger)(CvSession *,CvOperation *);
    ViStatus (*available)(CvSession *,ViUInt32 *);
    ViStatus (*get)(CvSession *,ViAttr,void *);
    ViStatus (*set)(CvSession *,ViAttr,ViAttrState);
    ViStatus (*remote_lock)(CvSession *,CvOperation *,ViAccessMode,const char *);
    ViStatus (*remote_unlock)(CvSession *,CvOperation *);
    ViStatus (*control)(CvSession *,CvOperation *,const wrvisa_usb_control_request_v1 *,
                        ViBuf,ViUInt32,ViUInt32 *);
    ViStatus (*peer)(CvSession *,ViBoolean *,char *,ViUInt16 *);
    void (*cancel)(CvSession *); /* Only backends with a protocol-level abort. */
} CvBackend;

typedef struct {
    unsigned char *bytes;
    size_t offset, used, allocated;
} CvQueue;

struct CvSession {
    CvObject base;
    CvResource resource;
    char identity[1024];
    const CvBackend *backend;
    void *transport;
    CvObject *opening_rm;
    atomic_uint epoch;
    CvMutex read_gate, write_gate, control_gate;
    ViUInt32 timeout, read_buffer, write_buffer;
    ViByte termchar;
    ViBoolean term_enabled, send_end;
    ViUInt16 serial_end_in, serial_end_out;
    CvQueue pending;
    /* Resource locking owns this opaque state. */
    void *lock;
};

CvSession *cv_create_session(const CvResource *resource, CvManager *manager);
CvOperation cv_operation(CvSession *s, ViUInt32 timeout, bool override_timeout);
ViStatus cv_interrupted(const CvOperation *op);
ViStatus cv_gate(CvMutex *mutex, const CvOperation *op);
ViStatus cv_queue_append(CvQueue *q, const void *data, size_t count);
size_t cv_queue_read(CvQueue *q, void *destination, size_t maximum);
void cv_queue_clear(CvQueue *q);

bool cv_resolve(CvManager *manager,const char *name,CvResource *resource,char *alias);
ViStatus cv_open_config(CvManager *manager,const CvResource *resource,CvOpenConfig *out);
void cv_config_free(CvOpenConfig *config);
ViStatus cv_serial_path(ViUInt16 board,char **path);
ViStatus cv_serial_names(CvNames *names);
ViStatus cv_usb_names(CvNames *names);
ViUInt16 cv_usb_default_iface(const CvResource *resource);
ViStatus cv_find_resources(CvManager *manager,const char *expression,CvNames *matches);
ViStatus cv_stream_open(CvSession *s,const CvOpenConfig *cfg,CvOperation *op,bool listener);
ViStatus cv_hislip_open(CvSession *s,const CvOpenConfig *cfg,CvOperation *op);
ViStatus cv_vxi_open(CvSession *s,const CvOpenConfig *cfg,CvOperation *op);
ViStatus cv_usb_open(CvSession *s,const CvOpenConfig *cfg,CvOperation *op);
ViStatus cv_gpib_open(CvSession *s,const CvOpenConfig *cfg,CvOperation *op);
ViStatus cv_mock_open(CvSession *s);

ViStatus cv_lock_take(CvSession *s,ViAccessMode mode,ViUInt32 timeout,const char *key,char *result);
ViStatus cv_lock_drop(CvSession *s);
ViStatus cv_lock_access(CvSession *s);
ViStatus cv_session_available(CvSession *s,ViPUInt32 count);
ViStatus cv_lock_state(const char *identity,ViAccessMode *mode);
void cv_lock_close(CvSession *s);
#endif
