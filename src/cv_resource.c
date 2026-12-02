#include "cv_resource.h"
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool name_format(CvResource *r, const char *format, ...) {
    va_list args;
    va_start(args, format);
    int n = vsnprintf(r->name, sizeof r->name, format, args);
    va_end(args);
    return n > 0 && (size_t)n < sizeof r->name;
}

static bool number(const char *s, unsigned base, unsigned limit, ViUInt16 *out) {
    if (!*s) return false;
    unsigned value = 0;
    for (; *s; ++s) {
        unsigned char c = (unsigned char)*s;
        unsigned digit;
        if (isdigit(c)) digit = c - '0';
        else if (isxdigit(c)) digit = (unsigned)tolower(c) - 'a' + 10;
        else return false;
        if (digit >= base || digit > limit || value > (limit - digit) / base) return false;
        value = value * base + digit;
    }
    *out = (ViUInt16)value;
    return true;
}

static bool prefix(const char *s, const char *type, ViUInt16 *board) {
    if (!cv_iprefix(s, type)) return false;
    s += strlen(type);
    return !*s || number(s, 10, UINT16_MAX, board);
}

static size_t split(char *s, char *parts[6]) {
    size_t count = 1;
    bool bracket = false;
    parts[0] = s;
    for (; *s; ++s) {
        if (*s == '[') {
            if (bracket) return 0;
            bracket = true;
        } else if (*s == ']') {
            if (!bracket) return 0;
            bracket = false;
        } else if (!bracket && s[0] == ':' && s[1] == ':') {
            if (s == parts[count - 1] || count == 6) return 0;
            *s++ = 0;
            parts[count++] = s + 1;
        }
    }
    return bracket || !*parts[count - 1] ? 0 : count;
}

const char *cv_resource_class(CvKind kind) {
    switch (kind) {
    case CV_TCP: return "SOCKET";
    case CV_GPIB_INTF: return "INTFC";
    case CV_USBRAW: return "RAW";
    default: return "INSTR";
    }
}

static bool tcp_name(char **parts, size_t n, CvResource *r) {
    if (n < 2 || n > 4) return false;
    r->type = VI_INTF_TCPIP;
    char *authority = parts[1], *host = authority;
    char *at = strchr(authority, '@');
    if (at) {
        if (at != authority && !isalpha((unsigned char)*authority)) return false;
        for (char *p = authority; p < at; ++p)
            if (!isalnum((unsigned char)*p) && *p != '-') return false;
        r->secure = true;
        host = at + 1;
    }
    if (!*host || strchr(host, '@')) return false;
    size_t hlen = strlen(host);
    if (*host == '[' && hlen > 2 && host[hlen-1] == ']') {
        memcpy(r->host, host+1, hlen-2);
        r->host[hlen-2] = 0;
    } else {
        for (char *p = host; *p; ++p) {
            if (*p == ':' || *p == '[' || *p == ']') return false;
            *p = (char)tolower((unsigned char)*p);
        }
        cv_copy(r->host, sizeof r->host, host);
    }
    if (n == 4 && cv_iequal(parts[3], "SOCKET")) {
        r->kind = CV_TCP;
        return number(parts[2], 10, UINT16_MAX, &r->port) &&
               name_format(r, "TCPIP%u::%s::%u::SOCKET",r->board,authority,r->port);
    }
    if (n == 4 && !cv_iequal(parts[3], "INSTR")) return false;
    const char *device = r->secure ? "hislip0" : "inst0";
    if (n == 4 || (n == 3 && !cv_iequal(parts[2], "INSTR"))) device = parts[2];
    cv_copy(r->device, sizeof r->device, device);
    if (cv_iprefix(device,"hislip")) {
        char *comma = strchr(r->device, ',');
        if (comma) {
            *comma++ = 0;
            if (!number(comma,10,UINT16_MAX,&r->port) || !r->port) return false;
        }
        r->kind = CV_HISLIP;
        for (const char *s = r->device+6; *s; ++s) {
            if (!isalnum((unsigned char)*s)) {
                if (r->port) return false;
                r->kind = CV_OTHER_INSTR;
            }
        }
    } else if (cv_iprefix(device,"inst") || cv_iprefix(device,"vxi") || cv_iprefix(device,"gpib")) {
        r->kind = CV_VXI11;
    } else r->kind = CV_OTHER_INSTR;
    if (r->port) return name_format(r,"TCPIP%u::%s::%s,%u::INSTR",r->board,authority,r->device,r->port);
    return name_format(r,"TCPIP%u::%s::%s::INSTR",r->board,authority,r->device);
}

static bool usb_id(const char *text,ViUInt16 *id) {
    return cv_iprefix(text,"0x") ? number(text+2,16,UINT16_MAX,id) : number(text,10,UINT16_MAX,id);
}

static bool usb_name(char **p, size_t n, CvResource *r) {
    if (n < 4) return false;
    r->type = VI_INTF_USB;
    if (!usb_id(p[1],&r->vid) || !usb_id(p[2],&r->pid)) return false;
    cv_copy(r->serial, sizeof r->serial, p[3]);
    size_t i = 4;
    bool has_iface = i < n && number(p[i],10,UINT8_MAX,&r->iface);
    if (has_iface) ++i;
    if (i == n || (i+1 == n && cv_iequal(p[i],"INSTR"))) r->kind = CV_USBTMC;
    else if (i+1 == n && cv_iequal(p[i],"RAW")) r->kind = CV_USBRAW;
    else return false;
    r->implicit_iface = !has_iface && r->kind == CV_USBTMC;
    if (r->implicit_iface) return name_format(r,"USB%u::0x%04X::0x%04X::%s::INSTR",r->board,r->vid,r->pid,r->serial);
    return name_format(r,"USB%u::0x%04X::0x%04X::%s::%u::%s",r->board,r->vid,r->pid,
                       r->serial,r->iface,cv_resource_class(r->kind));
}

static bool gpib_name(char **p, size_t n, CvResource *r) {
    if (n < 2 || n > 4) return false;
    r->type = VI_INTF_GPIB;
    if (n == 2 && cv_iequal(p[1],"INTFC")) {
        r->kind = CV_GPIB_INTF;
        return name_format(r,"GPIB%u::INTFC",r->board);
    }
    r->kind = CV_GPIB;
    if (!number(p[1],10,30,&r->primary)) return false;
    size_t end = n;
    if (cv_iequal(p[n-1],"INSTR")) --end;
    if (end == 2) return name_format(r,"GPIB%u::%u::INSTR",r->board,r->primary);
    if (end != 3 || !number(p[2],10,30,&r->secondary)) return false;
    r->has_secondary = true;
    return name_format(r,"GPIB%u::%u::%u::INSTR",r->board,r->primary,r->secondary);
}

bool cv_parse(const char *text, CvResource *r) {
    char copy[VI_FIND_BUFLEN], *p[6];
    if (!text || !cv_copy(copy,sizeof copy,text)) return false;
    memset(r,0,sizeof *r);
    if (cv_iequal(text,WRVISA_MOCK_RESOURCE)) {
        r->kind = CV_MOCK;
        r->type = WRVISA_INTF_MOCK;
        return cv_copy(r->name,sizeof r->name,WRVISA_MOCK_RESOURCE);
    }
    size_t n = split(copy,p);
    if (!n) return false;
    if (prefix(p[0],"ASRL",&r->board)) {
        if (n > 2 || (n == 2 && !cv_iequal(p[1],"INSTR"))) return false;
        r->kind = CV_ASRL;
        r->type = VI_INTF_ASRL;
        return name_format(r,"ASRL%u::INSTR",r->board);
    }
    if (prefix(p[0],"TCPIP",&r->board)) return tcp_name(p,n,r);
    if (prefix(p[0],"USB",&r->board)) return usb_name(p,n,r);
    if (prefix(p[0],"GPIB",&r->board)) return gpib_name(p,n,r);
    return false;
}

bool cv_names_add(CvNames *list,const char *name) {
    if (list->capacity == list->count) {
        size_t size = list->capacity ? list->capacity*2 : 8;
        if (size < list->capacity || size > SIZE_MAX/sizeof(char *)) return false;
        char **items = realloc(list->items,size*sizeof *items);
        if (!items) return false;
        list->items = items;
        list->capacity = size;
    }
    char *entry = cv_strdup(name);
    if (!entry) return false;
    list->items[list->count++] = entry;
    return true;
}

static int name_cmp(const void *a,const void *b) {
    return strcmp(*(char *const *)a,*(char *const *)b);
}

void cv_names_sort_unique(CvNames *list) {
    if (list->count < 2) return;
    qsort(list->items,list->count,sizeof *list->items,name_cmp);
    size_t keep = 1;
    for (size_t i=1; i<list->count; ++i) {
        if (strcmp(list->items[keep-1],list->items[i])) list->items[keep++] = list->items[i];
        else free(list->items[i]);
    }
    list->count = keep;
}

void cv_names_free(CvNames *list) {
    for (size_t i=0; i<list->count; ++i) free(list->items[i]);
    free(list->items);
    memset(list,0,sizeof *list);
}
