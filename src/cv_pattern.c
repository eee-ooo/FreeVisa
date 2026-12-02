#include "cv_pattern.h"
#include <ctype.h>
#include <string.h>

/* Fragments use explicit end states, so concatenation and repetition only
   rewire epsilon edges. The active-state set bounds work for nested repeats. */
typedef struct { int begin,end; } Fragment;
typedef struct { CvPattern *p; const unsigned char *at; bool failed; } Parser;
static int state(Parser *s,int kind) {
    if (s->p->count >= CV_PATTERN_STATES) { s->failed=true; return 0; }
    int index=s->p->count++;
    s->p->states[index]=(CvState){.next=-1,.branch=-1,.kind=kind};
    return index;
}
static Fragment alternate(Parser *,unsigned);
static void include(CvState *n,unsigned ch) {
    ch=(unsigned)toupper((unsigned char)ch);
    n->bits[ch/8] |= (unsigned char)(1u<<(ch%8));
}
static int literal(Parser *s) {
    if (*s->at=='\\') ++s->at;
    if (!*s->at) { s->failed=true; return 0; }
    return toupper(*s->at++);
}
static Fragment atom(Parser *s,unsigned depth) {
    if (*s->at=='(') {
        ++s->at;
        Fragment f=alternate(s,depth+1);
        if (*s->at!=')') s->failed=true;
        else ++s->at;
        return f;
    }
    Fragment f={state(s,CV_BYTE),state(s,CV_SPLIT)};
    CvState *n=&s->p->states[f.begin];
    n->next=f.end;
    if (*s->at=='?') { ++s->at; memset(n->bits,255,sizeof n->bits); }
    else if (*s->at=='[') {
        ++s->at;
        bool inverse=*s->at=='^';
        if (inverse) ++s->at;
        if (!*s->at || *s->at==']') s->failed=true;
        while (*s->at && *s->at!=']' && !s->failed) {
            int a=literal(s), b=a;
            if (*s->at=='-' && s->at[1] && s->at[1]!=']') { ++s->at; b=literal(s); }
            if (b<a) s->failed=true;
            for (int c=a;c<=b;++c) include(n,(unsigned)c);
        }
        if (*s->at!=']') s->failed=true;
        else ++s->at;
        if (inverse) for (size_t i=0;i<sizeof n->bits;++i) n->bits[i]=(unsigned char)~n->bits[i];
    } else if (!*s->at || strchr("*+|){}",*s->at)) s->failed=true;
    else include(n,(unsigned)literal(s));
    return f;
}
static Fragment sequence(Parser *s,unsigned depth) {
    Fragment all={-1,-1};
    while (*s->at && *s->at!='|' && *s->at!=')' && !s->failed) {
        Fragment f=atom(s,depth);
        if (*s->at=='*' || *s->at=='+') {
            bool star=*s->at++=='*';
            int end=state(s,CV_SPLIT);
            s->p->states[f.end].next=f.begin;
            s->p->states[f.end].branch=end;
            if (star) f.begin=f.end;
            f.end=end;
        }
        if (all.begin<0) all=f;
        else { s->p->states[all.end].next=f.begin; all.end=f.end; }
    }
    if (all.begin<0) { s->failed=true; return (Fragment){0,0}; }
    return all;
}
static Fragment alternate(Parser *s,unsigned depth) {
    if (depth>32) { s->failed=true; return (Fragment){0,0}; }
    Fragment f=sequence(s,depth);
    while (!s->failed && *s->at=='|') {
        ++s->at;
        Fragment right=sequence(s,depth);
        int start=state(s,CV_SPLIT), end=state(s,CV_SPLIT);
        s->p->states[start].next=f.begin;
        s->p->states[start].branch=right.begin;
        s->p->states[f.end].next=end;
        s->p->states[right.end].next=end;
        f=(Fragment){start,end};
    }
    return f;
}
bool cv_pattern_compile(CvPattern *p,const char *pattern) {
    if (!pattern || strlen(pattern)>=256) return false;
    p->count=0;
    Parser s={p,(const unsigned char *)pattern,false};
    Fragment f=alternate(&s,0);
    if (s.failed || *s.at) return false;
    p->entry=f.begin;
    p->states[f.end].kind=CV_ACCEPT;
    return true;
}
typedef struct { bool seen[CV_PATTERN_STATES]; int items[CV_PATTERN_STATES],count; } Active;
static void closure(const CvPattern *p,Active *a,int index) {
    if (index<0 || a->seen[index]) return;
    a->seen[index]=true;
    const CvState *n=&p->states[index];
    if (n->kind!=CV_SPLIT) { a->items[a->count++]=index; return; }
    closure(p,a,n->next);
    closure(p,a,n->branch);
}
bool cv_pattern_match(const CvPattern *p,const char *value,bool prefix_only) {
    Active sets[2]={0};
    unsigned cur=0;
    closure(p,&sets[cur],p->entry);
    for (const unsigned char *v=(const unsigned char *)value;*v;++v) {
        Active *a=&sets[cur],*b=&sets[cur^1];
        memset(b,0,sizeof *b);
        unsigned ch=(unsigned)toupper(*v);
        for (int i=0;i<a->count;++i) {
            const CvState *n=&p->states[a->items[i]];
            if (n->kind==CV_BYTE && (n->bits[ch/8] & (1u<<(ch%8)))) closure(p,b,n->next);
        }
        if (!b->count) return false;
        cur^=1;
    }
    Active *a=&sets[cur];
    if (prefix_only) return a->count!=0;
    for (int i=0;i<a->count;++i) if (p->states[a->items[i]].kind==CV_ACCEPT) return true;
    return false;
}
