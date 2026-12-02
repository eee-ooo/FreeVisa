#include "cv_platform.h"
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#ifndef _WIN32
#include <errno.h>
#include <time.h>
#endif

#ifdef _WIN32
void cv_mutex_init(CvMutex *m) { InitializeSRWLock(m); }
void cv_mutex_destroy(CvMutex *m) { (void)m; }
void cv_mutex_lock(CvMutex *m) { AcquireSRWLockExclusive(m); }
void cv_mutex_unlock(CvMutex *m) { ReleaseSRWLockExclusive(m); }
bool cv_mutex_try(CvMutex *m) { return TryAcquireSRWLockExclusive(m) != 0; }
void cv_cond_wake(CvCondition *c) { WakeAllConditionVariable(c); }
void cv_cond_wait(CvCondition *c, CvMutex *m) { SleepConditionVariableSRW(c, m, INFINITE, 0); }
uint64_t cv_now(void) {
    LARGE_INTEGER count, frequency;
    QueryPerformanceCounter(&count);
    QueryPerformanceFrequency(&frequency);
    uint64_t ticks = (uint64_t)count.QuadPart, hz = (uint64_t)frequency.QuadPart;
    return ticks / hz * 1000 + ticks % hz * 1000 / hz;
}
void cv_sleep(uint32_t ms) { Sleep(ms); }
#else
void cv_mutex_init(CvMutex *m) { pthread_mutex_init(m, NULL); }
void cv_mutex_destroy(CvMutex *m) { pthread_mutex_destroy(m); }
void cv_mutex_lock(CvMutex *m) { pthread_mutex_lock(m); }
void cv_mutex_unlock(CvMutex *m) { pthread_mutex_unlock(m); }
bool cv_mutex_try(CvMutex *m) { return pthread_mutex_trylock(m) == 0; }
void cv_cond_wake(CvCondition *c) { pthread_cond_broadcast(c); }
void cv_cond_wait(CvCondition *c, CvMutex *m) { pthread_cond_wait(c, m); }
uint64_t cv_now(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000 + (uint64_t)t.tv_nsec / 1000000;
}
void cv_sleep(uint32_t ms) {
    struct timespec t = {(time_t)(ms / 1000), (long)(ms % 1000) * 1000000};
    while (nanosleep(&t, &t) < 0 && errno == EINTR) {}
}
#endif

uint64_t cv_deadline(uint32_t ms) {
    /* cv_now rounds the start down. A positive timeout must not expire early. */
    return ms == UINT32_MAX ? UINT64_MAX : cv_now() + ms + (ms != 0);
}

uint32_t cv_remaining(uint64_t deadline) {
    if (deadline == UINT64_MAX) return UINT32_MAX;
    uint64_t now = cv_now();
    if (now >= deadline) return 0;
    uint64_t diff = deadline - now;
    return diff > UINT32_MAX ? UINT32_MAX : (uint32_t)diff;
}

bool cv_iprefix(const char *s, const char *prefix) {
    for (; *prefix; ++s, ++prefix) {
        if (tolower((unsigned char)*s) != tolower((unsigned char)*prefix)) return false;
    }
    return true;
}

bool cv_iequal(const char *a, const char *b) {
    return strlen(a) == strlen(b) && cv_iprefix(a, b);
}

bool cv_copy(char *dst, size_t capacity, const char *src) {
    size_t length = strlen(src);
    if (length >= capacity) return false;
    memcpy(dst, src, length + 1);
    return true;
}

char *cv_strdup(const char *text) {
    size_t n = strlen(text) + 1;
    char *p = malloc(n);
    if (p) memcpy(p, text, n);
    return p;
}
