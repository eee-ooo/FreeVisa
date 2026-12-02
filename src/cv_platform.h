#ifndef CV_PLATFORM_H
#define CV_PLATFORM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdatomic.h>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
typedef SRWLOCK CvMutex;
typedef CONDITION_VARIABLE CvCondition;
typedef SOCKET CvSocket;
#define CV_MUTEX_INITIAL SRWLOCK_INIT
#define CV_COND_INITIAL CONDITION_VARIABLE_INIT
#define CV_INVALID_SOCKET INVALID_SOCKET
#else
#include <pthread.h>
typedef pthread_mutex_t CvMutex;
typedef pthread_cond_t CvCondition;
typedef int CvSocket;
#define CV_MUTEX_INITIAL PTHREAD_MUTEX_INITIALIZER
#define CV_COND_INITIAL PTHREAD_COND_INITIALIZER
#define CV_INVALID_SOCKET (-1)
#endif

void cv_mutex_init(CvMutex *mutex);
void cv_mutex_destroy(CvMutex *mutex);
void cv_mutex_lock(CvMutex *mutex);
void cv_mutex_unlock(CvMutex *mutex);
bool cv_mutex_try(CvMutex *mutex);
void cv_cond_wake(CvCondition *condition);
void cv_cond_wait(CvCondition *condition, CvMutex *mutex);
uint64_t cv_now(void);
uint64_t cv_deadline(uint32_t milliseconds);
uint32_t cv_remaining(uint64_t deadline);
void cv_sleep(uint32_t milliseconds);
bool cv_iequal(const char *left, const char *right);
bool cv_iprefix(const char *s, const char *prefix);
bool cv_copy(char *dst, size_t capacity, const char *src);
char *cv_strdup(const char *text);
#endif
