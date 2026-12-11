// Included only by zenoh-pico's POSIX TCP and threading implementations.
#pragma once
#include <sys/socket.h>

// The upstream TCP opener has no source-address or send timeout option.
int qn_zenoh_connect(int fd, const struct sockaddr *remote, socklen_t size);
#define connect qn_zenoh_connect

#ifdef __ANDROID__
#include <errno.h>
#include <pthread.h>
// Bionic lacks pthread_cancel. Pico uses cooperative stop and join. Report
// unsupported if its optional cancellation hook is ever called.
static inline int pthread_cancel(pthread_t thread)
{
    (void)thread;
    return ENOTSUP;
}
#endif
