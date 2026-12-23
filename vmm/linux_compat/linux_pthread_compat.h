#pragma once
#include <pthread.h>
#include <time.h>
#include <stdint.h>
#include <sched.h>
#include <unistd.h>
static inline void linux_background_affinity(void) {
    cpu_set_t set;
    CPU_ZERO(&set);
    // Share the device service CPUs. Leave the other APs to runners.
    for (int i = 1; i < 5; ++i) CPU_SET(i, &set);
    if (pthread_setaffinity_np(pthread_self(), sizeof set, &set)) {
        for (int i = 5; i < 8; ++i) CPU_SET(i, &set);
        pthread_setaffinity_np(pthread_self(), sizeof set, &set);
    }
}
static inline void linux_idle_worker(void) {
    linux_background_affinity();
    struct sched_param param = {0};
    if (sched_setscheduler(0, SCHED_IDLE, &param)) (void)nice(19);
}
#ifndef QOS_CLASS_UTILITY
#define QOS_CLASS_UTILITY        0x11
#define QOS_CLASS_USER_INITIATED 0x19
#endif
static inline int pthread_set_qos_class_self_np(int q, int r) { (void)q; (void)r; return 0; }
static inline int pthread_cond_timedwait_relative_np(pthread_cond_t *c, pthread_mutex_t *m, const struct timespec *rel) {
    struct timespec abs;
    clock_gettime(CLOCK_REALTIME, &abs);
    abs.tv_sec += rel->tv_sec;
    abs.tv_nsec += rel->tv_nsec;
    if (abs.tv_nsec >= 1000000000L) { abs.tv_sec++; abs.tv_nsec -= 1000000000L; }
    return pthread_cond_timedwait(c, m, &abs);
}
