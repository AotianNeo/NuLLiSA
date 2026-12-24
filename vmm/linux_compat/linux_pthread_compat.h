#pragma once
#include <pthread.h>
#include <time.h>
#include <stdint.h>
#include <sched.h>
#include <unistd.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../kmod/chimera_limits.h"

typedef struct {
    int host_cpus;
    int first_guest_host_cpu;
    int guest_vcpus;
} LinuxCpuTopology;

/* The environment is fixed at launch. Never re-count CPUs from a worker:
 * musl reports the inherited affinity, often just the BSP's single CPU. */
static inline int linux_reserve_cpu0_requested(void) {
    const char *value = getenv("CHIMERA_RESERVE_CPU0");
    return !value || strcmp(value, "0") != 0;
}

static inline LinuxCpuTopology linux_cpu_plan(int online, long requested) {
    int hosts = online > 0 ? online : 1;
    int first = hosts > 1 && linux_reserve_cpu0_requested();
    long guests = requested > 0 ? requested : hosts - first;
    if (guests > CHIMERA_MAX_VCPUS) guests = CHIMERA_MAX_VCPUS;
    return (LinuxCpuTopology){hosts, first, (int)guests};
}

/* Only at the scheduler boundary. APIC IDs and interrupt masks stay guest-relative. */
static inline int linux_vcpu_host_cpu(LinuxCpuTopology plan, int vcpu) {
    int first = plan.first_guest_host_cpu;
    return first + vcpu % (plan.host_cpus - first);
}

static inline int linux_pin_host_cpu(unsigned host_cpu) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(host_cpu, &set);
    return pthread_setaffinity_np(pthread_self(), sizeof set, &set);
}

static inline cpu_set_t linux_legacy_service_mask(void) {
    cpu_set_t set;
    CPU_ZERO(&set);
    for (int i = 1; i < 5; ++i) CPU_SET(i, &set);
    return set;
}

static inline int linux_background_affinity(void) {
    int rc;
    if (!linux_reserve_cpu0_requested()) {
        cpu_set_t set = linux_legacy_service_mask();
        rc = pthread_setaffinity_np(pthread_self(), sizeof set, &set);
        if (rc != EINVAL) return rc;
        /* No such worker CPU on a single-CPU host. */
    }
    rc = linux_pin_host_cpu(0);
    if (rc) fprintf(stderr, "[AFFINITY] background host_cpu=0 rc=%d\n", rc);
    return rc;
}

/* SVGA VSYNC reapplies the legacy service mask even on BSP-created S3
 * resumes. Translate only that exact self-request in the Linux shim. */
static inline int linux_service_setaffinity(pthread_t thread, size_t size, const cpu_set_t *set) {
    cpu_set_t legacy = linux_legacy_service_mask();
    if (size == sizeof legacy && CPU_EQUAL(set, &legacy) &&
        pthread_equal(thread, pthread_self()))
        return linux_background_affinity();
    return pthread_setaffinity_np(thread, size, set);
}
#define pthread_setaffinity_np(thread, size, set) linux_service_setaffinity(thread, size, set)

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
