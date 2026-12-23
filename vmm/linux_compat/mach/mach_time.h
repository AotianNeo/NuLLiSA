#pragma once
#include <stdint.h>
#include <time.h>
typedef struct { uint32_t numer; uint32_t denom; } mach_timebase_info_data_t;
typedef int kern_return_t;
#define KERN_SUCCESS 0
static inline kern_return_t mach_timebase_info(mach_timebase_info_data_t *info) {
    info->numer = 1; info->denom = 1; return KERN_SUCCESS;
}
static inline uint64_t mach_absolute_time(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}
