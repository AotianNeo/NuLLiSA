#pragma once
#include <stdint.h>

/* Return the exception vector or zero. Only low 32 bits of each GPR count. */
static inline unsigned xcr_fault(uint64_t cr4, unsigned cpl, uint32_t index,
                                 int write, uint32_t lo, uint32_t hi) {
    if (!(cr4 & (1u << 18))) return 6;
    if (index || (write && (cpl || hi || (lo != 1 && lo != 3 && lo != 7))))
        return 13;
    return 0;
}
static inline void xstate_cpuid(uint32_t sub, uint64_t xcr0, uint32_t out[4]) {
    out[0] = out[1] = out[2] = out[3] = 0;
    if (!sub) {
        out[0] = 7;
        out[1] = xcr0 & 4 ? 832 : 576;
        out[2] = 832;
    } else if (sub == 1) {
        out[0] = 1;
    } else if (sub == 2) {
        out[0] = 256;
        out[1] = 576;
    }
}
