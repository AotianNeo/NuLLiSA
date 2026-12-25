#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#ifdef __linux__
#include <sys/auxv.h>
#include <asm/hwcap.h>
#endif

static inline int sysctlbyname(const char *name, void *oldp, size_t *oldlenp, void *newp, size_t newlen) {
    (void)newp;
    (void)newlen;
#ifdef __linux__
    if (!name || !oldp || !oldlenp || *oldlenp < sizeof(uint32_t))
        return -1;
    uint32_t val = 0;
    if (strcmp(name, "hw.optional.arm.FEAT_DotProd") == 0) {
#ifdef HWCAP_ASIMDDP
        val = (getauxval(AT_HWCAP) & HWCAP_ASIMDDP) ? 1U : 0U;
#endif
    } else if (strcmp(name, "hw.optional.arm.FEAT_I8MM") == 0) {
#ifdef HWCAP2_I8MM
        val = (getauxval(AT_HWCAP2) & HWCAP2_I8MM) ? 1U : 0U;
#endif
    } else if (strcmp(name, "hw.optional.arm.FEAT_CSSC") == 0) {
#ifdef HWCAP2_CSSC
        val = (getauxval(AT_HWCAP2) & HWCAP2_CSSC) ? 1U : 0U;
#endif
    } else {
        return -1;
    }
    memcpy(oldp, &val, sizeof(val));
    *oldlenp = sizeof(val);
    return 0;
#else
    (void)name; (void)oldp; (void)oldlenp;
    return -1;
#endif
}
