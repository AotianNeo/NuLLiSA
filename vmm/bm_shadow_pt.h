#pragma once
#ifndef BM_SVGA3_QEMU_EL1
#include "bm_pci_msi.h"
#include "bm_pci_pt.h"
#else
typedef int (*MsiPost)(uint32_t vector, uint64_t route);
extern void bm_pin_worker(unsigned core);
#endif
#include "bm_ram_map.h"
#include "chimeravm_el1.h"
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
typedef struct Shadow {
    uint8_t *ram, *arena;
    uint64_t top, pa, dma;
    uint64_t ram_bytes_cfg, ram_below_4g, ram_top_cfg;
    bool ram_packed;
    int fd;
    unsigned slot, barlen[2], cfg[64], mask[6];
    volatile uint32_t *bar[2];
    struct chimera_irq_ctl irq;
    pthread_mutex_t lock;
    pthread_t thread;
    atomic_bool active, pending;
    void (*sync)(void), (*reset)(void), (*notify)(void);
    void (*signal_vec)(void *opaque, unsigned vec);
    void *signal_opaque;
    uint32_t (*access)(unsigned, bool, uint32_t);
    unsigned long long submitted, completed, errors;
} Shadow;
typedef struct {
    int fd;
    uint8_t *ram, *priv;
    uint64_t top, pa, upper, bytes;
    MsiPost post;
    void (*notify)(void);
} ShadowArgs;
extern Shadow bm_nvme, bm_vmxnet3, bm_xhci;
bool shadow_start(Shadow *, ShadowArgs, unsigned, bool (*)(const struct chimera_pci_dev *));
void shadow_stop(Shadow *);
void shadow_dump(Shadow *);
bool shadow_mmio(Shadow *, uint64_t, unsigned, bool, uint64_t *);
uint32_t shadow_cfg(Shadow *, unsigned, unsigned, bool, uint32_t);
static inline void shadow_set_ram_layout(Shadow *s, uint64_t ram_bytes, uint64_t below_4g, bool packed_va) {
    s->ram_bytes_cfg = ram_bytes;
    s->ram_below_4g = below_4g;
    s->ram_packed = packed_va;
    s->ram_top_cfg = (packed_va && below_4g && ram_bytes > below_4g)
        ? (BM_HIGH_RAM_BASE + (ram_bytes - below_4g))
        : ram_bytes;
}
static inline uint64_t shadow_low_limit(const Shadow *s) {
    if (!s->ram_packed) return bm_low(s->top);
    return (s->ram_below_4g && s->ram_bytes_cfg > s->ram_below_4g) ? s->ram_below_4g : s->ram_bytes_cfg;
}
static inline uint64_t shadow_high_size(const Shadow *s) {
    if (!s->ram_packed) return bm_high(s->top);
    return (s->ram_top_cfg > BM_HIGH_RAM_BASE) ? (s->ram_top_cfg - BM_HIGH_RAM_BASE) : 0ULL;
}
static inline bool shadow_span(const Shadow *s, uint64_t g, uint64_t len) {
    if (!g || !len) return false;
    if (!s->ram_packed) return bm_span(g, len, s->top) != 0;
    return bm_gpa_range_contiguous_len(g, len, shadow_low_limit(s), shadow_high_size(s)) == len;
}
static inline void *guest(Shadow *s, uint64_t g, uint64_t len) {
    if (!shadow_span(s, g, len)) return NULL;
    if (!s->ram_packed) return s->ram + g;
    uint64_t off = bm_gpa_to_ram_off(g, shadow_low_limit(s), shadow_high_size(s));
    return off == ~0ULL ? NULL : (s->ram + off);
}
static inline uint64_t shadow_dma(const Shadow *s, uint64_t g) {
    if (!s->ram_packed) return bm_dma(g, s->pa, s->top);
    return bm_gpa_to_hpa(g, s->pa, shadow_low_limit(s), shadow_high_size(s));
}
static inline void shadow_signal(Shadow *s, unsigned i) {
    if (s->signal_vec) {
        s->pending = true;
        s->signal_vec(s->signal_opaque, i);
        return;
    }
#ifndef BM_SVGA3_QEMU_EL1
    if (!bm_msi_signal_vec(s->slot, i)) {
        s->pending = true;
        if (s->notify)
            s->notify();
    }
#else
    s->pending = true;
    if (s->notify)
        s->notify();
#endif
}
static inline void barrier_dma(void) { __asm__ volatile("dsb sy" ::: "memory"); }
