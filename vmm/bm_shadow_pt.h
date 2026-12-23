#pragma once
#include "bm_pci_msi.h"
#include "bm_pci_pt.h"
#include "bm_ram_map.h"
#include "chimeravm_el1.h"
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
typedef struct Shadow {
    uint8_t *ram, *arena;
    uint64_t top, pa, dma;
    int fd;
    unsigned slot, barlen[2], cfg[64], mask[6];
    volatile uint32_t *bar[2];
    struct chimera_irq_ctl irq;
    pthread_mutex_t lock;
    pthread_t thread;
    atomic_bool active, pending;
    void (*sync)(void), (*reset)(void), (*notify)(void);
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
static inline void *guest(Shadow *s, uint64_t g, uint64_t len) {
    return g && bm_span(g, len, s->top) ? s->ram + g : NULL;
}
static inline void shadow_signal(Shadow *s, unsigned i) {
    if (!bm_msi_signal_vec(s->slot, i)) {
        s->pending = true;
        if (s->notify)
            s->notify();
    }
}
static inline void barrier_dma(void) { __asm__ volatile("dsb sy" ::: "memory"); }
