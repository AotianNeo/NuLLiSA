#pragma once
#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdbool.h>
#include <stdint.h>
#endif

// Shared by the standalone monitor and the userspace device. The whole
// slot belongs to one vCPU, across the EL1/hostcall boundary. Only the
// unpaired hardware index and the config enable word are cross-CPU.
#define BM_SELECTOR_OFF 0x83c00ULL
#define BM_SELECTOR_PORT 0xd000U
#define BM_SELECTOR_MAGIC 0x53474958U
#define BM_SELECTOR_CPUS 16U
// The PCI IRQ handler owns the physical W1C. This is the guest latch,
// including software VSYNC and published DMA completions. The monitor
// never spins on a preemptible userspace producer.
typedef struct {
    uint32_t gate, latch, sample, reassert, mask, forwarding;
    uint32_t guest_id, caps, caps2, gb_kb, fifo_size, fifo_regs;
    uint64_t active;
    uint32_t cb_mode, fifo_command, sync_pending, writes_in_flight;
    uint32_t cmd_hi;
} BmSvgaState;

typedef struct {
    uint32_t enabled, global;
    BmSvgaState state;
    struct { uint32_t index, pending; uint64_t fast_writes, reads, acks, busy, bar_reads; } slot[BM_SELECTOR_CPUS];
} BmSvgaSelector;
_Static_assert(BM_SELECTOR_OFF + sizeof(BmSvgaSelector) <= 0x84000ULL, "selector overlaps fast tables");

#ifndef __KERNEL__
static inline void bm_selector_set(BmSvgaSelector *s, unsigned cpu, uint32_t index) {
    s->slot[cpu].index = index;
    s->slot[cpu].pending = 1;
    __atomic_store_n(&s->global, index, __ATOMIC_RELEASE);
}

static inline uint32_t bm_selector_get(BmSvgaSelector *s, unsigned cpu, bool consume) {
    if (!s->slot[cpu].pending)
        return __atomic_load_n(&s->global, __ATOMIC_ACQUIRE);
    if (consume) s->slot[cpu].pending = 0;
    return s->slot[cpu].index;
}

static inline bool bm_selector_fast(BmSvgaSelector *s, unsigned cpu, uint32_t index) {
    if (cpu >= BM_SELECTOR_CPUS || __atomic_load_n(&s->enabled, __ATOMIC_ACQUIRE) != BM_SELECTOR_MAGIC)
        return false;
    bm_selector_set(s, cpu, index);
    __atomic_fetch_add(&s->slot[cpu].fast_writes, 1, __ATOMIC_RELAXED);
    return true;
}

static inline bool bm_irq_try(BmSvgaState *dev) {
    return !__atomic_exchange_n(&dev->gate, 1U, __ATOMIC_ACQUIRE);
}
static inline void bm_irq_unlock(BmSvgaState *dev) {
    __atomic_store_n(&dev->gate, 0U, __ATOMIC_RELEASE);
}

// Only elide BUSY and SYNC for a fully published, idle CB queue.
// Active DMA, legacy FIFO work or a mode change needs the VMM tracker.
static inline bool bm_cb_idle(BmSvgaState *dev) {
    return !__atomic_load_n(&dev->writes_in_flight, __ATOMIC_ACQUIRE) &&
           __atomic_load_n(&dev->cb_mode, __ATOMIC_ACQUIRE) &&
           (__atomic_load_n(&dev->mask, __ATOMIC_ACQUIRE) & 0x100U) &&
           !__atomic_load_n(&dev->fifo_command, __ATOMIC_ACQUIRE) &&
           !__atomic_load_n(&dev->sync_pending, __ATOMIC_ACQUIRE) &&
           !__atomic_load_n(&dev->active, __ATOMIC_ACQUIRE);
}

// Default SVGA2 ports, 32-bit scalar operations only. A failed lookup
// must leave the pending INDEX intact for the device fallback.
static inline bool bm_selector_io(BmSvgaSelector *s, unsigned cpu, unsigned off,
                                  bool write, uint32_t *v) {
    if (cpu >= BM_SELECTOR_CPUS ||
        __atomic_load_n(&s->enabled, __ATOMIC_ACQUIRE) != BM_SELECTOR_MAGIC)
        return false;
    if (off == 0) {
        if (write) return bm_selector_fast(s, cpu, *v);
        *v = bm_selector_get(s, cpu, false);
        return true;
    }
    if (off != 1 && off != 8) return false;
    BmSvgaState *d = &s->state;
    uint32_t idx = off == 8 ? 82 : bm_selector_get(s, cpu, false);
    if (idx == 49) {
        // CMD_HI is a virtual latch. Only CMD_LO submits work and
        // translates the guest command buffer address for hardware.
        if (write) __atomic_store_n(&d->cmd_hi, *v, __ATOMIC_RELEASE);
        else *v = __atomic_load_n(&d->cmd_hi, __ATOMIC_ACQUIRE);
    } else if (idx == 82) {
        if (!__atomic_load_n(&d->forwarding, __ATOMIC_ACQUIRE) ||
            !bm_irq_try(d)) return false;
        if (write) {
            // A repeated cause needs a fresh APIC notification from VMM.
            if (d->reassert & *v) {
                bm_irq_unlock(d);
                return false;
            }
            d->sample &= ~*v;
            __atomic_fetch_and(&d->latch, ~*v, __ATOMIC_ACQ_REL);
        } else {
            // Return an already published cause even when another DMA
            // header remains active. An empty sample with outstanding
            // work must still let the VMM collect hardware completions.
            uint32_t causes = __atomic_load_n(&d->latch, __ATOMIC_ACQUIRE);
            if (!causes && __atomic_load_n(&d->active, __ATOMIC_ACQUIRE)) {
                bm_irq_unlock(d);
                return false;
            }
            *v = causes;
            d->sample = causes;
            d->reassert = 0;
        }
        bm_irq_unlock(d);
        if (write) s->slot[cpu].acks++;
    } else if ((!write && idx == 22) || (write && idx == 21)) {
        if (!bm_cb_idle(d)) return false;
        if (!write) { *v = 0; s->slot[cpu].busy++; }
    } else {
        if (write) return false;
        switch (idx) {
        case 0: *v = __atomic_load_n(&d->guest_id, __ATOMIC_ACQUIRE); break;
        case 17: *v = d->caps; break;
        case 19: *v = d->fifo_size; break;
        case 30: *v = d->fifo_regs; break;
        case 33: *v = __atomic_load_n(&d->mask, __ATOMIC_ACQUIRE); break;
        case 59: *v = d->caps2; break;
        case 76: *v = d->gb_kb; break;
        default: return false;
        }
    }
    if (off == 1) s->slot[cpu].pending = 0;
    if (write) __atomic_fetch_add(&s->slot[cpu].fast_writes, 1, __ATOMIC_RELAXED);
    else s->slot[cpu].reads++;
    return true;
}
#endif
