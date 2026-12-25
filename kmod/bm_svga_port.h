#pragma once
#ifdef __KERNEL__
#include <linux/atomic.h>
#include <linux/types.h>
#define BM_LOAD_ACQ(p)     smp_load_acquire(p)
#define BM_STORE_REL(p, v) smp_store_release((p), (v))
#define BM_INC_RELAXED(p)  atomic64_inc((atomic64_t *)(p))
#else
#include <stdbool.h>
#include <stdint.h>
#define BM_LOAD_ACQ(p)     __atomic_load_n((p), __ATOMIC_ACQUIRE)
#define BM_STORE_REL(p, v) __atomic_store_n((p), (v), __ATOMIC_RELEASE)
#define BM_INC_RELAXED(p)  __atomic_fetch_add((p), 1, __ATOMIC_RELAXED)
#endif

// Shared by the standalone monitor, kernel and userspace. Each slot
// belongs to one vCPU across the EL1/hostcall boundary. The unpaired
// index, device state and port snapshots are shared across CPUs.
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
    uint32_t cmd_hi, prepend_hi; // use existing tail padding, preserve slot offsets
} BmSvgaState;

typedef struct {
    uint32_t enabled, global;
    BmSvgaState state;
    struct { uint32_t index, pending; uint64_t fast_writes, reads, acks, busy, bar_reads; } slot[BM_SELECTOR_CPUS];
    uint64_t uhci_snapshot, uhci_reads, mask_skips;
    uint32_t svga_port, pad_port;
} BmSvgaSelector;
_Static_assert(BM_SELECTOR_OFF + sizeof(BmSvgaSelector) <= 0x84000ULL, "selector overlaps fast tables");

// Keep the original monitor ABI. A VMM built with an older monitor
// can still use these helpers in the kernel hostcall fallback.
_Static_assert(__builtin_offsetof(BmSvgaSelector, slot) == 88, "monitor slot ABI");

// One release store publishes PCI decode, relocated BAR4 base, FRNUM and USBSTS together:
// [63:48] = 0x5548 tag, [47:32] = BAR4 I/O base (non-zero), [31:16] = FRNUM, [15:0] = USBSTS.
#define BM_UHCI_FAST_BASE 0xc040U
#define BM_UHCI_FAST_TAG16 0x5548ULL
static inline uint64_t bm_uhci_pack_snap(uint16_t base, uint16_t frnum, uint16_t usbsts) {
    return (BM_UHCI_FAST_TAG16 << 48) | ((uint64_t)base << 32) | ((uint64_t)frnum << 16) | usbsts;
}
static inline bool bm_uhci_fast_read(BmSvgaSelector *s, uint32_t port, uint64_t size,
                                     uint64_t *result) {
    uint64_t snap = BM_LOAD_ACQ(&s->uhci_snapshot);
    if ((snap >> 48) != BM_UHCI_FAST_TAG16) return false;
    uint32_t base = (uint32_t)((snap >> 32) & 0xffffU);
    if (!base) return false;
    uint32_t off = port - base;
    if ((off != 2 && off != 6) || (size != 1 && size != 2)) return false;
    *result = (snap >> (off == 2 ? 0 : 16)) & (size == 1 ? 255U : 65535U);
    BM_INC_RELAXED(&s->uhci_reads);
    return true;
}

// Called only after validating port, width, cpu and selector enable.
// A changed mask must reach the VMM for wakeups and physical masking.
// LOW doorbells always fall through with the pending index intact.
static inline bool bm_svga_shadow_write(BmSvgaSelector *s, unsigned cpu,
                                        uint32_t idx, uint32_t value) {
    BmSvgaState *d = &s->state;
    switch (idx) {
    case 33:
        if (BM_LOAD_ACQ(&d->writes_in_flight) ||
            BM_LOAD_ACQ(&d->mask) != value) return false;
        BM_INC_RELAXED(&s->mask_skips);
        break;
    case 49: BM_STORE_REL(&d->cmd_hi, value); break;
    case 54: BM_STORE_REL(&d->prepend_hi, value); break;
    case 22: case 76: break; // read-only, also ignored by the device
    default: return false;
    }
    s->slot[cpu].pending = 0;
    BM_INC_RELAXED(&s->slot[cpu].fast_writes);
    return true;
}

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
    if (write && bm_svga_shadow_write(s, cpu, idx, *v)) return true;
    if (idx == 49 || idx == 54) {
        *v = __atomic_load_n(idx == 49 ? &d->cmd_hi : &d->prepend_hi, __ATOMIC_ACQUIRE);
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
