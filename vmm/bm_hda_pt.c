#include "bm_hda_pt.h"
#ifndef BM_SVGA3_QEMU_EL1
#include "bm_pci_msi.h"
#include "bm_pci_pt.h"
#else
extern void bm_pin_worker(unsigned core);
static inline void bm_pci_pt_exclude_bdf(uint32_t dom, uint8_t bus, uint8_t dev, uint8_t fn) {
    (void)dom; (void)bus; (void)dev; (void)fn;
}
#endif
#include "../kmod/bm_ram_map.h"
// Coherent, identity DMA only. Keep host addresses private to the controller.
#include "chimeravm_el1.h"
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#define BM_DMA_DEVICE "HDA"
#include "bm_dma_trace.h"

#include <string.h>
#include <sys/mman.h>
#include <unistd.h>
#include <errno.h>
#ifdef CHIMERA_AVSYNC_PROBE
#include <math.h>
#include <time.h>
#endif

enum { BAR = 16384, MAX_SD = 30, STRIDE = 4096 };
typedef struct {
    uint64_t addr;
    uint32_t len, ioc;
} Entry;
typedef struct {
    bool coasting;
    uint32_t ctl, cbl, hw_cbl, lpib_off;
    uint16_t lvi, fmt, hw_lvi, hw_fmt;
} WarmStream;
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static struct {
    volatile uint8_t *io;
    uint8_t *ram, *arena;
    uint64_t size, pa, shadow, arena_bytes, base[3 + MAX_SD];
    uint64_t ram_bytes_cfg, ram_below_4g, ram_top_cfg;
    bool ram_packed;
    uint32_t pci_id;
    unsigned streams, sync, errors, events, output, warm_hits;
    int fd;
    struct chimera_irq_ctl irq;
    pthread_t thread;
    void (*notify)(void);
    atomic_bool active, pending;
    WarmStream warm[MAX_SD];
#ifdef CHIMERA_AVSYNC_PROBE
    pthread_t probe_thread;
    atomic_bool probe_active;
    unsigned fifos_logs;
    struct {
        Entry bdl[256];
        unsigned count;
        uint32_t cbl;
        uint32_t gen;
    } pbdl[MAX_SD];
#endif
} h;

static uint64_t rd(unsigned o, int n) {
    volatile uint8_t *p = h.io + o;
    if (n == 1)
        return *p;
    if (n == 2)
        return *(volatile uint16_t *)p;
    if (n == 4)
        return *(volatile uint32_t *)p;
    return *(volatile uint64_t *)p;
}
static void wr(unsigned o, int n, uint64_t v) {
    volatile uint8_t *p = h.io + o;
    if (n == 1)
        *p = v;
    else if (n == 2)
        *(volatile uint16_t *)p = v;
    else if (n == 4)
        *(volatile uint32_t *)p = v;
    else
        *(volatile uint64_t *)p = v;
}
static int irq_op(unsigned op) {
    struct chimera_irq_ctl c = h.irq;
    c.op = op;
    if (op == CHIMERA_IRQ_OP_UNMASK && h.irq.pad) return 0;
    int rc = ioctl(h.fd, CHIMERA_IOC_IRQ_CTL, &c);
    if (!rc && op == CHIMERA_IRQ_OP_ENABLE) h.irq.pad=c.pad;
    return rc;
}
static void rearm(void) {
    if (h.pending && !(rd(0x24, 4) & 0x80000000)) {
        h.pending = false;
        if (irq_op(CHIMERA_IRQ_OP_UNMASK))
            h.errors++;
    }
}
static void *wait_irq(void *arg) {
    fprintf(stderr,"[PT-IRQ] hda host_msi=%u\n",(unsigned)h.irq.pad);
    bm_pin_worker(3);
    (void)arg;
    struct chimera_irq_ctl c = h.irq;
    c.op = CHIMERA_IRQ_OP_WAIT;
    c.timeout_ms = 500;
    while (h.active) {
        unsigned last = c.count;
        if (ioctl(h.fd, CHIMERA_IOC_IRQ_CTL, &c)) {
            if (errno == EINTR)
                continue;
            perror("[HDA-PT] IRQ wait");
            break;
        }
        if (last == c.count)
            continue;
        pthread_mutex_lock(&mu);
        h.events = c.count;
        h.pending = true;
        rearm();
        bool kick = h.pending;
        pthread_mutex_unlock(&mu);
        if (kick && h.notify)
            h.notify();
    }
    return NULL;
}
bool bm_hda_pt_irq_pending(void) { return h.pending; }
uint32_t bm_hda_pt_pci_id(void) { return h.pci_id; }
bool bm_hda_pt_active(void) { return h.active; }
void bm_hda_pt_set_ram_layout(uint64_t ram_bytes, uint64_t below_4g, bool packed_va) {
    pthread_mutex_lock(&mu);
    h.ram_bytes_cfg = ram_bytes;
    h.ram_below_4g = below_4g;
    h.ram_packed = packed_va;
    h.ram_top_cfg = (below_4g && ram_bytes > below_4g)
        ? (BM_HIGH_RAM_BASE + (ram_bytes - below_4g))
        : ram_bytes;
    pthread_mutex_unlock(&mu);
}
static inline uint64_t hda_low_limit(void) {
    if (!h.ram_packed) return bm_low(h.size);
    return (h.ram_below_4g && h.ram_bytes_cfg > h.ram_below_4g) ? h.ram_below_4g : h.ram_bytes_cfg;
}
static inline uint64_t hda_high_size(void) {
    if (!h.ram_packed) return bm_high(h.size);
    return (h.ram_top_cfg > BM_HIGH_RAM_BASE) ? (h.ram_top_cfg - BM_HIGH_RAM_BASE) : 0ULL;
}
static bool span(uint64_t a, uint64_t len) {
    if (!h.ram_packed) return bm_span(a, len, h.size) != 0;
    return len != 0 && bm_gpa_range_contiguous_len(a, len, hda_low_limit(), hda_high_size()) == len;
}
static inline uint8_t *hda_va(uint64_t gpa) {
    if (!h.ram_packed) return h.ram + gpa;
    uint64_t off = bm_gpa_to_ram_off(gpa, hda_low_limit(), hda_high_size());
    return off == ~0ULL ? NULL : (h.ram + off);
}
static inline uint64_t hda_dma(uint64_t gpa) {
    if (!h.ram_packed) return device_dma(gpa, h.pa, h.size);
    return bm_gpa_to_hpa(gpa, h.pa, hda_low_limit(), hda_high_size());
}
static unsigned sd(unsigned i) { return 0x80 + 32 * i; }
static int pair(unsigned o) {
    switch (o & ~7U) {
    case 0x40:
        return 0;
    case 0x50:
        return 1;
    case 0x70:
        return 2;
    }
    return o >= 0x80 && o < sd(h.streams) && (o & 31) >= 24 ? (int)((o - 0x80) / 32 + 3) : -1;
}
static bool valid(unsigned o, int n) {
    return (n == 1 || n == 2 || n == 4 || n == 8) && !(o & (n - 1)) && o < BAR;
}
static bool address_ok(unsigned k) {
    static const unsigned bytes[] = {1024, 2048, 256};
    uint64_t a = h.base[k] & ~127ULL;
    return a && span(a, k < 3 ? bytes[k] : 16);
}
// Never edit a table while DMA can fetch it. Validate the private snapshot.
static void program(unsigned k, unsigned o);
static bool snapshot_shifted(unsigned i, unsigned cbl_exp, unsigned lvi_exp, unsigned slot_shift) {
    unsigned count = 1 + (lvi_exp & 255);
    uint64_t a = h.base[i + 3] & ~127ULL, total = 0;
    if (!a || !span(a, count * sizeof(Entry)))
        return false;
    Entry tmp[256];
    if (count > 256)
        return false;
    uint8_t *va = hda_va(a);
    if (!va)
        return false;
    memcpy(tmp, va, count * sizeof(Entry));
    for (unsigned j = 0; j < count; j++) {
        if (!span(tmp[j].addr, tmp[j].len))
            return false;
        total += tmp[j].len;
    }
    if (total != cbl_exp)
        return false;
    Entry *dst = (Entry *)(h.arena + i * STRIDE);
#ifdef CHIMERA_AVSYNC_PROBE
    uint64_t sil_off = (uint64_t)(MAX_SD - 1) * STRIDE;
    uint64_t sil_cap = (h.arena_bytes > sil_off) ? (h.arena_bytes - sil_off) : 0ULL;
    bool probe_mute = (i >= h.output && h.streams < MAX_SD && sil_cap > 0ULL);
#endif
    for (unsigned j = 0; j < count; j++) {
        unsigned dj = (j + slot_shift) % count;
        Entry e = tmp[j];
#ifdef CHIMERA_AVSYNC_PROBE
        if (probe_mute && e.len <= sil_cap)
            e.addr = h.shadow + sil_off;
        else
            e.addr = hda_dma(e.addr);
#else
        e.addr = hda_dma(e.addr);
#endif
        e.ioc &= 1;
        dst[dj] = e;
    }
#ifdef CHIMERA_AVSYNC_PROBE
    if (i < MAX_SD && count <= 256) {
        for (unsigned j = 0; j < count; j++)
            h.pbdl[i].bdl[(j + slot_shift) % count] = tmp[j];
        h.pbdl[i].count = count;
        h.pbdl[i].cbl = (uint32_t)total;
        __atomic_fetch_add(&h.pbdl[i].gen, 1U, __ATOMIC_RELEASE);
    }
#endif
    __asm__ volatile("dsb sy" ::: "memory");
    h.sync++;
    return true;
}
static bool snapshot(unsigned i) {
    unsigned s = sd(i);
    return snapshot_shifted(i, (unsigned)rd(s + 8, 4), (unsigned)rd(s + 12, 2), 0);
}
static __attribute__((unused)) bool warm_enter(unsigned i, int n, uint64_t v) {
    if (h.pci_id != 0x197715adU || i < h.output || i >= h.streams || h.streams >= MAX_SD)
        return false;
    unsigned s = sd(i);
    uint32_t cbl = (uint32_t)rd(s + 8, 4);
    uint16_t lvi = (uint16_t)rd(s + 12, 2);
    uint16_t fmt = (uint16_t)rd(s + 18, 2);
    unsigned count = 1U + (lvi & 255U);
    if (!cbl || count == 0 || count > 256 || (cbl % count) != 0)
        return false;
    unsigned period = cbl / count;
    if (period == 0 || period > STRIDE)
        return false;
    uint8_t *sil = h.arena + (MAX_SD - 1) * STRIDE;
    uint64_t sil_pa = h.shadow + (MAX_SD - 1) * STRIDE;
    memset(sil, 0, period);
    Entry *dst = (Entry *)(h.arena + i * STRIDE);
    for (unsigned j = 0; j < count; j++) {
        dst[j].addr = sil_pa;
        dst[j].len = period;
        dst[j].ioc = 0;
    }
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t cur_ctl = (uint32_t)rd(s, 4);
    uint32_t mask = (n == 1) ? 0xFFU : (n == 2) ? 0xFFFFU : 0xFFFFFFFFU;
    uint32_t gctl = (cur_ctl & ~mask) | ((uint32_t)v & mask);
    gctl &= ~(2U | 0x1C000000U); /* guest sees RUN=0, status cleared */
    /* Keep hardware running quietly on silence with stream IRQs masked */
    wr(s + 3, 1, 0x1c);
    wr(s, 1, (cur_ctl & ~0x1CU) | 2U);
    WarmStream *w = &h.warm[i];
    w->coasting = true;
    w->ctl = gctl;
    w->cbl = w->hw_cbl = cbl;
    w->lvi = w->hw_lvi = lvi;
    w->fmt = w->hw_fmt = fmt;
    w->lpib_off = 0;
    return true;
}
static void warm_flush(unsigned i) {
    WarmStream *w = &h.warm[i];
    if (!w->coasting)
        return;
    unsigned s = sd(i);
    wr(s, 1, 0);
    for (int k = 0; k < 200 && (rd(s, 1) & 2); k++)
        usleep(500);
    wr(s + 3, 1, 0x1c);
    wr(s + 8, 4, w->cbl);
    wr(s + 12, 2, w->lvi);
    wr(s + 18, 2, w->fmt);
    program(i + 3, s + 24);
    w->coasting = false;
    w->lpib_off = 0;
}
static bool warm_try_resume(unsigned i, int n, uint64_t v) {
    WarmStream *w = &h.warm[i];
    unsigned s = sd(i);
    unsigned count = 1U + (w->lvi & 255U);
    if (w->cbl != w->hw_cbl || w->lvi != w->hw_lvi || w->fmt != w->hw_fmt || !w->cbl || (w->cbl % count) != 0)
        return false;
    /* Verify all guest BDL entries have uniform length == period so cyclic rotation is exact */
    unsigned period = w->cbl / count;
    uint64_t a = h.base[i + 3] & ~127ULL;
    if (!a || !span(a, count * sizeof(Entry)))
        return false;
    const Entry *ge = (const Entry *)hda_va(a);
    if (!ge)
        return false;
    for (unsigned j = 0; j < count; j++) {
        if (ge[j].len != period)
            return false;
    }
    uint32_t hw_lpib = (uint32_t)rd(s + 4, 4) % w->cbl;
    unsigned slot_shift = (hw_lpib / period) % count;
    if (!snapshot_shifted(i, w->cbl, w->lvi, slot_shift))
        return false;
    w->lpib_off = slot_shift * period;
    w->coasting = false;
    uint32_t mask = (n == 1) ? 0xFFU : (n == 2) ? 0xFFFFU : 0xFFFFFFFFU;
    uint32_t new_ctl = (w->ctl & ~mask) | ((uint32_t)v & mask);
    wr(s + 3, 1, 0x1c);
    wr(s, 4, new_ctl & 0x00FFFFFFU);
    h.warm_hits++;
    return true;
}
static void program(unsigned k, unsigned o) {
    uint64_t a = 0;
    if (address_ok(k)) {
        a = k < 3 ? hda_dma(h.base[k] & ~127ULL) : h.shadow + (k - 3) * STRIDE;
        if (k == 2)
            a |= h.base[k] & 1;
    }
    if (k == 2 && (rd(o, 4) & 1))
        wr(o, 4, 0);
    wr(o + 4, 4, a >> 32);
    wr(o, 4, a);
}
uint64_t bm_hda_pt_read(unsigned o, int n) {
    if (!valid(o, n))
        return 0;
    pthread_mutex_lock(&mu);
    int k = pair(o);
    uint64_t v = k < 0 ? rd(o, n) : (h.base[k] >> ((o & 7) * 8)) & (UINT64_MAX >> (64 - n * 8));
    if (k < 0) {
        unsigned base_o = (o >= 0x2080U && o < 0x2000U + sd(h.streams)) ? (o - 0x2000U) : o;
        if (base_o >= 0x80U && base_o < sd(h.streams)) {
            unsigned i = (base_o - 0x80U) / 32U, s = sd(i), rel = base_o - s;
            WarmStream *w = &h.warm[i];
            if (w->coasting) {
                if (rel < 4U) {
                    v = (w->ctl >> (rel * 8U)) & (UINT64_MAX >> (64 - n * 8));
                } else if (rel == 4U && n == 4) {
                    v = 0;
                } else if (rel == 8U && n == 4) {
                    v = w->cbl;
                } else if (rel == 12U && n == 2) {
                    v = w->lvi;
                } else if (rel == 18U && n == 2) {
                    v = w->fmt;
                } else if (rel == 16U && n == 4) {
                    v = (v & 0xFFFFULL) | ((uint64_t)w->fmt << 16);
                }
            } else if (rel == 4U && n == 4 && w->lpib_off && w->hw_cbl) {
                v = ((uint32_t)v + w->hw_cbl - w->lpib_off) % w->hw_cbl;
            }
        }
    }
    pthread_mutex_unlock(&mu);
    return v;
}
static void write_locked(unsigned o, int n, uint64_t v) {
    int k = pair(o);
    if (k >= 0) {
        bool locked_sd = k >= 3 && (rd(sd(k - 3), 1) & 2) && !h.warm[k - 3].coasting;
        if ((k < 2 && (rd(0x4c + 16 * k, 1) & 2)) || locked_sd)
            return;
        unsigned shift = (o & 7) * 8;
        uint64_t mask = (UINT64_MAX >> (64 - n * 8)) << shift;
        h.base[k] = ((h.base[k] & ~mask) | ((v << shift) & mask)) & (~127ULL | (k == 2));
        if (k < 3 || !h.warm[k - 3].coasting)
            program(k, o & ~7U);
        return;
    }
    // Limit writes to standard controller and stream registers.
    if (o >= sd(h.streams))
        return;
    if (o == 8 && !(v & 1)) {
        for (unsigned j = 0; j < h.streams; j++)
            h.warm[j].coasting = false, h.warm[j].lpib_off = 0;
        wr(o, n, v);
        memset(h.base, 0, sizeof h.base);
        return;
    }
    for (unsigned j = 0; j < 2; j++) {
        unsigned ctl = 0x4c + j * 16;
        if (o <= ctl && o + n > ctl && ((v >> ((ctl - o) * 8)) & 2) && !address_ok(j)) {
            h.errors++;
            return;
        }
    }
    if (o >= 0x80) {
        unsigned i = (o - 0x80) / 32, s = sd(i), rel = o - s;
        WarmStream *w = &h.warm[i];
        if (w->coasting) {
            if (rel == 0 && (v & 2) && !(v & 1)) {
                if (warm_try_resume(i, n, v))
                    return;
                warm_flush(i);
                /* Fall through to normal cold-start below */
            } else {
                if (rel < 4) {
                    unsigned sh = rel * 8U;
                    uint32_t m = (n == 1) ? 0xFFU : (n == 2) ? 0xFFFFU : 0xFFFFFFFFU;
                    uint32_t wm = m << sh;
                    uint32_t next_ctl = (w->ctl & ~wm) | (((uint32_t)v << sh) & wm);
                    /* Status bits [28:26] are W1C; clear them */
                    next_ctl &= ~0x1C000000U;
                    w->ctl = next_ctl;
                } else if (rel == 8 && n == 4) {
                    w->cbl = (uint32_t)v;
                } else if (rel == 12 && n == 2) {
                    w->lvi = (uint16_t)v;
                } else if (rel == 18 && n == 2) {
                    w->fmt = (uint16_t)v;
                } else if (rel == 16 && n == 4) {
                    w->fmt = (uint16_t)(v >> 16);
                }
                return;
            }
        }
        bool running = rd(s, 1) & 2;
        /* Never keep hardware RUN=1 on silence when guest stops the stream:
         * mutating the shadow BDL while DMA is active violates Intel HDA spec
         * and causes Fusion ALC885 to emit continuous speaker noise / hold BuiltInSpeakerDevice. */
        if (running && o >= s + 8)
            return;
        if (o == s && (v & 2) && !running) {
            w->lpib_off = 0;
            if (!snapshot(i)) {
                h.errors++;
                return;
            }
            program(i + 3, s + 24);
        }
    }
    wr(o, n, v);
}
void bm_hda_pt_write(unsigned o, int n, uint64_t v) {
    if (!valid(o, n))
        return;
    pthread_mutex_lock(&mu);
    write_locked(o, n, v);
    rearm();
    pthread_mutex_unlock(&mu);
}
static bool reset(void) {
    wr(0x20, 4, 0);
    for (unsigned i = 0; i < h.streams; i++)
        wr(sd(i), 1, 0);
    wr(0x4c, 1, 0);
    wr(0x5c, 1, 0);
    wr(0x70, 4, 0);
    wr(8, 4, 0);
    for (int i = 0; i < 100; i++) {
        if (!(rd(8, 4) & 1))
            return true;
        usleep(100);
    }
    return false;
}
#ifdef CHIMERA_AVSYNC_PROBE
static uint64_t avp_mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}
static uint64_t avp_real_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}
static uint64_t avp_cntvct(void) {
#if defined(__aarch64__)
    uint64_t v;
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(v));
    return v;
#else
    return avp_mono_ns();
#endif
}
static uint64_t avp_cntfrq(void) {
#if defined(__aarch64__)
    uint64_t v;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v));
    return v;
#else
    return 1000000000ULL;
#endif
}
static uint32_t avp_dpl_read(unsigned sd_idx) {
    uint64_t b = h.base[2];
    if (!(b & 1ULL)) return 0xFFFFFFFFU;
    uint64_t gpa = (b & ~127ULL) + (uint64_t)sd_idx * 8ULL;
    if (!span(gpa, 4)) return 0xFFFFFFFFU;
    return __atomic_load_n((const uint32_t *)(h.ram + gpa), __ATOMIC_RELAXED);
}
static void avp_decode_fmt(uint16_t fmt, unsigned *sr_out, unsigned *ch_out, unsigned *bps_out) {
    unsigned base = (fmt & (1U << 14)) ? 44100U : 48000U;
    unsigned mult = ((fmt >> 11) & 7U) + 1U;
    unsigned div = ((fmt >> 8) & 7U) + 1U;
    unsigned bits_code = (fmt >> 4) & 7U;
    unsigned bps = (bits_code == 0) ? 1U : (bits_code == 1) ? 2U : 4U;
    *sr_out = (base * mult) / div;
    *ch_out = (fmt & 0xFU) + 1U;
    *bps_out = bps;
}
static float avp_read_sample(unsigned sd_idx, uint32_t byte_off, unsigned bps) {
    unsigned count = h.pbdl[sd_idx].count;
    uint32_t cur = 0;
    for (unsigned j = 0; j < count; j++) {
        uint32_t len = h.pbdl[sd_idx].bdl[j].len;
        if (byte_off < cur + len) {
            uint64_t gpa = h.pbdl[sd_idx].bdl[j].addr + (byte_off - cur);
            if (!span(gpa, bps)) return 0.0f;
            const uint8_t *p = h.ram + gpa;
            if (bps == 2) {
                int16_t v;
                memcpy(&v, p, 2);
                return (float)v / 32768.0f;
            } else if (bps == 4) {
                int32_t iv;
                float fv;
                memcpy(&iv, p, 4);
                memcpy(&fv, p, 4);
                /* Heuristic: HDA usually carries signed 32-bit (24-in-32 or 32-bit PCM), rarely IEEE float. */
                float as_pcm = (float)iv / 2147483648.0f;
                if (fabsf(as_pcm) <= 1.0f && (!isfinite(fv) || fabsf(fv) > 1.05f || fabsf(fv) < 1e-6f))
                    return as_pcm;
                return as_pcm;
            }
            return ((float)((int8_t)p[0])) / 128.0f;
        }
        cur += len;
    }
    return 0.0f;
}
static void *avp_probe_main(void *arg) {
    (void)arg;
    fprintf(stderr, "[AVSYNC-CLK] mono_ns=%llu real_ns=%llu cntvct=%llu cntfrq=%llu hda_out=%u hda_streams=%u\n",
            (unsigned long long)avp_mono_ns(), (unsigned long long)avp_real_ns(),
            (unsigned long long)avp_cntvct(), (unsigned long long)avp_cntfrq(),
            h.output, h.streams);

    uint32_t prev_lpib[MAX_SD] = {0};
    uint32_t prev_dpl[MAX_SD] = {0};
    uint64_t prev_hb_ns[MAX_SD] = {0};
    uint64_t hb_lpib_bytes[MAX_SD] = {0};
    uint64_t hb_dpl_bytes[MAX_SD] = {0};
    uint64_t last_edge_ns[MAX_SD] = {0};
    unsigned edge_idx[MAX_SD] = {0};
    bool was_running[MAX_SD] = {false};

    while (atomic_load(&h.probe_active)) {
        usleep(1000); /* 1 ms poll */
        if (!atomic_load(&h.active)) break;
        uint64_t now_ns = avp_mono_ns();
        uint64_t cv = avp_cntvct();
        uint32_t wal = (uint32_t)rd(0x30, 4);

        for (unsigned i = h.output; i < h.streams && i < MAX_SD; i++) {
            unsigned s = sd(i);
            uint32_t ctl = (uint32_t)rd(s, 4) & 0x00FFFFFFU;
            bool run = ((ctl & 2U) != 0) && !h.warm[i].coasting;
            if (!run) {
                if (was_running[i]) {
                    was_running[i] = false;
                    fprintf(stderr, "[AVSYNC-HDA-STOP] sd=%u mono_ns=%llu cntvct=%llu walclk=%u lpib=%u dpl=%u\n",
                            i, (unsigned long long)now_ns, (unsigned long long)cv, wal,
                            (unsigned)rd(s + 4, 4), avp_dpl_read(i));
                }
                continue;
            }
            uint32_t cbl = (uint32_t)rd(s + 8, 4);
            uint16_t fmt = (uint16_t)rd(s + 18, 2);
            uint16_t fifos = (uint16_t)rd(s + 16, 2);
            uint32_t lpib = (uint32_t)rd(s + 4, 4);
            uint32_t alias = (uint32_t)rd(s + 0x2004, 4);
            uint32_t dpl = avp_dpl_read(i);
            if (!cbl) continue;
            unsigned sr = 48000, ch = 2, bps = 2;
            avp_decode_fmt(fmt, &sr, &ch, &bps);
            unsigned frame_bytes = ch * bps;
            if (!frame_bytes) continue;

            if (!was_running[i]) {
                was_running[i] = true;
                prev_lpib[i] = lpib;
                prev_dpl[i] = (dpl != 0xFFFFFFFFU) ? dpl : lpib;
                prev_hb_ns[i] = now_ns;
                hb_lpib_bytes[i] = 0;
                hb_dpl_bytes[i] = 0;
                fprintf(stderr, "[AVSYNC-HDA-START] sd=%u mono_ns=%llu cntvct=%llu walclk=%u lpib=%u alias=%u dpl=%u cbl=%u fifos=%u fmt=%#x sr=%u ch=%u bps=%u\n",
                        i, (unsigned long long)now_ns, (unsigned long long)cv, wal,
                        lpib, alias, dpl, cbl, fifos, fmt, sr, ch, bps);
                continue;
            }

            uint32_t dlpib = (lpib >= prev_lpib[i]) ? (lpib - prev_lpib[i]) : (cbl - prev_lpib[i] + lpib);
            if (dlpib > cbl) dlpib = 0;
            hb_lpib_bytes[i] += dlpib;

            if (dpl != 0xFFFFFFFFU) {
                uint32_t ddpl = (dpl >= prev_dpl[i]) ? (dpl - prev_dpl[i]) : (cbl - prev_dpl[i] + dpl);
                if (ddpl <= cbl) hb_dpl_bytes[i] += ddpl;
                prev_dpl[i] = dpl;
            }

            /* Scan the UPCOMING untouched DMA window [lpib .. lpib + dlpib) whenever lpib advances!
             * Scanning the just-finished [prev_lpib .. lpib) races with Windows audiodg.exe
             * immediately overwriting the completed half-buffer after IOC. The upcoming half
             * at [lpib .. lpib + dlpib) is already filled and untouched until the next DMA step! */
            if (dlpib >= frame_bytes && h.pbdl[i].cbl == cbl && h.pbdl[i].count > 0 &&
                (now_ns - last_edge_ns[i]) > 350000000ULL) {
                uint32_t pos = lpib % cbl;
                uint32_t step = frame_bytes;
                float peak = 0.0f;
                int found_off = -1;
                for (uint32_t off = 0; off < dlpib; off += step) {
                    uint32_t bo = (pos + off) % cbl;
                    float v = fabsf(avp_read_sample(i, bo, bps));
                    if (v > peak) peak = v;
                    if (found_off < 0 && v > 0.015f) {
                        found_off = (int)off;
                    }
                }
                if (found_off >= 0) {
                    uint64_t bytes_per_sec = (uint64_t)sr * frame_bytes;
                    uint64_t ahead_ns = bytes_per_sec ? (uint64_t)found_off * 1000000000ULL / bytes_per_sec : 0ULL;
                    uint64_t edge_ns = now_ns + ahead_ns;
                    uint64_t edge_cv = cv + (ahead_ns * avp_cntfrq() / 1000000000ULL);
                    uint64_t edge_gtsc = (cv * 125ULL) / 3ULL + ahead_ns;
                    last_edge_ns[i] = edge_ns;
                    edge_idx[i]++;
                    fprintf(stderr,
                            "[AVSYNC-HDA-EDGE] sd=%u idx=%u mono_ns=%llu cntvct=%llu gtsc=%llu walclk=%u lpib=%u alias=%u dpl=%u cbl=%u fmt=%#x sr=%u ch=%u bps=%u peak=%.4f\n",
                            i, edge_idx[i], (unsigned long long)edge_ns, (unsigned long long)edge_cv,
                            (unsigned long long)edge_gtsc,
                            wal, lpib, alias, dpl, cbl, fmt, sr, ch, bps, (double)peak);
                }
            }
            prev_lpib[i] = lpib;

            if (now_ns - prev_hb_ns[i] >= 2000000000ULL) {
                double dt_s = (double)(now_ns - prev_hb_ns[i]) / 1e9;
                double lrate = (double)hb_lpib_bytes[i] / ((double)frame_bytes * dt_s);
                double drate = (double)hb_dpl_bytes[i] / ((double)frame_bytes * dt_s);
                int32_t lag_b = 0;
                if (dpl != 0xFFFFFFFFU) {
                    int32_t diff = (int32_t)lpib - (int32_t)dpl;
                    if (diff < -(int32_t)(cbl / 2)) diff += (int32_t)cbl;
                    if (diff > (int32_t)(cbl / 2)) diff -= (int32_t)cbl;
                    lag_b = diff;
                }
                double lag_ms = (double)lag_b * 1000.0 / ((double)sr * frame_bytes);
                fprintf(stderr,
                        "[AVSYNC-HDA-HB] sd=%u mono_ns=%llu cntvct=%llu walclk=%u lpib=%u alias=%u dpl=%u lag_b=%d lag_ms=%.2f cbl=%u fifos=%u fmt=%#x rate_hz=%.2f dpl_rate_hz=%.2f irq=%u sync=%u err=%u\n",
                        i, (unsigned long long)now_ns, (unsigned long long)cv, wal,
                        lpib, alias, dpl, lag_b, lag_ms, cbl, fifos, fmt, lrate, drate,
                        h.events, h.sync, h.errors);
                prev_hb_ns[i] = now_ns;
                hb_lpib_bytes[i] = 0;
                hb_dpl_bytes[i] = 0;
            }
        }
    }
    return NULL;
}
#endif

void bm_hda_shutdown(void) {
    if (!atomic_exchange(&h.active, false))
        return;
#ifdef CHIMERA_AVSYNC_PROBE
    if (atomic_exchange(&h.probe_active, false))
        pthread_join(h.probe_thread, NULL);
#endif
    pthread_join(h.thread, NULL);
    pthread_mutex_lock(&mu);
    if (!reset())
        fprintf(stderr, "[HDA-PT] reset timeout\n");
    irq_op(CHIMERA_IRQ_OP_DISABLE);
    munmap((void *)h.io, BAR);
    irq_op(CHIMERA_IRQ_OP_RETURN_SHADOW);
    h.pending = false;
    pthread_mutex_unlock(&mu);
}
bool bm_hda_pt_probe_host(int fd, uint32_t *pci_id_out) {
    struct chimera_pci_list list = {0};
    if (fd < 0 || ioctl(fd, CHIMERA_IOC_SCAN_PCI, &list))
        return false;
    for (unsigned i = 0; i < list.count; i++) {
        struct chimera_pci_dev *d = &list.devs[i];
        if (d->class_code != 0x040300 || d->bar[0].len < BAR || (d->bar[0].start & 4095) ||
            (d->in_use && strcmp(d->driver, "snd_hda_intel")))
            continue;
        if (pci_id_out)
            *pci_id_out = ((uint32_t)d->device << 16) | d->vendor;
        return true;
    }
    return false;
}
void bm_hda_pt_reset_guest(void) {
    if (!h.active)
        return;
    pthread_mutex_lock(&mu);
    for (unsigned j = 0; j < h.streams; j++) {
        h.warm[j].coasting = false;
        h.warm[j].lpib_off = 0;
    }
    (void)reset();
    memset(h.base, 0, sizeof h.base);
    rearm();
    pthread_mutex_unlock(&mu);
}
bool bm_hda_pt_init(int fd, uint8_t *ram, uint64_t size, uint64_t pa, uint8_t *arena,
                    uint64_t shadow, uint64_t bytes, void (*notify)(void)) {
    struct chimera_pci_list list = {0};
    if (bytes < MAX_SD * STRIDE || !pa || !shadow || pa > UINT64_MAX - size ||
        ioctl(fd, CHIMERA_IOC_SCAN_PCI, &list))
        return false;
    for (unsigned i = 0; i < list.count; i++) {
        struct chimera_pci_dev *d = &list.devs[i];
        if (d->class_code != 0x040300 || d->bar[0].len < BAR || (d->bar[0].start & 4095) ||
            (d->in_use && strcmp(d->driver, "snd_hda_intel")))
            continue;
        struct chimera_bar_map b = {.domain = d->domain,
                                    .bus = d->bus,
                                    .dev = d->dev,
                                    .fn = d->fn,
                                    .pad = CHIMERA_BAR_MAP_F_UNBIND | CHIMERA_BAR_MAP_F_BUS_MASTER};
        h.fd = fd;
        h.irq =
            (struct chimera_irq_ctl){.domain = b.domain, .bus = b.bus, .dev = b.dev, .fn = b.fn};
        if (ioctl(fd, CHIMERA_IOC_MAP_BAR, &b)) {
            perror("[HDA-PT] map");
            continue;
        }
        h.io = mmap(NULL, BAR, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.mmap_off);
        if (h.io == MAP_FAILED)
            goto restore;
        unsigned cap = rd(0, 2);
        h.output = (cap >> 8) & 15;
        h.streams = h.output + (cap >> 12) + ((cap >> 3) & 31);
        if (!(cap & 1) || h.streams > MAX_SD || !(cap >> 12) || !reset())
            goto unmap;
        h.ram = ram;
        h.size = size;
        h.pa = pa;
        h.arena = arena;
        h.shadow = shadow;
        h.arena_bytes = bytes;
        if (bytes > (uint64_t)(MAX_SD - 1) * STRIDE)
            memset(arena + (MAX_SD - 1) * STRIDE, 0, (size_t)(bytes - (uint64_t)(MAX_SD - 1) * STRIDE));
        h.notify = notify;
        if (irq_op(CHIMERA_IRQ_OP_ENABLE)) {
            perror("[HDA-PT] irq");
            goto unmap;
        }
        struct chimera_pci_cfg cfg = {
            .domain = b.domain, .bus = b.bus, .dev = b.dev, .fn = b.fn, .reg = 4, .size = 2};
        if (ioctl(fd, CHIMERA_IOC_PCI_CFG, &cfg) || (cfg.val & (h.irq.pad ? 6 : 0x406)) != 6)
            goto disable;
        h.pci_id = ((uint32_t)d->device << 16) | d->vendor;
        h.active = true;
        if (pthread_create(&h.thread, NULL, wait_irq, NULL)) {
            h.active = false;
            goto disable;
        }
#ifdef CHIMERA_AVSYNC_PROBE
        h.probe_active = true;
        if (pthread_create(&h.probe_thread, NULL, avp_probe_main, NULL))
            h.probe_active = false;
        fprintf(stderr, "[HDA-PT] AVSYNC_PROBE active: host output redirected to zero-silence arena (%llu B)\n",
                (unsigned long long)(bytes > (uint64_t)(MAX_SD - 1) * STRIDE ? bytes - (uint64_t)(MAX_SD - 1) * STRIDE : 0ULL));
#endif
        bm_pci_pt_exclude_bdf(b.domain, b.bus, b.dev, b.fn);
        fprintf(stderr,
                "[HDA-PT] ACTIVE host=%04x:%02x:%02x.%u (%04x:%04x) -> 0:4.1 bar0=%#llx gcap=%#x "
                "cmd=%#x INTx GSI=5\n",
                b.domain, b.bus, b.dev, b.fn, d->vendor, d->device,
                (unsigned long long)b.phys_start, cap, cfg.val);
        return true;
    disable:
        irq_op(CHIMERA_IRQ_OP_DISABLE);
    unmap:
        munmap((void *)h.io, BAR);
    restore:
        irq_op(CHIMERA_IRQ_OP_RETURN_HDA);
    }
    return false;
}
void bm_hda_pt_dump_stats(void) {
    char line[512];
    pthread_mutex_lock(&mu);
    unsigned s = sd(h.output);
    snprintf(line, sizeof line,
            "[HDA-PT] gctl=%#x intsts=%#x sd%u_ctl=%#x lpib=%u alias=%u cbl=%u bdl_sync=%u warm=%u irq=%u "
            "err=%u\n",
            (unsigned)rd(8, 4), (unsigned)rd(36, 4), h.output, (unsigned)rd(s, 4) & 0xffffff,
            (unsigned)rd(s + 4, 4), (unsigned)rd(s + 0x2004, 4), (unsigned)rd(s + 8, 4), h.sync,
            h.warm_hits, h.events, h.errors);
    snprintf(line + strlen(line), sizeof line - strlen(line),"[HDA-CLOCK] WALCLK=%u DPLBASE=%#llx\n",(unsigned)rd(0x30,4),(unsigned long long)h.base[2]);
    pthread_mutex_unlock(&mu);
    fputs(line, stderr);
}
