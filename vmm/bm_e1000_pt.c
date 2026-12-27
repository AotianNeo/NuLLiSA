#ifndef BM_SVGA3_QEMU_EL1
#include "bm_pci_msi.h"
#include "bm_e1000.h"
#include "bm_pci_pt.h"
#else
#define BM_E1000_BAR0_SIZE 0x20000U
#define BM_E1000_BAR0_DEFAULT 0xfebc0000U
#define BM_E1000_BAR1_DEFAULT 0xc000U
extern void bm_pin_worker(unsigned core);
static inline void bm_pci_pt_exclude_bdf(uint32_t dom, uint8_t bus, uint8_t dev, uint8_t fn) {
    (void)dom; (void)bus; (void)dev; (void)fn;
}
#endif
#include "../kmod/bm_ram_map.h"
// Intel 82574L INTx passthrough. Only descriptors bounce, packet data stays in RAM.
#include "bm_e1000_pt.h"
#include "chimeravm_el1.h"
#include <errno.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#define BM_DMA_DEVICE "E1000"
#include "bm_dma_trace.h"

#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

enum {
    BAR = BM_E1000_BAR0_SIZE,
    PORTS = 32,
    STRIDE = 65536,
    CTRL = 0,
    STATUS = 8,
    ICR = 0xc0,
    ITR = 0xc4,
    IMS = 0xd0,
    IMC = 0xd8,
    RCTL = 0x100,
    TCTL = 0x400,
    PSRCTL = 0x2170,
    RFCTL = 0x5008,
    RST = 1 << 26,
    EXSTEN = 1 << 15,
    DEXT = 1 << 29,
    RS = 1 << 27,
    LEN = 8,
    HEAD = 16,
    TAIL = 24,
    WB = 0x38
};
typedef struct {
    uint64_t base, wb;
    unsigned len, tail, sync; // indices in 16-byte units, including split mode
} Ring;
typedef union {
    uint64_t a[4];
    uint32_t w[8];
    uint8_t b[32];
} Desc;
static pthread_mutex_t g_e1000_pt_mu = PTHREAD_MUTEX_INITIALIZER;
static atomic_bool active, pending;
static atomic_uint bar0, bar1, command;
static uint64_t g_ram_bytes_cfg, g_ram_below_4g, g_ram_top_cfg;
static bool g_ram_packed;
static void (*notify)(void);
static struct {
    volatile uint32_t *io;
    uint8_t *ram, *arena;
    uint64_t size, pa, shadow;
    Ring ring[4]; // TX0, TX1, RX0, RX1
    uint32_t cfg[64], addr, rctl, rfctl, psr;
    unsigned events, errors, posted[2], done[2];
    int fd;
    pthread_t thread;
    struct chimera_irq_ctl irq;
} n;

static void fence(void) { __asm__ volatile("dsb sy" ::: "memory"); }
static uint32_t rd(unsigned o) { return n.io[o / 4]; }
static void wr(unsigned o, uint32_t v) { n.io[o / 4] = v; }
static int irq_op(unsigned op) {
    struct chimera_irq_ctl c = n.irq;
    c.op = op;
    if (op == CHIMERA_IRQ_OP_UNMASK && n.irq.pad) return 0;
    int rc = ioctl(n.fd, CHIMERA_IOC_IRQ_CTL, &c);
    if (!rc && op == CHIMERA_IRQ_OP_ENABLE) n.irq.pad=c.pad;
    return rc;
}
static void ack(void) {
    // Flush posted IMC/ICR writes. A remaining level retriggers on UNMASK.
    if (pending) {
        (void)rd(STATUS);
        pending = false;
        if (irq_op(CHIMERA_IRQ_OP_UNMASK)) {
            n.errors++;
            pending = true;
        }
    }
}
void bm_e1000_pt_set_ram_layout(uint64_t ram_bytes, uint64_t below_4g, bool packed_va) {
    pthread_mutex_lock(&g_e1000_pt_mu);
    g_ram_bytes_cfg = ram_bytes;
    g_ram_below_4g = below_4g;
    g_ram_packed = packed_va;
    g_ram_top_cfg = (below_4g && ram_bytes > below_4g)
        ? (BM_HIGH_RAM_BASE + (ram_bytes - below_4g))
        : ram_bytes;
    pthread_mutex_unlock(&g_e1000_pt_mu);
}
static inline uint64_t e1000_low_limit(void) {
    if (!g_ram_packed) return bm_low(n.size);
    return (g_ram_below_4g && g_ram_bytes_cfg > g_ram_below_4g) ? g_ram_below_4g : g_ram_bytes_cfg;
}
static inline uint64_t e1000_high_size(void) {
    if (!g_ram_packed) return bm_high(n.size);
    return (g_ram_top_cfg > BM_HIGH_RAM_BASE) ? (g_ram_top_cfg - BM_HIGH_RAM_BASE) : 0ULL;
}
static bool span(uint64_t a, unsigned len) {
    if (!g_ram_packed) return bm_span(a, len, n.size) != 0;
    return len != 0 && bm_gpa_range_contiguous_len(a, len, e1000_low_limit(), e1000_high_size()) == len;
}
static inline uint8_t *e1000_va(uint64_t gpa) {
    if (!g_ram_packed) return n.ram + gpa;
    uint64_t off = bm_gpa_to_ram_off(gpa, e1000_low_limit(), e1000_high_size());
    return off == ~0ULL ? NULL : (n.ram + off);
}
static inline uint64_t e1000_dma(uint64_t gpa) {
    if (!g_ram_packed) return device_dma(gpa, n.pa, n.size);
    return bm_gpa_to_hpa(gpa, n.pa, e1000_low_limit(), e1000_high_size());
}
static unsigned regs(unsigned i) { return (i < 2 ? 0x3800 : 0x2800) + (i & 1) * 256; }
static unsigned step(unsigned i) { return i >= 2 && ((n.rctl >> 10) & 3) == 1 ? 2 : 1; }
static bool extended(void) { return (n.rfctl & EXSTEN) != 0; }
static unsigned rx_bytes(unsigned j, bool split) {
    if (split)
        return j ? ((n.psr >> (8 * j)) & 63) * 1024 : (n.psr & 127) * 128;
    unsigned flex = (n.rctl >> 27) & 15;
    if (flex)
        return flex * 1024;
    unsigned size = 2048 >> ((n.rctl >> 16) & 3);
    return (n.rctl & (1 << 25)) ? size * 16 : size;
}
static bool prepare(unsigned i, unsigned idx) {
    Ring *r = &n.ring[i];
    unsigned bytes = step(i) * 16;
    Desc d = {0};
    uint8_t *src_va = e1000_va(r->base + idx * 16);
    if (!src_va)
        return false;
    memcpy(&d, src_va, bytes);
    if (i < 2) {
        unsigned cmd = d.w[2], type = (cmd >> 20) & 15;
        if ((cmd & DEXT) && type > 1)
            return false;
        if (!(cmd & DEXT) || type == 1) {
            if (!span(d.a[0], cmd & ((cmd & DEXT) ? 0xfffff : 0xffff)))
                return false;
            d.a[0] = e1000_dma(d.a[0]);
        }
    } else {
        bool split = bytes == 32;
        if (split && (!extended() || !(n.psr & 127)))
            return false;
        if (((n.rctl >> 10) & 3) > 1)
            return false;
        if (!split)
            d.a[1] = 0;
        for (unsigned j = 0; j < (split ? 4U : 1U); j++) {
            unsigned len = rx_bytes(j, split);
            // Linux can mark unused packet-split pages with ~0ULL. Never
            // leave that sentinel in the status/DD slot of an armed descriptor.
            if (split && j && !len && (d.a[j] == UINT64_MAX || !d.a[j])) {
                d.a[j] = 0;
                continue;
            }
            if (!span(d.a[j], len))
                return false;
            d.a[j] = e1000_dma(d.a[j]);
            if (j == 1 && (d.a[j] & 1))
                return false;
        }
    }
    memcpy(n.arena + i * STRIDE + idx * 16, &d, bytes);
    return true;
}

static void sync_ring(unsigned i) {
    Ring *r = &n.ring[i];
    unsigned count = r->len / 16, s = step(i);
    bool rx = i >= 2, ext = rx && extended();
    if (!count || r->sync >= count || r->tail >= count || !span(r->base, r->len))
        return;
    // RX and report-status TX completions require descriptor writeback.
    // A physical HEAD read cannot retire either. Defer that PCI round trip
    // until an in-flight TX descriptor actually needs the head fallback.
    unsigned available = 0;
    bool sampled = false;
    while (r->sync != r->tail) {
        unsigned off = r->sync * 16;
        uint8_t *src = n.arena + i * STRIDE + off, *dst = e1000_va(r->base + off);
        if (!dst) break;
        unsigned status = ext ? 8 : 12;
        bool dd = (*(volatile uint8_t *)(src + status) & 1) != 0;
        // TDH can advance ahead of RS writeback. RX metadata is valid only on DD.
        if (!dd) {
            if (rx || (*(volatile uint32_t *)(src + 8) & RS))
                break;
            if (!sampled) {
                unsigned head = rd(regs(i) + HEAD);
                available = head < count ? (head + count - r->sync) % count : 0;
                if (available > (r->tail + count - r->sync) % count)
                    available = 0;
                sampled = true;
            }
            if (!available)
                break;
        }
        __asm__ volatile("dmb oshld" ::: "memory");
        // Publish the status dword last, including to a guest polling in RAM.
        if (ext) {
            memcpy(dst, src, 8);
            memcpy(dst + 12, src + 12, s * 16 - 12);
        } else if (rx)
            memcpy(dst + 8, src + 8, 4);
        uint32_t value;
        memcpy(&value, src + status, 4);
        __atomic_store_n((uint32_t *)(dst + status), value, __ATOMIC_RELEASE);
        r->sync = (r->sync + s) % count;
        if (available >= s)
            available -= s;
        n.done[rx]++;
    }
}
static void sync_all(void) {
    fence();
    for (unsigned i = 0; i < 4; i++)
        if (n.ring[i].sync != n.ring[i].tail)
            sync_ring(i);
    __asm__ volatile("dsb ish" ::: "memory");
}
static void doorbell(unsigned i, unsigned tail) {
    Ring *r = &n.ring[i];
    unsigned count = r->len / 16, s = step(i), o = regs(i);
    if (!tail && !r->tail) {
        wr(o + TAIL, 0);
        return;
    }
    if (tail >= count || tail % s || !span(r->base, r->len))
        goto bad;
    fence();
    sync_ring(i);
    // Never reuse an in-flight slot, even on wrap or an invalid guest tail.
    unsigned added = (tail + count - r->tail) % count;
    if (added + (r->tail + count - r->sync) % count >= count)
        goto bad;
    for (unsigned k = r->tail; k != tail; k = (k + s) % count)
        if (!prepare(i, k))
            goto bad;
    n.posted[i >= 2] += added / s;
    r->tail = tail;
    fence();
    wr(o + TAIL, tail);
    return;
bad:
    n.errors++;
}

static uint64_t replace(uint64_t old, bool high, uint32_t v) {
    return high ? ((uint64_t)v << 32) | (uint32_t)old : (old & ~0xffffffffULL) | v;
}
static void pair(unsigned o, uint64_t a) {
    wr(o + 4, a >> 32);
    wr(o, a);
}
static void ring_write(unsigned i, unsigned k, uint32_t v) {
    Ring *r = &n.ring[i];
    unsigned o = regs(i);
    switch (k) {
    case 0:
    case 4:
        r->base = replace(r->base, k != 0, v) & ~15ULL;
        pair(o, n.shadow + i * STRIDE);
        break;
    case LEN:
        r->len = v > STRIDE ? STRIDE : v & ~127U;
        r->sync = r->tail = 0;
        pair(o, n.shadow + i * STRIDE);
        wr(o + k, r->len);
        break;
    case HEAD:
        if (v && (v >= r->len / 16 || v % step(i))) {
            n.errors++;
            break;
        }
        r->sync = r->tail = v;
        wr(o + k, v);
        break;
    case TAIL:
        doorbell(i, v);
        break;
    case WB:
    case WB + 4: {
        if (i >= 2) {
            wr(o + k, v);
            break;
        }
        r->wb = replace(r->wb, k != WB, v);
        uint64_t a = r->wb & ~3ULL;
        wr(o + WB, 0);
        if (span(a, 4))
            pair(o + WB, e1000_dma(a) | (r->wb & 1));
        else {
            wr(o + WB + 4, 0);
            n.errors++;
        }
        break;
    }
    default:
        wr(o + k, v);
    }
}
static int queue(unsigned o) {
    switch (o & ~255U) {
    case 0x3800:
        return 0;
    case 0x3900:
        return 1;
    case 0x2800:
        return 2;
    case 0x2900:
        return 3;
    default:
        return -1;
    }
}
static uint32_t read_reg(unsigned o) {
    int i = queue(o);
    unsigned k = o & 255;
    if (i >= 0) {
        Ring *r = &n.ring[i];
        if (k == 0 || k == 4)
            return r->base >> (k * 8);
        if (i < 2 && (k == WB || k == WB + 4))
            return r->wb >> ((k - WB) * 8);
    }
    bool observe = o == ICR || o == ITR || (i >= 0 && k == HEAD);
    uint32_t v = rd(o);
    if (observe) {
        bool dirty = pending;
        for (unsigned j=0;j<4;j++) dirty |= n.ring[j].sync != n.ring[j].tail;
        if (dirty) sync_all();
    }
    if (o == ICR)
        ack();
    return v;
}
static void clear_state(void) {
    memset(n.ring, 0, sizeof(n.ring));
    n.rctl = n.rfctl = n.psr = 0;
}
static void write_reg(unsigned o, uint32_t v) {
    int i = queue(o);
    if (i >= 0) {
        ring_write(i, o & 255, v);
        return;
    }
    if (o == CTRL && (v & RST)) {
        wr(o, v);
        clear_state();
        ack();
        return;
    }
    if (o == RCTL || o == RFCTL || o == PSRCTL) {
        uint32_t *p = o == RCTL ? &n.rctl : o == RFCTL ? &n.rfctl : &n.psr;
        unsigned mask = o == RCTL ? 0x7a030c00U : o == RFCTL ? EXSTEN : ~0U;
        // In non-split mode legacy and extended RX descriptors share the
        // same 16-byte DMA input. Windows selects extended writeback
        // after posting buffers, before the first receive.
        if (o == RFCTL && step(2) == 1 && ((*p ^ v) & EXSTEN)) {
            sync_all();
            if (rd(0x2810) == n.ring[2].sync && rd(0x2910) == n.ring[3].sync)
                mask = 0;
        }
        if ((*p ^ v) & mask) {
            sync_all();
            for (unsigned j = 2; j < 4; j++) {
                Ring *r = &n.ring[j];
                if (r->tail != r->sync || (o == RCTL && ((v >> 10) & 3) == 1 && (r->tail & 1))) {
                    n.errors++;
                    return;
                }
            }
        }
        *p = v;
        if (o == RCTL && ((v >> 10) & 3) == 1)
            n.psr = rd(PSRCTL);
    }
    // Let the NIC implement ICS, IMS, IAM and CTRL_EXT.IAME. Never
    // probe ICR speculatively since a read can consume a new cause.
    if (o == ICR || o == IMC)
        sync_all();
    wr(o, v);
    if (o == ICR || o == IMC)
        ack();
}

bool bm_e1000_pt_active(void) { return active; }
bool bm_e1000_pt_irq_pending(void) {
#ifdef BM_SVGA3_QEMU_EL1
    return active && pending && !(command & 0x400);
#else
    return active && pending && (bm_msi_enabled(3) || !(command & 0x400));
#endif
}
void bm_e1000_pt_set_irq_notify(void (*fn)(void)) {
    pthread_mutex_lock(&g_e1000_pt_mu);
    notify = fn;
    pthread_mutex_unlock(&g_e1000_pt_mu);
}
bool bm_e1000_pt_host_bdf(uint32_t *dom, uint8_t *bus, uint8_t *dev, uint8_t *fn) {
    if (!active)
        return false;
    if (dom)
        *dom = 0;
    if (bus)
        *bus = 1;
    if (dev)
        *dev = 0;
    if (fn)
        *fn = 0;
    return true;
}
static void config(const struct chimera_pci_dev *d) {
    n.cfg[0] = 0x10d38086;
    n.cfg[1] = 0x100000 | (command = 7);
    n.cfg[2] = 0x02000000 | d->rev;
    n.cfg[4] = bar0 = BM_E1000_BAR0_DEFAULT;
    n.cfg[5] = (bar1 = BM_E1000_BAR1_DEFAULT) | 1;
    n.cfg[11] =
        d->subsys_vendor ? ((uint32_t)d->subsys_device << 16) | d->subsys_vendor : 0x07d015ad;
    n.cfg[13] = 0x80;
    n.cfg[15] = 0x10a;
    n.cfg[0xc8 / 4] = 0x30001;
}
static bool valid(unsigned o, int s) { return (s == 1 || s == 2 || s == 4) && !(o & (s - 1)); }
static uint32_t mask(int s) { return UINT32_MAX >> (32 - 8 * s); }
uint32_t bm_e1000_pt_pci_read(uint32_t o, int s) {
    if (o >= 256 || !valid(o, s))
        return UINT32_MAX;
    pthread_mutex_lock(&g_e1000_pt_mu);
    uint32_t v = active ? n.cfg[o / 4] : UINT32_MAX;
    pthread_mutex_unlock(&g_e1000_pt_mu);
    return (v >> (8 * (o % 4))) & mask(s);
}
void bm_e1000_pt_pci_write(uint32_t o, int s, uint32_t v) {
    if (o >= 256 || !valid(o, s))
        return;
    pthread_mutex_lock(&g_e1000_pt_mu);
    void (*kick)(void) = NULL;
    if (active) {
        unsigned shift = 8 * (o % 4);
        uint32_t *p = &n.cfg[o / 4];
        v = (*p & ~(mask(s) << shift)) | ((v & mask(s)) << shift);
        switch (o / 4) {
        case 1: {
            bool old = bm_e1000_pt_irq_pending();
            *p = 0x100000 | (command = v & 0x407);
            if (!old && bm_e1000_pt_irq_pending())
                kick = notify;
            break;
        }
        case 4:
            *p = bar0 = v & ~(BAR - 1U);
            break;
        case 5:
            *p = (bar1 = v & ~(PORTS - 1U)) | 1;
            break;
        case 0xcc / 4:
            *p = v & 3;
            break;
        }
    }
    pthread_mutex_unlock(&g_e1000_pt_mu);
    if (kick)
        kick();
}
bool bm_e1000_pt_mmio_hit(uint64_t a) {
    uint32_t b = bar0;
    return active && (command & 2) && b && a - b < BAR;
}
bool bm_e1000_pt_io_hit(uint16_t a) {
    uint32_t b = bar1;
    return active && (command & 1) && b && a - b < PORTS;
}
// PCIe register accesses are dwords. Split paired accesses under one lock,
// and never perform a read-modify-write on read-clear or W1C registers.
static uint64_t access_bar(bool port, uint64_t a, int s, bool write, uint64_t v) {
    uint64_t result = UINT64_MAX;
    pthread_mutex_lock(&g_e1000_pt_mu);
    if (port) {
        if (!bm_e1000_pt_io_hit(a) || s != 4)
            goto out;
        if (a == bar1) {
            if (write)
                n.addr = v;
            result = n.addr;
            goto out;
        }
        if (a != bar1 + 4)
            goto out;
        a = n.addr;
    } else {
        if (!bm_e1000_pt_mmio_hit(a))
            goto out;
        a -= bar0;
    }
    if (a >= BAR || (!(s == 8 && !(a & 7)) && !valid(a, s)))
        goto out;
    if (write) {
        if (s < 4) {
            unsigned o = a & ~3U, shift = 8 * (a % 4);
            v = (v & mask(s)) << shift;
            // Preserve other lanes only on ordinary configuration registers.
            if (queue(o) >= 0 || o == RCTL || o == RFCTL || o == PSRCTL || o == CTRL || o == TCTL ||
                o == ITR)
                v |= read_reg(o) & ~(mask(s) << shift);
        }
        // A paired head-writeback update must not enable DMA using the old high half.
        if (s == 8 && (a == 0x3838 || a == 0x3938)) {
            n.ring[queue(a)].wb = v;
            write_reg(a, (uint32_t)v);
            goto out;
        }
        write_reg(a & ~3U, v);
        if (s == 8)
            write_reg(a + 4, v >> 32);
    } else {
        result = read_reg(a & ~3U);
        if (s == 8)
            result |= (uint64_t)read_reg(a + 4) << 32;
        else
            result = (result >> (8 * (a % 4))) & mask(s);
    }
out:
    pthread_mutex_unlock(&g_e1000_pt_mu);
    return result;
}
uint64_t bm_e1000_pt_mmio_read(uint64_t a, int s) { return access_bar(false, a, s, false, 0); }
void bm_e1000_pt_mmio_write(uint64_t a, int s, uint64_t v) { access_bar(false, a, s, true, v); }
uint32_t bm_e1000_pt_io_read(uint16_t a, int s) { return access_bar(true, a, s, false, 0); }
void bm_e1000_pt_io_write(uint16_t a, int s, uint32_t v) { access_bar(true, a, s, true, v); }
void bm_e1000_pt_poll(void) {
    pthread_mutex_lock(&g_e1000_pt_mu);
    if (active)
        sync_all();
    pthread_mutex_unlock(&g_e1000_pt_mu);
}
static void *wait_irq(void *arg) {
    fprintf(stderr,"[PT-IRQ] e1000 host_msi=%u\n",(unsigned)n.irq.pad);
    bm_pin_worker(2);
    (void)arg;
    struct chimera_irq_ctl c = n.irq;
    c.op = CHIMERA_IRQ_OP_WAIT;
    c.timeout_ms = 500;
    while (active) {
        unsigned last = c.count;
        if (ioctl(n.fd, CHIMERA_IOC_IRQ_CTL, &c)) {
            if (errno == EINTR)
                continue;
            perror("[E1000-PT] WAIT");
            break;
        }
        if (c.count == last)
            continue;
        pthread_mutex_lock(&g_e1000_pt_mu);
        n.events++;
        sync_all();
        pending = true;
        void (*kick)(void) = bm_e1000_pt_irq_pending() ? notify : NULL;
        pthread_mutex_unlock(&g_e1000_pt_mu);
        if (kick)
            kick();
    }
    return NULL;
}
// Linux e1000e powers down PHY 1 on detach. A MAC reset alone can
// leave BMCR.PDOWN set even though STATUS reports link up on Fusion.
static bool phy_command(uint32_t op, uint16_t *data) {
    enum { MDIC = 0x20, READY = 1U << 28, ERROR = 1U << 30 };
    wr(MDIC, op | (1U << 21)); // PHY address 1, basic control register 0
    for (unsigned i = 0; i < 100; i++) {
        usleep(50);
        uint32_t value = rd(MDIC);
        if (value & READY) {
            *data = (uint16_t)value;
            return !(value & ERROR);
        }
    }
    return false;
}

static bool power_up_phy(void) {
    enum { READ = 2U << 26, WRITE = 1U << 26, PDOWN = 0x800, AUTONEG = 0x1200 };
    uint16_t control;
    if (!phy_command(READ, &control))
        return false;
    if (!(control & PDOWN))
        return true;
    if (!phy_command(WRITE | AUTONEG, &control))
        return false;
    usleep(50000);
    return phy_command(READ, &control) && !(control & PDOWN);
}

static bool reset(void) {
    wr(IMC, UINT32_MAX);
    wr(RCTL, 0);
    wr(TCTL, 8);
    (void)rd(STATUS);
    usleep(10000);
    wr(CTRL, rd(CTRL) | RST);
    (void)rd(STATUS);
    usleep(20000);
    for (int i = 0; i < 100; i++) {
        if (!(rd(CTRL) & RST)) {
            wr(IMC, UINT32_MAX);
            (void)rd(ICR);
            clear_state();
            n.psr = rd(PSRCTL);
            n.rctl = rd(RCTL);
            n.rfctl = rd(RFCTL);
            return true;
        }
        usleep(1000);
    }
    return false;
}
static bool match_e1000(const struct chimera_pci_dev *d) {
    return d->vendor == 0x8086 &&
           (d->device == 0x10d3 || d->device == 0x100f || d->device == 0x100e) &&
           d->class_code == 0x020000 && d->bar[0].len >= BAR &&
           !(d->bar[0].start & 4095) &&
           (!d->in_use || !strcmp(d->driver, "e1000e") || !strcmp(d->driver, "e1000"));
}
bool bm_e1000_pt_probe_host(int dev_fd, uint32_t *pci_id_out) {
    struct chimera_pci_list list = {0};
    if (dev_fd < 0 || ioctl(dev_fd, CHIMERA_IOC_SCAN_PCI, &list))
        return false;
    for (unsigned i = 0; i < list.count && i < CHIMERA_MAX_PCI_DEVS; i++) {
        struct chimera_pci_dev *d = &list.devs[i];
        if (!match_e1000(d))
            continue;
        if (pci_id_out)
            *pci_id_out = (uint32_t)d->vendor | ((uint32_t)d->device << 16);
        return true;
    }
    return false;
}
bool bm_e1000_pt_init(int fd, uint8_t *ram, uint64_t size, uint64_t pa, uint8_t *arena,
                      uint64_t shadow, uint64_t bytes) {
    struct chimera_pci_list list = {0};
    uint64_t phys_span = g_ram_packed ? g_ram_bytes_cfg : (bm_low(size) + bm_high(size));
    if (active || !ram || !size || !pa || !arena || !shadow || bytes < 4 * STRIDE ||
        ((pa | shadow | (uintptr_t)arena | (uintptr_t)ram) & 4095) || pa > UINT64_MAX - size ||
        shadow > UINT64_MAX - bytes || (shadow < pa + phys_span && pa < shadow + bytes) ||
        ioctl(fd, CHIMERA_IOC_SCAN_PCI, &list))
        return false;
    for (unsigned i = 0; i < list.count && i < CHIMERA_MAX_PCI_DEVS; i++) {
        struct chimera_pci_dev *d = &list.devs[i];
        if (!match_e1000(d))
            continue;
        struct chimera_bar_map b = {.domain = d->domain, .bus = d->bus, .dev = d->dev, .fn = d->fn,
                                    .pad = CHIMERA_BAR_MAP_F_UNBIND | CHIMERA_BAR_MAP_F_BUS_MASTER};
        if (ioctl(fd, CHIMERA_IOC_MAP_BAR, &b)) {
            perror("[E1000-PT] map");
            return false;
        }
        memset(&n, 0, sizeof(n));
        n.fd = fd;
        n.irq.domain = d->domain;
        n.irq.bus = d->bus;
        n.irq.dev = d->dev;
        n.irq.fn = d->fn;
        n.irq.op = CHIMERA_IRQ_OP_ENABLE;
        n.ram = ram;
        n.size = size;
        n.pa = pa;
        n.arena = arena;
        n.shadow = shadow;
        n.io = mmap(NULL, BAR, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.mmap_off);
        if (n.io == MAP_FAILED) {
            perror("[E1000-PT] mmap");
            irq_op(CHIMERA_IRQ_OP_RETURN_SHADOW);
            return false;
        }
        struct chimera_pci_cfg cfg = {.domain = d->domain, .bus = d->bus, .dev = d->dev, .fn = d->fn,
                                      .reg = 4, .size = 2};
        if (!reset() || !power_up_phy()) {
            fprintf(stderr, "[E1000-PT] reset failed\n");
            goto fail;
        }
        memset(arena, 0, 4 * STRIDE);
        config(d);
        if (ioctl(fd, CHIMERA_IOC_IRQ_CTL, &n.irq)) {
            perror("[E1000-PT] ENABLE");
            goto fail;
        }
        // Older modules implement masking only for HDA. Do not start
        // a level-triggered NIC with an ISR that cannot mask its line.
        if (irq_op(CHIMERA_IRQ_OP_UNMASK) || ioctl(fd, CHIMERA_IOC_PCI_CFG, &cfg) ||
            (cfg.val & (n.irq.pad ? 6 : 0x406)) != 6) {
            fprintf(stderr, "[E1000-PT] IRQ rearm or PCI command check failed (%#x)\n", cfg.val);
            irq_op(CHIMERA_IRQ_OP_DISABLE);
            goto fail;
        }
        pending = false;
        active = true;
        if (pthread_create(&n.thread, NULL, wait_irq, NULL)) {
            active = false;
            irq_op(CHIMERA_IRQ_OP_DISABLE);
            goto fail;
        }
        bm_pci_pt_exclude_bdf(d->domain, d->bus, d->dev, d->fn);
        fprintf(stderr, "[E1000-PT] ACTIVE %04x:%02x:%02x.%u (%04x:%04x)\n",
                d->domain, d->bus, d->dev, d->fn, d->vendor, d->device);
        return true;
    fail:
        munmap((void *)n.io, BAR);
        irq_op(CHIMERA_IRQ_OP_RETURN_SHADOW);
        return false;
    }
    return false;
}
// All vCPUs are parked. Drain the old waiter before discarding guest rings
// so a late interrupt cannot republish pending after the picker reset.
bool bm_e1000_pt_reset(void) {
    if (!atomic_exchange(&active, false))
        return true;
    pthread_join(n.thread, NULL);
    pthread_mutex_lock(&g_e1000_pt_mu);
    bool ok = reset() && power_up_phy();
    pending = false;
    n.addr = 0;
    memset(n.arena, 0, 4 * STRIDE);
    n.cfg[1] = 0x100000 | (command = 7);
    n.cfg[4] = bar0 = BM_E1000_BAR0_DEFAULT;
    n.cfg[5] = (bar1 = BM_E1000_BAR1_DEFAULT) | 1;
    if (irq_op(CHIMERA_IRQ_OP_DISABLE) || !ok || ioctl(n.fd, CHIMERA_IOC_IRQ_CTL, &n.irq) ||
        irq_op(CHIMERA_IRQ_OP_UNMASK))
        ok = false;
    if (ok) {
        active = true;
        if (pthread_create(&n.thread, NULL, wait_irq, NULL))
            active = ok = false;
    }
    if (!ok) {
        irq_op(CHIMERA_IRQ_OP_DISABLE);
        munmap((void *)n.io, BAR);
        irq_op(CHIMERA_IRQ_OP_RETURN_SHADOW);
    }
    pthread_mutex_unlock(&g_e1000_pt_mu);
    return ok;
}
void bm_e1000_pt_shutdown(void) {
    if (!atomic_exchange(&active, false))
        return;
    pthread_join(n.thread, NULL);
    pthread_mutex_lock(&g_e1000_pt_mu);
    if (!reset())
        fprintf(stderr, "[E1000-PT] reset timeout, DMA stop unconfirmed\n");
    irq_op(CHIMERA_IRQ_OP_UNMASK);
    irq_op(CHIMERA_IRQ_OP_DISABLE);
    pending = false;
    munmap((void *)n.io, BAR);
    irq_op(CHIMERA_IRQ_OP_RETURN_SHADOW);
    pthread_mutex_unlock(&g_e1000_pt_mu);
}
void bm_e1000_pt_dump_stats(void) {
    char line[512];
    pthread_mutex_lock(&g_e1000_pt_mu);
    snprintf(line, sizeof line, "[E1000-PT] active=%d IRQ=%u pending=%d TX=%u/%u RX=%u/%u errors=%u\n",
            (int)active, n.events, (int)pending, n.done[0], n.posted[0], n.done[1], n.posted[1],
            n.errors);
    pthread_mutex_unlock(&g_e1000_pt_mu);
    fputs(line, stderr);
}
void bm_e1000_pt_set_pci_state(uint16_t cmd_reg) {
    pthread_mutex_lock(&g_e1000_pt_mu);
    uint32_t old = command;
    command = (uint32_t)(cmd_reg & 0x407U);
    void (*kick)(void) = NULL;
    if ((old & 0x400U) && !(command & 0x400U) && bm_e1000_pt_irq_pending())
        kick = notify;
    pthread_mutex_unlock(&g_e1000_pt_mu);
    if (kick)
        kick();
}
void bm_e1000_pt_reset_guest(void) {
    if (!active) return;
    pthread_mutex_lock(&g_e1000_pt_mu);
    reset();
    power_up_phy();
    pending = false;
    n.addr = 0;
    memset(n.arena, 0, 4 * STRIDE);
    pthread_mutex_unlock(&g_e1000_pt_mu);
}
uint64_t bm_e1000_pt_reg_read(unsigned off, int s) {
    uint64_t result = UINT64_MAX;
    pthread_mutex_lock(&g_e1000_pt_mu);
    if (active && off < BAR && ((s == 8 && !(off & 7)) || valid(off, s))) {
        result = read_reg(off & ~3U);
        if (s == 8)
            result |= (uint64_t)read_reg(off + 4) << 32;
        else
            result = (result >> (8 * (off % 4))) & mask(s);
    }
    pthread_mutex_unlock(&g_e1000_pt_mu);
    return result;
}
void bm_e1000_pt_reg_write(unsigned off, int s, uint64_t v) {
    pthread_mutex_lock(&g_e1000_pt_mu);
    if (active && off < BAR && ((s == 8 && !(off & 7)) || valid(off, s))) {
        if (s < 4) {
            unsigned o = off & ~3U, shift = 8 * (off % 4);
            v = (v & mask(s)) << shift;
            if (queue(o) >= 0 || o == RCTL || o == RFCTL || o == PSRCTL || o == CTRL || o == TCTL ||
                o == ITR)
                v |= read_reg(o) & ~(mask(s) << shift);
        }
        if (s == 8 && (off == 0x3838 || off == 0x3938)) {
            n.ring[queue(off)].wb = v;
            write_reg(off, (uint32_t)v);
        } else {
            write_reg(off & ~3U, (uint32_t)v);
            if (s == 8)
                write_reg(off + 4, (uint32_t)(v >> 32));
        }
    }
    pthread_mutex_unlock(&g_e1000_pt_mu);
}
uint32_t bm_e1000_pt_io_reg_read(unsigned off, int s) {
    uint32_t result = UINT32_MAX;
    pthread_mutex_lock(&g_e1000_pt_mu);
    if (active && s == 4) {
        if (off == 0) result = n.addr;
        else if (off == 4 && n.addr < BAR && valid(n.addr, 4)) result = read_reg(n.addr & ~3U);
    }
    pthread_mutex_unlock(&g_e1000_pt_mu);
    return result;
}
void bm_e1000_pt_io_reg_write(unsigned off, int s, uint32_t v) {
    pthread_mutex_lock(&g_e1000_pt_mu);
    if (active && s == 4) {
        if (off == 0) n.addr = v;
        else if (off == 4 && n.addr < BAR && valid(n.addr, 4)) write_reg(n.addr & ~3U, v);
    }
    pthread_mutex_unlock(&g_e1000_pt_mu);
}
