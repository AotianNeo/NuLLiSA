#include "bm_pci_msi.h"
#include "../kmod/bm_ram_map.h"
// AHCI 0:2.0. Only the descriptor snapshots live outside guest RAM.
#include "bm_ahci_pt.h"
#include "bm_ahci.h"
#include "bm_pci_pt.h"
#include "chimeravm_el1.h"
#include <errno.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#define BM_DMA_DEVICE "AHCI"
#include "bm_dma_trace.h"

#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define BIT(i) (1U << (i))
enum {
    CAP = 0,
    GHC = 4,
    IS = 8,
    PI = 12,
    VS = 16,
    PORT = 0x100,
    STEP = 0x80,
    CLB = 0,
    FB = 8,
    PIS = 16,
    IE = 20,
    CMD = 24,
    TFD = 32,
    SIG = 36,
    SSTS = 40,
    SCTL = 44,
    SERR = 48,
    SACT = 52,
    CI = 56,
    SNTF = 60,
    FBS = 64,
    ST = 1,
    FRE = 16,
    FR = BIT(14),
    CR = BIT(15),
    TABLE = 4096,
    MAX_PRDT = (TABLE - 128) / 16
};
typedef struct {
    uint64_t clb, fb, pa;
    uint8_t *va;
    uint32_t issued, staged;
    bool clb_set, fb_set;
} Port;
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static atomic_bool active, pending;
static atomic_bool irq_wait_failed;
static _Atomic uint32_t bar, command;
static void (*notify)(void);
static struct {
    volatile uint32_t *io;
    size_t map_len;
    uint8_t *ram;
    uint64_t size, pa;
    Port ports[32];
    uint32_t mask, slots;
    unsigned submitted, completed, errors, events, notifications, coalesced;
    bool masked;
    int fd;
    struct chimera_irq_ctl irq;
    pthread_t thread;
} a;

static uint32_t rd(unsigned off) { return a.io[off / 4]; }
static void wr(unsigned off, uint32_t v) {
#ifdef AHCI_PT_TEST
    if (off == IS)
        v = rd(IS) & ~v; // emulate hardware W1C on the memory-backed BAR
#endif
    a.io[off / 4] = v;
}
static void pair(unsigned off, uint64_t v) {
    wr(off, v);
    wr(off + 4, v >> 32);
}
static unsigned base(unsigned p) { return PORT + p * STEP; }
static bool span(uint64_t g, uint64_t n) { return bm_span(g,n,a.size); }
static void fence_dma(void) { __asm__ volatile("dsb sy" ::: "memory"); }
static unsigned take(uint32_t *bits) {
    unsigned i = __builtin_ctz(*bits);
    *bits &= *bits - 1;
    return i;
}
static int irq_op(unsigned op) {
    struct chimera_irq_ctl c = a.irq;
    c.op = op;
    if (op == CHIMERA_IRQ_OP_UNMASK && a.irq.pad) return 0;
    int rc = ioctl(a.fd, CHIMERA_IOC_IRQ_CTL, &c);
    if (!rc && op == CHIMERA_IRQ_OP_ENABLE) a.irq.pad=c.pad;
    return rc;
}

// Snapshot each untrusted descriptor once. Never validate one fetch and
// publish another, even if a second vCPU changes the list during submission.
static bool prepare(Port *p, unsigned s) {
    uint32_t h[8];
    memcpy(h, a.ram + p->clb + 32 * s, sizeof h);
    unsigned n = h[0] >> 16, cfl = h[0] & 31;
    uint64_t ct = ((uint64_t)h[3] << 32) | (h[2] & ~127U);
    if (n > MAX_PRDT || cfl < 2 || cfl > 16 || !span(ct, 128 + 16 * n))
        return false;
    unsigned off = 1024 + s * TABLE;
    uint8_t *t = p->va + off;
    memcpy(t, a.ram + ct, 128);
    for (unsigned i = 0; i < n; i++) {
        uint32_t e[4];
        memcpy(e, a.ram + ct + 128 + i * 16, sizeof e);
        uint64_t g = ((uint64_t)e[1] << 32) | (e[0] & ~1U);
        if (!span(g, 1 + (e[3] & 0x3fffffU)))
            return false;
        uint64_t addr = device_dma(g,a.pa,a.size);
        e[0] = addr;
        e[1] = addr >> 32;
        memcpy(t + 128 + i * 16, e, sizeof e);
    }
    h[1] = 0;
    h[2] = p->pa + off;
    h[3] = (p->pa + off) >> 32;
    memcpy(p->va + s * 32, h, sizeof h);
    return true;
}

static void complete(unsigned i, uint32_t ci, uint32_t sact) {
    Port *p = &a.ports[i];
    p->staged &= sact;
    uint32_t done = p->issued & ~(ci | sact);
    if (!done)
        return;
    fence_dma();
    p->issued &= ~done;
    while (done) {
        unsigned off = take(&done) * 32 + 4;
        memcpy(a.ram + p->clb + off, p->va + off, 4);
        a.completed++;
    }
    __asm__ volatile("dsb ish" ::: "memory");
}

// Use the same hardware sample for polling and write-back. In particular,
// never return a newer cleared CI bit before its PRDBC has been published.
static uint32_t refresh(unsigned wanted) {
    uint32_t value = 0;
    for (uint32_t bits = a.mask; bits;) {
        unsigned i = take(&bits), b = base(i);
        if (!a.ports[i].issued && !a.ports[i].staged && wanted != b + CI && wanted != b + SACT)
            continue;
        uint32_t ci = rd(b + CI), sa = rd(b + SACT);
        complete(i, ci, sa);
        if (wanted == b + CI)
            value = ci;
        if (wanted == b + SACT)
            value = sa;
    }
    return value;
}
static void issue(unsigned i, unsigned reg, uint32_t v) {
    Port *p = &a.ports[i];
    unsigned b = base(i);
    uint32_t ci = rd(b + CI), sa = rd(b + SACT);
    complete(i, ci, sa);
    v &= ~(p->issued | ci);
    if (reg == SACT)
        v &= ~sa;
    if (!v)
        return;
    if (!p->clb_set || !span(p->clb, 1024) || !(command & 4) || (v & ~a.slots)) {
        a.errors++;
        return;
    }
    // SACT reserves a tag. Only CI makes the command executable. Keep the
    // validated snapshot stable across both doorbells.
    for (uint32_t bits = v & ~p->staged; bits;) {
        if (!prepare(p, take(&bits))) {
            a.errors++;
            return;
        }
    }
    if (reg == SACT)
        p->staged |= v;
    else {
        p->staged &= ~v;
        p->issued |= v;
        a.submitted += __builtin_popcount(v);
    }
    fence_dma();
    wr(b + reg, v);
}

typedef void (*Callback)(void);
// One refresh publishes all completed PRDBCs before the notification.
// Host IRQ counts are wakeups, not guest edges. Only guest MSI W1C can
// require a new edge while the controller level is still asserted.
enum ServiceReason { SAMPLE, HOST_IRQ, MSI_ACK };
static Callback service(enum ServiceReason reason) {
    uint32_t status = rd(IS) & a.mask;
    refresh(0);
    bool level = status && (rd(GHC) & 2) && (bm_msi_enabled(2) || !(command & 0x400));
    bool old = atomic_exchange(&pending, level);
    if (a.masked && !status) {
        if (irq_op(CHIMERA_IRQ_OP_UNMASK))
            a.errors++;
        else
            a.masked = false;
    }
    if (!level || !notify) return NULL;
    if (old && reason != MSI_ACK) {
        if (reason == HOST_IRQ) a.coalesced++;
        return NULL;
    }
    a.notifications++;
    return notify;
}
static void *wait_irq(void *arg) {
    fprintf(stderr,"[PT-IRQ] ahci host_msi=%u\n",(unsigned)a.irq.pad);
    bm_pin_worker(4);
    (void)arg;
    struct chimera_irq_ctl c = a.irq;
    c.op = CHIMERA_IRQ_OP_WAIT;
    c.timeout_ms = 500;
    while (active) {
        unsigned last = c.count;
        if (ioctl(a.fd, CHIMERA_IOC_IRQ_CTL, &c)) {
            if (errno == EINTR)
                continue;
            perror("[AHCI-PT] IRQ wait");
            atomic_store_explicit(&irq_wait_failed, true, memory_order_release);
            break;
        }
        if (last == c.count)
            continue;
        pthread_mutex_lock(&mu);
        a.events = c.count;
        a.masked = true;
        Callback cb = active ? service(HOST_IRQ) : NULL;
        pthread_mutex_unlock(&mu);
        if (cb)
            cb();
    }
    return NULL;
}
bool bm_ahci_pt_needs_poll(void) {
    return atomic_load_explicit(&irq_wait_failed, memory_order_acquire) && active;
}
void bm_ahci_pt_poll(void) {
    if (!bm_ahci_pt_needs_poll()) return;
    pthread_mutex_lock(&mu);
    Callback cb = bm_ahci_pt_needs_poll() ? service(SAMPLE) : NULL;
    pthread_mutex_unlock(&mu);
    if (cb)
        cb();
}
void bm_ahci_pt_set_irq_notify(Callback fn) {
    pthread_mutex_lock(&mu);
    notify = fn;
    bool kick = active && pending;
    if (kick && fn) a.notifications++;
    pthread_mutex_unlock(&mu);
    if (kick && fn)
        fn();
}
bool bm_ahci_pt_irq_pending(void) { return pending; }
bool bm_ahci_pt_active(void) { return active; }

// Never forward a global HBA reset to hidden disks. Stop only owned engines.
static bool stop(unsigned b, unsigned enable, unsigned running) {
    wr(b + CMD, rd(b + CMD) & ~enable);
    for (unsigned j = 0; j < 5000; j++) {
        if (!(rd(b + CMD) & running))
            return true;
        usleep(100);
    }
    return false;
}
static bool reset_ports(void) {
    wr(GHC, BIT(31));
    bool ok = true;
    for (uint32_t bits = a.mask; bits;) {
        unsigned i = take(&bits), b = base(i);
        Port *p = &a.ports[i];
        wr(b + IE, 0);
        if (!stop(b, ST, CR) || !stop(b, FRE, FR) || rd(b + CI) || rd(b + SACT)) {
            ok = false;
            continue;
        }
        // Refuse inherited FIS switching: it needs a 4 KiB receive area.
        if ((rd(CAP) & BIT(16)) && (rd(b + FBS) & 1)) {
            ok = false;
            continue;
        }
        fence_dma();
        wr(b + SERR, rd(b + SERR));
        wr(b + PIS, rd(b + PIS));
        pair(b + CLB, 0);
        pair(b + FB, 0);
        *p = (Port){.va = p->va, .pa = p->pa};
        memset(p->va, 0, 1024);
    }
    wr(IS, rd(IS) & a.mask);
    return ok;
}
static uint32_t read_reg(unsigned o) {
    // Hide enclosure management, CCC and port multiplier/FIS switching.
    if (o == CAP)
        return (rd(CAP) | BIT(31)) & ~(BIT(6) | BIT(7) | BIT(16) | BIT(17));
    if (o == PI)
        return rd(PI) & a.mask;
    if (o == IS) {
        uint32_t v = rd(IS) & a.mask;
        refresh(0);
        return v;
    }
    if (o == VS || o == GHC)
        return rd(o);
    if (o < PORT || o >= base(32))
        return 0;
    unsigned i = (o - PORT) / STEP, r = (o - PORT) % STEP;
    if (!(a.mask & BIT(i)))
        return 0;
    Port *p = &a.ports[i];
    if (r < PIS)
        return (r < FB ? p->clb : p->fb) >> ((r & 4) * 8);
    if (r == CI || r == SACT)
        return refresh(o);
    if (r == PIS) {
        uint32_t v = rd(o);
        refresh(0);
        return v;
    }
    switch (r) {
    case IE:
    case CMD:
    case TFD:
    case SIG:
    case SSTS:
    case SCTL:
    case SERR:
    case SNTF:
        return rd(o);
    default:
        return 0;
    }
}
static void write_reg(unsigned o, uint32_t v, uint32_t mask) {
    if (o == IS) {
        wr(IS, v & a.mask);
        return;
    }
    if (o == GHC) {
        if (v & 1) {
            if (!reset_ports())
                a.errors++;
        } else
            wr(GHC, BIT(31) | (((rd(GHC) & ~mask) | v) & 2));
        return;
    }
    if (o < PORT || o >= base(32))
        return;
    unsigned i = (o - PORT) / STEP, r = (o - PORT) % STEP, b = base(i);
    if (!(a.mask & BIT(i)))
        return;
    Port *p = &a.ports[i];
    if (r < PIS) {
        bool fis = r >= FB;
        if (rd(b + CMD) & (fis ? (FRE | FR) : (ST | CR)))
            return;
        if (!fis) {
            refresh(0);
            if (p->issued || p->staged)
                return;
        }
        uint64_t *addr = fis ? &p->fb : &p->clb;
        unsigned shift = (r & 4) * 8;
        *addr = ((*addr & ~((uint64_t)mask << shift)) | ((uint64_t)v << shift)) &
                ~(fis ? 255ULL : 1023ULL);
        if (fis) {
            p->fb_set = span(p->fb, 256);
            pair(b + FB, p->fb_set ? device_dma(p->fb,a.pa,a.size) : 0);
        } else {
            p->clb_set = span(p->clb, 1024);
            pair(b + CLB, p->pa);
        }
        return;
    }
    switch (r) {
    case CI:
    case SACT:
        issue(i, r, v);
        break;
    case PIS:
    case SERR:
    case SNTF:
        wr(o, v);
        break;
    case IE:
    case SCTL:
    case CMD:
        v = (rd(o) & ~mask) | v;
        if (r == CMD) {
            if (!p->fb_set || !(command & 4))
                v &= ~FRE;
            if (!p->clb_set || !(v & FRE))
                v &= ~ST;
            v &= ~BIT(17); // no port multiplier
            fence_dma();
        }
        wr(o, v);
        if (r == CMD && !(v & ST)) {
            complete(i, rd(b + CI), rd(b + SACT));
            p->staged = 0;
        } else if (r == SCTL && (v & 15) == 1) {
            p->staged = p->issued = 0;
        }
        break;
    }
}
static uint32_t lanes(unsigned off, int n) {
    if (n == 4 && !(off & 3))
        return UINT32_MAX;
    if (n == 2 && !(off & 1))
        return 0xffff;
    return n == 1 ? 255 : 0;
}
uint64_t bm_ahci_pt_bar5_addr(void) { return bar; }
bool bm_ahci_pt_mmio_hit(uint64_t g) {
    uint32_t b = bar;
    return active && b && (command & 2) && g - b < BM_AHCI_BAR5_SIZE;
}
uint64_t bm_ahci_pt_mmio_read(uint64_t g, int n) {
    pthread_mutex_lock(&mu);
    uint64_t v = 0;
    if (bm_ahci_pt_mmio_hit(g)) {
        unsigned o = g - bar;
        if (n == 8 && !(o & 7)) {
            v = read_reg(o);
            v |= (uint64_t)read_reg(o + 4) << 32;
        } else if (lanes(o, n))
            v = (read_reg(o & ~3U) >> ((o & 3) * 8)) & lanes(o, n);
    }
    pthread_mutex_unlock(&mu);
    return v;
}
void bm_ahci_pt_mmio_write(uint64_t g, int n, uint64_t v) {
    pthread_mutex_lock(&mu);
    Callback cb = NULL;
    if (bm_ahci_pt_mmio_hit(g)) {
        unsigned o = g - bar, s = (o & 3) * 8;
        if (n == 8 && !(o & 7)) {
            write_reg(o, v, UINT32_MAX);
            write_reg(o + 4, v >> 32, UINT32_MAX);
        } else if (lanes(o, n))
            write_reg(o & ~3U, (v & lanes(o, n)) << s, lanes(o, n) << s);
        else
            goto out;
        // Single MSI must retrigger for ports still pending after W1C (AHCI 10.7.2.1).
        if ((o & ~3U) == IS || (o & ~3U) == GHC || (n == 8 && !o))
            cb = service((o & ~3U) == IS && ((uint32_t)(v << s) & a.mask) &&
                         bm_msi_enabled(2) ? MSI_ACK : SAMPLE);
    }
out:
    pthread_mutex_unlock(&mu);
    if (cb)
        cb();
}
uint32_t bm_ahci_pt_pci_read(uint32_t reg, int n) {
    uint32_t v = 0;
    switch (reg & ~3U) {
    case 0:
    case 0x2c:
        v = 0x29228086;
        break;
    case 4:
        v = command | 0x100000;
        break;
    case 8:
        v = 0x01060102;
        break;
    case 0x24:
        v = bar;
        break;
    case 0x34: v = 0x80; break;
    case 0x3c:
        v = 0x100 | BM_AHCI_PT_GSI;
        break;
    }
    return (v >> ((reg & 3) * 8)) & lanes(reg, n);
}
void bm_ahci_pt_pci_write(uint32_t reg, int n, uint32_t v) {
    unsigned s = (reg & 3) * 8;
    uint32_t m = lanes(reg, n) << s;
    v = (v << s) & m;
    pthread_mutex_lock(&mu);
    Callback cb = NULL;
    if (active) {
        if ((reg & ~3U) == 4) {
            command = ((command & ~m) | v) & 0x407;
            cb = service(SAMPLE);
        } else if ((reg & ~3U) == 0x24)
            bar = ((bar & ~m) | v) & ~(BM_AHCI_BAR5_SIZE - 1);
    }
    pthread_mutex_unlock(&mu);
    if (cb)
        cb();
}
bool bm_ahci_pt_host_bdf(uint32_t *dom, uint8_t *bus, uint8_t *dev, uint8_t *fn) {
    pthread_mutex_lock(&mu);
    bool ok = active;
    if (ok) {
        if (dom)
            *dom = a.irq.domain;
        if (bus)
            *bus = a.irq.bus;
        if (dev)
            *dev = a.irq.dev;
        if (fn)
            *fn = a.irq.fn;
    }
    pthread_mutex_unlock(&mu);
    return ok;
}

static bool layout(uint8_t *arena, uint64_t pa, uint64_t bytes, uint32_t mask) {
    a.mask = rd(PI) & mask & ~1U;
    unsigned count = __builtin_popcount(a.mask);
    uint32_t cap = rd(CAP);
    if (!count || count > 8 || bytes < count * BM_AHCI_PT_PORT_BYTES || !(cap & BIT(31)))
        return false;
    a.slots = UINT32_MAX >> (31 - ((cap >> 8) & 31));
    for (uint32_t bits = a.mask; bits;) {
        Port *p = &a.ports[take(&bits)];
        p->va = arena;
        p->pa = pa;
        arena += BM_AHCI_PT_PORT_BYTES;
        pa += BM_AHCI_PT_PORT_BYTES;
    }
    return true;
}
static struct chimera_pci_dev *select_hba(struct chimera_pci_list *list) {
    struct chimera_pci_dev *only = NULL;
    unsigned count = 0;
    for (unsigned i = 0; i < list->count; i++) {
        struct chimera_pci_dev *d = &list->devs[i];
        if (d->class_code != 0x010601)
            continue;
        if (!d->domain && !d->bus && d->dev == 0x11 && !d->fn && d->vendor == 0x15ad &&
            d->device == 0x07e0)
            return d;
        only = d;
        count++;
    }
    return count == 1 ? only : NULL;
}
bool bm_ahci_pt_probe_host(int fd) {
    struct chimera_pci_list list = {0};
    if (ioctl(fd, CHIMERA_IOC_SCAN_PCI, &list))
        return false;
    struct chimera_pci_dev *d = select_hba(&list);
    // The backend maps ports only on this controller.
    return d && !d->domain && !d->bus && d->dev == 0x11 && !d->fn &&
           d->bar[5].len >= PORT && !(d->bar[5].start & 4095) &&
           (!d->in_use || !strcmp(d->driver, "ahci"));
}
bool bm_ahci_pt_init(int fd, uint8_t *ram, uint64_t size, uint64_t pa, uint8_t *arena,
                     uint64_t shadow, uint64_t bytes, uint32_t mask) {
    struct chimera_pci_list list = {0};
    if ((bm_ahci_pci_read(4, 2) & 6) != 6) {
        fprintf(stderr, "[AHCI-PT] MEM/BME disabled, retaining software HBA\n");
        return false;
    }
    mask &= ~1U;
    if (active || !ram || !arena || !size || !pa || !shadow || !mask ||
        __builtin_popcount(mask) > 8 || bytes < BM_AHCI_PT_PORT_BYTES || (pa & 255) ||
        (shadow & 1023) || pa > UINT64_MAX - size || shadow > UINT64_MAX - bytes ||
        (shadow < pa + (bm_low(size) + bm_high(size)) && pa < shadow + bytes) || ioctl(fd, CHIMERA_IOC_SCAN_PCI, &list))
        return false;
    struct chimera_pci_dev *d = select_hba(&list);
    if (!d || d->bar[5].len < PORT || (d->bar[5].start & 4095) ||
        (d->in_use && strcmp(d->driver, "ahci")))
        return false;
    struct chimera_bar_map b = {.domain = d->domain,
                                .bus = d->bus,
                                .dev = d->dev,
                                .fn = d->fn,
                                .bar_idx = 5,
                                .pad = CHIMERA_BAR_MAP_F_UNBIND | CHIMERA_BAR_MAP_F_BUS_MASTER};
    b.pad |= CHIMERA_BAR_MAP_F_ALLOW_AHCI_UNBIND;
    if (ioctl(fd, CHIMERA_IOC_MAP_BAR, &b)) {
        perror("[AHCI-PT] map");
        return false;
    }
    a = (__typeof__(a)){.fd = fd,
                        .ram = ram,
                        .size = size,
                        .pa = pa,
                        .irq = {.domain = b.domain, .bus = b.bus, .dev = b.dev, .fn = b.fn}};
    size_t len = d->bar[5].len < BM_AHCI_BAR5_SIZE ? d->bar[5].len : BM_AHCI_BAR5_SIZE;
    a.map_len = len;
    a.io = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.mmap_off);
    if (a.io == MAP_FAILED)
        goto restore;
    if (!layout(arena, shadow, bytes, mask) || a.mask != mask || base(32 - __builtin_clz(a.mask)) > len)
        goto unmap;
    // Keep PxSIG intact. Already stopped Linux engines need no COMRESET.
    wr(GHC, BIT(31));
    if (!(rd(GHC) & BIT(31)))
        goto unmap;
    for (uint32_t bits = a.mask; bits;) {
        unsigned b0 = base(take(&bits));
        if ((rd(b0 + SSTS) & 15) != 3 || rd(b0 + SIG) == UINT32_MAX)
            goto unmap;
    }
    if (!reset_ports()) {
        fprintf(stderr, "[AHCI-PT] could not quiesce selected ports\n");
        goto unmap;
    }
    if (irq_op(CHIMERA_IRQ_OP_ENABLE)) {
        perror("[AHCI-PT] IRQ enable");
        goto unmap;
    }
    struct chimera_pci_cfg cfg = {
        .domain = b.domain, .bus = b.bus, .dev = b.dev, .fn = b.fn, .reg = 4, .size = 2};
    // Host MSI disables legacy INTx. Both modes require memory decoding and DMA.
    if (irq_op(CHIMERA_IRQ_OP_UNMASK) || ioctl(fd, CHIMERA_IOC_PCI_CFG, &cfg) ||
        (cfg.val & 6) != 6)
        goto disable;
    bar = bm_ahci_pci_read(0x24, 4);
    command = bm_ahci_pci_read(4, 2);
    fprintf(stderr, "[AHCI-PT] inherited BAR5=%#x command=%#x\n", bar, command);
    pending = false;
    irq_wait_failed = false;
    active = true;
    if (pthread_create(&a.thread, NULL, wait_irq, NULL)) {
        active = false;
        goto disable;
    }
    bm_pci_pt_exclude_bdf(b.domain, b.bus, b.dev, b.fn);
    fprintf(stderr, "[AHCI-PT] %04x:%02x:%02x.%u -> 0:2.0 PI=%#x INTx GSI=11\n", b.domain, b.bus,
            b.dev, b.fn, a.mask);
    return true;
disable:
    irq_op(CHIMERA_IRQ_OP_DISABLE);
unmap:
    munmap((void *)a.io, len);
restore:
    irq_op(CHIMERA_IRQ_OP_RETURN_SHADOW);
    return false;
}
void bm_ahci_pt_shutdown(void) {
    if (!atomic_exchange(&active, false))
        return;
    pthread_join(a.thread, NULL);
    pthread_mutex_lock(&mu);
    bool stopped = reset_ports();
    if (!stopped)
        fprintf(stderr, "[AHCI-PT] DMA stop failed, retain DMA memory until device teardown\n");
    irq_op(CHIMERA_IRQ_OP_DISABLE);
    munmap((void *)a.io, a.map_len);
    if (stopped && irq_op(CHIMERA_IRQ_OP_RETURN_SHADOW)) perror("[AHCI-PT] rebind");
    pending = false;
    notify = NULL;
    pthread_mutex_unlock(&mu);
}
void bm_ahci_pt_dump_stats(void) {
    char line[512];
    pthread_mutex_lock(&mu);
    bool enabled = active;
    if (enabled)
        snprintf(line, sizeof line, "[AHCI-PT] PI=%#x submitted=%u completed=%u irq=%u errors=%u notify=%u coalesced=%u\n", a.mask,
                a.submitted, a.completed, a.events, a.errors, a.notifications, a.coalesced);
    pthread_mutex_unlock(&mu);
    if (enabled) fputs(line, stderr);
}
