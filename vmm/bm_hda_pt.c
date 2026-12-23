#include "bm_pci_msi.h"
#include "../kmod/bm_ram_map.h"
// Coherent, identity DMA only. Keep host addresses private to the controller.
#include "bm_hda_pt.h"
#include "bm_pci_pt.h"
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

enum { BAR = 16384, MAX_SD = 30, STRIDE = 4096 };
typedef struct {
    uint64_t addr;
    uint32_t len, ioc;
} Entry;
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static struct {
    volatile uint8_t *io;
    uint8_t *ram, *arena;
    uint64_t size, pa, shadow, base[3 + MAX_SD];
    uint32_t pci_id;
    unsigned streams, sync, errors, events, output;
    int fd;
    struct chimera_irq_ctl irq;
    pthread_t thread;
    void (*notify)(void);
    atomic_bool active, pending;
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
static bool span(uint64_t a, uint64_t len) { return bm_span(a,len,h.size); }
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
static bool snapshot(unsigned i) {
    unsigned s = sd(i), count = 1 + (rd(s + 12, 2) & 255);
    uint64_t a = h.base[i + 3] & ~127ULL, total = 0;
    if (!a || !span(a, count * sizeof(Entry)))
        return false;
    Entry *dst = (Entry *)(h.arena + i * STRIDE);
    memcpy(dst, h.ram + a, count * sizeof(Entry));
    for (unsigned j = 0; j < count; j++) {
        Entry e = dst[j];
        if (!span(e.addr, e.len))
            return false;
        total += e.len;
        e.addr = device_dma(e.addr,h.pa,h.size);
        e.ioc &= 1;
        dst[j] = e;
    }
    if (total != rd(s + 8, 4))
        return false;
    __asm__ volatile("dsb sy" ::: "memory");
    h.sync++;
    return true;
}
static void program(unsigned k, unsigned o) {
    uint64_t a = 0;
    if (address_ok(k)) {
        a = k < 3 ? device_dma(h.base[k] & ~127ULL,h.pa,h.size) : h.shadow + (k - 3) * STRIDE;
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
    pthread_mutex_unlock(&mu);
    return v;
}
static void write_locked(unsigned o, int n, uint64_t v) {
    int k = pair(o);
    if (k >= 0) {
        if ((k < 2 && (rd(0x4c + 16 * k, 1) & 2)) || (k >= 3 && (rd(sd(k - 3), 1) & 2)))
            return;
        unsigned shift = (o & 7) * 8;
        uint64_t mask = (UINT64_MAX >> (64 - n * 8)) << shift;
        h.base[k] = ((h.base[k] & ~mask) | ((v << shift) & mask)) & (~127ULL | (k == 2));
        program(k, o & ~7U);
        return;
    }
    // Limit writes to standard controller and stream registers.
    if (o >= sd(h.streams))
        return;
    if (o == 8 && !(v & 1)) {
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
        unsigned i = (o - 0x80) / 32, s = sd(i);
        bool running = rd(s, 1) & 2;
        if (running && o >= s + 8)
            return;
        if (o == s && (v & 2) && !running) {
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
void bm_hda_shutdown(void) {
    if (!atomic_exchange(&h.active, false))
        return;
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
            "[HDA-PT] gctl=%#x intsts=%#x sd%u_ctl=%#x lpib=%u alias=%u cbl=%u bdl_sync=%u irq=%u "
            "err=%u\n",
            (unsigned)rd(8, 4), (unsigned)rd(36, 4), h.output, (unsigned)rd(s, 4) & 0xffffff,
            (unsigned)rd(s + 4, 4), (unsigned)rd(s + 0x2004, 4), (unsigned)rd(s + 8, 4), h.sync,
            h.events, h.errors);
    snprintf(line + strlen(line), sizeof line - strlen(line),"[HDA-CLOCK] WALCLK=%u DPLBASE=%#llx\n",(unsigned)rd(0x30,4),(unsigned long long)h.base[2]);
    pthread_mutex_unlock(&mu);
    fputs(line, stderr);
}
