#include "../kmod/bm_ram_map.h"
/*
 * bm_pci_pt.c — Generic host PCI auto-discovery and safe BAR MMIO passthrough
 * engine for ChimeraVM-Linux.
 *
 * Uses the exact ioctl ABI from ../kmod/chimeravm_el1.h:
 *   CHIMERA_IOC_SCAN_PCI (5), CHIMERA_IOC_PCI_CFG (6), CHIMERA_IOC_MAP_BAR (7).
 *
 * Safety invariants (VMware Fusion ARM64 exposes zero SMMU/IOMMU):
 *   - Protected host drivers (ahci, vmwgfx, pcieport, nvme, virtio-pci,
 *     simple-framebuffer) are NEVER unbound automatically or via --pt-bdf.
 *   - Unbound non-bridge PCI devices with fitting MMIO BARs are auto-mapped
 *     to guest slots 0:5.0+ inside [0xE0000000, 0xF0000000).
 *   - Opt-in devices still claimed by a protected host driver fall back to
 *     read-only MMIO proxy mode (writes blocked, BusMaster cleared in virtual
 *     PCI Command register) so live console/boot storage cannot be corrupted.
 */
#include "bm_pci_pt.h"
#include "fb_console.h"
#include "../kmod/chimeravm_el1.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

/* Linux include/linux/ioport.h resource flags (matches kernel bar[i].flags). */
#define PT_IORES_IO       0x00000100U
#define PT_IORES_MEM      0x00000200U
#define PT_IORES_PREFETCH 0x00002000U
#define PT_IORES_MEM_64   0x00100000U

/* SVGA3 (15ad:0406) DMA-triggering BAR0 register offsets (vmwgfx_drv.c). */
#define SVGA_VENDOR_ID        0x15ADU
#define SVGA3_DEVICE_ID       0x0406U
#define SVGA_REG_IRQMASK_OFF  (33U * 4U)
#define SVGA_REG_CMD_LO_OFF   (48U * 4U)
#define SVGA_REG_CMD_HI_OFF   (49U * 4U)
#define SVGA_REG_IRQSTAT_OFF  (82U * 4U)

#define PT_MAX_OPTIN 16
#define PT_MAX_SLOTS 16

typedef struct {
    uint32_t domain;
    uint8_t  bus, dev, fn;
    bool     has_domain;
} PtOptin;

typedef struct {
    bool     active;
    bool     is_64;
    bool     prefetch;
    bool     probe_mode;
    uint8_t  bar_idx;
    uint64_t phys_start;
    uint64_t len;
    uint64_t aligned_size;
    uint64_t guest_gpa;
    uint64_t guest_gpa_default;
    void    *mmap_base;
    size_t   mmap_len;
    volatile uint8_t *host_va;
} PtBar;

typedef struct {
    bool     active;
    bool     host_protected;
    bool     is_svga3;
    uint8_t  guest_bus, guest_dev, guest_fn;
    uint8_t  guest_irq;
    uint16_t cmd_reg;
    struct chimera_pci_dev host;
    PtBar    bars[6];
    int      mapped_bars;
    uint64_t mmio_reads;
    uint64_t mmio_writes;
    uint64_t blocked_writes;
    bool     warned_ro;
} PtSlot;

static int      g_dev_fd = -1;
static uint8_t *g_ram = NULL;
static uint64_t g_ram_size = 0;
static uint64_t g_ram_pa = 0;
static uint64_t g_page_size = 4096ULL;
static int      g_host_count = 0;
static int      g_slot_count = 0;
static int      g_total_bar_maps = 0;
static uint64_t g_gpa_cursor = BM_PCI_PT_GPA_BASE;
typedef struct { uint64_t lo, hi; } PtRange;
static PtOptin  g_optin[PT_MAX_OPTIN];
static int      g_optin_count = 0;
static PtOptin  g_excl[PT_MAX_OPTIN];
static int      g_excl_count = 0;
static PtRange  g_rsvd[8];
static int      g_rsvd_count = 0;
static PtSlot   g_slots[PT_MAX_SLOTS];

static uint64_t round_up_pow2(uint64_t v) {
    if (v <= g_page_size) return g_page_size;
    v--;
    v |= v >> 1;
    v |= v >> 2;
    v |= v >> 4;
    v |= v >> 8;
    v |= v >> 16;
    v |= v >> 32;
    return v + 1ULL;
}

static uint64_t align_up(uint64_t v, uint64_t align) {
    return (v + align - 1ULL) & ~(align - 1ULL);
}

static const char *classify_pci(const struct chimera_pci_dev *d) {
    uint8_t base = (uint8_t)(d->class_code >> 16);
    uint8_t sub  = (uint8_t)(d->class_code >> 8);
    uint8_t pi   = (uint8_t)(d->class_code & 0xFFU);
    if (d->vendor == SVGA_VENDOR_ID && d->device == SVGA3_DEVICE_ID) return "GPU/SVGA3";
    if (d->vendor == SVGA_VENDOR_ID && d->device == 0x0405U) return "GPU/SVGA2";
    if (base == 0x03U) return "GPU";
    if (base == 0x02U) return "NIC";
    if (base == 0x01U && sub == 0x06U) return "AHCI";
    if (base == 0x01U && sub == 0x08U) return "NVMe";
    if (base == 0x01U) return "Storage";
    if (base == 0x0CU && sub == 0x03U && pi == 0x30U) return "xHCI";
    if (base == 0x0CU && sub == 0x03U) return "USB";
    if (base == 0x04U && sub == 0x03U) return "HDA";
    if (base == 0x06U) return "Bridge";
    return "Other";
}

static bool is_protected_driver(const char *drv) {
    static const char *const k_prot[] = {
        "ahci", "vmwgfx", "pcieport", "nvme", "virtio-pci", "simple-framebuffer", NULL
    };
    if (!drv || !drv[0]) return false;
    for (int i = 0; k_prot[i]; i++) {
        if (strcmp(drv, k_prot[i]) == 0) return true;
    }
    return false;
}

static bool is_optin_match(const struct chimera_pci_dev *d) {
    for (int i = 0; i < g_optin_count; i++) {
        const PtOptin *o = &g_optin[i];
        if (o->has_domain && o->domain != d->domain) continue;
        if (o->bus == d->bus && o->dev == d->dev && o->fn == d->fn) return true;
    }
    return false;
}

static bool is_excluded(const struct chimera_pci_dev *d) {
    for (int i = 0; i < g_excl_count; i++) {
        const PtOptin *o = &g_excl[i];
        if (o->has_domain && o->domain != d->domain) continue;
        if (o->bus == d->bus && o->dev == d->dev && o->fn == d->fn) return true;
    }
    return false;
}

void bm_pci_pt_exclude_bdf(uint32_t domain, uint8_t bus, uint8_t dev, uint8_t fn) {
    if (g_excl_count >= PT_MAX_OPTIN) return;
    PtOptin o = { .domain = domain, .bus = bus, .dev = dev, .fn = fn, .has_domain = true };
    g_excl[g_excl_count++] = o;
}

void bm_pci_pt_reserve_gpa(uint64_t lo, uint64_t hi) {
    if (g_rsvd_count >= 8 || hi <= lo) return;
    g_rsvd[g_rsvd_count].lo = lo;
    g_rsvd[g_rsvd_count].hi = hi;
    g_rsvd_count++;
}

/* Guest-to-host physical translation helper for contiguous CMA RAM. */
static uint64_t pt_gpa_to_hpa(uint64_t gpa) {
    if (!g_ram_pa || gpa >= g_ram_size) return 0;
    return bm_dma(gpa,g_ram_pa,g_ram_size);
}

static uint8_t irq_for_guest_dev(uint8_t guest_dev) {
    /* Matches DSDT _PRT routing: 0:5.0 -> GSI 10, 0:6.0 -> GSI 11, 0:7.0 -> GSI 5. */
    switch (guest_dev) {
    case 5: return 10;
    case 6: return 11;
    case 7: return 5;
    default: return (uint8_t)((guest_dev % 3 == 0) ? 11 : ((guest_dev % 3 == 1) ? 5 : 10));
    }
}

static int host_cfg_read(const struct chimera_pci_dev *d, uint32_t reg, int size, uint32_t *out) {
    if (g_dev_fd < 0 || (size != 1 && size != 2 && size != 4) || (reg + (uint32_t)size) > 4096U)
        return -EINVAL;
    uint32_t aligned = reg & ~3U;
    int shift = (int)((reg & 3U) * 8U);
    struct chimera_pci_cfg cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.domain = d->domain;
    cfg.bus = d->bus;
    cfg.dev = d->dev;
    cfg.fn = d->fn;
    cfg.size = 4;
    cfg.reg = aligned;
    cfg.is_write = 0;
    if (ioctl(g_dev_fd, CHIMERA_IOC_PCI_CFG, &cfg) != 0) return -errno;
    uint32_t v = cfg.val >> shift;
    if (size == 1) v &= 0xFFU;
    else if (size == 2) v &= 0xFFFFU;
    *out = v;
    return 0;
}

static bool bar_window_valid(uint64_t base, uint64_t size, const PtBar *self) {
    if (size == 0 || (base & (size - 1ULL)) != 0) return false;
    if (base < BM_PCI_PT_GPA_BASE || base + size > BM_PCI_PT_GPA_LIMIT || base + size < base)
        return false;
    for (int i = 0; i < g_rsvd_count; i++) {
        if (base < g_rsvd[i].hi && base + size > g_rsvd[i].lo)
            return false;
    }
    for (int s = 0; s < g_slot_count; s++) {
        for (int i = 0; i < 6; i++) {
            const PtBar *b = &g_slots[s].bars[i];
            if (!b->active || b == self || b->guest_gpa == 0) continue;
            if (base < b->guest_gpa + b->aligned_size && base + size > b->guest_gpa)
                return false;
        }
    }
    return true;
}

static void log_host_dev(const struct chimera_pci_dev *d) {
    char bar_buf[384];
    int pos = 0;
    bar_buf[0] = '\0';
    for (int i = 0; i < 6; i++) {
        const struct chimera_pci_bar *b = &d->bar[i];
        if (b->len == 0) continue;
        const char *tag = (b->flags & PT_IORES_IO) ? "IO" :
                          ((b->flags & PT_IORES_MEM_64) ? "M64" : "M32");
        const char *pref = (b->flags & PT_IORES_PREFETCH) ? "P" : "";
        int n = snprintf(bar_buf + pos, sizeof(bar_buf) - (size_t)pos,
                         " BAR%d=%s%s:0x%llx/0x%llx", i, tag, pref,
                         (unsigned long long)b->start, (unsigned long long)b->len);
        if (n > 0 && pos + n < (int)sizeof(bar_buf)) pos += n;
        else break;
    }
    fprintf(stderr,
            "[PCI-PT] %04x:%02x:%02x.%u %04x:%04x class=%06x(%s) drv=%s in_use=%u%s IRQ=%u\n",
            d->domain, d->bus, d->dev, d->fn,
            d->vendor, d->device, d->class_code, classify_pci(d),
            d->driver[0] ? d->driver : "-", d->in_use,
            bar_buf, d->irq);
}

void bm_pci_pt_add_optin(const char *bdf) {
    if (!bdf || !bdf[0] || g_optin_count >= PT_MAX_OPTIN) return;
    unsigned dom = 0, bus = 0, dev = 0, fn = 0;
    PtOptin o;
    memset(&o, 0, sizeof(o));
    if (sscanf(bdf, "%x:%x:%x.%x", &dom, &bus, &dev, &fn) == 4) {
        o.domain = dom;
        o.has_domain = true;
    } else if (sscanf(bdf, "%x:%x.%x", &bus, &dev, &fn) == 3) {
        o.has_domain = false;
    } else {
        fprintf(stderr, "[PCI-PT] ignoring malformed opt-in BDF '%s'\n", bdf);
        return;
    }
    if (bus > 255U || dev > 31U || fn > 7U) {
        fprintf(stderr, "[PCI-PT] ignoring out-of-range opt-in BDF '%s'\n", bdf);
        return;
    }
    o.bus = (uint8_t)bus;
    o.dev = (uint8_t)dev;
    o.fn  = (uint8_t)fn;
    g_optin[g_optin_count++] = o;
    fprintf(stderr, "[PCI-PT] opt-in registered: %s\n", bdf);
}

static bool map_slot_bar(PtSlot *slot, int bar_idx, bool request_unbind) {
    if (g_total_bar_maps >= CHIMERA_MAX_BAR_MAPS) {
        fprintf(stderr, "[PCI-PT] BAR map limit (%d) reached; skipping %02x:%02x.%u BAR%d\n",
                CHIMERA_MAX_BAR_MAPS, slot->host.bus, slot->host.dev, slot->host.fn, bar_idx);
        return false;
    }
    const struct chimera_pci_bar *hb = &slot->host.bar[bar_idx];
    if (!(hb->flags & PT_IORES_MEM) || hb->start == 0 || hb->len == 0) return false;

    uint64_t asize = round_up_pow2(hb->len);
    uint64_t candidate = align_up(g_gpa_cursor, asize);
    for (int pass = 0; pass < g_rsvd_count + 1; pass++) {
        bool bumped = false;
        for (int i = 0; i < g_rsvd_count; i++) {
            if (candidate < g_rsvd[i].hi && candidate + asize > g_rsvd[i].lo) {
                candidate = align_up(g_rsvd[i].hi, asize);
                bumped = true;
            }
        }
        if (!bumped) break;
    }
    if (candidate + asize > BM_PCI_PT_GPA_LIMIT || candidate + asize < candidate) {
        fprintf(stderr, "[PCI-PT] GPA window exhausted for %02x:%02x.%u BAR%d (size=0x%llx)\n",
                slot->host.bus, slot->host.dev, slot->host.fn, bar_idx,
                (unsigned long long)asize);
        return false;
    }

    struct chimera_bar_map req;
    memset(&req, 0, sizeof(req));
    req.domain  = slot->host.domain;
    req.bus     = slot->host.bus;
    req.dev     = slot->host.dev;
    req.fn      = slot->host.fn;
    req.bar_idx = (uint8_t)bar_idx;
    req.pad     = request_unbind ? CHIMERA_BAR_MAP_F_UNBIND : 0U;

    if (ioctl(g_dev_fd, CHIMERA_IOC_MAP_BAR, &req) != 0) {
        int err = errno;
        if (request_unbind && err == EBUSY) {
            /* Protected host driver: fall back to read-only MMIO proxy without unbinding. */
            slot->host_protected = true;
            req.pad = 0U;
            if (ioctl(g_dev_fd, CHIMERA_IOC_MAP_BAR, &req) != 0) {
                fprintf(stderr, "[PCI-PT] MAP_BAR %02x:%02x.%u BAR%d proxy failed: %s\n",
                        req.bus, req.dev, req.fn, bar_idx, strerror(errno));
                return false;
            }
        } else {
            fprintf(stderr, "[PCI-PT] MAP_BAR %02x:%02x.%u BAR%d failed: %s\n",
                    req.bus, req.dev, req.fn, bar_idx, strerror(err));
            return false;
        }
    }
    if (req.is_io || req.len == 0) return false;

    uint64_t sub_off = req.phys_start & (g_page_size - 1ULL);
    size_t   map_len = (size_t)align_up(sub_off + req.len, g_page_size);
    void *ptr = mmap(NULL, map_len, PROT_READ | PROT_WRITE, MAP_SHARED,
                     g_dev_fd, (off_t)req.mmap_off);
    if (ptr == MAP_FAILED) {
        fprintf(stderr, "[PCI-PT] mmap BAR%d cookie=0x%llx len=0x%zx failed: %s\n",
                bar_idx, (unsigned long long)req.mmap_off, map_len, strerror(errno));
        return false;
    }

    PtBar *b = &slot->bars[bar_idx];
    b->active            = true;
    b->is_64             = (hb->flags & PT_IORES_MEM_64) != 0;
    b->prefetch          = (hb->flags & PT_IORES_PREFETCH) != 0;
    b->probe_mode        = false;
    b->bar_idx           = (uint8_t)bar_idx;
    b->phys_start        = req.phys_start;
    b->len               = req.len;
    b->aligned_size      = asize;
    b->guest_gpa         = candidate;
    b->guest_gpa_default = candidate;
    b->mmap_base         = ptr;
    b->mmap_len          = map_len;
    b->host_va           = (volatile uint8_t *)ptr + sub_off;

    g_gpa_cursor = candidate + asize;
    g_total_bar_maps++;
    slot->mapped_bars++;
    return true;
}

void bm_pci_pt_init(int dev_fd, uint8_t *ram, uint64_t ram_size, uint64_t ram_pa) {
    g_dev_fd = dev_fd;
    g_ram = ram;
    g_ram_size = ram_size;
    g_ram_pa = ram_pa;
    long ps = sysconf(_SC_PAGESIZE);
    g_page_size = (ps > 0) ? (uint64_t)ps : 4096ULL;
    g_host_count = 0;
    g_slot_count = 0;
    g_total_bar_maps = 0;
    g_gpa_cursor = BM_PCI_PT_GPA_BASE;
    memset(g_slots, 0, sizeof(g_slots));

    if (dev_fd < 0) {
        fprintf(stderr, "[PCI-PT] disabled (invalid /dev/chimeravm fd)\n");
        return;
    }

    struct chimera_pci_list *list = calloc(1, sizeof(*list));
    if (!list) {
        fprintf(stderr, "[PCI-PT] OOM allocating chimera_pci_list\n");
        return;
    }
    if (ioctl(dev_fd, CHIMERA_IOC_SCAN_PCI, list) != 0) {
        fprintf(stderr, "[PCI-PT] CHIMERA_IOC_SCAN_PCI failed: %s\n", strerror(errno));
        free(list);
        return;
    }

    uint32_t count = list->count;
    if (count > CHIMERA_MAX_PCI_DEVS) count = CHIMERA_MAX_PCI_DEVS;
    g_host_count = (int)count;
    fprintf(stderr, "[PCI-PT] discovered %u host PCI device(s) (ram_pa=0x%llx, no-IOMMU GPA window=0x%llx..0x%llx)\n",
            count, (unsigned long long)g_ram_pa,
            (unsigned long long)BM_PCI_PT_GPA_BASE,
            (unsigned long long)(BM_PCI_PT_GPA_LIMIT - 1ULL));

    uint8_t next_dev = BM_PCI_PT_FIRST_DEV + (uint8_t)(g_excl_count ? 1U : 0U);
    for (uint32_t i = 0; i < count; i++) {
        const struct chimera_pci_dev *d = &list->devs[i];
        log_host_dev(d);

        if (is_excluded(d) || d->class_code == 0x010802 || (d->vendor == 0x15ad && d->device == 0x07b0)) {
            fprintf(stderr, "[PCI-PT] skipping %04x:%02x:%02x.%u (owned by dedicated passthrough engine)\n",
                    d->domain, d->bus, d->dev, d->fn);
            continue;
        }
        bool optin = is_optin_match(d);
        uint8_t base_cls = (uint8_t)(d->class_code >> 16);
        bool is_bridge = (base_cls == 0x06U) || ((d->hdr_type & 0x7FU) != 0);
        if (is_bridge && !optin) continue;
        if (is_bridge && optin) {
            fprintf(stderr, "[PCI-PT] skipping bridge %04x:%02x:%02x.%u even though opted in\n",
                    d->domain, d->bus, d->dev, d->fn);
            continue;
        }

        bool unbound = (d->in_use == 0);
        if (!unbound && !optin) continue;
        if (next_dev == 6 || next_dev == 7) next_dev = 8;
        if (g_slot_count >= PT_MAX_SLOTS || next_dev >= 32U) continue;

        PtSlot *slot = &g_slots[g_slot_count];
        memset(slot, 0, sizeof(*slot));
        slot->host = *d;
        slot->guest_bus = 0;
        slot->guest_dev = next_dev;
        slot->guest_fn = 0;
        slot->guest_irq = irq_for_guest_dev(next_dev);
        slot->host_protected = (d->in_use != 0) && is_protected_driver(d->driver);
        slot->is_svga3 = (d->vendor == SVGA_VENDOR_ID && d->device == SVGA3_DEVICE_ID);
        slot->cmd_reg = 0x0002U; /* Memory Space Enable; BusMaster off unless unbound & guest enables */

        bool try_unbind = optin && (d->in_use != 0) && !slot->host_protected;
        for (int b = 0; b < 6; b++) {
            if (!(d->bar[b].flags & PT_IORES_MEM) || d->bar[b].len == 0) continue;
            if (!map_slot_bar(slot, b, try_unbind)) {
                if (d->bar[b].flags & PT_IORES_MEM_64) b++;
                continue;
            }
            if (d->bar[b].flags & PT_IORES_MEM_64) b++;
        }

        if (slot->mapped_bars == 0) {
            fprintf(stderr, "[PCI-PT] %04x:%02x:%02x.%u had no mappable MMIO BARs; not exposed\n",
                    d->domain, d->bus, d->dev, d->fn);
            memset(slot, 0, sizeof(*slot));
            continue;
        }

        slot->active = true;
        g_slot_count++;
        next_dev++;
        fprintf(stderr, "[PCI-PT] slot 0:%u.0 <- %04x:%02x:%02x.%u (%04x:%04x %s) mode=%s gsi=%u bars=%d\n",
                slot->guest_dev, d->domain, d->bus, d->dev, d->fn,
                d->vendor, d->device, classify_pci(d),
                slot->host_protected ? "ro-proxy" : "mmio-rw",
                slot->guest_irq, slot->mapped_bars);
        for (int b = 0; b < 6; b++) {
            if (!slot->bars[b].active) continue;
            fprintf(stderr, "[PCI-PT]   slot 0:%u.0 BAR%d gpa=0x%llx..0x%llx -> phys=0x%llx (len=0x%llx)\n",
                    slot->guest_dev, b,
                    (unsigned long long)slot->bars[b].guest_gpa,
                    (unsigned long long)(slot->bars[b].guest_gpa + slot->bars[b].aligned_size - 1ULL),
                    (unsigned long long)slot->bars[b].phys_start,
                    (unsigned long long)slot->bars[b].len);
        }
        if (slot->is_svga3 && slot->host_protected) {
            fprintf(stderr,
                    "[PCI-PT]   SVGA3 proxy note: BAR0=regs BAR2=VRAM; BusMaster & DMA CMD_HI/LO writes masked while host vmwgfx owns device (no IOMMU; ram_pa=0x%llx)\n",
                    (unsigned long long)pt_gpa_to_hpa(0));
        }
    }

    free(list);
    fprintf(stderr, "[PCI-PT] init complete: host=%d active_slots=%d mapped_bars=%d\n",
            g_host_count, g_slot_count, g_total_bar_maps);
}

static PtSlot *find_slot(uint8_t bus, uint8_t dev, uint8_t fn) {
    for (int i = 0; i < g_slot_count; i++) {
        PtSlot *s = &g_slots[i];
        if (s->active && s->guest_bus == bus && s->guest_dev == dev && s->guest_fn == fn)
            return s;
    }
    return NULL;
}

bool bm_pci_pt_pci_hit(uint8_t bus, uint8_t dev, uint8_t fn) {
    return find_slot(bus, dev, fn) != NULL;
}

static uint32_t slot_read_dword(PtSlot *s, uint32_t reg) {
    reg &= ~3U;
    switch (reg) {
    case 0x00:
        return ((uint32_t)s->host.device << 16) | (uint32_t)s->host.vendor;
    case 0x04:
        return (uint32_t)s->cmd_reg; /* Status=0 (no broken cap list exposed) */
    case 0x08:
        return (s->host.class_code << 8) | (uint32_t)s->host.rev;
    case 0x0C:
        return 0x00000000U; /* Type 0 single-function header */
    case 0x2C:
        return ((uint32_t)s->host.subsys_device << 16) | (uint32_t)s->host.subsys_vendor;
    case 0x34:
        return 0x00000000U; /* Cap pointer hidden so guest uses INTx _PRT cleanly */
    case 0x3C:
        return (1U << 8) | (uint32_t)s->guest_irq; /* INTA# -> assigned GSI */
    default:
        break;
    }
    if (reg >= 0x10 && reg <= 0x24) {
        int idx = (int)((reg - 0x10) >> 2);
        PtBar *b = &s->bars[idx];
        if (b->active) {
            uint32_t type_bits = (b->is_64 ? 0x04U : 0x00U) | (b->prefetch ? 0x08U : 0x00U);
            if (b->probe_mode) {
                return (~(uint32_t)(b->aligned_size - 1ULL) & ~0xFU) | type_bits;
            }
            return ((uint32_t)b->guest_gpa & ~0xFU) | type_bits;
        }
        /* Upper 32 bits of an active 64-bit BAR in the previous slot */
        if (idx > 0 && s->bars[idx - 1].active && s->bars[idx - 1].is_64) {
            PtBar *lo = &s->bars[idx - 1];
            if (lo->probe_mode) {
                return (uint32_t)(~(lo->aligned_size - 1ULL) >> 32);
            }
            return (uint32_t)(lo->guest_gpa >> 32);
        }
        return 0;
    }
    if (reg >= 0x40 && reg < 4096U) {
        uint32_t v = 0;
        if (host_cfg_read(&s->host, reg, 4, &v) == 0) return v;
    }
    return 0;
}

uint32_t bm_pci_pt_pci_read(uint8_t bus, uint8_t dev, uint8_t fn, uint32_t reg, int size) {
    PtSlot *s = find_slot(bus, dev, fn);
    if (!s) return (size == 1) ? 0xFFU : (size == 2 ? 0xFFFFU : 0xFFFFFFFFU);
    uint32_t v = slot_read_dword(s, reg);
    v >>= ((reg & 3U) * 8U);
    if (size == 1) return v & 0xFFU;
    if (size == 2) return v & 0xFFFFU;
    return v;
}

void bm_pci_pt_pci_write(uint8_t bus, uint8_t dev, uint8_t fn, uint32_t reg, int size, uint32_t val) {
    PtSlot *s = find_slot(bus, dev, fn);
    if (!s) return;
    uint32_t aligned = reg & ~3U;
    int shift = (int)((reg & 3U) * 8U);
    uint32_t mask = (size == 1) ? 0xFFU : (size == 2 ? 0xFFFFU : 0xFFFFFFFFU);
    uint32_t cur = slot_read_dword(s, aligned);
    uint32_t next = (cur & ~(mask << shift)) | ((val & mask) << shift);

    if (aligned == 0x04) {
        uint16_t cmd = (uint16_t)(next & 0x0547U);
        if (s->host_protected) cmd &= (uint16_t)~0x0004U; /* Force BusMaster off for protected host devices */
        s->cmd_reg = cmd;
        return;
    }
    if (aligned == 0x3C) {
        s->guest_irq = (uint8_t)(next & 0xFFU);
        return;
    }
    if (aligned >= 0x10 && aligned <= 0x24) {
        int idx = (int)((aligned - 0x10) >> 2);
        PtBar *b = &s->bars[idx];
        if (b->active) {
            if ((next & ~0xFU) == 0xFFFFFFF0U) {
                b->probe_mode = true;
                return;
            }
            b->probe_mode = false;
            uint64_t new_base = (uint64_t)(next & ~0xFU);
            if (new_base == 0) {
                b->guest_gpa = 0;
            } else if (bar_window_valid(new_base, b->aligned_size, b)) {
                b->guest_gpa = new_base;
            } else {
                /* Keep existing non-overlapping safe aperture below 4 GiB */
                b->guest_gpa = b->guest_gpa_default;
            }
            return;
        }
        /* Upper 32 bits of 64-bit BAR: keep 32-bit GPA window below 4 GiB */
        if (idx > 0 && s->bars[idx - 1].active && s->bars[idx - 1].is_64) {
            if (next == 0xFFFFFFFFU) s->bars[idx - 1].probe_mode = true;
            else s->bars[idx - 1].probe_mode = false;
        }
    }
    /* Writes to host extended config >= 0x40 are intentionally ignored to protect host PCIe state. */
}

static PtBar *find_mmio_bar(uint64_t gpa, PtSlot **slot_out) {
    for (int s = 0; s < g_slot_count; s++) {
        PtSlot *sl = &g_slots[s];
        if (!sl->active) continue;
        for (int i = 0; i < 6; i++) {
            PtBar *b = &sl->bars[i];
            if (!b->active || !b->host_va || b->guest_gpa == 0) continue;
            if (gpa >= b->guest_gpa && gpa < b->guest_gpa + b->len) {
                if (slot_out) *slot_out = sl;
                return b;
            }
        }
    }
    return NULL;
}

bool bm_pci_pt_mmio_hit(uint64_t gpa) {
    return find_mmio_bar(gpa, NULL) != NULL;
}

uint64_t bm_pci_pt_mmio_read(uint64_t gpa, int size) {
    PtSlot *sl = NULL;
    PtBar *b = find_mmio_bar(gpa, &sl);
    if (!b || !sl) return 0xFFFFFFFFFFFFFFFFULL;
    uint64_t off = gpa - b->guest_gpa;
    if (size <= 0 || off + (uint64_t)size > b->len) return 0;
    volatile uint8_t *p = b->host_va + off;
    sl->mmio_reads++;
    switch (size) {
    case 1: return *(volatile uint8_t *)p;
    case 2:
        if (((uintptr_t)p & 1U) == 0) return *(volatile uint16_t *)p;
        return (uint64_t)p[0] | ((uint64_t)p[1] << 8);
    case 4:
        if (((uintptr_t)p & 3U) == 0) return *(volatile uint32_t *)p;
        return (uint64_t)p[0] | ((uint64_t)p[1] << 8) |
               ((uint64_t)p[2] << 16) | ((uint64_t)p[3] << 24);
    case 8:
        if (((uintptr_t)p & 7U) == 0) return *(volatile uint64_t *)p;
        {
            uint64_t v = 0;
            for (int i = 0; i < 8; i++) v |= ((uint64_t)p[i]) << (i * 8);
            return v;
        }
    default:
        return 0;
    }
}

void bm_pci_pt_mmio_write(uint64_t gpa, int size, uint64_t val) {
    PtSlot *sl = NULL;
    PtBar *b = find_mmio_bar(gpa, &sl);
    if (!b || !sl) return;
    uint64_t off = gpa - b->guest_gpa;
    if (size <= 0 || off + (uint64_t)size > b->len) return;

    if (sl->host_protected) {
        if (sl->is_svga3 && b->bar_idx == 0 &&
            (off == SVGA_REG_CMD_LO_OFF || off == SVGA_REG_CMD_HI_OFF ||
             off == SVGA_REG_IRQMASK_OFF || off == SVGA_REG_IRQSTAT_OFF)) {
            sl->blocked_writes++;
            if (!sl->warned_ro) {
                sl->warned_ro = true;
                fprintf(stderr,
                        "[PCI-PT] blocked SVGA3 BAR0 write off=0x%llx (host vmwgfx active / no-IOMMU)\n",
                        (unsigned long long)off);
            }
            return;
        }
        sl->blocked_writes++;
        if (!sl->warned_ro) {
            sl->warned_ro = true;
            fprintf(stderr,
                    "[PCI-PT] blocked write to ro-proxy %02x:%02x.%u BAR%u off=0x%llx (host driver '%s' owns device)\n",
                    sl->host.bus, sl->host.dev, sl->host.fn, b->bar_idx,
                    (unsigned long long)off, sl->host.driver[0] ? sl->host.driver : "?");
        }
        return;
    }

    volatile uint8_t *p = b->host_va + off;
    sl->mmio_writes++;
    switch (size) {
    case 1: *(volatile uint8_t *)p = (uint8_t)val; break;
    case 2:
        if (((uintptr_t)p & 1U) == 0) *(volatile uint16_t *)p = (uint16_t)val;
        else { p[0] = (uint8_t)val; p[1] = (uint8_t)(val >> 8); }
        break;
    case 4:
        if (((uintptr_t)p & 3U) == 0) *(volatile uint32_t *)p = (uint32_t)val;
        else {
            for (int i = 0; i < 4; i++) p[i] = (uint8_t)(val >> (i * 8));
        }
        break;
    case 8:
        if (((uintptr_t)p & 7U) == 0) *(volatile uint64_t *)p = val;
        else {
            for (int i = 0; i < 8; i++) p[i] = (uint8_t)(val >> (i * 8));
        }
        break;
    default:
        break;
    }
}

void bm_pci_pt_dump_stats(void) {
    char line[192];
    snprintf(line, sizeof line, "[PCI-PT] host=%d slots=%d bars=%d\n",
            g_host_count, g_slot_count, g_total_bar_maps);
    fb_console_puts(line);
    for (int i = 0; i < g_slot_count; i++) {
        const PtSlot *s = &g_slots[i];
        if (!s->active) continue;
        snprintf(line, sizeof line, "[PCI-PT]   slot 0:%u.0 %04x:%04x r=%llu w=%llu blk=%llu\n",
                s->guest_dev, s->host.vendor, s->host.device,
                (unsigned long long)s->mmio_reads,
                (unsigned long long)s->mmio_writes,
                (unsigned long long)s->blocked_writes);
        fb_console_puts(line);
    }
}

int bm_pci_pt_slot_count(void) {
    return g_slot_count;
}
