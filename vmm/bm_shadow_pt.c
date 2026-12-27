#include "bm_shadow_pt.h"
#include <errno.h>
#include <sys/mman.h>
static int ctl(Shadow *s, unsigned op) {
    struct chimera_irq_ctl c = s->irq;
    c.op = op;
    return ioctl(s->fd, CHIMERA_IOC_IRQ_CTL, &c);
}
static void *worker(void *arg) {
    Shadow *s = arg;
    bm_pin_worker(s->slot == 3 ? 2 : s->slot == 6 ? 4 : 5);
    struct chimera_irq_ctl c = s->irq;
    c.op = CHIMERA_IRQ_OP_WAIT;
    c.timeout_ms = 100;
    while (s->active) {
        unsigned prev = c.count;
        if (ioctl(s->fd, CHIMERA_IOC_IRQ_CTL, &c)) {
            if (errno == EINTR)
                continue;
            perror("shadow IRQ");
            break;
        }
        pthread_mutex_lock(&s->lock);
        if (s->active)
            s->sync();
        pthread_mutex_unlock(&s->lock);
        if (prev != c.count && !c.pad)
            ctl(s, CHIMERA_IRQ_OP_UNMASK);
    }
    return NULL;
}
static const char *label(Shadow *s) {
    return s->slot == 3 ? "VMXNET3-PT" : s->slot == 6 ? "NVMe-PT" : "xHCI-PT";
}
static void release(Shadow *s) {
    for (int i = 0; i < 2; i++)
        if (s->bar[i] && s->bar[i] != MAP_FAILED)
            munmap((void *)s->bar[i], s->barlen[i]);
    fprintf(stderr, "[%s] return rc=%d\n", label(s), ctl(s, CHIMERA_IRQ_OP_RETURN_SHADOW));
}
void shadow_dump(Shadow *s) {
    if (!s->active)
        return;
    pthread_mutex_lock(&s->lock);
    fprintf(stderr, "[%s] submitted=%llu completed=%llu errors=%llu\n", label(s), s->submitted,
            s->completed, s->errors);
    pthread_mutex_unlock(&s->lock);
}
void shadow_stop(Shadow *s) {
    if (!atomic_exchange(&s->active, false))
        return;
    pthread_join(s->thread, NULL);
    s->reset();
    ctl(s, CHIMERA_IRQ_OP_DISABLE);
    release(s);
}
bool shadow_start(Shadow *s, ShadowArgs a, unsigned slot, bool (*match)(const struct chimera_pci_dev *)) {
    bool nic = slot == 3, xhci = slot == 7;
    unsigned off = (nic ? 1990u : xhci ? 2002u : 1994u) << 20;
    unsigned arena_sz = (nic ? 4u : 8u) << 20;
    struct chimera_pci_list list = {0};
    if (a.bytes < off + arena_sz || !a.pa || !a.upper ||
        ioctl(a.fd, CHIMERA_IOC_SCAN_PCI, &list))
        return false;
    for (unsigned j = 0; j < list.count && j < CHIMERA_MAX_PCI_DEVS; j++) {
        struct chimera_pci_dev *d = &list.devs[j];
        if (!match(d))
            continue;
#ifndef BM_SVGA3_QEMU_EL1
        bm_pci_pt_exclude_bdf(d->domain, d->bus, d->dev, d->fn);
#endif
        if (d->bar[0].len < (nic || xhci ? 4096u : 8192u) || (nic && d->bar[1].len < 4096u))
            continue;
        s->slot = slot;
        s->fd = a.fd;
        s->ram = a.ram;
        s->pa = a.pa;
        s->top = a.top;
        s->notify = a.notify;
        s->arena = a.priv + off;
        s->dma = a.upper + (off - (1u << 30));
        s->irq = (struct chimera_irq_ctl){
            .domain = d->domain, .bus = d->bus, .dev = d->dev, .fn = d->fn, .op = CHIMERA_IRQ_OP_ENABLE};
        for (int i = 0; i <= (int)nic; i++) {
            struct chimera_bar_map b = {.domain = d->domain,
                                        .bus = d->bus,
                                        .dev = d->dev,
                                        .fn = d->fn,
                                        .bar_idx = i,
                                        .pad = CHIMERA_BAR_MAP_F_BUS_MASTER | CHIMERA_BAR_MAP_F_UNBIND |
                                               (nic ? 0
                                                    : xhci ? CHIMERA_BAR_MAP_F_ALLOW_XHCI_UNBIND
                                                           : CHIMERA_BAR_MAP_F_ALLOW_NVME_UNBIND)};
            if ((d->bar[i].start & 4095) || ioctl(a.fd, CHIMERA_IOC_MAP_BAR, &b)) {
                if (i)
                    release(s);
                return false;
            }
            s->barlen[i] = nic ? 4096u
                               : xhci ? (b.len > 524288u ? 524288u : b.len)
                                      : (b.len > 65536u ? 65536u : b.len);
            s->bar[i] = mmap(NULL, s->barlen[i], PROT_READ | PROT_WRITE, MAP_SHARED, a.fd, b.mmap_off);
            if (s->bar[i] == MAP_FAILED) {
                release(s);
                return false;
            }
        }
        s->reset();
        if (ioctl(a.fd, CHIMERA_IOC_IRQ_CTL, &s->irq) || ctl(s, CHIMERA_IRQ_OP_UNMASK)) {
            release(s);
            return false;
        }
        s->cfg[0] = d->vendor | ((unsigned)d->device << 16);
        s->cfg[1] = 0x100006;
        s->cfg[2] = d->class_code << 8 | (nic ? 1 : d->rev);
        s->cfg[4] = nic ? 0xfeb00000u : xhci ? 0xfea00004u : 0xfebc0004u;
        s->mask[0] = nic ? 0xfffff000u : xhci ? 0xfff80000u : 0xffff0000u;
        if (nic) {
            s->cfg[5] = 0xfeb01000u;
            s->mask[1] = 0xfffff000u;
        }
        unsigned x = nic ? 2 : 4;
        s->cfg[4 + x] = nic ? 0xfeb02000u : xhci ? 0xfea80000u : 0xfebd0000u;
        s->mask[x] = 0xffffe000u;
        s->cfg[11] = nic ? s->cfg[0] : d->subsys_vendor | ((unsigned)d->subsys_device << 16);
        s->cfg[13] = 0x80;
        s->cfg[15] = nic ? 0x10au : xhci ? 0x105u : 0x10bu;
        pthread_mutex_init(&s->lock, NULL);
        s->active = true;
        if (pthread_create(&s->thread, NULL, worker, s)) {
            s->active = false;
            release(s);
            return false;
        }
#ifndef BM_SVGA3_QEMU_EL1
        bm_msi_init_n(slot, 0, x, nic ? 8 : xhci ? 1 : 16, a.post);
#endif
        fprintf(stderr, "[%s] %04x:%04x %02x:%02x.%u -> 0:%u.0 host_msi=%u\n", label(s), d->vendor,
                d->device, d->bus, d->dev, d->fn, slot, s->irq.pad);
        return true;
    }
    return false;
}
uint32_t shadow_cfg(Shadow *s, unsigned o, unsigned n, bool wr, uint32_t v) {
    if (o >= 256 || !n || n > 4 || (o & (n - 1)))
        return ~0u;
#ifndef BM_SVGA3_QEMU_EL1
    if (bm_msi_cfg(s->slot, o, n, wr, &v))
        return v;
#endif
    pthread_mutex_lock(&s->lock);
    unsigned i = o / 4, k = (o & 3) * 8, m = ~0u >> (32 - 8 * n);
    unsigned mask = i == 1 ? 0x407 : i == 15 ? 255 : i >= 4 && i < 10 ? s->mask[i - 4] : 0;
    mask &= m << k;
    if (wr)
        s->cfg[i] = (s->cfg[i] & ~mask) | ((v << k) & mask);
    v = (s->cfg[i] >> k) & m;
    pthread_mutex_unlock(&s->lock);
    return v;
}
bool shadow_mmio(Shadow *s, uint64_t g, unsigned n, bool wr, uint64_t *v) {
    if (!s->active || g > UINT32_MAX || !(n == 1 || n == 2 || n == 4 || n == 8) || (g & (n - 1)))
        return false;
    pthread_mutex_lock(&s->lock);
    bool hit = false;
    if (s->cfg[1] & 2)
        for (unsigned i = 0; i < 6; i++) {
            unsigned m = s->mask[i];
            if (!m || (g & m) != (s->cfg[4 + i] & m))
                continue;
            hit = true;
            uint64_t result = 0;
            for (unsigned j = 0; j < n; j += 4) {
                unsigned o = (g & ~m) + j, w = *v >> (8 * j);
                if (i >= 2) {
#ifndef BM_SVGA3_QEMU_EL1
                    if (!bm_msix_mmio(s->slot, o, n > 4 ? 4 : n, wr, &w))
#endif
                        w = 0;
                } else if (n < 4) {
                    unsigned align = o & ~3u, sh = (o & 3u) * 8u;
                    unsigned msk = n == 1 ? 0xffu : 0xffffu;
                    unsigned cur = s->access(align + 4096 * i, false, 0);
                    if (wr) {
                        s->access(align + 4096 * i, true, (cur & ~(msk << sh)) | ((w & msk) << sh));
                        w = 0;
                    } else {
                        w = (cur >> sh) & msk;
                    }
                } else {
                    w = s->access(o + 4096 * i, wr, w);
                }
                result |= (uint64_t)w << (8 * j);
            }
            if (!wr)
                *v = result;
            break;
        }
    pthread_mutex_unlock(&s->lock);
    return hit;
}
