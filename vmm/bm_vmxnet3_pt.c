#include "bm_vmxnet3_pt.h"
// Linux vmxnet3_defs.h, legacy (revisions 1..3) DriverShared ABI.
typedef struct {
    uint32_t version, len;
    uint64_t addr;
} Var;
typedef struct {
    uint32_t magic, size, info[4];
    uint64_t features, dd, queues;
    uint32_t ddlen, qlen, mtu;
    uint16_t sg;
    uint8_t tx, rx, res[16];
    uint8_t automask, nintr, event, mod[25];
    uint32_t ctrl, pad[2];
    uint32_t mode;
    uint16_t mf_len, pad2;
    uint64_t mf;
    uint32_t vlan[128];
    Var rss, pm, plugin;
    uint32_t ecr, res2[5];
} Shared;
typedef struct {
    uint32_t ctrl[4];
    uint64_t base[3], dd, data;
    uint32_t count[3], ddlen;
    uint8_t iv, pad;
    uint16_t stride;
    uint32_t reserved;
    uint8_t status_stats[88], tail[88];
} Queue;
_Static_assert(__builtin_offsetof(Shared, ecr) == 696 && sizeof(Queue) == 256, "vmxnet3 ABI");
typedef struct {
    uint64_t addr;
    uint32_t flags, last;
} Desc;
typedef struct {
    uint8_t *g, *h;
    uint64_t gpa;
    unsigned size, pos, stride;
} Ring;
typedef struct {
    Ring ring[4];
    unsigned iv, gen;
} Pair;
Shadow bm_vmxnet3;
#define S bm_vmxnet3
static struct {
    uint64_t ds;
    Shared *g, *h;
    Queue *guestq, *q;
    Pair pair[16];
    unsigned used, mask, pending, event, result, auto_mask;
    bool running;
} v;
static volatile uint32_t *vd(void) { return S.bar[1]; }
static unsigned command(unsigned c) {
    barrier_dma();
    vd()[8] = c;
    barrier_dma();
#ifdef VMXNET3_TEST
    vd()[8] = 0;
#endif
    return vd()[8];
}
static bool alloc_ring(Ring *r, uint64_t *base, unsigned size, unsigned stride) {
    uint64_t bytes = (uint64_t)size * stride;
    unsigned off = (v.used + 511) & ~511u;
    if (!size || size > 8192 || !stride || bytes + off > 4u << 20)
        return false;
    uint8_t *gva = guest(&S, *base, bytes);
    if (!gva)
        return false;
    *r = (Ring){gva, S.arena + off, *base, size, 0, stride};
    *base = S.dma + off;
    v.used = off + bytes;
    memset(r->h, 0, bytes);
    return true;
}
static bool blob(uint64_t *dst, uint64_t addr, unsigned len, unsigned off) {
    if (len > 65535)
        return false;
    uint8_t *src = len ? guest(&S, addr, len) : NULL;
    if (len && !src)
        return false;
    if (len)
        memcpy(S.arena + off, src, len);
    *dst = len ? S.dma + off : 0;
    return true;
}
static bool filters(void) {
    Shared *h = v.h, *g = v.g;
    unsigned len = g->mf_len;
    Var rss = g->rss, pm = g->pm;
    if (!blob(&h->mf, g->mf, len, 8192) || !blob(&rss.addr, rss.addr, rss.len, 8192 + 65536) ||
        !blob(&pm.addr, pm.addr, pm.len, 8192 + 131072))
        return false;
    h->mf_len = len;
    h->rss = rss;
    h->pm = pm;
    h->mode = g->mode;
    h->features = g->features;
    memcpy(h->vlan, g->vlan, sizeof h->vlan);
    return true;
}
static bool activate(void) {
    if (v.running || (v.ds & 7) || !(v.g = guest(&S, v.ds, sizeof(Shared))))
        return false;
    v.h = (void *)S.arena;
    Shared *h = v.h;
    memcpy(h, v.g, sizeof *h);
    unsigned n = h->tx + h->rx;
    if (h->magic != 3133079265u || !h->tx || !h->rx || h->tx > 8 || h->rx > 8 || h->qlen != 256 * n ||
        h->event >= 8 || (h->queues & 127) || !(v.guestq = guest(&S, h->queues, n * 256)))
        return false;
    v.q = (void *)(S.arena + 4096);
    memcpy(v.q, v.guestq, n * 256);
    h->queues = S.dma + 4096;
    h->dd = h->ddlen = 0;
    h->plugin = (Var){0};
    v.event = h->event;
    v.auto_mask = h->automask;
    h->event = h->automask = 0;
    h->nintr = 1;
    h->ctrl = 0;
    h->ecr = 0;
    memset(h->res2, 0, sizeof h->res2);
    v.used = 8192 + 3 * 65536;
    if (!filters())
        return false;
    for (unsigned i = 0; i < n; i++) {
        Queue *q = v.q + i;
        Pair *p = v.pair + i;
        bool rx = i >= h->tx;
        *p = (Pair){.iv = q->iv, .gen = 1};
        if (p->iv >= 8)
            return false;
        q->iv = 0;
        q->dd = q->ddlen = 0;
        memset(q->tail, 0, sizeof q->tail);
        for (unsigned j = 0; j < 3; j++) {
            if (!rx && j == 1 && !q->count[j]) {
                q->base[j] = 0;
                continue;
            }
            if (!alloc_ring(p->ring + j, q->base + j, q->count[j],
                            !rx && j == 1 ? (q->stride ? q->stride : 128) : 16))
                return false;
        }
        if (rx && q->data) {
            if (!alloc_ring(p->ring + 3, &q->data, q->count[0], q->stride))
                return false;
        } else
            q->data = 0;
    }
    vd()[4] = S.dma;
    vd()[6] = S.dma >> 32;
    v.running = command(0xcafe0000) == 0;
    if (v.running)
        for (unsigned i = 0; i < n; i++) {
            v.guestq[i].ctrl[0] = i < h->tx ? 0 : 1;
            if (i < h->tx)
                v.guestq[i].ctrl[1] = 1;
        }
    return v.running;
}
static void deliver(void) {
    unsigned ready = v.pending & ~v.mask;
    v.pending &= ~ready;
    if (v.auto_mask)
        v.mask |= ready;
    for (unsigned i = 0; i < 8; i++)
        if (ready & (1u << i))
            shadow_signal(&S, i);
}
static void sync_net(void) {
    if (!v.running)
        return;
    for (unsigned i = 0; i < v.h->tx + v.h->rx; i++) {
        Pair *p = v.pair + i;
        Ring *r = p->ring + 2, *data = p->ring + 3;
        for (unsigned j = 0; j < r->size; j++) {
            Desc *src = (Desc *)r->h + r->pos, *dst = (Desc *)r->g + r->pos;
            unsigned last = __atomic_load_n(&src->last, __ATOMIC_ACQUIRE);
            if ((last >> 31) != p->gen)
                break;
            unsigned idx = src->addr & 4095;
            if (data->size && idx < data->size)
                memcpy(data->g + idx * data->stride, data->h + idx * data->stride, data->stride);
            memcpy(dst, src, 12);
            __atomic_store_n(&dst->last, last, __ATOMIC_RELEASE);
            if (++r->pos == r->size) {
                r->pos = 0;
                p->gen ^= 1;
            }
            S.completed++;
            v.pending |= 1u << p->iv;
        }
    }
    unsigned e = __atomic_load_n(&v.h->ecr, __ATOMIC_ACQUIRE);
    if (e) {
        __atomic_store_n(&v.g->ecr, e, __ATOMIC_RELEASE);
        v.pending |= 1u << v.event;
    }
    deliver();
}
static bool produce(unsigned off, unsigned val) {
    unsigned q = (off & 511) / 8, which = (off - 0x600) / 512;
    if (!v.running || which > 2 || q >= (which ? v.h->rx : v.h->tx))
        return false;
    Pair *p = v.pair + (which ? v.h->tx : 0) + q;
    Ring *r = p->ring + (which == 2), *data = p->ring + 1;
    if (val >= r->size)
        return false;
    while (r->pos != val) {
        unsigned i = r->pos;
        Desc d;
        memcpy(&d, r->g + i * 16, 16);
        unsigned len = d.flags & 16383;
        if (!len)
            len = 16384;
        if (!guest(&S, d.addr, len))
            return false;
        if (!which && data->size && d.addr >= data->gpa &&
            d.addr - data->gpa < (uint64_t)data->stride * data->size) {
            unsigned pos = (unsigned)(d.addr - data->gpa);
            if (len > data->size * data->stride - pos)
                return false;
            memcpy(data->h + pos, data->g + pos, len);
            d.addr = S.dma + (data->h - S.arena) + pos;
        } else
            d.addr = shadow_dma(&S, d.addr);
        Desc *dst = (Desc *)r->h + i;
        dst->addr = d.addr;
        dst->last = d.last;
        __atomic_store_n(&dst->flags, d.flags, __ATOMIC_RELEASE);
        r->pos = (i + 1) % r->size;
        S.submitted++;
    }
    barrier_dma();
    S.bar[0][off / 4] = val;
    return true;
}
static void reset_net(void) {
    command(0xcafe0001);
    command(0xcafe0002);
    memset(&v, 0, sizeof v);
    v.mask = 255;
    S.pending = false;
}
static uint32_t net_access(unsigned o, bool wr, uint32_t val) {
    if (o & 7)
        return 0;
    if (o < 64) {
        sync_net();
        unsigned b = 1u << (o / 8);
        if (wr) {
            v.mask = (v.mask & ~b) | ((val & 1) ? b : 0);
            deliver();
            barrier_dma();
            S.bar[0][0] = v.mask == 255;
        }
        return !!(v.mask & b);
    }
    if (o < 4096) {
        if (wr && o >= 0x600 && o < 0xc00 && !produce(o, val))
            S.errors++;
        return 0;
    }
    unsigned i = (o - 4096) / 4;
    if (i == 4 || i == 6) {
        unsigned k = i == 4 ? 0 : 32;
        if (wr)
            v.ds = (v.ds & ~(0xffffffffULL << k)) | ((uint64_t)val << k);
        return v.ds >> k;
    }
    if (i == 8) {
        if (!wr)
            return v.result;
        sync_net();
        if (val == 0xcafe0000) {
            v.result = !activate();
            if (v.result)
                S.errors++;
            fprintf(stderr, "[VMXNET3-PT] activate=%u\n", v.result);
        } else if (val == 0xcafe0002)
            reset_net();
        else if (val == 0xcafe0001) {
            v.result = command(val);
            sync_net();
            v.running = false;
            v.pending = 0;
            S.pending = false;
        } else if ((val >= 0xf00d0000 && val <= 0xf00d000a) ||
                   (v.running && val >= 0xcafe0003 && val <= 0xcafe0009 && filters())) {
            v.result = command(val);
            if (v.running && (val == 0xf00d0000 || val == 0xf00d0001))
                for (unsigned j = 0; j < v.h->tx + v.h->rx; j++)
                    memcpy(v.guestq[j].status_stats, v.q[j].status_stats, 88);
        } else
            v.result = 1;
        return v.result;
    }
    if (i == 16 || i == 14)
        sync_net();
    if (i == 14) {
        bool pending = atomic_exchange(&S.pending, false);
        return vd()[14] | pending;
    }
    if (i == 0 || i == 2 || i == 10 || i == 12 || i == 16) {
        if (wr)
            vd()[i] = i == 0 ? val & 7 : val;
        return vd()[i] & (i == 0 ? 7u : ~0u);
    }
    return 0;
}
static bool match(const struct chimera_pci_dev *d) {
    return d->class_code == 0x020000 && d->vendor == 0x15ad && d->device == 0x07b0 &&
           (!d->in_use || !strcmp(d->driver, "vmxnet3"));
}
void bm_vmxnet3_pt_set_ram_layout(uint64_t ram_bytes, uint64_t below_4g, bool packed_va) {
    S.ram_bytes_cfg = ram_bytes;
    S.ram_below_4g = below_4g;
    S.ram_packed = packed_va;
    S.ram_top_cfg = (below_4g && ram_bytes > below_4g)
        ? (BM_HIGH_RAM_BASE + (ram_bytes - below_4g))
        : ram_bytes;
}
void bm_vmxnet3_pt_set_signal_vec(void (*fn)(void *opaque, unsigned vec), void *opaque) {
    S.signal_opaque = opaque;
    S.signal_vec = fn;
}
bool bm_vmxnet3_pt_probe_host(int fd) {
    struct chimera_pci_list list = {0};
    if (fd < 0 || ioctl(fd, CHIMERA_IOC_SCAN_PCI, &list))
        return false;
    for (unsigned j = 0; j < list.count && j < CHIMERA_MAX_PCI_DEVS; j++) {
        struct chimera_pci_dev *d = &list.devs[j];
        if (match(d) && d->bar[0].len >= 4096u && d->bar[1].len >= 4096u &&
            !(d->bar[0].start & 4095) && !(d->bar[1].start & 4095))
            return true;
    }
    return false;
}
bool bm_vmxnet3_pt_init(ShadowArgs args) {
    S.reset = reset_net;
    S.sync = sync_net;
    S.access = net_access;
    return shadow_start(&S, args, 3, match);
}
void bm_vmxnet3_pt_reset_guest(void) {
    if (!S.active)
        return;
    pthread_mutex_lock(&S.lock);
    reset_net();
    pthread_mutex_unlock(&S.lock);
}
bool bm_vmxnet3_pt_active(void) { return S.active; }
bool bm_vmxnet3_pt_irq_pending(void) { return S.pending; }
uint32_t bm_vmxnet3_pt_bar_access(unsigned bar_idx, unsigned off, unsigned size, bool wr, uint32_t val) {
    if (!S.active || bar_idx > 1 || off >= 4096u || !(size == 1 || size == 2 || size == 4) || (off & (size - 1)))
        return 0;
    pthread_mutex_lock(&S.lock);
    uint32_t res = 0;
    if (size < 4) {
        unsigned align = off & ~3u, sh = (off & 3u) * 8u;
        unsigned msk = size == 1 ? 0xffu : 0xffffu;
        unsigned cur = net_access(align + 4096u * bar_idx, false, 0);
        if (wr) {
            net_access(align + 4096u * bar_idx, true, (cur & ~(msk << sh)) | ((val & msk) << sh));
        } else {
            res = (cur >> sh) & msk;
        }
    } else {
        res = net_access(off + 4096u * bar_idx, wr, val);
    }
    pthread_mutex_unlock(&S.lock);
    return res;
}
void bm_vmxnet3_pt_dump_stats(void) { shadow_dump(&S); }
void bm_vmxnet3_pt_shutdown(void) { shadow_stop(&S); }
