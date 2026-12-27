#include "bm_nvme_pt.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <sys/mount.h>
#include <sys/stat.h>
Shadow bm_nvme;
#define S bm_nvme
enum { Queues = 17, Depth = 256, Page = 4096, Pool = 128, Pages = 2048 };
typedef struct {
    uint32_t dw[4];
} CQE;
typedef struct {
    uint32_t dw[6];
    uint64_t p1, p2;
    uint32_t cd[6];
} SQE;
_Static_assert(sizeof(SQE) == 64, "SQE");
typedef struct {
    unsigned size, pos, phase, iv, cqid;
    bool ien, active;
    uint8_t *g[4], *h;
} Queue;
// PRP list lifetime follows CID, not SQ tail (hardware may consume ahead).
typedef struct {
    bool busy;
    unsigned cid, op, id, list, ns;
    uint8_t *identify;
} Request;
static struct {
    Queue sq[Queues], cq[Queues];
    Request req[Queues][Depth];
    bool used[Pages], enabled, fault;
    uint64_t asq, acq;
    unsigned long long io_posted,io_done,io_errors,admin_errors,admin_unsup,aer_posted,aer_done;
    unsigned io_queues, vectors;
    unsigned aqa, stride, mask, pending, lba[256], cc;
} n;
static uint64_t phys(const void *p) { return S.dma + ((const uint8_t *)p - S.arena); }
static void *entry(Queue *q, unsigned size) {
    unsigned off = q->pos * size;
    return q->g[off / Page] + off % Page;
}
static bool setup(Queue *q, unsigned id, unsigned size, bool cq, bool pc, uint64_t addr) {
    if (q->active || size < 2 || size > Depth || !addr || (addr & (pc ? 4095 : 7)))
        return false;
    unsigned len = size * (cq ? 16 : 64);
    uint64_t *pages = pc ? NULL : guest(&S, addr, 8 * ((len + 4095) / Page));
    if (!pc && !pages)
        return false;
    *q = (Queue){
        .size = size, .phase = 1, .ien = true, .h = S.arena + id * 5 * Page + (cq ? 4 * Page : 0)};
    for (unsigned i = 0; i * Page < len; i++) {
        uint64_t g = pc ? addr + i * Page : pages[i];
        if ((g & 4095) || !(q->g[i] = guest(&S, g, Page)))
            return false;
    }
    memset(q->h, 0, len);
    q->active = true;
    return true;
}
static uint64_t *list_page(Request *r) {
    for (unsigned i = Pool; i < Pages; i++)
        if (!n.used[i]) {
            n.used[i] = true;
            r->list = i;
            return (void *)(S.arena + i * Page);
        }
    return NULL;
}
static bool translate(SQE *e, Request *r, uint64_t bytes) {
    if (!bytes) {
        e->p1 = e->p2 = 0;
        return true;
    }
    unsigned psdt = e->dw[0] >> 14 & 3;
    if (psdt) {
        if (psdt != 1)
            return false;
        unsigned type = e->p2 >> 56;
        if (!type) {
            if (e->p2 != bytes || !guest(&S, e->p1, bytes))
                return false;
            e->p1 = shadow_dma(&S, e->p1);
            return true;
        }
        unsigned len = e->p2;
        if ((type != 0x20 && type != 0x30) || len > Page || !len || (len & 15))
            return false;
        uint64_t *src = guest(&S, e->p1, len), *dst = list_page(r);
        if (!src || !dst)
            return false;
        memcpy(dst, src, len);
        for (unsigned i = 0; i < len / 8; i += 2) {
            if (dst[i + 1] > bytes || !guest(&S, dst[i], dst[i + 1]))
                return false;
            dst[i] = shadow_dma(&S, dst[i]);
            bytes -= dst[i + 1];
        }
        e->p1 = phys(dst);
        return bytes == 0;
    }
    unsigned first = Page - (e->p1 & 4095);
    if (!e->p1 || !shadow_span(&S, e->p1 & ~4095ULL, Page))
        return false;
    e->p1 = shadow_dma(&S, e->p1);
    if (bytes <= first) {
        e->p2 = 0;
        return true;
    }
    bytes -= first;
    uint64_t g = e->p2;
    if (bytes <= Page) {
        if ((g & 4095) || !guest(&S, g, Page))
            return false;
        e->p2 = shadow_dma(&S, g);
        return true;
    }
    unsigned count = (bytes + 4095) / Page;
    if (count > 512 || !g || (g & 7))
        return false;
    uint64_t *dst = list_page(r);
    if (!dst)
        return false;
    for (unsigned i = 0; i < count; i++) {
        uint64_t *src = guest(&S, g, 8);
        if (!src)
            return false;
        uint64_t p = *src;
        if ((p & 4095) || !guest(&S, p, Page))
            return false;
        if ((g & 4095) == 4088 && i + 1 < count) {
            g = p;
            uint64_t *next_src = guest(&S, g, 8);
            if (!next_src)
                return false;
            p = *next_src;
            if ((p & 4095) || !guest(&S, p, Page))
                return false;
        }
        dst[i] = shadow_dma(&S, p);
        g += 8;
    }
    e->p2 = phys(dst);
    return true;
}
static Request *lookup(unsigned q, unsigned cid, bool create) {
    Request *free_slot = NULL;
    for (unsigned i = 0; i < Depth; i++) {
        Request *r = &n.req[q][i];
        if (r->busy && r->cid == cid)
            return create ? NULL : r;
        if (!r->busy)
            free_slot = r;
    }
    return create ? free_slot : NULL;
}
static bool prepare(unsigned q, SQE *e) {
    unsigned op = e->dw[0] & 255, cid = e->dw[0] >> 16, ns = e->dw[1], a = e->cd[0], b = e->cd[1],
             id = a & 65535;
    Request *r = lookup(q, cid, true);
    if (!r || e->dw[4] || e->dw[5])
        return false;
    *r = (Request){.busy = true, .cid = cid, .op = op, .id = id, .ns = ns};
    uint64_t bytes = 0;
    if (!q) {
        if (e->dw[0] & 0xc000)
            return false;
        switch (op) {
        case 1:
        case 5: {
            bool cq = op == 5;
            if (!id || id >= Queues || (cq ? (b >> 16) >= 16 : (!(b >> 16) || (b >> 16) >= Queues)))
                return false;
            Queue *z = cq ? n.cq + id : n.sq + id;
            if (!setup(z, id, (a >> 16) + 1, cq, b & 1, e->p1))
                return false;
            z->iv = cq ? b >> 16 : 0;
            z->ien = (b & 2) != 0;
            z->cqid = b >> 16;
            if(cq) {
                n.io_queues |= 1u<<id;
                n.vectors |= 1u<<z->iv;
            }
            e->p1 = phys(z->h);
            e->p2 = 0;
            e->cd[1] = (cq ? b & 65535 : b) | 1;
            return true;
        }
        case 0:
        case 4:
            if (!id || id >= Queues)
                return false;
            break;
        case 6:
            bytes = Page;
            if (!(a & 255) && ns < 256)
                r->identify = guest(&S, e->p1, 256);
            break;
        case 2:
            bytes = 4ULL * (1 + (uint64_t)(a >> 16) + ((uint64_t)(b & 65535) << 16));
            break;
        case 9:
        case 10:
            switch (a & 255) {
            case 7:
                if (op == 9)
                    e->cd[1] =
                        ((b >> 16) > 15 ? 15 : b >> 16) << 16 | ((b & 65535) > 15 ? 15 : b & 65535);
                break;
            case 9:
                e->cd[1] = b & 0x10000;
                break;
            case 3:
                bytes = Page;
                break;
            case 12:
                bytes = 256;
                break;
            case 0x81:
                bytes = (b & 1) ? 16 : 8;
                break;
            case 0x0e:
                bytes = 8;
                break;
            case 0x16:
                bytes = 512;
                break;
            case 0x0d:
                if (op == 9)
                    e->cd[1] = 0;
                memset(e->cd + 2, 0, 16);
                break;
            default:
                break;
            }
            break;
        case 8:
        case 12:
        case 0x18:
            break;
        default:
            return false;
        }
    } else
        switch (op) {
        case 0:
        case 8:
            break;
        case 1:
        case 2:
        case 5:
            if (ns >= 256 || !n.lba[ns])
                return false;
            bytes = ((e->cd[2] & 65535) + 1ULL) * n.lba[ns];
            break;
        case 9:
            bytes = ((a & 255) + 1) * 16;
            break;
        default:
            return false;
        }
    return bytes <= 512ULL * Page && translate(e, r, bytes);
}
static void signal_ready(void) {
    unsigned ready = n.pending & ~n.mask;
    n.pending &= ~ready;
    for (unsigned i = 0; i < 16; i++)
        if (ready & (1u << i))
            shadow_signal(&S, i);
}
static void sync_all_cqs_locked(void) {
    if (!n.enabled)
        return;
    for (unsigned q = 0; q < Queues; q++) {
        Queue *z = n.cq + q;
        if (!z->active)
            continue;
        for (unsigned j = 0; j < z->size; j++) {
            CQE *src = (CQE *)z->h + z->pos, *dst = entry(z, 16);
            unsigned last = __atomic_load_n(src->dw + 3, __ATOMIC_ACQUIRE);
            if (((last >> 16) & 1) != z->phase)
                break;
            unsigned sq = src->dw[2] >> 16;
            Request *r = sq < Queues ? lookup(sq, last & 65535, false) : NULL;
            bool ok = !(last & 0x0ffe0000);
            unsigned status = (last >> 17) & 0x7ff;
            bool probe_unsup = !q && r &&
                ((r->op == 0x0a && status == 0x002) ||
                 (r->op == 0x02 && status == 0x109));
            if (!ok || !r) {
                if (probe_unsup)
                    n.admin_unsup++;
                else {
                    if(q) n.io_errors++;
                    else n.admin_errors++;
                    if(S.errors++ < 16)
                        fprintf(stderr,"[NVMe-PT] CQ=%u SQ=%u cid=%u op=%x id=%x status=%#x\n",q,sq,last&65535,r?r->op:255,r?r->id:0,status);
                }
            }
            if(q)n.io_done++;
            if(!q && r && r->op==12)n.aer_done++;
            if (r) {
                if (!q) {
                    if (ok && r->identify) {
                        uint8_t *buf = r->identify;
                        unsigned shift = buf[130 + 4 * (buf[26] & 15)];
                        n.lba[r->ns] = shift == 9 || shift == 12 ? 1u << shift : 0;
                    }
                    if ((ok && r->op == 0) || (!ok && r->op == 1))
                        n.sq[r->id].active = false;
                    if ((ok && r->op == 4) || (!ok && r->op == 5))
                        n.cq[r->id].active = false;
                }
                n.used[r->list] = false;
                r->busy = false;
            }
            memcpy(dst, src, 12);
            __atomic_store_n(dst->dw + 3, last, __ATOMIC_RELEASE);
            S.completed++;
            if (++z->pos == z->size) {
                z->pos = 0;
                z->phase ^= 1;
            }
            if (z->ien)
                n.pending |= 1u << z->iv;
        }
    }
    signal_ready();
}
static void wr(unsigned o, unsigned value) {
    barrier_dma();
    S.bar[0][o / 4] = value;
    barrier_dma();
}
static void disable(void) {
    sync_all_cqs_locked();
    wr(20, 0);
    for (unsigned i = 0; i < 5000 && (S.bar[0][7] & 1); i++)
        usleep(1000);
    n.enabled = false;
    n.cc = 0;
    n.fault = (S.bar[0][7] & 1) != 0;
    S.pending = false;
    if (!n.fault) {
        memset(n.sq, 0, sizeof n.sq);
        memset(n.cq, 0, sizeof n.cq);
        memset(n.req, 0, sizeof n.req);
        memset(n.used, 0, sizeof n.used);
        n.pending = n.mask = 0;
    }
}
static void reset_nv(void) {
    disable();
    n.stride = 4u << (S.bar[0][1] & 15);
}
static uint32_t nv_access(unsigned o, bool write, uint32_t val) {
    if (o + 4 > S.barlen[0])
        return 0;
    if (o >= 4096) {
        if (!write || !n.enabled || n.fault || (o - 4096) % n.stride)
            return 0;
        unsigned db = (o - 4096) / n.stride, q = db / 2;
        if (q >= Queues)
            return 0;
        Queue *z = db & 1 ? n.cq + q : n.sq + q;
        if (!z->active || val >= z->size)
            goto error;
        sync_all_cqs_locked();
        if (db & 1)
            S.pending = false;
        else
            while (z->pos != val) {
                SQE e;
                memcpy(&e, entry(z, 64), 64);
                if (!prepare(q, &e)) {
                    fprintf(stderr, "[NVMe-PT] rejected q=%u op=%#x dw0=%#x ns=%u p1=%#llx p2=%#llx cdw10=%#x cdw11=%#x\n",
                            q, e.dw[0] & 255, e.dw[0], e.dw[1],
                            (unsigned long long)e.p1, (unsigned long long)e.p2, e.cd[0], e.cd[1]);
                    goto error;
                }
                memcpy(z->h + z->pos * 64, &e, 64);
                z->pos = (z->pos + 1) % z->size;
                S.submitted++;
                if(q)n.io_posted++;
                else if((e.dw[0]&255)==12)n.aer_posted++;
            }
        wr(o, val);
        return 0;
    }
    if (o == 0) {
        unsigned cap = S.bar[0][0];
        return (cap & 0xffff0000) | ((cap & 65535) > 255 ? 255 : cap & 65535);
    }
    if (o == 4 || o == 8)
        return S.bar[0][o / 4];
    if (o == 28) {
        sync_all_cqs_locked();
        return S.bar[0][7] | (n.fault ? 2 : 0);
    }
    if (o == 12 || o == 16) {
        if (write) {
            if (o == 12)
                n.mask |= val;
            else
                n.mask &= ~val;
            signal_ready();
        }
        return n.mask;
    }
    if (o == 36) {
        if (write && !n.enabled) {
            n.aqa = ((val & 4095) > 255 ? 255 : val & 4095) |
                    ((((val >> 16) & 4095) > 255 ? 255 : (val >> 16) & 4095) << 16);
            wr(o, n.aqa);
        }
        return n.aqa;
    }
    if (o >= 40 && o < 56) {
        uint64_t *addr = o < 48 ? &n.asq : &n.acq;
        unsigned shift = (o & 4) * 8;
        if (write && !n.enabled) {
            *addr = (*addr & ~(0xffffffffULL << shift)) | ((uint64_t)val << shift);
            wr(o, (S.dma + (o < 48 ? 0 : 4 * Page)) >> shift);
        }
        return *addr >> shift;
    }
    if (o == 20) {
        if (!write)
            return n.cc;
        if (!(val & 1)) {
            disable();
            return 0;
        }
        fprintf(stderr,"[NVMe-PT] CC=%#x AQA=%#x ASQ=%#llx ACQ=%#llx CSTS=%#x\n",val,n.aqa,(unsigned long long)n.asq,(unsigned long long)n.acq,S.bar[0][7]);
        // Admin-only initialization may leave IOSQES/IOCQES at zero.
        if (!(val & 0xff0000)) val |= 0x460000;
        if (n.fault || (val & 0x7f0) || ((val >> 16) & 255) != 0x46)
            goto error;
        if (!n.enabled) {
            if (!setup(n.sq, 0, (n.aqa & 255) + 1, false, true, n.asq) ||
                !setup(n.cq, 0, (n.aqa >> 16) + 1, true, true, n.acq))
                goto error;
            wr(40, S.dma);
            wr(44, S.dma >> 32);
            wr(48, S.dma + 4 * Page);
            wr(52, (S.dma + 4 * Page) >> 32);
            n.enabled = true;
        }
        n.cc = val;
        wr(o, val);
        if (val & 0xc000)
            sync_all_cqs_locked();
    }
    return 0;
error:
    fprintf(stderr,"[NVMe-PT] rejected MMIO off=%#x value=%#x cc=%#x\n",o,val,n.cc);
    n.fault = true;
    S.errors++;
    return 0;
}
// Fail closed on mounted media, unknown topology, or an appliance ESP.
// The initramfs is single-purpose and does not run an automounter.
static bool safe_media(const char *name) {
    char path[320];
    snprintf(path, sizeof path, "/dev/%s", name);
    int fd = open(path, O_RDONLY | O_EXCL | O_CLOEXEC);
    if (fd < 0)
        return false;
    unsigned char sector[512];
    bool ok = read(fd, sector, 512) == 512;
    close(fd);
    if (!ok)
        return false;
    mkdir("/tmp/check-esp", 0700);
    if (!mount(path, "/tmp/check-esp", "vfat", MS_RDONLY | MS_NODEV | MS_NOEXEC | MS_NOSUID, NULL)) {
        bool safe = access("/tmp/check-esp/EFI/BOOT/BOOTAA64.EFI", F_OK) < 0 && errno == ENOENT;
        return !umount("/tmp/check-esp") && safe;
    }
    return errno == EINVAL && memcmp(sector + 54, "FAT", 3) && memcmp(sector + 82, "FAT", 3);
}
static bool match(const struct chimera_pci_dev *d) {
    if (d->class_code != 0x010802 || strcmp(d->driver, "nvme"))
        return false;
    char bdf[64], link[512], path[1024];
    snprintf(bdf, sizeof bdf, "/%04x:%02x:%02x.%u/nvme/", d->domain, d->bus, d->dev, d->fn);
    DIR *dir = opendir("/sys/block");
    if (!dir)
        return false;
    unsigned found = 0;
    bool ok = true;
    struct dirent *de;
    while (ok && (de = readdir(dir))) {
        if (strncmp(de->d_name, "nvme", 4))
            continue;
        snprintf(path, sizeof path, "/sys/block/%s", de->d_name);
        ssize_t len = readlink(path, link, sizeof link - 1);
        if (len <= 0 || len == (ssize_t)sizeof(link) - 1) {
            ok = false;
            break;
        }
        link[len] = 0;
        if (!strstr(link, bdf))
            continue;
        if (++found > 1 || !safe_media(de->d_name)) {
            ok = false;
            break;
        }
        DIR *parts = opendir(path);
        if (!parts) {
            ok = false;
            break;
        }
        struct dirent *p;
        while ((p = readdir(parts)))
            if (!strncmp(p->d_name, "nvme", 4) && !safe_media(p->d_name)) {
                ok = false;
                break;
            }
        closedir(parts);
        snprintf(path, sizeof path, "/sys/block/%s/queue/logical_block_size", de->d_name);
        FILE *f = fopen(path, "r");
        unsigned size;
        if (!f || fscanf(f, "%u", &size) != 1 || (size != 512 && size != 4096))
            ok = false;
        else
            n.lba[1] = size;
        if (f)
            fclose(f);
    }
    closedir(dir);
    fprintf(stderr, "[NVMe-PT] %s namespaces=%u safe=%d\n", bdf, found, ok);
    return ok && found == 1;
}
bool bm_nvme_pt_init(ShadowArgs args) {
    S.reset = reset_nv;
    S.sync = sync_all_cqs_locked;
    S.access = nv_access;
    return shadow_start(&S, args, 6, match);
}
void bm_nvme_pt_shutdown(void) { shadow_stop(&S); }

void bm_nvme_pt_dump(void) {
    if (!S.active) return;
    pthread_mutex_lock(&S.lock);
    fprintf(stderr,"[NVMe-PT] IO submitted=%llu completed=%llu errors=%llu queues=%#x vectors=%#x admin_errors=%llu admin_unsup=%llu AER=%llu/%llu total=%llu/%llu errors=%llu\n",
        n.io_posted,n.io_done,n.io_errors,n.io_queues,n.vectors,n.admin_errors,n.admin_unsup,n.aer_done,n.aer_posted,S.completed,S.submitted,S.errors);
    pthread_mutex_unlock(&S.lock);
}
void bm_nvme_pt_set_ram_layout(uint64_t ram_bytes, uint64_t below_4g, bool packed_va) {
    shadow_set_ram_layout(&S, ram_bytes, below_4g, packed_va);
}
void bm_nvme_pt_set_signal_vec(void (*fn)(void *opaque, unsigned vec), void *opaque) {
    pthread_mutex_lock(&S.lock);
    S.signal_vec = fn;
    S.signal_opaque = opaque;
    pthread_mutex_unlock(&S.lock);
}
bool bm_nvme_pt_probe_host(int dev_fd, uint32_t *pci_id_out, uint32_t *bar0_len_out) {
    struct chimera_pci_list list = {0};
    if (dev_fd < 0 || ioctl(dev_fd, CHIMERA_IOC_SCAN_PCI, &list))
        return false;
    for (unsigned j = 0; j < list.count && j < CHIMERA_MAX_PCI_DEVS; j++) {
        struct chimera_pci_dev *d = &list.devs[j];
        if (!match(d) || d->bar[0].len < 8192u || (d->bar[0].start & 4095u))
            continue;
        if (pci_id_out)
            *pci_id_out = (uint32_t)d->vendor | ((uint32_t)d->device << 16);
        if (bar0_len_out)
            *bar0_len_out = d->bar[0].len > 65536u ? 65536u : (uint32_t)d->bar[0].len;
        return true;
    }
    return false;
}
void bm_nvme_pt_reset_guest(void) {
    if (!S.active) return;
    pthread_mutex_lock(&S.lock);
    S.reset();
    S.pending = false;
    pthread_mutex_unlock(&S.lock);
}
bool bm_nvme_pt_active(void) { return S.active; }
bool bm_nvme_pt_irq_pending(void) { return S.active && S.pending; }
uint32_t bm_nvme_pt_bar0_size(void) { return S.barlen[0] ? S.barlen[0] : 16384u; }
uint64_t bm_nvme_pt_bar_access(unsigned bar, unsigned off, unsigned size, bool write, uint64_t val) {
    if (!S.active || bar != 0)
        return write ? 0 : UINT64_MAX;
    if (size == 8 && !(off & 7)) {
        pthread_mutex_lock(&S.lock);
        uint64_t v = 0;
        if (write) {
            S.access(off, true, (uint32_t)val);
            S.access(off + 4, true, (uint32_t)(val >> 32));
        } else {
            v = S.access(off, false, 0);
            v |= (uint64_t)S.access(off + 4, false, 0) << 32;
        }
        pthread_mutex_unlock(&S.lock);
        return v;
    }
    if (size != 4 || (off & 3))
        return write ? 0 : UINT64_MAX;
    pthread_mutex_lock(&S.lock);
    uint64_t v = S.access(off, write, (uint32_t)val);
    pthread_mutex_unlock(&S.lock);
    return v;
}
