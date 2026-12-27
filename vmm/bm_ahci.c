#include "../kmod/bm_ram_map.h"
#include <stdbool.h>
#include "bm_mmc.h"
/*
 * bm_ahci.c — Virtual Intel ICH9 AHCI 1.3 SATA controller (PCI 0:2.0, 8086:2922)
 * for Windows 10 inbox storahci.sys + cdrom.sys.
 *   Guest Port 0 -> unused
 *   Guest Port 1 -> Host HDD    (SATA HDD 512B persistent target disk)
 *   Guest Port 2 -> Host CD-ROM (SATAPI 2048B optical drive /dev/sr0..sr3)
 */
#include "bm_ahci.h"
#include "bm_host_ahci.h"
#include "fb_console.h"
#include <string.h>
#ifdef __linux__
#include <sys/uio.h>
extern bool bm_host_ahci_readv(int port, uint64_t lba, uint32_t total_sectors,
                               const struct iovec *iov, int iovcnt);
extern bool bm_host_ahci_writev(int port, uint64_t lba, uint32_t total_sectors,
                                const struct iovec *iov, int iovcnt);
#endif

#define MAX_GPORTS 4

typedef struct {
    uint64_t clb;
    uint64_t fb;
    uint32_t is;
    uint32_t ie;
    uint32_t cmd;
    uint32_t tfd;
    uint32_t sig;
    uint32_t ssts;
    uint32_t sctl;
    uint32_t serr;
    uint32_t sact;
    uint32_t ci;
    int      host_port; /* -1 if absent */
    int      type;      /* 0=none, 1=HDD, 2=CDROM */
    bool     srst;
    uint8_t  sense_key, sense_asc, sense_ascq;
} GuestPort;

static uint8_t   *g_ram = 0;
static uint64_t   g_ram_size = 0;
static uint32_t   g_pci_cmd = 0x0006U;
static uint32_t   g_bar5 = (uint32_t)BM_AHCI_BAR5_DEFAULT;
static uint32_t   g_ghc = (1U << 31); /* AE=1 */
static uint32_t   g_pi = 0;
static uint32_t   g_is = 0;
static GuestPort  g_gp[MAX_GPORTS];
static uint8_t    g_xfer_buf[65536];
static uint64_t   g_cmd_cnt = 0, g_rd_cnt = 0, g_wr_cnt = 0;
static uint32_t   g_low_wr_log = 0;
static bool       g_defer_gis = false;

static void update_global_is(void) {
    if (g_defer_gis) return;
    uint32_t is = 0;
    for (int i = 0; i < MAX_GPORTS; i++) {
        if ((g_gp[i].is & g_gp[i].ie) != 0) is |= (1U << i);
    }
    __atomic_store_n(&g_is, is, __ATOMIC_RELEASE);
}

static inline bool ram_range_ok(uint64_t addr, uint64_t len) {
    return bm_span(addr,len,g_ram_size);
}

static inline uint32_t rd32_ram(uint64_t gpa) {
    if (!ram_range_ok(gpa, 4)) return 0;
    return *(uint32_t *)(g_ram + gpa);
}
static inline void wr32_ram(uint64_t gpa, uint32_t v) {
    if (ram_range_ok(gpa, 4)) *(uint32_t *)(g_ram + gpa) = v;
}

static void put_ata_str(uint8_t *buf, int word_off, int words, const char *s) {
    int n = (int)strlen(s);
    for (int i = 0; i < words * 2; i += 2) {
        uint8_t c0 = (i < n) ? (uint8_t)s[i] : ' ';
        uint8_t c1 = (i + 1 < n) ? (uint8_t)s[i + 1] : ' ';
        buf[word_off * 2 + i]     = c1;
        buf[word_off * 2 + i + 1] = c0;
    }
}

static uint32_t prdt_read_from_buf(uint64_t ctbl, uint16_t prdtl, const uint8_t *src, uint32_t total) {
    uint32_t pos = 0;
    for (uint16_t i = 0; i < prdtl && pos < total; i++) {
        uint64_t ent = ctbl + 0x80ULL + (uint64_t)i * 16ULL;
        uint64_t dba = ((uint64_t)rd32_ram(ent + 4) << 32) | rd32_ram(ent);
        uint32_t dbc = (rd32_ram(ent + 12) & 0x3FFFFFU) + 1U;
        uint32_t n = (total - pos < dbc) ? (total - pos) : dbc;
        if (ram_range_ok(dba, n)) memcpy(g_ram + dba, src + pos, n);
        pos += n;
    }
    return pos;
}

static __attribute__((unused)) uint32_t prdt_write_to_buf(uint64_t ctbl, uint16_t prdtl, uint8_t *dst, uint32_t total) {
    uint32_t pos = 0;
    for (uint16_t i = 0; i < prdtl && pos < total; i++) {
        uint64_t ent = ctbl + 0x80ULL + (uint64_t)i * 16ULL;
        uint64_t dba = ((uint64_t)rd32_ram(ent + 4) << 32) | rd32_ram(ent);
        uint32_t dbc = (rd32_ram(ent + 12) & 0x3FFFFFU) + 1U;
        uint32_t n = (total - pos < dbc) ? (total - pos) : dbc;
        if (ram_range_ok(dba, n)) memcpy(dst + pos, g_ram + dba, n);
        pos += n;
    }
    return pos;
}

static bool prdt_transfer_disk(int host_port, uint64_t lba, uint32_t bsz, uint32_t count,
                               uint64_t ctbl, uint16_t prdtl, bool is_write, uint32_t *done_out) {
    if (bsz == 0) return false;
    if (count > 0 && prdtl == 0) return false;
    if ((uint64_t)count > UINT64_MAX / (uint64_t)bsz) return false;
    uint64_t total = (uint64_t)count * (uint64_t)bsz;
    uint64_t pos = 0;
    uint32_t prdt_i = 0, prdt_off = 0;
    while (pos < total && prdt_i < prdtl) {
#ifdef __linux__
        /* Zero-copy scatter-gather fast path: coalesce up to 64 sector-aligned PRDTs */
        if (prdt_off == 0) {
            struct iovec iov[64];
            int iovcnt = 0;
            uint32_t j = prdt_i;
            uint64_t batch = 0;
            uint64_t max_batch = (4ULL << 20);
            uint32_t next_off = 0;
            while (j < prdtl && iovcnt < 64 && batch < total - pos && batch < max_batch) {
                uint64_t e = ctbl + 0x80ULL + (uint64_t)j * 16ULL;
                if (!ram_range_ok(e, 16)) return false;
                uint64_t d = ((uint64_t)rd32_ram(e + 4) << 32) | rd32_ram(e);
                uint32_t c = (rd32_ram(e + 12) & 0x3FFFFFU) + 1U;
                uint64_t rem = (total - pos) - batch;
                uint64_t take = (c < rem) ? (uint64_t)c : rem;
                if (batch + take > max_batch) take = max_batch - batch;
                if (take == 0 || (take % bsz) != 0) break;
                if (!ram_range_ok(d, take)) return false;
                iov[iovcnt].iov_base = g_ram + d;
                iov[iovcnt].iov_len = (size_t)take;
                iovcnt++;
                batch += take;
                if (take < c) { next_off = (uint32_t)take; break; }
                j++;
            }
            if (iovcnt > 0) {
                uint32_t nsec_b = (uint32_t)(batch / bsz);
                bool ok = is_write ? bm_host_ahci_writev(host_port, lba, nsec_b, iov, iovcnt)
                                   : bm_host_ahci_readv(host_port, lba, nsec_b, iov, iovcnt);
                if (!ok) return false;
                if (is_write) __atomic_fetch_add(&g_wr_cnt, 1, __ATOMIC_RELAXED);
                else          __atomic_fetch_add(&g_rd_cnt, 1, __ATOMIC_RELAXED);
                lba += nsec_b;
                pos += batch;
                prdt_i = j;
                prdt_off = next_off;
                continue;
            }
        }
#endif
        uint64_t ent = ctbl + 0x80ULL + (uint64_t)prdt_i * 16ULL;
        if (!ram_range_ok(ent, 16)) return false;
        uint64_t dba = ((uint64_t)rd32_ram(ent + 4) << 32) | rd32_ram(ent);
        uint32_t dbc = (rd32_ram(ent + 12) & 0x3FFFFFU) + 1U;
        if (prdt_off >= dbc) return false;
        uint32_t avail = dbc - prdt_off;
        uint64_t max_bytes = sizeof(g_xfer_buf);
        uint64_t chunk64 = total - pos;
        if (chunk64 > avail) chunk64 = avail;
        if (chunk64 > max_bytes) chunk64 = max_bytes;
        uint32_t chunk = (uint32_t)chunk64;
        /* Keep transfers sector-aligned when possible */
        if (chunk >= bsz) chunk = (chunk / bsz) * bsz;
        else {
            /* Partial-sector boundary across PRDTs: transfer 1 full sector via bounce */
            if (!is_write) {
                if (!bm_host_ahci_read(host_port, lba, 1, g_xfer_buf)) return false;
                uint32_t rem = bsz, soff = 0;
                while (rem > 0 && prdt_i < prdtl) {
                    ent = ctbl + 0x80ULL + (uint64_t)prdt_i * 16ULL;
                    if (!ram_range_ok(ent, 16)) return false;
                    dba = ((uint64_t)rd32_ram(ent + 4) << 32) | rd32_ram(ent);
                    dbc = (rd32_ram(ent + 12) & 0x3FFFFFU) + 1U;
                    if (prdt_off >= dbc) return false;
                    uint32_t take = dbc - prdt_off;
                    if (take > rem) take = rem;
                    if (!ram_range_ok(dba, prdt_off) || !ram_range_ok(dba + prdt_off, take))
                        return false;
                    memcpy(g_ram + dba + prdt_off, g_xfer_buf + soff, take);
                    soff += take; rem -= take; pos += take; prdt_off += take;
                    if (prdt_off >= dbc) { prdt_i++; prdt_off = 0; }
                }
                lba += 1;
                g_rd_cnt++;
                continue;
            } else {
                uint32_t rem = bsz, soff = 0;
                while (rem > 0 && prdt_i < prdtl) {
                    ent = ctbl + 0x80ULL + (uint64_t)prdt_i * 16ULL;
                    if (!ram_range_ok(ent, 16)) return false;
                    dba = ((uint64_t)rd32_ram(ent + 4) << 32) | rd32_ram(ent);
                    dbc = (rd32_ram(ent + 12) & 0x3FFFFFU) + 1U;
                    if (prdt_off >= dbc) return false;
                    uint32_t take = dbc - prdt_off;
                    if (take > rem) take = rem;
                    if (!ram_range_ok(dba, prdt_off) || !ram_range_ok(dba + prdt_off, take))
                        return false;
                    memcpy(g_xfer_buf + soff, g_ram + dba + prdt_off, take);
                    soff += take; rem -= take; pos += take; prdt_off += take;
                    if (prdt_off >= dbc) { prdt_i++; prdt_off = 0; }
                }
                if (rem > 0) return false;
                if (!bm_host_ahci_write(host_port, lba, 1, g_xfer_buf)) return false;
                lba += 1;
                g_wr_cnt++;
                continue;
            }
        }
        uint32_t nsec = chunk / bsz;
        if (!ram_range_ok(dba, prdt_off) || !ram_range_ok(dba + prdt_off, chunk))
            return false;
        if (!is_write) {
            if (!bm_host_ahci_read(host_port, lba, nsec, g_xfer_buf)) return false;
            memcpy(g_ram + dba + prdt_off, g_xfer_buf, chunk);
            g_rd_cnt++;
        } else {
            memcpy(g_xfer_buf, g_ram + dba + prdt_off, chunk);
            if (!bm_host_ahci_write(host_port, lba, nsec, g_xfer_buf)) return false;
            g_wr_cnt++;
        }
        lba += nsec; pos += chunk; prdt_off += chunk;
        if (prdt_off >= dbc) { prdt_i++; prdt_off = 0; }
    }
    if (is_write && pos < total) return false;
    if (done_out) *done_out = (pos > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (uint32_t)pos;
    return true;
}

static void post_d2h(int p, uint8_t status, uint8_t err) {
    GuestPort *gp = &g_gp[p];
    gp->tfd = (uint32_t)status | ((uint32_t)err << 8);
    if (gp->fb && ram_range_ok(gp->fb, 0x60)) {
        uint8_t *rfis = g_ram + gp->fb + 0x40;
        memset(rfis, 0, 20);
        rfis[0] = 0x34; /* D2H Register FIS */
        rfis[1] = 0x40; /* Interrupt bit */
        rfis[2] = status;
        rfis[3] = err;
    }
    gp->is |= (status & 0x01U) ? ((1U << 30) | (1U << 0)) : (1U << 0);
    update_global_is();
}

static void post_d2h_sig(int p, uint8_t status, uint8_t err, bool set_tfes) {
    GuestPort *gp = &g_gp[p];
    bool is_cd = (gp->type == BM_HOST_AHCI_CDROM);
    gp->sig = is_cd ? 0xEB140101U : 0x00000101U;
    gp->tfd = (uint32_t)status | ((uint32_t)err << 8);
    if (gp->fb && ram_range_ok(gp->fb, 0x60)) {
        uint8_t *rfis = g_ram + gp->fb + 0x40;
        memset(rfis, 0, 20);
        rfis[0] = 0x34; /* D2H Register FIS */
        rfis[1] = 0x40; /* Interrupt bit */
        rfis[2] = status;
        rfis[3] = err;
        rfis[4] = 0x01;
        rfis[5] = is_cd ? 0x14 : 0x00;
        rfis[6] = is_cd ? 0xEB : 0x00;
        rfis[12] = 0x01;
    }
    gp->is |= set_tfes ? ((1U << 30) | (1U << 0)) : (1U << 0);
    update_global_is();
}

static void atapi_sense(int p, uint8_t key, uint8_t asc, uint8_t ascq) {
    GuestPort *gp = &g_gp[p];
    gp->sense_key = key;
    gp->sense_asc = asc;
    gp->sense_ascq = ascq;
    post_d2h(p, 0x51, (uint8_t)(key << 4));
}

static void put_be16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v);
}

static void put_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v);
}

static void put_toc_addr(uint8_t *dst, uint32_t lba, bool msf) {
    if (msf) {
        uint32_t t = lba + 150U;
        uint32_t f = t % 75U;
        t /= 75U;
        uint32_t s = t % 60U;
        uint32_t m = t / 60U;
        dst[0] = 0;
        dst[1] = (uint8_t)(m > 99 ? 99 : m);
        dst[2] = (uint8_t)s;
        dst[3] = (uint8_t)f;
    } else {
        put_be32(dst, lba);
    }
}

static int append_mode_page(uint8_t page, uint8_t pc, uint8_t *out, uint32_t max_len) {
    uint8_t tmp[32];
    uint32_t len = 0;
    memset(tmp, 0, sizeof(tmp));
    switch (page) {
    case 0x01: /* Read/Write Error Recovery */
        len = 12;
        tmp[0] = 0x01; tmp[1] = 0x0A;
        if (pc != 1) tmp[3] = 0x03;
        break;
    case 0x0E: /* CD Audio Control */
        len = 16;
        tmp[0] = 0x0E; tmp[1] = 0x0E;
        if (pc != 1) {
            tmp[2] = 0x04;
            tmp[8] = 0x01; tmp[9] = 0xFF;
            tmp[10] = 0x02; tmp[11] = 0xFF;
        }
        break;
    case 0x1A: /* Power Condition */
        len = 12;
        tmp[0] = 0x1A; tmp[1] = 0x0A;
        break;
    case 0x2A: /* CD/DVD Capabilities & Mechanical Status (MMC-5) */
        len = 28;
        tmp[0] = 0x2A; tmp[1] = 0x1A;
        if (pc != 1) {
            tmp[2] = 0x0F; /* read CD-R, CD-RW, Method 2, DVD-ROM */
            tmp[3] = 0x00; /* read-only */
            tmp[4] = 0x71; /* AudioPlay, MultiSession, Mode2Form2, Mode2Form1 */
            tmp[5] = 0x00;
            tmp[6] = 0x29; /* tray, eject, lock */
            tmp[7] = 0x00;
            tmp[8] = 0x10; tmp[9] = 0x00;  /* max read speed */
            tmp[10] = 0x00; tmp[11] = 0x02; /* volume levels */
            tmp[12] = 0x02; tmp[13] = 0x00; /* 512 KiB buffer */
            tmp[14] = 0x10; tmp[15] = 0x00; /* current read speed */
        }
        break;
    default:
        return -1;
    }
    if (len > max_len) return -1;
    memcpy(out, tmp, len);
    return (int)len;
}

static uint32_t append_feature(uint8_t *resp, uint32_t pos, uint32_t cap,
                               uint16_t start_feat, uint8_t rt,
                               uint16_t code, uint8_t flags, const uint8_t *data, uint8_t dlen) {
    bool is_cur = (flags & 0x01U) != 0;
    if (rt == 1 && !is_cur) return pos;
    if (rt == 2 && code != start_feat) return pos;
    if (rt != 2 && code < start_feat) return pos;
    if (pos + 4U + dlen > cap) return pos;
    put_be16(resp + pos, code);
    resp[pos + 2] = flags;
    resp[pos + 3] = dlen;
    if (dlen && data) memcpy(resp + pos + 4, data, dlen);
    return pos + 4U + dlen;
}

static void mmc_error(BmMmc *m, uint8_t key, uint8_t asc, uint8_t ascq) {
    m->error = true;
    m->sense_key = key;
    m->sense_asc = asc;
    m->sense_ascq = ascq;
}

void bm_mmc_decode(BmMmc *gp, int host_port, const uint8_t *cdb) {
    gp->length = gp->count = 0;
    gp->error = false;
    uint8_t op = cdb[0];
    uint64_t total_sec = bm_host_ahci_port_sectors(host_port);
    uint32_t bsz = bm_host_ahci_port_blocksize(host_port);
    if (bsz != 2048 && bsz != 512) bsz = 2048;
    uint8_t *resp = gp->data;
    memset(resp, 0, sizeof(gp->data));

    switch (op) {
    case 0xbd: // MECHANISM STATUS, fixed tray
        gp->length = ((uint32_t)cdb[8] << 8) | cdb[9];
        if (gp->length > 8) gp->length = 8;
        return;
    case 0x42: // READ SUB-CHANNEL, no audio in progress
        resp[1] = 0x15;
        gp->length = ((uint32_t)cdb[7] << 8) | cdb[8];
        if (gp->length > 4) gp->length = 4;
        return;
    case 0x00: /* TEST UNIT READY */
        if (total_sec == 0) {
            mmc_error(gp, 0x02, 0x3A, 0x00); /* MEDIUM NOT PRESENT */
            return;
        }
        return;

    case 0x1E: /* PREVENT ALLOW MEDIUM REMOVAL */
    case 0x1B: /* START STOP UNIT */
        return;

    case 0x03: { /* REQUEST SENSE */
        uint32_t alloc = cdb[4];
        resp[0] = 0x70;
        resp[2] = gp->sense_key;
        resp[7] = 10;
        resp[12] = gp->sense_asc;
        resp[13] = gp->sense_ascq;
        gp->sense_key = gp->sense_asc = gp->sense_ascq = 0;
        gp->length = alloc < 18U ? alloc : 18U;
        return;
    }

    case 0x12: { /* INQUIRY */
        uint32_t alloc = ((uint32_t)cdb[3] << 8) | cdb[4];
        if (cdb[1] & 0x01U) { /* EVPD */
            uint8_t page = cdb[2];
            if (page == 0x00) {
                resp[0] = 0x05; resp[1] = 0x00; resp[2] = 0x00; resp[3] = 0x02;
                resp[4] = 0x00; resp[5] = 0x80;
                gp->length = alloc < 6U ? alloc : 6U;
                        return;
            } else if (page == 0x80) {
                resp[0] = 0x05; resp[1] = 0x80; resp[2] = 0x00; resp[3] = 0x0C;
                memcpy(resp + 4, "CHIMERA-CD02", 12);
                gp->length = alloc < 16U ? alloc : 16U;
                        return;
            }
            mmc_error(gp, 0x05, 0x24, 0x00); /* INVALID FIELD IN CDB */
            return;
        }
        if (cdb[2] != 0) {
            mmc_error(gp, 0x05, 0x24, 0x00);
            return;
        }
        resp[0] = 0x05; /* CD/DVD-ROM */
        resp[1] = 0x80; /* Removable */
        resp[2] = 0x05; /* SPC-3 */
        resp[3] = 0x02;
        resp[4] = 31;
        memcpy(resp + 8,  "CHIMERA ", 8);
        memcpy(resp + 16, "Virtual DVD-ROM ", 16);
        memcpy(resp + 32, "1.0 ", 4);
        gp->length = alloc < 36U ? alloc : 36U;
        return;
    }

    case 0x25: { /* READ CAPACITY(10) */
        if (total_sec == 0) {
            mmc_error(gp, 0x02, 0x3A, 0x00);
            return;
        }
        uint32_t last = (total_sec > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (uint32_t)(total_sec - 1ULL);
        put_be32(resp + 0, last);
        put_be32(resp + 4, bsz);
        gp->length = 8;
        return;
    }

    case 0x28: { /* READ(10) */
        uint64_t lba = ((uint64_t)cdb[2] << 24) | ((uint64_t)cdb[3] << 16) |
                       ((uint64_t)cdb[4] << 8)  | (uint64_t)cdb[5];
        uint32_t cnt = ((uint32_t)cdb[7] << 8) | (uint32_t)cdb[8];
        if (cnt == 0) { return; }
        if (total_sec == 0) { mmc_error(gp, 0x02, 0x3A, 0x00); return; }
        if (lba >= total_sec || cnt > total_sec - lba) {
            mmc_error(gp, 0x05, 0x21, 0x00); /* LBA OUT OF RANGE */
            return;
        }
        gp->lba = lba;
        gp->count = cnt;
        return;
    }

    case 0xA8: { /* READ(12) */
        uint64_t lba = ((uint64_t)cdb[2] << 24) | ((uint64_t)cdb[3] << 16) |
                       ((uint64_t)cdb[4] << 8)  | (uint64_t)cdb[5];
        uint32_t cnt = ((uint32_t)cdb[6] << 24) | ((uint32_t)cdb[7] << 16) |
                       ((uint32_t)cdb[8] << 8)  | (uint32_t)cdb[9];
        if (cnt == 0) { return; }
        if (total_sec == 0) { mmc_error(gp, 0x02, 0x3A, 0x00); return; }
        if (lba >= total_sec || cnt > total_sec - lba) {
            mmc_error(gp, 0x05, 0x21, 0x00);
            return;
        }
        gp->lba = lba;
        gp->count = cnt;
        return;
    }

    case 0x43: { /* READ TOC/PMA/ATIP */
        if (total_sec == 0) { mmc_error(gp, 0x02, 0x3A, 0x00); return; }
        bool msf = (cdb[1] & 0x02U) != 0;
        uint8_t fmt = (uint8_t)(cdb[2] & 0x0FU);
        if (fmt == 0) fmt = (uint8_t)((cdb[9] >> 6) & 0x03U);
        uint8_t track = cdb[6];
        uint16_t alloc = (uint16_t)(((uint16_t)cdb[7] << 8) | cdb[8]);
        uint32_t len = 0;

        if (fmt == 0) { /* Formatted TOC */
            if (track > 1 && track != 0xAA) {
                mmc_error(gp, 0x05, 0x24, 0x00);
                return;
            }
            resp[2] = 0x01; resp[3] = 0x01;
            uint32_t off = 4;
            if (track <= 1) {
                resp[off + 0] = 0; resp[off + 1] = 0x14; resp[off + 2] = 0x01; resp[off + 3] = 0;
                put_toc_addr(resp + off + 4, 0, msf);
                off += 8;
            }
            resp[off + 0] = 0; resp[off + 1] = 0x14; resp[off + 2] = 0xAA; resp[off + 3] = 0;
            put_toc_addr(resp + off + 4, (uint32_t)total_sec, msf);
            off += 8;
            put_be16(resp, (uint16_t)(off - 2));
            len = off;
        } else if (fmt == 1) { /* Multi-session Info */
            put_be16(resp, 10);
            resp[2] = 0x01; resp[3] = 0x01;
            resp[4] = 0; resp[5] = 0x14; resp[6] = 0x01; resp[7] = 0;
            put_toc_addr(resp + 8, 0, msf);
            len = 12;
        } else if (fmt == 2) { /* Raw TOC */
            uint8_t *d;
            put_be16(resp, 46);
            resp[2] = 0x01; resp[3] = 0x01;
            d = resp + 4;  d[0] = 1; d[1] = 0x14; d[3] = 0xA0; d[8] = 1; d[9] = 0x00;
            d = resp + 15; d[0] = 1; d[1] = 0x14; d[3] = 0xA1; d[8] = 1;
            d = resp + 26; d[0] = 1; d[1] = 0x14; d[3] = 0xA2; put_toc_addr(d + 7, (uint32_t)total_sec, true);
            d = resp + 37; d[0] = 1; d[1] = 0x14; d[3] = 0x01; d[8] = 0; d[9] = 2; d[10] = 0;
            len = 48;
        } else {
            mmc_error(gp, 0x05, 0x24, 0x00);
            return;
        }
        gp->length = alloc < len ? alloc : len;
        return;
    }

    case 0x46: { /* GET CONFIGURATION */
        uint8_t rt = (uint8_t)(cdb[1] & 0x03U);
        uint16_t start_feat = (uint16_t)(((uint16_t)cdb[2] << 8) | cdb[3]);
        uint16_t alloc = (uint16_t)(((uint16_t)cdb[7] << 8) | cdb[8]);
        uint8_t cur_bit = total_sec ? 0x01U : 0x00U;
        uint32_t pos = 8;
        const uint8_t prof_list[8] = {
            0x00, 0x10, cur_bit, 0x00, /* DVD-ROM (current when disc present) */
            0x00, 0x08, 0x00,    0x00  /* CD-ROM */
        };
        const uint8_t core_data[8] = { 0x00, 0x00, 0x00, 0x02, 0x01, 0x00, 0x00, 0x00 }; /* ATAPI, DBE=1 */
        const uint8_t morph_data[4] = { 0x02, 0x00, 0x00, 0x00 }; /* OCEvent=1 */
        const uint8_t rem_data[4] = { 0x29, 0x00, 0x00, 0x00 };   /* tray, eject, lock */
        const uint8_t rr_data[8] = { 0x00, 0x00, 0x08, 0x00, 0x00, 0x01, 0x00, 0x00 }; /* 2048B, blocking=1 */
        const uint8_t cd_read[4] = { 0x00, 0x00, 0x00, 0x00 };
        const uint8_t dvd_read[4] = { 0x00, 0x00, 0x00, 0x00 };
        const uint8_t to_data[4] = { 0x00, 0x00, 0x00, 0x00 };

        pos = append_feature(resp, pos, sizeof(gp->data), start_feat, rt, 0x0000, 0x03, prof_list, 8);
        pos = append_feature(resp, pos, sizeof(gp->data), start_feat, rt, 0x0001, 0x0B, core_data, 8);
        pos = append_feature(resp, pos, sizeof(gp->data), start_feat, rt, 0x0002, 0x07, morph_data, 4);
        pos = append_feature(resp, pos, sizeof(gp->data), start_feat, rt, 0x0003, 0x03, rem_data, 4);
        pos = append_feature(resp, pos, sizeof(gp->data), start_feat, rt, 0x0010, cur_bit, rr_data, 8);
        pos = append_feature(resp, pos, sizeof(gp->data), start_feat, rt, 0x001E, 0x08, cd_read, 4);
        pos = append_feature(resp, pos, sizeof(gp->data), start_feat, rt, 0x001F, (uint8_t)(0x04U | cur_bit), dvd_read, 4);
        pos = append_feature(resp, pos, sizeof(gp->data), start_feat, rt, 0x0100, 0x03, NULL, 0);
        pos = append_feature(resp, pos, sizeof(gp->data), start_feat, rt, 0x0105, 0x07, to_data, 4);

        put_be32(resp + 0, pos - 4U);
        put_be16(resp + 6, total_sec ? 0x0010U : 0x0000U); /* Current profile: DVD-ROM */
        gp->length = alloc < pos ? alloc : pos;
        return;
    }

    case 0x4A: { /* GET EVENT STATUS NOTIFICATION */
        uint16_t alloc = (uint16_t)(((uint16_t)cdb[7] << 8) | cdb[8]);
        if (!(cdb[1] & 0x01U)) { /* require polled mode */
            mmc_error(gp, 0x05, 0x24, 0x00);
            return;
        }
        uint32_t len;
        if (cdb[4] & 0x10U) { /* Media class requested */
            put_be16(resp, 6);
            resp[2] = 0x04; /* Notification Class = Media */
            resp[3] = 0x10; /* Supported Classes = Media */
            resp[4] = 0x00; /* No Change */
            resp[5] = total_sec ? 0x02 : 0x00; /* bit 1 = Media Present */
            len = 8;
        } else {
            put_be16(resp, 2);
            resp[2] = 0x80; /* NEA = 1 */
            resp[3] = 0x10; /* Supported Classes = Media */
            len = 4;
        }
        gp->length = alloc < len ? alloc : len;
        return;
    }

    case 0x5A: { /* MODE SENSE(10) */
        uint16_t alloc = (uint16_t)(((uint16_t)cdb[7] << 8) | cdb[8]);
        uint8_t pc = (uint8_t)((cdb[2] >> 6) & 0x03U);
        uint8_t page = (uint8_t)(cdb[2] & 0x3FU);
        uint32_t off = 8;
        if (page == 0x3F) {
            int n1 = append_mode_page(0x01, pc, resp + off, sizeof(gp->data) - off);
            if (n1 > 0) off += (uint32_t)n1;
            int n2 = append_mode_page(0x2A, pc, resp + off, sizeof(gp->data) - off);
            if (n2 > 0) off += (uint32_t)n2;
        } else if (page != 0x00) {
            int n = append_mode_page(page, pc, resp + off, sizeof(gp->data) - off);
            if (n < 0) {
                mmc_error(gp, 0x05, 0x24, 0x00);
                return;
            }
            off += (uint32_t)n;
        }
        put_be16(resp, (uint16_t)(off - 2U));
        resp[2] = total_sec ? 0x41 : 0x70; /* DVD-ROM or no medium */
        gp->length = alloc < off ? alloc : off;
        return;
    }

    case 0x1A: { /* MODE SENSE(6) */
        uint32_t alloc = cdb[4];
        uint8_t pc = (uint8_t)((cdb[2] >> 6) & 0x03U);
        uint8_t page = (uint8_t)(cdb[2] & 0x3FU);
        uint32_t off = 4;
        if (page == 0x3F) {
            int n1 = append_mode_page(0x01, pc, resp + off, sizeof(gp->data) - off);
            if (n1 > 0) off += (uint32_t)n1;
            int n2 = append_mode_page(0x2A, pc, resp + off, sizeof(gp->data) - off);
            if (n2 > 0) off += (uint32_t)n2;
        } else if (page != 0x00) {
            int n = append_mode_page(page, pc, resp + off, sizeof(gp->data) - off);
            if (n < 0) {
                mmc_error(gp, 0x05, 0x24, 0x00);
                return;
            }
            off += (uint32_t)n;
        }
        resp[0] = (uint8_t)(off - 1U);
        resp[1] = total_sec ? 0x41 : 0x70;
        gp->length = alloc < off ? alloc : off;
        return;
    }

    case 0x51: { /* READ DISC INFORMATION */
        if (total_sec == 0) { mmc_error(gp, 0x02, 0x3A, 0x00); return; }
        uint16_t alloc = (uint16_t)(((uint16_t)cdb[7] << 8) | cdb[8]);
        put_be16(resp, 32);
        resp[2] = 0x0E; /* finalized disc, complete last session */
        resp[3] = 1; resp[4] = 1; resp[5] = 1; resp[6] = 1;
        gp->length = alloc < 34U ? alloc : 34U;
        return;
    }

    default:
        mmc_error(gp, 0x05, 0x20, 0x00); /* INVALID COMMAND OPERATION CODE */
        return;
    }
}

static void exec_atapi(int p, uint64_t ctbl, uint16_t prdtl, uint32_t *prdbc) {
    GuestPort *gp = &g_gp[p];
    BmMmc m = {.sense_key=gp->sense_key, .sense_asc=gp->sense_asc, .sense_ascq=gp->sense_ascq};
    bm_mmc_decode(&m, gp->host_port, g_ram + ctbl + 0x40);
    if (m.error) {
        atapi_sense(p, m.sense_key, m.sense_asc, m.sense_ascq);
        return;
    }
    gp->sense_key = m.sense_key;
    gp->sense_asc = m.sense_asc;
    gp->sense_ascq = m.sense_ascq;
    if (m.length) *prdbc = prdt_read_from_buf(ctbl, prdtl, m.data, m.length);
    uint32_t bsz = bm_host_ahci_port_blocksize(gp->host_port);
    if (bsz != 512) bsz = 2048;
    if (m.count && !prdt_transfer_disk(gp->host_port, m.lba, bsz, m.count, ctbl, prdtl, false, prdbc)) {
        atapi_sense(p, 3, 0x11, 0);
        return;
    }
    post_d2h(p, 0x50, 0);
}

static void exec_slot(int p, int slot) {
    GuestPort *gp = &g_gp[p];
    if (!gp->clb || !gp->type) return;
    uint64_t hdr = gp->clb + (uint64_t)slot * 32ULL;
    if (!ram_range_ok(hdr, 32)) return;
    uint16_t flags = (uint16_t)(rd32_ram(hdr) & 0xFFFFU);
    uint16_t prdtl = (uint16_t)(rd32_ram(hdr) >> 16);
    uint64_t ctbl  = ((uint64_t)rd32_ram(hdr + 12) << 32) | rd32_ram(hdr + 8);
    if (!ram_range_ok(ctbl, 0x80)) return;
    const uint8_t *fis = g_ram + ctbl;
    if (fis[0] != 0x27) return;
    /* Handle H2D soft reset (C=0, SRST in control byte fis[15]) */
    if (!(fis[1] & 0x80U)) {
        if (fis[15] & 0x04U) {
            gp->srst = true;
            gp->tfd = 0x80U; /* BSY */
        } else if (gp->srst) {
            gp->srst = false;
            post_d2h_sig(p, 0x50, 0x01, false);
        } else {
            post_d2h(p, 0x50, 0);
        }
        wr32_ram(hdr + 4, 0);
        return;
    }
    uint8_t cmd = fis[2];
    uint32_t prdbc = 0;
    g_cmd_cnt++;

    if (gp->type == BM_HOST_AHCI_CDROM) {
        if (cmd == 0xA1) { /* IDENTIFY PACKET DEVICE */
            uint8_t id[512];
            memset(id, 0, sizeof(id));
            *(uint16_t *)(id + 0) = 0x85C0; /* ATAPI CD-ROM, removable, 12-byte packet */
            put_ata_str(id, 10, 10, "CHIMERA-CD02");
            put_ata_str(id, 23, 4,  "1.0");
            put_ata_str(id, 27, 20, "ChimeraVM Virtual DVD-ROM");
            *(uint16_t *)(id + 98)  = 0x0F00; /* IORDY | LBA | DMA */
            *(uint16_t *)(id + 106) = 0x0006; /* words 64-70 and 88 valid */
            *(uint16_t *)(id + 126) = 0x0407; /* MDMA 0..2, MDMA2 selected */
            *(uint16_t *)(id + 128) = 0x0003; /* PIO3/4 */
            *(uint16_t *)(id + 152) = 0x0006; /* SATA Gen1/Gen2 */
            *(uint16_t *)(id + 160) = 0x01F0; /* ATA8/7/6/5/4 */
            *(uint16_t *)(id + 164) = 0x0210; /* DEVICE RESET | PACKET */
            *(uint16_t *)(id + 166) = 0x4000;
            *(uint16_t *)(id + 170) = 0x0210;
            *(uint16_t *)(id + 174) = 0x4000;
            *(uint16_t *)(id + 176) = 0x203F; /* UDMA5 */
            prdbc = prdt_read_from_buf(ctbl, prdtl, id, 512);
            post_d2h(p, 0x50, 0);
        } else if (cmd == 0xA0) {
            exec_atapi(p, ctbl, prdtl, &prdbc);
        } else if (cmd == 0x08) { /* DEVICE RESET */
            post_d2h_sig(p, 0x50, 0x01, false);
        } else if (cmd == 0xEF || cmd == 0x00 || cmd == 0xE0 || cmd == 0xE1) {
            post_d2h(p, 0x50, 0);
        } else if (cmd == 0xEC) {
            /* Per ATA spec, ATAPI device aborts IDENTIFY DEVICE with signature 0xEB140101 */
            post_d2h_sig(p, 0x51, 0x04, true);
        } else {
            post_d2h(p, 0x51, 0x04);
        }
    } else {
        uint64_t lba;
        uint32_t cnt = (uint32_t)fis[12] | ((uint32_t)fis[13] << 8);
        if (cmd == 0xC8 || cmd == 0xCA) {
            /* ATA 28-bit LBA: bits [27:24] live in fis[7] low nibble (Device), NOT fis[8] */
            lba = (uint64_t)fis[4] | ((uint64_t)fis[5] << 8) | ((uint64_t)fis[6] << 16) |
                  ((uint64_t)(fis[7] & 0x0FU) << 24);
            cnt = fis[12] ? (uint32_t)fis[12] : 256U;
        } else {
            lba = (uint64_t)fis[4] | ((uint64_t)fis[5] << 8) | ((uint64_t)fis[6] << 16) |
                  ((uint64_t)fis[8] << 24) | ((uint64_t)fis[9] << 32) | ((uint64_t)fis[10] << 40);
            if ((cmd == 0x25 || cmd == 0x35) && cnt == 0) {
                cnt = 65536U;
            }
        }
        uint64_t total_sec = bm_host_ahci_port_sectors(gp->host_port);

        if (cmd == 0xEC) { /* IDENTIFY DEVICE */
            uint8_t id[512];
            memset(id, 0, sizeof(id));
            *(uint16_t *)(id + 0) = 0x0040;
            char ser[13] = "CHIMERA-SSD0";
            ser[11] = (char)('0' + (p & 7));
            put_ata_str(id, 10, 10, ser);
            put_ata_str(id, 23, 4,  "1.0");
            put_ata_str(id, 27, 20, "ChimeraVM Target SATA SSD");
            *(uint16_t *)(id + 94)  = 0x8010;
            *(uint16_t *)(id + 98)  = 0x0F00; /* LBA | DMA */
            *(uint16_t *)(id + 106) = 0x0006; /* words 64-70 and 88 valid */
            *(uint32_t *)(id + 120) = (total_sec > 0x0FFFFFFFULL) ? 0x0FFFFFFFU : (uint32_t)total_sec;
            *(uint16_t *)(id + 160) = 0x01F0; /* ATA8 */
            *(uint16_t *)(id + 166) = 0x7400; /* LBA48 */
            *(uint16_t *)(id + 168) = 0x4000;
            *(uint16_t *)(id + 170) = 0x7400;
            *(uint16_t *)(id + 172) = 0x4000;
            *(uint16_t *)(id + 176) = 0x203F; /* UDMA5 */
            *(uint64_t *)(id + 200) = total_sec;
            *(uint16_t *)(id + 212) = 0x4000; /* 512 B logical/physical */
            prdbc = prdt_read_from_buf(ctbl, prdtl, id, 512);
            post_d2h(p, 0x50, 0);
        } else if (cmd == 0x25 || cmd == 0xC8) {
            if (lba >= total_sec || cnt > total_sec - lba) {
                post_d2h(p, 0x51, 0x10); /* IDNF */
            } else if (!prdt_transfer_disk(gp->host_port, lba, 512, cnt, ctbl, prdtl, false, &prdbc)) {
                post_d2h(p, 0x51, 0x04);
            } else {
                post_d2h(p, 0x50, 0);
            }
        } else if (cmd == 0x35 || cmd == 0xCA) {
            if (lba >= total_sec || cnt > total_sec - lba) {
                post_d2h(p, 0x51, 0x10); /* IDNF */
            } else {
                if (lba < 206848ULL && g_low_wr_log < 32U) {
                    g_low_wr_log++;
                    fb_console_puts("[G-AHCI] LOW-WR cmd="); fb_console_put_hex(cmd);
                    fb_console_puts(" f7="); fb_console_put_hex(fis[7]);
                    fb_console_puts(" f8="); fb_console_put_hex(fis[8]);
                    fb_console_puts(" lba="); fb_console_put_hex(lba);
                    fb_console_puts(" cnt="); fb_console_put_dec(cnt);
                    fb_console_puts(" prdtl="); fb_console_put_dec(prdtl);
                    fb_console_putc('\n');
                }
                if (!prdt_transfer_disk(gp->host_port, lba, 512, cnt, ctbl, prdtl, true, &prdbc))
                    post_d2h(p, 0x51, 0x04);
                else
                    post_d2h(p, 0x50, 0);
            }
        } else if (cmd == 0xEA || cmd == 0xE7) {
            bm_host_ahci_flush(gp->host_port);
            post_d2h(p, 0x50, 0);
        } else if (cmd == 0xEF || cmd == 0xE0 || cmd == 0xE1 || cmd == 0xE2 || cmd == 0xE3 || cmd == 0xE5 || cmd == 0x00) {
            post_d2h(p, 0x50, 0);
        } else {
            post_d2h(p, 0x51, 0x04);
        }
    }
    (void)flags;
    wr32_ram(hdr + 4, prdbc);
}

void bm_ahci_init(uint8_t *guest_ram, uint64_t guest_ram_size) {
    g_bar5 = BM_AHCI_BAR5_DEFAULT;
    g_pci_cmd = 6;
    g_ram = guest_ram;
    g_ram_size = guest_ram_size;
    memset(g_gp, 0, sizeof(g_gp));
    g_pi = 0; g_is = 0; g_ghc = (1U << 31);
    g_low_wr_log = 0;
    for (int i = 0; i < MAX_GPORTS; i++) g_gp[i].host_port = -1;

    /* Guest Port 1 = Host HDD target disk (prefer host port 1, then 2..7, fallback 0) */
    for (int hp = 1; hp < 8; hp++) {
        if (bm_host_ahci_port_type(hp) == BM_HOST_AHCI_HDD) {
            g_gp[1].host_port = hp;
            g_gp[1].type = BM_HOST_AHCI_HDD;
            g_gp[1].sig = 0x00000101U;
            g_gp[1].ssts = 0x123U;
            g_gp[1].tfd = 0x50U;
            g_pi |= (1U << 1);
            break;
        }
    }
    if (!(g_pi & (1U << 1)) && bm_host_ahci_port_type(0) == BM_HOST_AHCI_HDD) {
        g_gp[1].host_port = 0;
        g_gp[1].type = BM_HOST_AHCI_HDD;
        g_gp[1].sig = 0x00000101U;
        g_gp[1].ssts = 0x123U;
        g_gp[1].tfd = 0x50U;
        g_pi |= (1U << 1);
    }
    /* Guest Port 2 = Host CD-ROM (prefer host port 2 /dev/sr*, fallback any remaining optical port) */
    if (bm_host_ahci_port_type(2) == BM_HOST_AHCI_CDROM) {
        g_gp[2].host_port = 2;
        g_gp[2].type = BM_HOST_AHCI_CDROM;
        g_gp[2].sig = 0xEB140101U;
        g_gp[2].ssts = 0x123U;
        g_gp[2].tfd = 0x50U;
        g_pi |= (1U << 2);
    } else {
        for (int hp = 0; hp < 8; hp++) {
            if (hp == g_gp[1].host_port) continue;
            if (bm_host_ahci_port_type(hp) == BM_HOST_AHCI_CDROM) {
                g_gp[2].host_port = hp;
                g_gp[2].type = BM_HOST_AHCI_CDROM;
                g_gp[2].sig = 0xEB140101U;
                g_gp[2].ssts = 0x123U;
                g_gp[2].tfd = 0x50U;
                g_pi |= (1U << 2);
                break;
            }
        }
    }
    /* Guest Port 3 = Optional secondary Host HDD (e.g. local disk while booting USB on Port 1) */
    if (bm_host_ahci_port_type(3) == BM_HOST_AHCI_HDD && g_gp[1].host_port != 3) {
        g_gp[3].host_port = 3;
        g_gp[3].type = BM_HOST_AHCI_HDD;
        g_gp[3].sig = 0x00000101U;
        g_gp[3].ssts = 0x123U;
        g_gp[3].tfd = 0x50U;
        g_pi |= (1U << 3);
    }
    fb_console_puts("[G-AHCI] init pi="); fb_console_put_hex(g_pi);
    for (int i = 0; i < MAX_GPORTS; i++) {
        if (!g_gp[i].type) continue;
        fb_console_puts(" p"); fb_console_put_dec((uint64_t)i);
        fb_console_puts(g_gp[i].type == BM_HOST_AHCI_CDROM ? "=CDROM(hp=" : "=HDD(hp=");
        fb_console_put_dec((uint64_t)g_gp[i].host_port);
        fb_console_puts(",sig="); fb_console_put_hex(g_gp[i].sig);
        fb_console_putc(')');
    }
    fb_console_putc('\n');
}

uint32_t bm_ahci_pci_read(uint32_t reg, int size) {
    uint32_t r = reg & ~3U;
    uint32_t v = 0;
    if (r == 0x00) v = 0x29228086U;
    else if (r == 0x04) v = __atomic_load_n(&g_pci_cmd, __ATOMIC_RELAXED);
    else if (r == 0x08) v = 0x01060102U;
    else if (r == 0x0C) v = 0x00000000U;
    else if (r == 0x24) v = __atomic_load_n(&g_bar5, __ATOMIC_RELAXED);
    else if (r == 0x2C) v = 0x29228086U;
    else if (r == 0x3C) v = 0x0000010BU; /* INTA, IRQ 11 */
    v >>= ((reg & 3U) * 8U);
    if (size == 1) return v & 0xFFU;
    if (size == 2) return v & 0xFFFFU;
    return v;
}

void bm_ahci_pci_write(uint32_t reg, int size, uint32_t val) {
    // Preserve other byte lanes during enumeration. In particular, a
    // status acknowledgement at 0x06 must not clear memory decoding at
    // 0x04 just before PT inherits the software PCI configuration.
    unsigned shift = (reg & 3U) * 8;
    uint32_t mask = (size == 1 ? 0xffU : size == 2 ? 0xffffU : UINT32_MAX) << shift;
    uint32_t r = reg & ~3U;
    if (r != 4 && r != 0x24) return;
    uint32_t merged = (bm_ahci_pci_read(r, 4) & ~mask) | ((val << shift) & mask);
    if (r == 4)
        __atomic_store_n(&g_pci_cmd, merged & 0x0407U, __ATOMIC_RELEASE);
    else
        __atomic_store_n(&g_bar5, merged & ~(BM_AHCI_BAR5_SIZE - 1U), __ATOMIC_RELEASE);
}

uint64_t bm_ahci_bar5_addr(void) { return (uint64_t)(__atomic_load_n(&g_bar5, __ATOMIC_ACQUIRE) & ~0x1FFFU); }

bool bm_ahci_mmio_hit(uint64_t gpa) {
    if (!(__atomic_load_n(&g_pci_cmd, __ATOMIC_ACQUIRE) & 2U)) return false;
    uint64_t base = bm_ahci_bar5_addr();
    return base && base < 0xffc00000ULL && gpa >= base && gpa < base + BM_AHCI_BAR5_SIZE;
}

uint64_t bm_ahci_mmio_read(uint64_t gpa, int size) {
    (void)size;
    uint64_t off = gpa - bm_ahci_bar5_addr();
    if (off < 0x100) {
        if (off == 0x00) return 0x80201F00U | (uint32_t)(MAX_GPORTS - 1); /* S64A, ISS=Gen2, NCS=32, NP=MAX_GPORTS-1 */
        if (off == 0x04) return g_ghc;
        if (off == 0x08) return g_is;
        if (off == 0x0C) return g_pi;
        if (off == 0x10) return 0x00010300U; /* AHCI 1.3 */
        return 0;
    }
    int p = (int)((off - 0x100) / 0x80);
    if (p < 0 || p >= MAX_GPORTS) return 0;
    uint64_t po = (off - 0x100) % 0x80;
    GuestPort *gp = &g_gp[p];
    switch (po) {
    case 0x00: return (size == 8) ? gp->clb : (uint32_t)gp->clb;
    case 0x04: return (uint32_t)(gp->clb >> 32);
    case 0x08: return (size == 8) ? gp->fb  : (uint32_t)gp->fb;
    case 0x0C: return (uint32_t)(gp->fb >> 32);
    case 0x10: return gp->is;
    case 0x14: return gp->ie;
    case 0x18: return gp->cmd;
    case 0x20: return gp->tfd;
    case 0x24: return gp->sig;
    case 0x28: return gp->ssts;
    case 0x2C: return gp->sctl;
    case 0x30: return gp->serr;
    case 0x34: return gp->sact;
    case 0x38: return gp->ci;
    default: return 0;
    }
}

void bm_ahci_mmio_write(uint64_t gpa, int size, uint64_t val) {
    (void)size;
    uint64_t off = gpa - bm_ahci_bar5_addr();
    uint32_t v = (uint32_t)val;
    if (off < 0x100) {
        if (off == 0x04) {
            if (v & 1U) { /* HR reset */
                __atomic_store_n(&g_ghc, (1U << 31), __ATOMIC_RELEASE);
                __atomic_store_n(&g_is, 0U, __ATOMIC_RELEASE);
                for (int i = 0; i < MAX_GPORTS; i++) {
                    g_gp[i].is = 0; g_gp[i].ie = 0; g_gp[i].ci = 0;
                    g_gp[i].cmd = 0; g_gp[i].serr = 0;
                }
            } else {
                __atomic_store_n(&g_ghc, (v & 0x02U) | (1U << 31), __ATOMIC_RELEASE);
            }
        } else if (off == 0x08) {
            __atomic_fetch_and(&g_is, ~v, __ATOMIC_ACQ_REL);
            update_global_is();
        }
        return;
    }
    int p = (int)((off - 0x100) / 0x80);
    if (p < 0 || p >= MAX_GPORTS) return;
    uint64_t po = (off - 0x100) % 0x80;
    GuestPort *gp = &g_gp[p];
    switch (po) {
    case 0x00: gp->clb = (size == 8) ? val : ((gp->clb & ~0xFFFFFFFFULL) | v); break;
    case 0x04: gp->clb = (gp->clb & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x08: gp->fb  = (size == 8) ? val : ((gp->fb  & ~0xFFFFFFFFULL) | v); break;
    case 0x0C: gp->fb  = (gp->fb  & 0xFFFFFFFFULL) | ((uint64_t)v << 32); break;
    case 0x10: gp->is &= ~v; update_global_is(); break;
    case 0x14: gp->ie = v; update_global_is(); break;
    case 0x18: {
        gp->cmd = v & ~((1U << 15) | (1U << 14) | (1U << 3));
        if (v & (1U << 3)) gp->tfd &= ~0x88U; /* CLO clears BSY/DRQ */
        if (v & (1U << 0)) gp->cmd |= (1U << 15); /* CR mirrors ST */
        if (v & (1U << 4)) gp->cmd |= (1U << 14); /* FR mirrors FRE */
        break;
    }
    case 0x2C:
        gp->sctl = v;
        if ((v & 0x0FU) == 1U && gp->type) { /* COMRESET */
            gp->srst = false;
            gp->ci = 0;
            gp->sact = 0;
            gp->tfd = 0x50U;
            gp->sig = (gp->type == BM_HOST_AHCI_CDROM) ? 0xEB140101U : 0x00000101U;
            gp->ssts = 0x123U;
        }
        break;
    case 0x30: gp->serr &= ~v; break;
    case 0x34: gp->sact |= v; break;
    case 0x38: {
        uint32_t go = v & ~gp->ci;
        gp->ci |= v;
        g_defer_gis = true;
        for (int s = 0; s < 32; s++) {
            if (go & (1U << s)) {
                exec_slot(p, s);
                gp->ci &= ~(1U << s);
                gp->sact &= ~(1U << s);
            }
        }
        g_defer_gis = false;
        /* Publish g_is AFTER prdbc and ci/sact updates for lockless poll_irqs() */
        update_global_is();
        break;
    }
    default: break;
    }
}

bool bm_ahci_irq_pending(void) {
    return (__atomic_load_n(&g_ghc, __ATOMIC_ACQUIRE) & 2U) != 0 &&
           __atomic_load_n(&g_is, __ATOMIC_ACQUIRE) != 0;
}

uint32_t bm_ahci_is(void) {
    return __atomic_load_n(&g_is, __ATOMIC_ACQUIRE);
}

void bm_ahci_dump_stats(void) {
    fb_console_puts("[G-AHCI] pi="); fb_console_put_hex(__atomic_load_n(&g_pi, __ATOMIC_RELAXED));
    fb_console_puts(" is="); fb_console_put_hex(__atomic_load_n(&g_is, __ATOMIC_RELAXED));
    fb_console_puts(" cmd="); fb_console_put_dec(__atomic_load_n(&g_cmd_cnt, __ATOMIC_RELAXED));
    fb_console_puts(" r/w="); fb_console_put_dec(__atomic_load_n(&g_rd_cnt, __ATOMIC_RELAXED));
    fb_console_putc('/'); fb_console_put_dec(__atomic_load_n(&g_wr_cnt, __ATOMIC_RELAXED));
    fb_console_puts("   \n");
}
