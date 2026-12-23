// PIIX3 compatibility channels. Port accesses and interrupt acknowledge run
// under the PC device lock. DMA is synchronous and walks guest physical PRDs.
#include "bm_ide.h"
#include "bm_host_ahci.h"
#include "bm_mmc.h"
#include "bm_pc.h"
#include <stdio.h>
#include <string.h>
extern void irq_fast_notify(void);
typedef struct {
    uint8_t reg[8], high[6], control, error, multiple, bm[8];
    bool cd, pending, packet, write, dma, ext, media;
    uint64_t lba;
    uint32_t left, pos, end, limit, blocks;
    uint8_t data[8192];
    BmMmc sense;
} Channel;
static Channel ch[2];
static uint8_t *memory;
static uint64_t capacity;
static uint32_t config[64], edges;
bool bm_ide_enabled(void) { return __atomic_load_n(&memory, __ATOMIC_ACQUIRE) != NULL; }
uint32_t bm_ide_irq_mask(void) { return __atomic_load_n(&edges, __ATOMIC_ACQUIRE); }
void bm_ide_ack_edge(int i) { __atomic_fetch_and(&edges, ~(BM_PC_IRQ_IDE0 << i), __ATOMIC_RELEASE); }
static void signal_irq(Channel *d) {
    d->pending = true;
    if (!(d->control & 2)) {
        d->bm[2] |= 4;
        __atomic_fetch_or(&edges, BM_PC_IRQ_IDE0 << d->cd, __ATOMIC_RELEASE);
        irq_fast_notify();
    }
}
static void signature(Channel *d) {
    d->reg[2] = d->reg[3] = 1;
    d->reg[4] = d->cd ? 0x14 : 0;
    d->reg[5] = d->cd ? 0xeb : 0;
    d->reg[6] = 0xa0;
    d->reg[7] = 0x50;
    d->error = 1;
    d->dma = d->pending = d->packet = false;
    d->pos = d->end = d->left = 0;
    bm_ide_ack_edge(d->cd);
}
void bm_ide_init(uint8_t *ram, uint64_t bytes) {

    capacity = bytes;
    __atomic_store_n(&edges, 0, __ATOMIC_RELEASE);
    memset(config, 0, sizeof config);
    config[0] = 0x70108086;
    config[1] = 5;
    config[2] = 0x01018000;
    config[8] = 0xc081;
    config[16] = 0x80008000;
    memset(ch, 0, sizeof ch);
    ch[1].cd = true;
    for (int i = 0; i < 2; i++) {
        signature(ch + i);
        ch[i].bm[2] = 0x20;
    }
    __atomic_store_n(&memory, ram, __ATOMIC_RELEASE);
}
uint32_t bm_ide_config(unsigned reg, int size, bool write, uint32_t value) {
    unsigned idx = reg / 4, shift = (reg % 4) * 8;
    uint32_t mask = size == 1 ? 255 : size == 2 ? 65535 : ~0u;
    if (idx >= 64)
        return mask;
    if (write) {
        uint32_t bits = (idx == 1    ? 5u
                         : idx == 8  ? 0xfffffff0u
                         : idx == 16 ? ~0u
                         : idx == 17 ? 255u
                                     : 0) &
                        (mask << shift);
        config[idx] = (config[idx] & ~bits) | ((value << shift) & bits);
    }
    return (config[idx] >> shift) & mask;
}
static void finish(Channel *d, uint8_t error) {
    if (d->dma) {
        d->bm[2] &= ~1;
        if (error)
            d->bm[2] |= 2;
    }
    d->dma = d->packet = false;
    d->reg[7] = 0x50 | !!error;
    d->error = error;
    if (d->cd)
        d->reg[2] = 3;
    signal_irq(d);
}
static void identify(Channel *d) {
    uint16_t id[256] = {0};
    id[0] = d->cd ? 0x8580 : 0x40;
    id[49] = 0xf00;
    id[53] = 6;
    id[63] = 0x407;
    id[64] = 3;
    id[80] = 0x7e;
    if (!d->cd) {
        uint64_t sectors = bm_host_ahci_port_sectors(1);
        uint32_t small = sectors > 0xfffffff ? 0xfffffff : (uint32_t)sectors;
        id[1] = 16383;
        id[3] = 16;
        id[6] = 63;
        id[47] = 0x8010;
        id[59] = 0x100 | d->multiple;
        memcpy(id + 60, &small, 4);
        memcpy(id + 100, &sectors, 8);
        id[83] = id[86] = 0x7400;
    }
    memcpy(d->data, id, 512);
    const char *model = d->cd ? "ChimeraVM ATAPI CD-ROM" : "ChimeraVM IDE Disk";
    memset(d->data + 54, ' ', 40);
    for (unsigned i = 0; model[i]; i++)
        d->data[54 + (i ^ 1)] = model[i];
    d->end = 512;
    d->reg[7] = 0x58;
    signal_irq(d);
    fprintf(stderr, "[IDE] IDENTIFY %s\n", model);
}
static unsigned sector(Channel *d) { return d->cd ? 2048 : 512; }
static bool prepare(Channel *d) {
    d->pos = 0;
    d->blocks = d->left < d->limit ? d->left : d->limit;
    d->end = d->blocks * sector(d);
    return d->write || bm_host_ahci_read(1 + d->cd, d->lba, d->blocks, d->data);
}
static bool advance(Channel *d) {
    if (d->write && !bm_host_ahci_write(1, d->lba, d->blocks, d->data))
        return false;
    d->lba += d->blocks;
    d->left -= d->blocks;
    if (!d->cd) {
        d->reg[2] = d->left;
        d->high[2] = d->left >> 8;
        for (int i = 0; i < 3; i++) {
            d->reg[3 + i] = d->lba >> (8 * i);
            d->high[3 + i] = d->lba >> (24 + 8 * i);
        }
        if (!d->ext)
            d->reg[6] = (d->reg[6] & 0xf0) | ((d->lba >> 24) & 15);
    }
    return !d->left || prepare(d);
}
static void transfer(Channel *d) {
    if (!d->dma || !(d->bm[0] & 1))
        return;
    if (!(config[1] & 4) || !!(d->bm[0] & 8) == d->write)
        goto bad;
    uint32_t table;
    memcpy(&table, d->bm + 4, 4);
    table &= ~3u;
    for (unsigned i = 0; i < 8192; i++) {
        uint64_t p = (uint64_t)table + i * 8;
        if (p + 8 > capacity || (p >> 16) != (table >> 16))
            break;
        uint32_t addr, desc;
        memcpy(&addr, memory + p, 4);
        memcpy(&desc, memory + p + 4, 4);
        unsigned len = desc & 65535;
        if (!len)
            len = 65536;
        if ((uint64_t)addr + len > capacity)
            break;
        while (len) {
            unsigned n = d->end - d->pos;
            if (n > len)
                n = len;
            if (!n)
                goto bad;
            if (d->write)
                memcpy(d->data + d->pos, memory + addr, n);
            else
                memcpy(memory + addr, d->data + d->pos, n);
            addr += n;
            len -= n;
            d->pos += n;
            if (d->pos == d->end) {
                if (d->media && !advance(d))
                    goto bad;
                if (!d->left) {
                    finish(d, 0);
                    return;
                }
            }
        }
        if (desc >> 31)
            break;
    }
bad:
    finish(d, 4);
}
static void ready(Channel *d, bool first) {
    if (d->dma) {
        d->reg[7] = 0x50;
        transfer(d);
        return;
    }
    if (d->cd) {
        d->reg[2] = 2;
        d->reg[4] = d->end;
        d->reg[5] = d->end >> 8;
    }
    d->reg[7] = 0x58;
    if (!first || !d->write)
        signal_irq(d);
}
static void packet(Channel *d) {
    BmMmc *m = &d->sense;
    bm_mmc_decode(m, 2, d->data);
    static unsigned packets;
    if (++packets <= 32 || !(packets & 255))
        fprintf(stderr, "[IDE] packet #%u op=%02x dma=%u lba=%llu count=%u err=%u\n",
                packets, d->data[0], d->reg[1] & 1, (unsigned long long)m->lba, m->count, m->error);
    d->packet = false;
    d->write = false; // CDB received. MMC responses transfer from device to host.
    d->pos = 0;
    d->dma = d->reg[1] & 1;
    if (m->error) {
        finish(d, m->sense_key << 4);
        return;
    }
    if (m->count) {
        d->media = true;
        d->left = m->count;
        d->lba = m->lba;
        d->limit = d->dma ? 4 : 1;
        if (!prepare(d)) {
            finish(d, 0x30);
            return;
        }
    } else if (m->length) {
        d->end = m->length;
        memcpy(d->data, m->data, d->end);
    } else {
        finish(d, 0);
        return;
    }
    ready(d, true);
}
static void command(Channel *d, uint8_t op) {
    static unsigned commands;
    if (++commands <= 48 || !(commands & 511))
        fprintf(stderr, "[IDE] command #%u channel=%u op=%02x bm=%02x/%02x\n",
                commands, d->cd, op, d->bm[0], d->bm[2]);
    d->error = 0;
    d->pos = d->end = d->left = 0;
    d->packet = d->write = d->media = d->dma = d->pending = false;
    bm_ide_ack_edge(d->cd);
    if (op == 8) {
        signature(d);
        return;
    }
    if (op == (d->cd ? 0xa1 : 0xec)) {
        identify(d);
        return;
    }
    if (op == 0xef || op == 0) {
        finish(d, 0);
        return;
    }
    if (d->cd) {
        if (op != 0xa0) {
            signature(d);
            finish(d, 4);
            return;
        }
        d->packet = true;
        d->write = true;
        d->end = 12;
        d->reg[2] = 1;
        d->reg[7] = 0x58;
        return;
    }
    bool multi = false, verify = false;
    switch (op) {
    case 0xe7:
    case 0xea:
        finish(d, bm_host_ahci_flush(1) ? 0 : 4);
        return;
    case 0xc6:
        if (d->reg[2] > 16 || (d->reg[2] & (d->reg[2] - 1))) {
            finish(d, 4);
            return;
        }
        d->multiple = d->reg[2];
        finish(d, 0);
        return;
    case 0xe5:
        d->reg[2] = 255;
        finish(d, 0);
        return;
    case 0x10:
    case 0x91:
    case 0xe0:
    case 0xe1:
    case 0xe2:
    case 0xe3:
    case 0xe4:
        finish(d, 0);
        return;
    case 0x40:
    case 0x42:
        verify = true;
        break;
    case 0xc4:
    case 0x29:
        multi = true;
        break;
    case 0xc5:
    case 0x39:
        multi = d->write = true;
        break;
    case 0x20:
    case 0x21:
    case 0x24:
        break;
    case 0x30:
    case 0x31:
    case 0x34:
        d->write = true;
        break;
    case 0xc8:
    case 0x25:
        d->dma = true;
        break;
    case 0xca:
    case 0x35:
        d->dma = d->write = true;
        break;
    default:
        finish(d, 4);
        return;
    }
    d->ext = op == 0x24 || op == 0x34 || op == 0x25 || op == 0x35 || op == 0x29 || op == 0x39 || op == 0x42;
    d->left = d->reg[2];
    d->lba = 0;
    for (int i = 0; i < 3; i++)
        d->lba |= (uint64_t)d->reg[3 + i] << (8 * i);
    if (d->ext) {
        d->left |= d->high[2] << 8;
        for (int i = 0; i < 3; i++)
            d->lba |= (uint64_t)d->high[3 + i] << (24 + 8 * i);
    } else if (d->reg[6] & 64)
        d->lba |= (uint64_t)(d->reg[6] & 15) << 24;
    else
        d->lba = ((d->lba >> 8) * 16 + (d->reg[6] & 15)) * 63 + d->reg[3] - 1;
    if (!d->left)
        d->left = d->ext ? 65536 : 256;
    uint64_t total = bm_host_ahci_port_sectors(1);
    if (d->lba >= total || d->left > total - d->lba) {
        finish(d, 0x10);
        return;
    }
    if (verify) {
        finish(d, 0);
        return;
    }
    d->limit = d->dma ? 16 : multi ? d->multiple : 1;
    d->media = true;
    if (!d->limit || !prepare(d)) {
        finish(d, 4);
        return;
    }
    ready(d, true);
}
static void data_io(Channel *d, unsigned size, bool write, uint32_t *v) {
    if (!(d->reg[7] & 8) || write != d->write)
        return;
    unsigned n = d->end - d->pos;
    if (n > size)
        n = size;
    if (write)
        memcpy(d->data + d->pos, v, n);
    else {
        *v = 0;
        memcpy(v, d->data + d->pos, n);
    }
    d->pos += n;
    if (d->pos != d->end)
        return;
    if (d->packet) {
        packet(d);
        return;
    }
    if (d->media && !advance(d)) {
        finish(d, 4);
        return;
    }
    if (d->left)
        ready(d, false);
    else if (d->write || (d->cd && d->end != 512))
        finish(d, 0);
    else
        d->reg[7] = 0x50;
}
bool bm_ide_io(uint16_t port, int size, bool write, uint32_t *v) {
    if (!memory || !(config[1] & 1) || size < 1 || size > 4)
        return false;
    unsigned off = port - (config[8] & 0xfff0);
    if (off < 16) {
        Channel *d = &ch[off / 8];
        off %= 8;
        if (!write) {
            *v = 0;
            memcpy(v, d->bm + off, size > 8 - (int)off ? 8 - off : (unsigned)size);
        } else if (off == 0) {
            d->bm[0] = *v & 9;
            d->bm[2] = (d->bm[2] & ~1) | (d->bm[0] & 1);
            transfer(d);
        } else if (off == 2)
            d->bm[2] = (d->bm[2] & ~(0x60 | (*v & 6))) | (*v & 0x60);
        else if (off >= 4 && off + size <= 8)
            memcpy(d->bm + off, v, size);
        return true;
    }
    bool alt = port == 0x376 || port == 0x3f6;
    if (!alt && (port & ~7) != 0x170 && (port & ~7) != 0x1f0)
        return false;
    Channel *d = &ch[!(port & 128)];
    unsigned r = port & 7;
    if (!write)
        *v = 0;
    if (!(config[16] & (0x8000u << (16 * d->cd))) || !bm_host_ahci_port_sectors(1 + d->cd))
        return true;
    if (alt && write) {
        if ((d->control & 4) && !(*v & 4))
            signature(d);
        d->control = *v;
        if (*v & 4)
            d->reg[7] = 0x80;
        if (d->pending && !(*v & 2))
            signal_irq(d);
    } else if (!alt && r == 6 && write)
        d->reg[6] = *v;
    else if (d->reg[6] & 16) {
        if (!write && !alt && r == 6)
            *v = d->reg[6];
    } else if (alt)
        *v = d->reg[7];
    else if (!r)
        data_io(d, size, write, v);
    else if (write) {
        if (r == 7)
            command(d, *v);
        else {
            d->high[r] = d->reg[r];
            d->reg[r] = *v;
        }
    } else {
        if (r == 7) {
            d->pending = false;
            bm_ide_ack_edge(d->cd);
        }
        *v = r == 1 ? d->error : r < 6 && (d->control & 128) ? d->high[r] : d->reg[r];
    }
    return true;
}
