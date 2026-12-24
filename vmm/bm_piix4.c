#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#include "bm_piix4.h"

#include <string.h>
#include <time.h>

enum {
    PAM0 = 0x59, SMRAM = 0x72, D_OPEN = 0x40, D_LCK = 0x10,
    IORT = 0x4c, PIRQA = 0x60, TOM = 0x69,
    PMBA = 0x40, PMREGMISC = 0x80, SMBBA = 0x90, SMBHSTCFG = 0xd2,
    PM1_EVT = 0, PM1_CNT = 4, PM_TMR = 8, GPE0 = 0x20,
    SCI_EN = 1, SLP_EN = 1 << 13, PM_HZ = 3579545
};

static uint16_t get16(const uint8_t *p)
{
    return p[0] | (p[1] << 8);
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void pci_header(uint8_t *cfg, uint16_t device, uint16_t command,
                       uint16_t class_subclass, uint8_t rev)
{
    memset(cfg, 0, 256);
    put16(cfg, 0x8086);
    put16(cfg + 2, device);
    put16(cfg + 4, command);
    cfg[8] = rev;
    put16(cfg + 10, class_subclass);
}

void bm_piix4_reset(BmPiix4State *s)
{
    pci_header(s->cfg_i440fx, 0x1237, 6, 0x0600, 2);
    put16(s->cfg_i440fx + 6, 0x0200);
    s->cfg_i440fx[SMRAM] = 2;

    uint8_t *isa = s->cfg_piix3_isa;
    pci_header(isa, 0x7000, 7, 0x0601, 0);
    isa[0x0e] = 0x80;
    isa[IORT] = 0x4d;
    memset(isa + PIRQA, 0x80, 4);
    isa[TOM] = 2;

    uint8_t *pm = s->cfg_piix4_pm;
    pci_header(pm, 0x7113, 1, 0x0680, 3);
    pm[0x3c] = 9;
    pm[0x3d] = 1;
    put16(pm + PMBA, (s->default_pm_base & 0xffc0u) | 1);
    /* DEVACTB[25] (APMC_EN): tell SeaBIOS SMM setup is already done on non-SMM machines. */
    pm[0x5b] = 0x02;
    put16(pm + SMBBA, 0x0701);

    s->pm1_sts = s->pm1_en = s->gpe0_sts = s->gpe0_en = 0;
    s->pm1_cnt = SCI_EN;
    s->last_slp_typ = 0;
    s->poweroff_count = s->s3_count = 0;
}

void bm_piix4_init(BmPiix4State *s, uint16_t default_pm_base)
{
    *s = (BmPiix4State){ .default_pm_base = default_pm_base ? default_pm_base : 0x600 };
    bm_piix4_reset(s);
}

uint8_t bm_piix4_pam_read(const BmPiix4State *s, unsigned idx)
{
    return idx < 7 ? s->cfg_i440fx[PAM0 + idx] : 0;
}

void bm_piix4_pam_write(BmPiix4State *s, unsigned idx, uint8_t val)
{
    if (idx >= 7) return;
    uint8_t old = s->cfg_i440fx[PAM0 + idx];
    if (old == val) return;
    s->cfg_i440fx[PAM0 + idx] = val;
    if (s->on_pam_change) s->on_pam_change(s->opaque, idx, old, val);
}

uint8_t bm_piix4_smram_read(const BmPiix4State *s)
{
    return s->cfg_i440fx[SMRAM];
}

uint8_t bm_piix4_pirq_read(const BmPiix4State *s, unsigned pirq_idx)
{
    return pirq_idx < 4 ? s->cfg_piix3_isa[PIRQA + pirq_idx] : 0x80;
}

uint16_t bm_piix4_pm_base(const BmPiix4State *s)
{
    return get16(s->cfg_piix4_pm + PMBA) & 0xffc0u;
}

bool bm_piix4_pm_io_enabled(const BmPiix4State *s)
{
    return (s->cfg_piix4_pm[PMREGMISC] & 1) != 0;
}

uint16_t bm_piix4_smb_base(const BmPiix4State *s)
{
    return get16(s->cfg_piix4_pm + SMBBA) & 0xfff0u;
}

bool bm_piix4_pci_hit(uint8_t bus, uint8_t dev, uint8_t func)
{
    return bus == 0 && ((dev == 0 && func == 0) ||
                        (dev == 1 && (func == 0 || func == 3)));
}

static uint32_t size_mask(int size)
{
    switch (size) {
    case 1: return UINT8_MAX;
    case 2: return UINT16_MAX;
    case 4: return UINT32_MAX;
    default: return 0;
    }
}

uint32_t bm_piix4_pci_read(const BmPiix4State *s, uint8_t bus, uint8_t dev,
                           uint8_t func, uint32_t reg, int size)
{
    uint32_t mask = size_mask(size);
    if (!mask) return UINT32_MAX;
    if (!bm_piix4_pci_hit(bus, dev, func) || reg > 256u - (unsigned)size) return mask;
    const uint8_t *cfg = dev == 0 ? s->cfg_i440fx :
                         func == 0 ? s->cfg_piix3_isa : s->cfg_piix4_pm;
    uint32_t val = 0;
    for (int i = 0; i < size; ++i)
        val |= (uint32_t)cfg[reg + i] << (8 * i);
    return val;
}

void bm_piix4_pci_write(BmPiix4State *s, uint8_t bus, uint8_t dev,
                        uint8_t func, uint32_t reg, int size, uint32_t val)
{
    if (!bm_piix4_pci_hit(bus, dev, func) || !size_mask(size) ||
        reg > 256u - (unsigned)size) return;

    /* Apply write masks per byte so a dword cannot overwrite adjacent RO bits. */
    uint8_t *cfg = dev == 0 ? s->cfg_i440fx :
                   func == 0 ? s->cfg_piix3_isa : s->cfg_piix4_pm;
    for (int i = 0; i < size; ++i, ++reg, val >>= 8) {
        uint8_t byte = (uint8_t)val;
        if (reg == 4 || reg == 5) {
            cfg[reg] = byte;
        } else if (dev == 0) {
            if (reg >= PAM0 && reg < PAM0 + 7) {
                bm_piix4_pam_write(s, reg - PAM0, byte);
            } else if (reg == SMRAM && !(cfg[reg] & D_LCK)) {
                cfg[reg] = (byte & 0x78) | 2;
                if (byte & D_LCK) cfg[reg] &= ~D_OPEN;
            }
        } else if (func == 0) {
            if (reg == IORT || reg == TOM || (reg >= PIRQA && reg < PIRQA + 4))
                cfg[reg] = byte;
        } else {
            switch (reg) {
            case PMBA: cfg[reg] = (byte & 0xc0) | 1; break;
            case SMBBA: cfg[reg] = (byte & 0xf0) | 1; break;
            case PMBA + 1:
            case SMBBA + 1:
            case 0x3c:
            case PMREGMISC:
            case SMBHSTCFG: cfg[reg] = byte; break;
            }
        }
    }
}

uint32_t bm_piix4_pmtmr_now(const BmPiix4State *s)
{
    uint64_t ticks, freq;
    if (s->clock_ticks) {
        ticks = s->clock_ticks(s->opaque);
        freq = s->clock_freq_hz;
    } else {
#ifdef __aarch64__
        __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(freq));
        __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(ticks));
#else
        struct timespec ts;
        if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
        freq = 1000000000;
        ticks = (uint64_t)ts.tv_sec * freq + ts.tv_nsec;
#endif
    }
    if (!freq) return 0;
    uint64_t sec = ticks / freq, rem = ticks % freq;
    /* Keep the native counter path in 64 bits, even after long uptimes. */
    uint64_t fraction = rem <= UINT64_MAX / PM_HZ ? rem * PM_HZ / freq :
                        (uint64_t)((__uint128_t)rem * PM_HZ / freq);
    return (uint32_t)(sec * PM_HZ + fraction) & 0xffffffu;
}

bool bm_piix4_io_hit(const BmPiix4State *s, uint16_t port)
{
    return bm_piix4_pm_io_enabled(s) && (unsigned)port - bm_piix4_pm_base(s) < 0x40;
}

bool bm_piix4_io_read(BmPiix4State *s, uint16_t port, int size, uint32_t *out_val)
{
    uint32_t mask = size_mask(size);
    if (!out_val || !mask || !bm_piix4_io_hit(s, port)) return false;
    unsigned off = port - bm_piix4_pm_base(s);
    uint32_t value = 0;
    switch (off & ~3u) {
    case PM1_EVT: value = s->pm1_sts | ((uint32_t)s->pm1_en << 16); break;
    case PM1_CNT: value = s->pm1_cnt; break;
    case PM_TMR: value = bm_piix4_pmtmr_now(s); break;
    case GPE0: value = s->gpe0_sts | ((uint32_t)s->gpe0_en << 16); break;
    }
    *out_val = (value >> (8 * (off & 3))) & mask;
    return true;
}

static void write_events(uint16_t *sts, uint16_t *en, uint32_t mask, uint32_t val)
{
    *sts &= (uint16_t)~val;
    *en = (uint16_t)((*en & ~(mask >> 16)) | (val >> 16));
}

static void write_control(BmPiix4State *s, uint32_t mask, uint32_t val)
{
    s->pm1_cnt = (uint16_t)((s->pm1_cnt & ~mask) | (val & ~SLP_EN));
    if (!(val & SLP_EN)) return;
    uint8_t typ = (val >> 10) & 7;
    s->last_slp_typ = typ;
    if (typ == 0 || typ == 5) {
        ++s->poweroff_count;
        if (s->on_poweroff) s->on_poweroff(s->opaque, typ);
    } else if (typ == 1) {
        ++s->s3_count;
        if (s->on_s3_sleep) s->on_s3_sleep(s->opaque, typ);
    }
}

bool bm_piix4_io_write(BmPiix4State *s, uint16_t port, int size, uint32_t val)
{
    uint32_t mask = size_mask(size);
    if (!mask || !bm_piix4_io_hit(s, port)) return false;
    unsigned off = port - bm_piix4_pm_base(s);
    unsigned shift = 8 * (off & 3);
    val = (val & mask) << shift;
    mask <<= shift;
    switch (off & ~3u) {
    case PM1_EVT: write_events(&s->pm1_sts, &s->pm1_en, mask, val); break;
    case PM1_CNT: write_control(s, mask, val); break;
    case GPE0: write_events(&s->gpe0_sts, &s->gpe0_en, mask, val); break;
    }
    return true;
}

void bm_piix4_raise_pm1_sts(BmPiix4State *s, uint16_t bits)
{
    s->pm1_sts |= bits;
}

void bm_piix4_raise_gpe0_sts(BmPiix4State *s, uint16_t bits)
{
    s->gpe0_sts |= bits;
}

bool bm_piix4_sci_pending(const BmPiix4State *s)
{
    return (s->pm1_cnt & SCI_EN) &&
           ((s->pm1_sts & s->pm1_en) || (s->gpe0_sts & s->gpe0_en));
}

static uint16_t capped16(uint64_t n)
{
    return n > UINT16_MAX ? UINT16_MAX : (uint16_t)n;
}

void bm_piix4_fill_cmos_mem(uint8_t cmos[128], uint64_t low_ram_bytes, uint64_t high_ram_bytes)
{
    uint64_t kb = low_ram_bytes >> 10;
    uint16_t ext = capped16(kb > 1024 ? kb - 1024 : 0);
    put16(cmos + 0x15, kb < 640 ? (uint16_t)kb : 640);
    put16(cmos + 0x17, ext);
    put16(cmos + 0x30, ext);
    put16(cmos + 0x34, capped16(kb > 16384 ? (kb - 16384) >> 6 : 0));
    uint64_t high = high_ram_bytes >> 16;
    put16(cmos + 0x5b, (uint16_t)high);
    cmos[0x5d] = (uint8_t)(high >> 16);
}

void bm_piix4_fill_cmos_smp(uint8_t cmos[128], uint32_t ncpus)
{
    cmos[0x5f] = ncpus > 256 ? 255 : (uint8_t)(ncpus ? ncpus - 1 : 0);
}

void bm_piix4_fill_cmos(uint8_t cmos[128], uint64_t low_ram_bytes,
                        uint64_t high_ram_bytes, uint32_t ncpus)
{
    bm_piix4_fill_cmos_mem(cmos, low_ram_bytes, high_ram_bytes);
    bm_piix4_fill_cmos_smp(cmos, ncpus);
}
