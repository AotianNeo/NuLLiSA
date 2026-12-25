#!/bin/bash
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cd "$tmp"
cat >test.c <<'C'
#define _POSIX_C_SOURCE 200809L
#include "bm_piix4.h"
#include "bm_acpi_loader.h"
#include "bm_ram_map.h"

#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static uint64_t le(const uint8_t *p, unsigned size)
{
    uint64_t v = 0;
    assert(size <= 8);
    while (size) v = (v << 8) | p[--size];
    return v;
}

static uint16_t u16(const uint8_t *p) { return (uint16_t)le(p, 2); }
static uint32_t u32(const uint8_t *p) { return (uint32_t)le(p, 4); }
static uint64_t u64(const uint8_t *p) { return le(p, 8); }

static uint8_t sum(const uint8_t *p, size_t n)
{
    uint8_t s = 0;
    while (n--) s += *p++;
    return s;
}

typedef struct {
    uint64_t ticks;
    unsigned samples, pam, idx, off, s3;
    uint8_t old_val, new_val, typ;
} Events;

static uint64_t fake_ticks(void *opaque)
{
    Events *e = opaque;
    ++e->samples;
    return e->ticks;
}

static void pam_change(void *opaque, unsigned idx, uint8_t old_val, uint8_t new_val)
{
    Events *e = opaque;
    ++e->pam;
    e->idx = idx;
    e->old_val = old_val;
    e->new_val = new_val;
}

static void poweroff(void *opaque, uint8_t typ)
{
    Events *e = opaque;
    ++e->off;
    e->typ = typ;
}

static void sleep_s3(void *opaque, uint8_t typ)
{
    Events *e = opaque;
    ++e->s3;
    e->typ = typ;
}

static void test_bridges(void)
{
    BmPiix4State s, other;
    Events e = {0};
    bm_piix4_init(&s, 0);
    bm_piix4_init(&other, 0xb03f);
    s.opaque = &e;
    s.on_pam_change = pam_change;
    const struct {
        uint8_t dev, func, header;
        uint32_t id, class_rev, command_status;
    } devices[] = {
        {0, 0, 0,    0x12378086, 0x06000002, 0x02000006},
        {1, 0, 0x80, 0x70008086, 0x06010000, 7},
        {1, 3, 0,    0x71138086, 0x06800003, 1}
    };
    for (unsigned i = 0; i < 3; ++i) {
        uint8_t d = devices[i].dev, f = devices[i].func;
        assert(bm_piix4_pci_hit(0, d, f));
        assert(bm_piix4_pci_read(&s, 0, d, f, 4, 4) == devices[i].command_status);
        for (unsigned r = 0; r < 16; r += 4)
            bm_piix4_pci_write(&s, 0, d, f, r, 4, 0xffffabcd);
        assert(bm_piix4_pci_read(&s, 0, d, f, 0, 4) == devices[i].id);
        assert(bm_piix4_pci_read(&s, 0, d, f, 2, 2) == devices[i].id >> 16);
        assert(bm_piix4_pci_read(&s, 0, d, f, 8, 4) == devices[i].class_rev);
        assert(bm_piix4_pci_read(&s, 0, d, f, 14, 1) == devices[i].header);
        assert(bm_piix4_pci_read(&s, 0, d, f, 4, 2) == 0xabcd);
        assert(bm_piix4_pci_read(&s, 0, d, f, 6, 2) == devices[i].command_status >> 16);
    }
    assert(!bm_piix4_pci_hit(1, 0, 0) && !bm_piix4_pci_hit(0, 1, 1));
    assert(!bm_piix4_pci_hit(0, 0, 3) && !bm_piix4_pci_hit(0, 2, 0));
    assert(bm_piix4_pci_read(&s, 0, 1, 1, 0, 2) == 0xffff);
    assert(bm_piix4_pci_read(&s, 0, 0, 0, UINT32_MAX, 4) == UINT32_MAX);
    bm_piix4_pci_write(&s, 0, 0, 0, 255, 2, 0);

    for (unsigned i = 0; i < 7; ++i) {
        assert(bm_piix4_pam_read(&s, i) == 0);
        bm_piix4_pci_write(&s, 0, 0, 0, 0x59 + i, 1, 0x10 + i);
        assert(bm_piix4_pam_read(&s, i) == 0x10 + i);
        assert(e.idx == i && e.old_val == 0 && e.new_val == 0x10 + i);
        bm_piix4_pam_write(&s, i, 0x33);
        bm_piix4_pam_write(&s, i, 0x33);
        assert(e.pam == 2 * (i + 1) && e.old_val == 0x10 + i && e.new_val == 0x33);
        assert(bm_piix4_pci_read(&s, 0, 0, 0, 0x59 + i, 1) == 0x33);
        assert(!bm_piix4_pam_read(&other, i));
    }
    bm_piix4_pam_write(&s, 7, 1);
    assert(!bm_piix4_pam_read(&s, 7) && e.pam == 14);
    bm_piix4_pci_write(&s, 0, 0, 0, 0x5c, 4, 0x01020304);
    assert(e.pam == 18 && bm_piix4_pam_read(&s, 6) == 1);
    assert(bm_piix4_smram_read(&s) == 2);
    bm_piix4_pci_write(&s, 0, 0, 0, 0x72, 1, 0xcf);
    assert(bm_piix4_smram_read(&s) == 0x4a);
    bm_piix4_pci_write(&s, 0, 0, 0, 0x72, 1, 0x20);
    assert(bm_piix4_smram_read(&s) == 0x22);
    bm_piix4_pci_write(&s, 0, 0, 0, 0x70, 4, 0xffff0000);
    assert(bm_piix4_smram_read(&s) == 0x3a);
    bm_piix4_pci_write(&s, 0, 0, 0, 0x72, 1, 0x40);
    assert(bm_piix4_pci_read(&s, 0, 0, 0, 0x72, 1) == 0x3a);
    bm_piix4_reset(&s);
    assert(bm_piix4_smram_read(&s) == 2 && !bm_piix4_pam_read(&s, 6));
    bm_piix4_pci_write(&s, 0, 0, 0, 0x72, 1, 0x40);
    assert(bm_piix4_smram_read(&s) == 0x42 && bm_piix4_smram_read(&other) == 2);
    bm_piix4_pam_write(&s, 0, 1);
    assert(e.pam == 19 && bm_piix4_pm_base(&other) == 0xb000);

    assert(bm_piix4_pci_read(&s, 0, 1, 0, 0x60, 4) == 0x80808080);
    bm_piix4_pci_write(&s, 0, 1, 0, 0x60, 4, 0x0b0a0b0a);
    for (unsigned i = 0; i < 4; ++i)
        assert(bm_piix4_pirq_read(&s, i) == 10 + (i & 1));
    assert(bm_piix4_pci_read(&s, 0, 1, 0, 0x4c, 1) == 0x4d);
    assert(bm_piix4_pci_read(&s, 0, 1, 0, 0x69, 1) == 2);
    bm_piix4_pci_write(&s, 0, 1, 0, 0x4c, 1, 0x11);
    bm_piix4_pci_write(&s, 0, 1, 0, 0x69, 1, 0x88);
    assert(bm_piix4_pci_read(&s, 0, 1, 0, 0x4c, 1) == 0x11);
    assert(bm_piix4_pci_read(&s, 0, 1, 0, 0x69, 1) == 0x88);
    puts("PASS PCI identification, PAM/SMRAM, PIRQ and reset isolation");
}

static uint32_t pm_read(BmPiix4State *s, unsigned offset, int size)
{
    uint32_t v;
    assert(bm_piix4_io_read(s, bm_piix4_pm_base(s) + offset, size, &v));
    return v;
}

static void pm_write(BmPiix4State *s, unsigned offset, int size, uint32_t v)
{
    assert(bm_piix4_io_write(s, bm_piix4_pm_base(s) + offset, size, v));
}

static void check_events(BmPiix4State *s, unsigned off, void (*raise)(BmPiix4State *, uint16_t))
{
    assert(!bm_piix4_sci_pending(s));
    raise(s, 0x8103);
    raise(s, 0x4000);
    assert(pm_read(s, off, 4) == 0xc103 && !bm_piix4_sci_pending(s));
    pm_write(s, off + 2, 2, 0x0100);
    assert(bm_piix4_sci_pending(s));
    pm_write(s, 4, 1, 0);
    assert(!bm_piix4_sci_pending(s));
    pm_write(s, 4, 1, 1);
    assert(bm_piix4_sci_pending(s));
    pm_write(s, off + 1, 1, 1);
    assert(!bm_piix4_sci_pending(s) && pm_read(s, off, 2) == 0xc003);
    pm_write(s, off, 1, 0xffff0001);
    assert(pm_read(s, off, 4) == 0x0100c002);
    pm_write(s, off + 2, 1, 2);
    assert(bm_piix4_sci_pending(s) && pm_read(s, off + 2, 2) == 0x0102);
    pm_write(s, off + 3, 1, 0x04);
    assert(pm_read(s, off + 2, 2) == 0x0402);
    pm_write(s, off, 2, 0x8002);
    assert(!bm_piix4_sci_pending(s) && pm_read(s, off, 4) == 0x04024000);
    pm_write(s, off, 4, 0x40000001);
    assert(bm_piix4_sci_pending(s) && pm_read(s, off, 4) == 0x40004000);
    pm_write(s, off, 4, 0x0000ffff);
    assert(!bm_piix4_sci_pending(s) && !pm_read(s, off, 4));
}

static void test_pm(void)
{
    BmPiix4State s;
    Events e = {0};
    bm_piix4_init(&s, 0);
    s.opaque = &e;
    s.on_poweroff = poweroff;
    s.on_s3_sleep = sleep_s3;
    assert(bm_piix4_pci_read(&s, 0, 1, 3, 0x3c, 2) == 0x109);
    bm_piix4_pci_write(&s, 0, 1, 3, 0x3c, 2, 0xff0a);
    assert(bm_piix4_pci_read(&s, 0, 1, 3, 0x3c, 2) == 0x10a);
    assert(bm_piix4_pci_read(&s, 0, 1, 3, 0x40, 4) == 0x601);
    assert(!bm_piix4_pm_io_enabled(&s) && !bm_piix4_io_hit(&s, 0x600));
    bm_piix4_pci_write(&s, 0, 1, 3, 0x40, 4, 0xb000);
    assert(bm_piix4_pci_read(&s, 0, 1, 3, 0x40, 4) == 0xb001);
    bm_piix4_pci_write(&s, 0, 1, 3, 0x40, 4, 0xffffb03e);
    assert(bm_piix4_pci_read(&s, 0, 1, 3, 0x40, 4) == 0xb001);
    assert(bm_piix4_pm_base(&s) == 0xb000);
    uint32_t v;
    assert(!bm_piix4_io_read(&s, 0xb004, 2, &v));
    assert(!bm_piix4_io_write(&s, 0xb004, 2, 0x2000) && !e.off);
    bm_piix4_pci_write(&s, 0, 1, 3, 0x80, 1, 1);
    assert(bm_piix4_pm_io_enabled(&s) && bm_piix4_io_hit(&s, 0xb000));
    assert(!bm_piix4_io_hit(&s, 0x600) && !bm_piix4_io_hit(&s, 0xafff));
    assert(bm_piix4_io_hit(&s, 0xb03f) && !bm_piix4_io_hit(&s, 0xb040));
    assert(!bm_piix4_io_read(&s, 0xb000, 3, &v));
    pm_write(&s, 0x30, 4, UINT32_MAX);
    assert(!pm_read(&s, 0x30, 4) && !pm_read(&s, 0x3f, 1));
    assert(bm_piix4_pci_read(&s, 0, 1, 3, 0x90, 4) == 0x701);
    assert(!bm_piix4_pci_read(&s, 0, 1, 3, 0xd2, 1));
    bm_piix4_pci_write(&s, 0, 1, 3, 0x90, 4, 0xabcd123e);
    bm_piix4_pci_write(&s, 0, 1, 3, 0xd2, 1, 0x19);
    assert(bm_piix4_smb_base(&s) == 0x1230);
    assert(bm_piix4_pci_read(&s, 0, 1, 3, 0x90, 4) == 0x1231);
    assert(bm_piix4_pci_read(&s, 0, 1, 3, 0xd2, 1) == 0x19);
    check_events(&s, 0, bm_piix4_raise_pm1_sts);
    check_events(&s, 0x20, bm_piix4_raise_gpe0_sts);
    pm_write(&s, 4, 2, 0x2000 | (5 << 10) | 1);
    assert(e.off == 1 && e.typ == 5 && s.poweroff_count == 1 && s.last_slp_typ == 5);
    assert(pm_read(&s, 4, 2) == 0x1401);
    pm_write(&s, 4, 2, 0x2000 | (1 << 10));
    assert(e.s3 == 1 && e.typ == 1 && s.s3_count == 1 && s.last_slp_typ == 1);
    assert(pm_read(&s, 4, 2) == 0x400);
    pm_write(&s, 4, 1, 1);
    pm_write(&s, 5, 1, 0x20);
    assert(pm_read(&s, 4, 2) == 1 && e.off == 2 && e.typ == 0);
    pm_write(&s, 4, 2, 0x2800);
    assert(s.last_slp_typ == 2 && s.poweroff_count == 2 && s.s3_count == 1);
    bm_piix4_pci_write(&s, 0, 1, 3, 0x80, 1, 2);
    assert(!bm_piix4_io_hit(&s, 0xb000));
    bm_piix4_reset(&s);
    assert(bm_piix4_pm_base(&s) == 0x600 && !s.poweroff_count && !s.s3_count);
    puts("PASS PM and SMB config, PM1/GPE byte lanes, SCI, S3 and poweroff");
}

#define TIMER_MASK 0xffffffu
#define TIMER_HZ 3579545u

static uint64_t native_ticks(void)
{
#ifdef __aarch64__
    uint64_t ticks;
    __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(ticks) :: "memory");
    return ticks;
#else
    struct timespec ts;
    assert(clock_gettime(CLOCK_MONOTONIC, &ts) == 0);
    return (uint64_t)ts.tv_sec * 1000000000 + ts.tv_nsec;
#endif
}

static uint64_t scaled(uint64_t ticks, uint64_t hz)
{
    return (uint64_t)((__uint128_t)ticks * TIMER_HZ / hz);
}

static void test_timer(void)
{
    BmPiix4State s;
    Events e = {0};
    bm_piix4_init(&s, 0);
    bm_piix4_pci_write(&s, 0, 1, 3, 0x80, 1, 1);
    s.opaque = &e;
    s.clock_ticks = fake_ticks;
    s.clock_freq_hz = 24000000;
    uint32_t prev = 0;
    for (unsigned i = 0; i <= 400; ++i) {
        e.ticks = i * (s.clock_freq_hz / 100);
        uint32_t t = pm_read(&s, 8, 4);
        assert(t == TIMER_HZ * i / 100 && t >= prev);
        prev = t;
    }
    assert(e.samples == 401); /* Exactly one clock sample per dword read. */
    assert(pm_read(&s, 8, 1) == (prev & 255));
    assert(pm_read(&s, 9, 2) == ((prev >> 8) & 0xffff));
    assert(pm_read(&s, 10, 2) == (prev >> 16));
    assert(!pm_read(&s, 11, 1));
    pm_write(&s, 8, 4, 0);
    assert(bm_piix4_pmtmr_now(&s) == prev);
    s.clock_freq_hz = TIMER_HZ;
    e.ticks = TIMER_MASK;
    assert(pm_read(&s, 8, 4) == TIMER_MASK);
    ++e.ticks;
    assert(!pm_read(&s, 8, 4));
    e.ticks = UINT64_MAX - 1;
    s.clock_freq_hz = UINT64_MAX;
    assert(pm_read(&s, 8, 4) == TIMER_HZ - 1);
    s.clock_freq_hz = 0;
    assert(!pm_read(&s, 8, 4));

    s.clock_ticks = NULL;
    uint64_t hz;
#ifdef __aarch64__
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
    const char *source = "cntvct_el0";
#else
    hz = 1000000000;
    const char *source = "CLOCK_MONOTONIC";
#endif
    assert(hz);
    /* Bound each result by independent counter reads. Compare modulo 2^24
     * so a real rollover or scheduling delay does not give a false failure. */
    uint64_t start = native_ticks(), last_before = start;
    uint32_t first = 0;
    for (unsigned i = 0; i <= 4; ++i) {
        if (i) {
            struct timespec delay = { .tv_nsec = 5000000 };
            assert(nanosleep(&delay, NULL) == 0);
        }
        uint64_t before = native_ticks();
        uint32_t t = pm_read(&s, 8, 4);
        uint64_t after = native_ticks();
        assert(before >= last_before && after >= before && t <= TIMER_MASK);
        uint64_t lo = scaled(before, hz), hi = scaled(after, hz);
        assert(((t - lo) & TIMER_MASK) <= hi - lo);
        if (!i) first = t;
        else if (hi - scaled(last_before, hz) < TIMER_MASK)
            assert(((t - prev) & TIMER_MASK) > 0);
        last_before = before;
        prev = t;
    }
    assert(last_before - start >= hz / 100);
    printf("PASS synthetic and %s timer (%" PRIu64 " Hz), 24-bit delta %u\n",
           source, hz, (prev - first) & TIMER_MASK);
}

static void test_cmos(void)
{
    uint8_t cmos[128];
    memset(cmos, 0x55, sizeof cmos);
    bm_piix4_fill_cmos(cmos, 0x80000000, 0, 2);
    assert(u16(cmos + 0x15) == 640 && u16(cmos + 0x17) == 0xffff);
    assert(u16(cmos + 0x30) == 0xffff && u16(cmos + 0x34) == 0x7f00);
    assert(!le(cmos + 0x5b, 3) && cmos[0x5f] == 1);
    bm_piix4_fill_cmos(cmos, BM_LOW_RAM_LIMIT, 0xa0000000, 4);
    assert(u16(cmos + 0x34) == 0xdf00 && le(cmos + 0x5b, 3) == 0x00a000);
    assert(cmos[0x5f] == 3 && cmos[0x32] == 0x55 && cmos[0x0b] == 0x55);
    bm_piix4_fill_cmos(cmos, 512 * 1024, 0x1234560000ULL, 0);
    assert(u16(cmos + 0x15) == 512 && !u16(cmos + 0x17) && !u16(cmos + 0x34));
    assert(le(cmos + 0x5b, 3) == 0x123456 && !cmos[0x5f]);
    bm_piix4_fill_cmos(cmos, 16 << 20, 0, 257);
    assert(u16(cmos + 0x30) == 15360 && !u16(cmos + 0x34) && cmos[0x5f] == 255);
    bm_piix4_fill_cmos_mem(cmos, 8ULL << 30, 0);
    assert(u16(cmos + 0x34) == 0xffff);
    puts("PASS CMOS low/high RAM and SMP");
}

/* Interpret the wire format at fixed byte offsets, independently of the
 * producer's packed declarations. Guest allocations own copies of the files. */
typedef struct {
    const char *name;
    const uint8_t *file;
    size_t len;
    uint32_t gpa;
    uint8_t *ram;
} Image;

enum { TABLES, RSDP };

static Image *find_file(Image files[2], const uint8_t *name)
{
    assert(memchr(name, 0, 56));
    for (unsigned i = 0; i < 2; ++i)
        if (strcmp((const char *)name, files[i].name) == 0) return files + i;
    abort();
}

static uint8_t *region(Image *img, uint64_t offset, size_t size)
{
    assert(img->ram && offset <= img->len && size <= img->len - offset);
    return img->ram + offset;
}

static void run_loader(const BmAcpiBlobs *b, Image files[2])
{
    const char *targets[] = {"FACS", "DSDT", "FACS", "DSDT", "FACP",
                             "APIC", "FACP", "APIC", "RSDT", "XSDT"};
    const uint8_t widths[] = {4, 4, 8, 8, 4, 4, 8, 8, 4, 8};
    const char *sums[] = {"DSDT", "FACP", "APIC", "RSDT", "XSDT"};
    assert(b->table_loader && b->table_loader_len == 19 * 128);
    for (unsigned i = 0; i < 19; ++i) {
        const uint8_t *cmd = b->table_loader + 128 * i;
        uint32_t opcode = u32(cmd);
        Image *dest = find_file(files, cmd + 4);
        assert(opcode == (i < 2 ? 1u : i < 12 ? 2u : 3u));
        switch (opcode) {
        case 1: {
            uint32_t align = u32(cmd + 60);
            unsigned zone = cmd[64];
            assert(dest == &files[i] && !dest->ram && dest->file && dest->len);
            assert(zone == (i == TABLES ? 1u : 2u));
            if (zone == 1) assert(align == 64 || align == 4096);
            else assert(align == 16 && dest->len == 36);
            uint32_t start = zone == 1 ? 0x7f000000 : 0x000f1000;
            dest->gpa = (start + align - 1) & ~(align - 1);
            dest->ram = malloc(dest->len);
            assert(dest->ram);
            memcpy(dest->ram, dest->file, dest->len);
            break;
        }
        case 2: {
            Image *src = find_file(files, cmd + 60);
            uint32_t off = u32(cmd + 116);
            unsigned width = cmd[120];
            assert(dest == &files[i < 10 ? TABLES : RSDP] && src == &files[TABLES]);
            assert(width == widths[i - 2]);
            uint8_t *field = region(dest, off, width);
            uint64_t addend = le(field, width);
            assert(!memcmp(region(src, addend, 4), targets[i - 2], 4));
            uint64_t addr = src->gpa + addend;
            for (unsigned j = 0; j < width; ++j) {
                field[j] = (uint8_t)addr;
                addr >>= 8;
            }
            assert(addr == 0);
            break;
        }
        case 3: {
            uint32_t off = u32(cmd + 60), start = u32(cmd + 64), len = u32(cmd + 68);
            uint8_t *field = region(dest, off, 1);
            uint8_t *block = region(dest, start, len);
            assert(*field == 0 && off >= start && off - start < len);
            if (i < 17) {
                assert(dest == &files[TABLES] && len >= 36 && off == start + 9);
                assert(!memcmp(block, sums[i - 12], 4) && len == u32(block + 4));
            } else {
                assert(dest == &files[RSDP] && start == 0);
                assert(off == (i == 17 ? 8u : 32u) && len == (i == 17 ? 20u : 36u));
            }
            *field -= sum(block, len);
            assert(!sum(block, len));
            break;
        }
        default: abort();
        }
    }
}

static const uint8_t *sdt(Image *tables, uint64_t gpa, const char *sig, uint8_t rev)
{
    assert(gpa >= tables->gpa && !(gpa & 7));
    uint64_t off = gpa - tables->gpa;
    const uint8_t *p = region(tables, off, 36);
    uint32_t len = u32(p + 4);
    assert(len >= 36 && !sum(region(tables, off, len), len));
    assert(!memcmp(p, sig, 4) && p[8] == rev);
    assert(!memcmp(p + 10, "CHIMERCHIMBM  ", 14));
    return p;
}

/* Each parsed package returns a subcursor limited by its own PkgLength.
 * Require exact consumption both inside the subcursor and in its parent. */
typedef struct {
    const uint8_t *p, *end;
} Cursor;

static const uint8_t *take(Cursor *c, size_t n)
{
    assert(n <= (size_t)(c->end - c->p));
    const uint8_t *start = c->p;
    c->p += n;
    return start;
}

static uint8_t byte(Cursor *c) { return *take(c, 1); }
static void done(Cursor c) { assert(c.p == c.end); }

static Cursor package(Cursor *c, uint8_t op)
{
    assert(byte(c) == op);
    uint8_t lead = byte(c);
    unsigned follow = lead >> 6;
    assert(!follow || !(lead & 0x30));
    uint32_t length = follow ? lead & 15 : lead;
    for (unsigned i = 0; i < follow; ++i)
        length |= (uint32_t)byte(c) << (4 + i * 8);
    assert(length >= follow + 1);
    size_t body = length - follow - 1;
    const uint8_t *p = take(c, body);
    return (Cursor){p, p + body};
}

static void nameseg(Cursor *c, const char *name)
{
    assert(!memcmp(take(c, 4), name, 4));
}

static void nameop(Cursor *c, const char *name)
{
    assert(byte(c) == 8);
    nameseg(c, name);
}

static uint64_t integer(Cursor *c)
{
    uint8_t op = byte(c);
    if (op < 2) return op;
    assert(op >= 0x0a && op <= 0x0c);
    unsigned width = 1u << (op - 0x0a);
    return le(take(c, width), width);
}

static void named_integer(Cursor *c, const char *name, uint32_t value)
{
    nameop(c, name);
    assert(integer(c) == value);
}

static Cursor resources(Cursor *dev)
{
    nameop(dev, "_CRS");
    Cursor buf = package(dev, 0x11);
    uint64_t size = integer(&buf);
    assert(size == (uint64_t)(buf.end - buf.p) && size >= 2);
    assert(buf.end[-2] == 0x79 && buf.end[-1] == 0);
    buf.end -= 2;
    return buf;
}

static void address_range(Cursor *crs, uint8_t type, uint32_t first, uint32_t last)
{
    uint8_t op = byte(crs);
    unsigned w = type ? 2 : 4;
    assert(op == (type ? 0x88 : 0x87));
    assert(u16(take(crs, 2)) == 3 + 5 * w);
    assert(byte(crs) == type && byte(crs) == 0x0c);
    assert(byte(crs) == (type == 2 ? 0 : type == 1 ? 3 : 1));
    assert(!le(take(crs, w), w));
    assert(le(take(crs, w), w) == first);
    assert(le(take(crs, w), w) == last);
    assert(!le(take(crs, w), w));
    assert(le(take(crs, w), w) == last - first + 1);
}

static Cursor aml_device(Cursor *sb, const char *name, uint32_t hid)
{
    assert(byte(sb) == 0x5b);
    Cursor dev = package(sb, 0x82);
    nameseg(&dev, name);
    named_integer(&dev, "_HID", hid);
    return dev;
}

static void check_aml(const uint8_t *dsdt, const BmAcpiConfig *cfg)
{
    Cursor root = {dsdt + 36, dsdt + u32(dsdt + 4)};
    for (unsigned i = 0; i < 2; ++i) {
        nameop(&root, i ? "_S5_" : "_S3_");
        Cursor sleep = package(&root, 0x12);
        assert(byte(&sleep) == 4);
        for (unsigned j = 0; j < 4; ++j)
            assert(integer(&sleep) == (j >= 2 ? 0u : i ? 5u : 1u));
        done(sleep);
    }
    Cursor sb = package(&root, 0x10);
    nameseg(&sb, "_SB_");
    Cursor pci = aml_device(&sb, "PCI0", 0x030ad041); /* PNP0A03 */
    named_integer(&pci, "_CID", 0x080ad041); /* PNP0A08 */
    named_integer(&pci, "_UID", 0);
    named_integer(&pci, "_BBN", 0);
    named_integer(&pci, "_ADR", 0);
    Cursor crs = resources(&pci);
    address_range(&crs, 2, 0, 0xff);
    address_range(&crs, 1, 0, 0x5f);
    address_range(&crs, 1, 0x61, 0x63);
    address_range(&crs, 1, 0x65, 0xcf7);
    address_range(&crs, 1, 0xd00, 0xffff);
    address_range(&crs, 0, 0xa0000, 0xbffff);
    uint32_t hole = ((cfg->low_ram_bytes + 0xfffff) >> 20) << 20;
    address_range(&crs, 0, hole, cfg->pci_hole32_end ? cfg->pci_hole32_end : 0xfebfffff);
    done(crs);
    nameop(&pci, "_PRT");
    Cursor prt = package(&pci, 0x12);
    assert(byte(&prt) == 60);
    unsigned seen[16] = {0};
    for (unsigned i = 0; i < 60; ++i) {
        Cursor route = package(&prt, 0x12);
        assert(byte(&route) == 4);
        uint64_t addr = integer(&route), pin = integer(&route), slot = addr >> 16;
        assert((addr & 0xffff) == 0xffff && slot >= 1 && slot <= 15 && pin <= 3);
        assert(integer(&route) == 0);
        uint64_t expected_gsi = 10 + ((slot + pin) & 1);
        if (slot == 2 && pin == 0) expected_gsi = 11;
        else if (slot == 3 && pin == 0) expected_gsi = 10;
        else if (slot == 4 && pin == 0) expected_gsi = 5;
        else if (slot == 4 && pin == 1) expected_gsi = 17;
        else if (slot == 5 && pin == 0) expected_gsi = 16;
        else if (slot == 6 && pin == 0) expected_gsi = 11;
        else if (slot == 7 && pin == 0) expected_gsi = 5;
        assert(integer(&route) == expected_gsi);
        seen[slot] |= 1u << pin;
        done(route);
    }
    for (unsigned i = 1; i <= 15; ++i) assert(seen[i] == 15);
    done(prt);
    done(pci);
    Cursor kbd = aml_device(&sb, "KBD0", 0x0303d041);
    named_integer(&kbd, "_STA", 0x0f);
    crs = resources(&kbd);
    for (unsigned port = 0x60; port <= 0x64; port += 4) {
        assert(byte(&crs) == 0x47 && byte(&crs) == 1);
        assert(u16(take(&crs, 2)) == port && u16(take(&crs, 2)) == port);
        assert(byte(&crs) == 1 && byte(&crs) == 1);
    }
    assert(byte(&crs) == 0x22 && u16(take(&crs, 2)) == 2);
    done(crs);
    done(kbd);
    Cursor mou = aml_device(&sb, "MOU0", 0x130fd041);
    named_integer(&mou, "_STA", 0x0f);
    crs = resources(&mou);
    assert(byte(&crs) == 0x22 && u16(take(&crs, 2)) == 0x1000);
    done(crs);
    done(mou);
    done(sb);

    Cursor pr = package(&root, 0x10);
    nameseg(&pr, "_PR_");
    for (unsigned i = 0; i < cfg->ncpus; ++i) {
        assert(byte(&pr) == 0x5b);
        Cursor cpu = package(&pr, 0x83);
        char name[5];
        assert(snprintf(name, sizeof name, "CP%02u", i) == 4);
        nameseg(&cpu, name);
        assert(byte(&cpu) == i && !u32(take(&cpu, 4)) && !byte(&cpu));
        done(cpu);
    }
    done(pr);
    done(root);
}

static void gas(const uint8_t *p, unsigned bits, unsigned access, unsigned addr)
{
    assert(p[0] == 1 && p[1] == bits && p[2] == 0 && p[3] == access);
    assert(u64(p + 4) == addr);
}

static void check_madt(const uint8_t *p, const BmAcpiConfig *cfg, unsigned sci)
{
    uint32_t lapic = cfg->lapic_base ? cfg->lapic_base : 0xfee00000;
    uint32_t ioapic = cfg->ioapic_base ? cfg->ioapic_base : 0xfec00000;
    assert(u32(p + 4) == 44 + 8 * cfg->ncpus + 12 + 20);
    assert(u32(p + 36) == lapic && u32(p + 40) == 1);
    Cursor records = {p + 44, p + u32(p + 4)};
    for (unsigned i = 0; i < cfg->ncpus; ++i) {
        const uint8_t *cpu = take(&records, 8);
        assert(cpu[0] == 0 && cpu[1] == 8 && cpu[2] == i && cpu[3] == i);
        assert(u32(cpu + 4) == 1);
    }
    const uint8_t *io = take(&records, 12);
    assert(io[0] == 1 && io[1] == 12 && !io[2] && !io[3]);
    assert(u32(io + 4) == ioapic && !u32(io + 8));
    for (unsigned i = 0; i < 2; ++i) {
        const uint8_t *iso = take(&records, 10);
        assert(iso[0] == 2 && iso[1] == 10 && !iso[2]);
        assert(iso[3] == (i ? sci : 0) && u32(iso + 4) == (i ? sci : 2));
        assert(u16(iso + 8) == (i ? 0x000f : 0));
    }
    done(records);
}

static void check_acpi(const BmAcpiBlobs *b, const BmAcpiConfig *cfg)
{
    Image files[2] = {
        {.name = "etc/acpi/tables", .file = b->acpi_tables, .len = b->acpi_tables_len},
        {.name = "etc/acpi/rsdp", .file = b->acpi_rsdp, .len = b->acpi_rsdp_len}
    };
    run_loader(b, files);
    Image *tables = &files[TABLES];
    const uint8_t *r = files[RSDP].ram;
    assert(!memcmp(r, "RSD PTR ", 8) && !memcmp(r + 9, "CHIMER", 6));
    assert(r[15] == 2 && u32(r + 20) == 36 && !le(r + 33, 3));
    assert(!sum(r, 20) && !sum(r, 36));
    const uint8_t *rsdt = sdt(tables, u32(r + 16), "RSDT", 1);
    const uint8_t *xsdt = sdt(tables, u64(r + 24), "XSDT", 1);
    assert(u32(rsdt + 4) == 44 && u32(xsdt + 4) == 52);
    assert(u32(rsdt + 36) == u64(xsdt + 36) && u32(rsdt + 40) == u64(xsdt + 44));
    const uint8_t *f = sdt(tables, u32(rsdt + 36), "FACP", 4);
    const uint8_t *m = sdt(tables, u32(rsdt + 40), "APIC", 3);
    assert(u32(f + 4) == 244 && f[45] == 1);
    assert(u32(f + 36) == u64(f + 132) && u32(f + 40) == u64(f + 140));
    assert(u32(f + 36) == tables->gpa && !(u32(f + 36) & 63));
    const uint8_t *facs = region(tables, 0, 64);
    assert(!memcmp(facs, "FACS", 4) && u32(facs + 4) == 64 && facs[32] == 2);
    const uint8_t *dsdt = sdt(tables, u32(f + 40), "DSDT", 2);
    uint32_t pm = cfg->pm_base ? cfg->pm_base : 0x600;
    unsigned sci = cfg->sci_irq ? cfg->sci_irq : 9;
    assert(u16(f + 46) == sci && u32(f + 56) == pm && u32(f + 64) == pm + 4);
    assert(u32(f + 76) == pm + 8 && u32(f + 80) == pm + 0x20);
    assert(f[88] == 4 && f[89] == 2 && f[91] == 4 && f[92] == 4);
    assert(u16(f + 96) == 0x65 && u16(f + 98) == 0x3e9);
    assert(f[108] == 0x32 && u16(f + 109) == 2 && u32(f + 112) == 0x435);
    gas(f + 116, 8, 1, 0xcf9);
    assert(f[128] == 6);
    gas(f + 148, 32, 2, pm);
    gas(f + 172, 16, 2, pm + 4);
    gas(f + 208, 32, 3, pm + 8);
    gas(f + 220, 32, 1, pm + 0x20);
    check_madt(m, cfg, sci);
    check_aml(dsdt, cfg);
    free(files[TABLES].ram);
    free(files[RSDP].ram);
}

static void check_e820(const BmAcpiBlobs *b, const BmAcpiConfig *cfg)
{
    const uint8_t *p = b->e820;
    assert(p && b->e820_len == (cfg->high_ram_bytes ? 40u : 20u));
    assert(!u64(p) && u64(p + 8) == cfg->low_ram_bytes && u32(p + 16) == 1);
    if (cfg->high_ram_bytes) {
        assert(u64(p + 20) == 0x100000000ULL && u64(p + 28) == cfg->high_ram_bytes);
        assert(u32(p + 36) == 1);
    }
}

static void check_smbios(const BmAcpiBlobs *b, const BmAcpiConfig *cfg)
{
    const uint8_t *a = b->smbios_anchor;
    assert(a && b->smbios_anchor_len == 31 && a[5] == 31);
    assert(!memcmp(a, "_SM_", 4) && !memcmp(a + 16, "_DMI_", 5));
    assert(!sum(a, 31) && !sum(a + 16, 15));
    assert(u16(a + 22) == b->smbios_tables_len && b->smbios_tables);
    const uint8_t types[] = {0, 1, 4, 16, 17, 127};
    const uint8_t strings[] = {3, 3, 3, 0, 2, 0};
    const uint8_t *p = b->smbios_tables, *end = p + b->smbios_tables_len;
    uint64_t bytes = cfg->low_ram_bytes + cfg->high_ram_bytes;
    size_t count = 0, max_size = 0;
    uint16_t array_handle = 0;
    while (p < end) {
        assert(count < sizeof types && end - p >= 6 && p[0] == types[count]);
        assert(p[1] >= 4 && end - p >= p[1] + 2);
        switch (p[0]) {
        case 0: assert(p[1] >= 0x18 && p[4] == 1 && p[5] == 2 && p[8] == 3); break;
        case 1: assert(p[1] >= 0x1b && p[4] == 1 && p[5] == 2 && p[6] == 3); break;
        case 4:
            assert(p[1] >= 0x2a && p[35] == cfg->ncpus && p[36] == p[35] && p[37] == p[35]);
            break;
        case 16:
            assert(p[1] >= 0x17 && u16(p + 13) == 1);
            array_handle = u16(p + 2);
            if (bytes >= (2ULL << 40))
                assert(u32(p + 7) == 0x80000000 && u64(p + 15) == bytes);
            else assert(u32(p + 7) == bytes >> 10);
            break;
        case 17:
            assert(p[1] >= 0x28 && u16(p + 4) == array_handle);
            if ((bytes >> 20) >= 0x7fff)
                assert(u16(p + 12) == 0x7fff && u32(p + 28) == bytes >> 20);
            else assert(u16(p + 12) == bytes >> 20);
            break;
        case 127: assert(p[1] == 4); break;
        default: abort();
        }
        const uint8_t *q = p + p[1];
        for (unsigned j = 0; j < strings[count]; ++j) {
            assert(q < end && *q);
            const uint8_t *nul = memchr(q, 0, end - q);
            assert(nul);
            q = nul + 1;
        }
        if (!strings[count]) {
            assert(q < end && *q == 0);
            ++q;
        }
        assert(q < end && *q == 0 && q[-1] == 0);
        ++q;
        size_t size = (size_t)(q - p);
        if (size > max_size) max_size = size;
        ++count;
        p = q;
    }
    assert(p == end && count == sizeof types && count == u16(a + 28));
    assert(max_size == u16(a + 8));
}

static void check_config(BmAcpiConfig cfg)
{
    BmAcpiBlobs b;
    assert(bm_acpi_blobs_build(&cfg, &b));
    check_acpi(&b, &cfg);
    check_e820(&b, &cfg);
    check_smbios(&b, &cfg);
    printf("PASS 19 loader commands, ACPI/AML, E820, SMBIOS (%" PRIu64
           " MiB, %u CPUs, PM %#x)\n", (cfg.low_ram_bytes + cfg.high_ram_bytes) >> 20,
           cfg.ncpus, cfg.pm_base ? cfg.pm_base : 0x600);
    bm_acpi_blobs_free(&b);
    assert(!b.acpi_tables && !b.acpi_rsdp && !b.table_loader && !b.e820);
    assert(!b.smbios_anchor && !b.smbios_tables && !b.acpi_tables_len && !b.table_loader_len);
    bm_acpi_blobs_free(&b);
}

static void test_validation(void)
{
    BmAcpiBlobs b;
    BmAcpiConfig c = {.ncpus = 1};
    assert(!bm_acpi_blobs_build(NULL, &b));
    assert(!bm_acpi_blobs_build(&c, NULL));
    assert(!bm_acpi_blobs_build(&c, &b));
    c.low_ram_bytes = BM_LOW_RAM_LIMIT + 1;
    assert(!bm_acpi_blobs_build(&c, &b));
    c.low_ram_bytes = BM_LOW_RAM_LIMIT;
    c.ncpus = 65;
    assert(!bm_acpi_blobs_build(&c, &b));
    c.ncpus = 0;
    assert(!bm_acpi_blobs_build(&c, &b));
    c.ncpus = 1;
    c.pci_hole32_end = 0xdfffffff;
    assert(!bm_acpi_blobs_build(&c, &b) && !b.acpi_tables);
    bm_acpi_blobs_free(&b);
}

int main(void)
{
    test_bridges();
    test_pm();
    test_timer();
    test_cmos();
    test_validation();
    check_config((BmAcpiConfig){.low_ram_bytes = 0x80000000, .ncpus = 1, .pm_base = 0x600});
    check_config((BmAcpiConfig){.low_ram_bytes = 0xe0000000, .high_ram_bytes = 0xa0000000,
                               .ncpus = 4, .pm_base = 0xb000});
    check_config((BmAcpiConfig){.low_ram_bytes = 0x80001000, .high_ram_bytes = 2ULL << 40,
                               .ncpus = 64, .pci_hole32_end = 0xefffffff,
                               .ioapic_base = 0xfec01000, .lapic_base = 0xfee01000, .sci_irq = 7});
    puts("All PIIX4 and firmware table assertions passed.");
    return 0;
}
C

clang -std=c11 -O2 -Wall -Wextra -Werror -Wformat -Wsign-compare \
    -Wunused-function -Wunused-parameter -I"$ROOT/vmm" -I"$ROOT/kmod" \
    "$ROOT/vmm/bm_piix4.c" "$ROOT/vmm/bm_acpi_loader.c" test.c -o test
./test
