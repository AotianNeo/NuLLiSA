#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

cat >"$tmp/test.c" <<'C'
#include "bm_fwcfg.h"
#include "bm_pflash.h"
#include "bm_bochs_vga.h"
#include "bm_ram_map.h"
#include <assert.h>
#include <endian.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

static uint8_t *load(const char *path, size_t *len) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(1); }
    assert(fseek(f, 0, SEEK_END) == 0);
    long end = ftell(f);
    assert(end > 0);
    *len = (size_t)end;
    rewind(f);
    uint8_t *buf = malloc(*len);
    assert(buf && fread(buf, 1, *len, f) == *len);
    assert(fclose(f) == 0);
    return buf;
}

static uint64_t le(const uint8_t *p, int len) {
    uint64_t v = 0;
    for (int i = 0; i < len; ++i) v |= (uint64_t)p[i] << (8 * i);
    return v;
}

static uint32_t be32(const uint8_t *p) {
    uint32_t v;
    memcpy(&v, p, 4);
    return be32toh(v);
}

static void put32(uint8_t *p, uint32_t v) {
    v = htobe32(v);
    memcpy(p, &v, 4);
}

static void put64(uint8_t *p, uint64_t v) {
    v = htobe64(v);
    memcpy(p, &v, 8);
}

static void select_key(uint16_t key) { bm_fwcfg_io_write(0x510, 2, key); }
static uint8_t next_byte(void) { return bm_fwcfg_io_read(0x511, 1); }

static uint64_t scalar(uint16_t key, int len) {
    select_key(key);
    uint8_t bytes[8];
    for (int i = 0; i < len; ++i) bytes[i] = next_byte();
    assert(next_byte() == 0);
    return le(bytes, len);
}

/* Keep expected offsets independent of the device's translation. */
#define HIGH 0x100000000ULL
#define LOW  0xe0000000ULL
#define DESC 0x800
#define DATA 0x2000
#define SELECT 8U
#define READ   2U
#define SKIP   4U
#define WRITE  16U
static uint8_t *ram;

static uint32_t dma(uint64_t gpa, uint16_t key, uint16_t op, uint32_t len,
                    uint64_t addr, int chunk) {
    uint8_t *desc = ram + (gpa >= HIGH ? LOW + (gpa - HIGH) : gpa);
    uint32_t control = ((uint32_t)key << 16) | op;
    put32(desc, control);
    put32(desc + 4, len);
    put64(desc + 8, addr);
    uint8_t reg[8];
    put64(reg, gpa);
    /* A zero chunk exercises the low-only trigger after a 64-bit transfer. */
    int start = chunk ? 0 : 4;
    if (!chunk) chunk = 4;
    for (int i = start; i < 8; i += chunk) {
        assert(be32(desc) == control);
        bm_fwcfg_io_write(0x514 + i, chunk, le(reg + i, chunk));
    }
    return be32(desc);
}

static unsigned notifications;
static void written(void *opaque, uint32_t offset, uint32_t len) {
    unsigned *last = opaque;
    last[0] = offset;
    last[1] = len;
    ++notifications;
}

static uint16_t file_tests(void) {
    char contents[] = "abcdef";
    uint16_t ro = bm_fwcfg_add_file("z-test", contents, 6);
    contents[0] = 'X';
    static uint8_t rw[8];
    static unsigned last[2];
    uint16_t wr = bm_fwcfg_add_file_cb("a-test", rw, sizeof(rw), true, written, last);
    assert(ro >= 0x20 && wr >= 0x20 && wr != ro);
    assert(!bm_fwcfg_add_file("a-test", "duplicate", 9));
    assert(!bm_fwcfg_add_file("01234567890123456789012345678901234567890123456789012345", NULL, 0));
    assert(!bm_fwcfg_add_file("bad", NULL, 1));
    /* Grow the directory past its initial allocation in reverse order. */
    for (int i = 18; i >= 0; --i) {
        char name[24];
        snprintf(name, sizeof(name), "etc/test%02d", i);
        assert(bm_fwcfg_add_file(name, &i, sizeof(i)) >= 0x20);
    }
    select_key(0x19);
    uint8_t dir[4 + 22 * 64];
    for (size_t i = 0; i < sizeof(dir); ++i) dir[i] = next_byte();
    assert(be32(dir) == 22 && next_byte() == 0);
    uint16_t fb = 0;
    bool seen[22] = {0};
    for (unsigned i = 0; i < 22; ++i) {
        const uint8_t *rec = dir + 4 + i * 64;
        const char *name = (const char *)rec + 8;
        uint16_t sel = (rec[4] << 8) | rec[5];
        assert(sel >= 0x20 && sel < 0x20 + 22 && !seen[sel - 0x20]);
        seen[sel - 0x20] = true;
        assert(!rec[6] && !rec[7] && memchr(name, 0, 56));
        if (i) assert(strcmp(name - 64, name) < 0);
        if (i == 0) assert(!strcmp(name, "a-test") && sel == wr && be32(rec) == 8);
        if (i == 21) assert(!strcmp(name, "z-test") && sel == ro && be32(rec) == 6);
        if (!strcmp(name, "etc/ramfb")) {
            assert(be32(rec) == 28);
            fb = sel;
        }
    }
    assert(fb == 0x20);
    assert(!dma(DESC, 0x19, SELECT | READ, sizeof(dir), DATA, 4));
    assert(!memcmp(dir, ram + DATA, sizeof(dir)));
    /* A high dword write discards stale bytes in the low half. Trigger
     * with a final halfword, leaving the discarded bytes unwritten. */
    put32(ram + DESC, SELECT | READ);
    put32(ram + DESC + 4, 4);
    put64(ram + DESC + 8, DATA);
    bm_fwcfg_io_write(0x518, 2, htobe16(1));
    bm_fwcfg_io_write(0x514, 4, 0);
    assert(be32(ram + DESC) == (SELECT | READ));
    bm_fwcfg_io_write(0x51a, 2, htobe16(DESC));
    assert(!be32(ram + DESC) && !memcmp(ram + DATA, "QEMU", 4));
    assert(!dma(HIGH + DESC, ro, SELECT | READ, 8, HIGH + DATA, 4));
    assert(!memcmp(ram + LOW + DATA, "abcdef\0\0", 8));
    assert(!dma(DESC, ro, SELECT | SKIP, 2, UINT64_MAX, 0));
    assert(next_byte() == 'c');
    assert(!dma(DESC, 0, READ, 3, DATA, 2));
    assert(!memcmp(ram + DATA, "def", 3));
    assert(!dma(HIGH + DESC, wr, SELECT | WRITE, 6, HIGH + DATA, 1));
    assert(!memcmp(rw, "abcdef", 6) && notifications == 1 && !last[0] && last[1] == 6);
    bm_fwcfg_io_write(0x511, 1, 'g');
    assert(rw[6] == 'g' && notifications == 2 && last[0] == 6 && last[1] == 1);
    assert(dma(DESC, 0, WRITE, 2, DATA, 4) == 1 && !rw[7] && notifications == 2);
    assert(dma(DESC, ro, SELECT | WRITE, 3, DATA, 4) == 1);
    assert(scalar(ro, 6) == le((const uint8_t *)"abcdef", 6));
    assert(dma(DESC, ro, SELECT | READ, 4, LOW - 2, 4) == 1);
    assert(dma(DESC, wr, SELECT | WRITE, 1, LOW, 4) == 1);
    assert(dma(DESC, ro, SELECT | READ, 4, HIGH + 0xfffe, 4) == 1);
    assert(dma(DESC, ro, SELECT | READ, 4, UINT64_MAX - 1, 4) == 1);
    assert(dma(DESC, ro, SELECT | READ | WRITE, 1, DATA, 4) == 1);
    assert(dma(DESC, 0, 1, 1, DATA, 4) == 1);
    put32(ram + LOW - 4, SELECT | READ);
    bm_fwcfg_io_write(0x518, 4, htobe32(LOW - 4));
    assert(be32(ram + LOW - 4) == 1);
    return fb;
}

static void ramfb_tests(uint16_t key) {
    BmRamfbCfg fb;
    assert(!bm_fwcfg_get_ramfb(&fb) && !fb.configured);
    uint8_t *wire = ram + DATA, *pixels = ram + LOW + 0x4000;
    put64(wire, HIGH + 0x4000);
    put32(wire + 12, 0x1234);
    put32(wire + 16, 2);
    put32(wire + 20, 2);
    put32(wire + 24, 12);
    const struct { uint32_t code, red, green, blue, white; unsigned bytes; } cases[] = {
        { 0x34325258, 0xff0000, 0xff00, 0xff, 0xffffff, 4 },
        { 0x34325241, 0xaaff0000, 0x8000ff00, 0x110000ff, 0xffffffff, 4 },
        { 0x34324258, 0xff, 0xff00, 0xff0000, 0xffffff, 4 },
        { 0x36314752, 0xf800, 0x7e0, 0x1f, 0xffff, 2 },
        { 0x34324752, 0xff0000, 0xff00, 0xff, 0xffffff, 3 },
    };
    uint32_t dst[4][5];
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        put32(wire + 8, cases[i].code);
        unsigned n = cases[i].bytes;
        memcpy(pixels, &cases[i].red, n);
        memcpy(pixels + n, &cases[i].green, n);
        memcpy(pixels + 12, &cases[i].blue, n);
        memcpy(pixels + 12 + n, &cases[i].white, n);
        if (i == 0) {
            select_key(key);
            for (int j = 0; j < 28; ++j) bm_fwcfg_io_write(0x511, 1, wire[j]);
        } else {
            assert(!dma(DESC, key, SELECT | WRITE, 28, DATA, 4));
        }
        assert(bm_fwcfg_get_ramfb(&fb) && fb.configured && fb.addr == HIGH + 0x4000);
        assert(fb.fourcc == cases[i].code && fb.flags == 0x1234);
        assert(fb.width == 2 && fb.height == 2 && fb.stride == 12);
        memset(dst, 0x5a, sizeof(dst));
        assert(bm_fwcfg_blit_ramfb(&dst[0][0], 4, 4, 5));
        for (int y = 0; y < 4; ++y) {
            assert(dst[y][4] == 0x5a5a5a5a);
            for (int x = 0; x < 4; ++x) {
                uint32_t want = y < 2 ? (x < 2 ? 0xff0000 : 0xff00) : (x < 2 ? 0xff : 0xffffff);
                assert(dst[y][x] == want);
            }
        }
        assert(!bm_fwcfg_blit_ramfb(&dst[0][0], 4, 4, 3));
    }
    put64(wire, LOW - 12);
    assert(!dma(DESC, key, SELECT | WRITE, 28, DATA, 4));
    assert(!bm_fwcfg_get_ramfb(&fb) && !bm_fwcfg_blit_ramfb(&dst[0][0], 4, 4, 5));
    put64(wire, HIGH);
    put32(wire + 24, 1);
    assert(!dma(DESC, key, SELECT | WRITE, 28, DATA, 4));
    assert(!bm_fwcfg_get_ramfb(&fb));
}

static void fwcfg_tests(void) {
    size_t bytes = LOW + 0x10000;
    ram = mmap(NULL, bytes, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
    assert(ram != MAP_FAILED);
    assert(bm_fwcfg_init(ram, bm_top(bytes), 6, 16));
    assert(bm_fwcfg_io_hit(0x510) && bm_fwcfg_io_hit(0x511) && !bm_fwcfg_io_hit(0x512));
    assert(!bm_fwcfg_io_hit(0x51c) && bm_fwcfg_io_read(0x510, 2) == 0);
    assert(scalar(0, 4) == 0x554d4551 && scalar(1, 4) == 3);
    assert(scalar(FW_CFG_RAM_SIZE, 8) == bytes); /* low + high, excluding the PCI hole */
    assert(scalar(4, 2) == 0 && scalar(5, 2) == 6);
    assert(scalar(7, 2) == 'c' && scalar(13, 8) == 0);
    assert(scalar(14, 4) == 1 && scalar(15, 2) == 16);
    bm_fwcfg_set_nographic(1);
    bm_fwcfg_set_boot_device('d');
    assert(scalar(4, 2) == 1 && scalar(7, 2) == 'd');
    assert(scalar(0xffff, 8) == 0);
    assert(bm_fwcfg_io_read(0x514, 4) == 0x554d4551);
    assert(bm_fwcfg_io_read(0x518, 4) == 0x47464320);
    const uint8_t sig[] = "QEMU CFG";
    for (int n = 1; n <= 4; n *= 2) {
        for (int i = 0; i + n <= 8; ++i) {
            assert(bm_fwcfg_io_hit(0x514 + i));
            assert(bm_fwcfg_io_read(0x514 + i, n) == le(sig + i, n));
        }
    }
    ramfb_tests(file_tests());
    assert(bm_fwcfg_init(ram, 0x10000, 1, 1));
    assert(scalar(FW_CFG_RAM_SIZE, 8) == 0x10000 && scalar(7, 2) == 'c');
    bm_fwcfg_shutdown();
    assert(!munmap(ram, bytes));
    puts("PASS fw_cfg: PIO, sorted files, split-RAM DMA, callbacks and five ramfb formats");
}

#define VARS 0xffc00000ULL
#define CODE 0xffc84000ULL
#define RESET 0xfffffff0ULL

static uint8_t flash_byte(uint64_t addr) { return bm_pflash_read(addr, 1); }
static void flash_cmd(uint64_t addr, uint8_t val) { bm_pflash_write(addr, 1, val); }

static void check_cfi(uint64_t base, size_t len) {
    flash_cmd(base + 0x55, 0x98);
    assert(flash_byte(base + 0x10) == 'Q' && flash_byte(base + 0x11) == 'R');
    assert(flash_byte(base + 0x12) == 'Y');
    assert(bm_pflash_read(base + 0x13, 2) == 1 && bm_pflash_read(base + 0x15, 2) == 0x31);
    unsigned log2 = flash_byte(base + 0x27);
    assert(log2 > 0 && log2 <= 22 && (1U << log2) >= len && (1U << (log2 - 1)) < len);
    assert(bm_pflash_read(base + 0x28, 2) == 2);
    assert(bm_pflash_read(base + 0x2a, 2) == 6);
    assert(flash_byte(base + 0x2c) == 1);
    assert(bm_pflash_read(base + 0x2d, 2) + 1 == len / 4096);
    assert(bm_pflash_read(base + 0x2f, 2) == 0x10);
    for (int i = 0; i < 5; ++i) assert(flash_byte(base + 0x31 + i) == "PRI10"[i]);
    flash_cmd(base, 0x90);
    assert(flash_byte(base) == 0x89 && flash_byte(base + 1) == 0x18);
    assert(flash_byte(base + 2) == 0);
    assert(bm_pflash_read(base, 2) == 0x0089 && bm_pflash_read(base + 2, 2) == 0x8918);
    flash_cmd(base, 0x70);
    assert(flash_byte(base) == 0x80);
    flash_cmd(base, 0xff);
}

static void ovmf_tests(void) {
    size_t n, len;
    uint8_t *code = load("firmware/ovmf_code.fd", &n);
    assert(n == 3653632 && HIGH - n == CODE);
    assert(bm_pflash_init_ovmf(code, n, NULL, 0));
    assert(bm_pflash_active() && bm_pflash_is_ovmf() && !bm_pflash_is_seabios());
    assert(bm_pflash_mmio_hit(VARS) && bm_pflash_mmio_hit(HIGH - 1));
    assert(!bm_pflash_mmio_hit(VARS - 1) && !bm_pflash_mmio_hit(HIGH));
    const uint8_t *vars = bm_pflash_vars_data(&len);
    assert(vars && len == 540672 && len / 4096 == 132);
    for (size_t i = 0; i < len; ++i) assert(vars[i] == 0xff);
    assert(flash_byte(VARS) == 0xff && flash_byte(CODE - 1) == 0xff);
    assert(!bm_pflash_code_ptr(CODE - 1, &len) && !len);
    const uint8_t *rom = bm_pflash_code_ptr(CODE, &len);
    assert(rom && len == n && !memcmp(rom, code, n));
    uint8_t span[32];
    assert(bm_pflash_array_read(CODE + 4095, span, sizeof span));
    assert(!memcmp(span, code + 4095, sizeof span));
    assert(!bm_pflash_array_read(CODE - 1, span, 2));
    assert(!bm_pflash_array_read(RESET, span, sizeof span));
    assert(bm_pflash_read(CODE + 0x28, 4) == 0x4856465f); /* _FVH */
    for (int i = 0; i < 16; ++i) assert(flash_byte(RESET + i) == code[n - 16 + i]);
    check_cfi(VARS, CODE - VARS);
    check_cfi(CODE, n);

    uint64_t p = VARS + 0x1234;
    for (unsigned i = 0; i < 4; ++i) {
        flash_cmd(p + i, 0x10);
        flash_cmd(p + i, 0xd0 + i);
        assert(flash_byte(p) == 0x80 && bm_pflash_read(RESET, 8) == le(code + n - 16, 8));
    }
    flash_cmd(p + 4, 0x40);
    bm_pflash_write(p + 4, 2, 0xabcd);
    assert(flash_byte(p) == 0x80);
    flash_cmd(p, 0xff);
    assert(bm_pflash_read(p, 4) == 0xd3d2d1d0 && bm_pflash_read(p + 4, 2) == 0xabcd);
    flash_cmd(p, 0x10);
    flash_cmd(p, 0xff); /* data cycle, cannot program zero bits back to one */
    flash_cmd(p, 0xff);
    assert(flash_byte(p) == 0xd0);

    uint64_t b = VARS + 0x1400;
    flash_cmd(b, 0xe8);
    assert(flash_byte(b) == 0x80);
    flash_cmd(b, 3);
    for (int i = 0; i < 4; ++i) bm_pflash_write(b + 2 * i, 2, 0x2010 + i);
    assert(vars[0x1400] == 0xff);
    flash_cmd(b, 0xd0);
    assert(flash_byte(b) == 0x80);
    flash_cmd(b, 0xff);
    assert(bm_pflash_read(b, 8) == 0x2013201220112010ULL);
    flash_cmd(b, 0xe8);
    flash_cmd(b, 1);
    flash_cmd(b, 0xff); /* a data byte */
    flash_cmd(b + 1, 0);
    flash_cmd(b, 0xff); /* cancel the pending confirmation */
    assert(bm_pflash_read(b, 2) == 0x2010);
    flash_cmd(b, 0xe8);
    flash_cmd(b, 0);
    flash_cmd(b, 0);
    flash_cmd(b, 0x12); /* bad confirm, no partial commit */
    assert(flash_byte(b) & 0x10);
    flash_cmd(b, 0x50);
    assert(bm_pflash_array_read(b, span, 8) && le(span, 8) == 0x2013201220112010ULL);
    flash_cmd(b, 0x70);
    assert(flash_byte(b) == 0x00 && !bm_pflash_array_read(b, span, 8));
    flash_cmd(b, 0xff);
    assert(flash_byte(b) == 0x10);
    flash_cmd(VARS + 0xfff, 0x10);
    flash_cmd(VARS + 0xfff, 0x5a);
    flash_cmd(p, 0x20);
    flash_cmd(p, 0xd0);
    assert(flash_byte(p) == 0x80);
    flash_cmd(p, 0xff);
    assert(flash_byte(VARS + 0xfff) == 0x5a);
    for (unsigned i = 0x1000; i < 0x2000; ++i) assert(flash_byte(VARS + i) == 0xff);

    flash_cmd(RESET, 0x10);
    flash_cmd(RESET, 0);
    assert((flash_byte(RESET) & 0x90) == 0x90);
    flash_cmd(RESET, 0x50);
    assert(bm_pflash_array_read(RESET, span, 16) && !memcmp(span, code + n - 16, 16));
    flash_cmd(RESET, 0x70);
    assert(flash_byte(RESET) == 0x00 && !bm_pflash_array_read(RESET, span, 16));
    flash_cmd(RESET, 0xff);
    assert(flash_byte(RESET) == code[n - 16]);
    flash_cmd(RESET, 0x20);
    flash_cmd(RESET, 0xd0);
    assert((flash_byte(RESET) & 0xa0) == 0xa0);
    flash_cmd(RESET, 0xe8);
    flash_cmd(RESET, 0);
    flash_cmd(RESET, 0);
    flash_cmd(RESET, 0xd0);
    assert((flash_byte(RESET) & 0x90) == 0x90);
    flash_cmd(RESET, 0xff);
    assert(!memcmp(code, rom, n));
    assert(bm_pflash_code_ptr(RESET, &len) == rom + n - 16 && len == 16);

    assert(!bm_pflash_init_ovmf(code, n, NULL, 540673));
    assert(bm_pflash_init_ovmf(code, n, NULL, 4096));
    assert(bm_pflash_vars_data(&len) && len == 4096 && flash_byte(CODE - 1) == 0xff);
    uint8_t bank[4096] = { 0x3c };
    assert(bm_pflash_init_ovmf(code, n, bank, sizeof(bank)));
    bank[0] = 0;
    assert(flash_byte(CODE - sizeof(bank)) == 0x3c && flash_byte(CODE - sizeof(bank) - 1) == 0xff);
    bm_pflash_shutdown();
    assert(!bm_pflash_active() && !bm_pflash_vars_data(&len) && len == 0);
    free(code);
    puts("PASS OVMF: real CODE, blank 132-sector VARS, CFI, program, buffered writes, erase and protection");
}

static void seabios_tests(void) {
    size_t n, len;
    uint8_t *bios = load("firmware/seabios.bin", &n);
    assert(n == 262144 && bios[n - 16] == 0xea);
    assert(bm_pflash_init_seabios(bios, n));
    assert(bm_pflash_active() && bm_pflash_is_seabios() && !bm_pflash_is_ovmf());
    assert(!bm_pflash_vars_data(&len) && len == 0);
    assert(bm_pflash_mmio_hit(0xc0000) && bm_pflash_mmio_hit(0xfffff));
    assert(!bm_pflash_mmio_hit(0xbffff) && !bm_pflash_mmio_hit(0x100000));
    for (unsigned i = 0; i < 16; ++i) {
        assert(flash_byte(RESET + i) == bios[n - 16 + i]);
        assert(flash_byte(0xffff0 + i) == bios[n - 16 + i]);
    }
    flash_cmd(RESET, 0x90);
    flash_cmd(0xffff0, 0);
    assert(flash_byte(RESET) == 0xea && flash_byte(0xffff0) == 0xea);
    const uint8_t *rom = bm_pflash_code_ptr(HIGH - n, &len);
    assert(rom && len == n && !memcmp(rom, bios, len));
    assert(bm_pflash_code_ptr(0xc0000, &len) == rom && len == n);
    assert(bm_pflash_code_ptr(0xffff0, &len) == rom + n - 16 && len == 16);
    for (int r = 0x59; r <= 0x5f; ++r) assert(bm_pflash_pam_read(r) == 0);

    /* Test each nibble in isolation, including both ends of every other region. */
    for (unsigned i = 0; i < 13; ++i) {
        uint8_t reg = i == 12 ? 0x59 : 0x5a + i / 2;
        unsigned shift = i == 12 || (i & 1) ? 4 : 0;
        for (unsigned mode = 0; mode < 4; ++mode) {
            bm_pflash_pam_write(reg, mode << shift);
            assert(bm_pflash_pam_read(reg) == mode << shift);
            for (unsigned j = 0; j < 13; ++j) {
                unsigned start = 0xc0000 + j * 0x4000;
                unsigned span = j == 12 ? 0x10000 : 0x4000;
                for (unsigned edge = 0; edge < 2; ++edge) {
                    unsigned addr = start + (edge ? span - 1 : 0);
                    bool read = i == j && (mode & 1);
                    bool write = i == j && (mode & 2);
                    assert(bm_pflash_low_is_ram_read(addr) == read);
                    assert(bm_pflash_low_is_ram_write(addr) == write);
                    assert(bm_pflash_low_rom_read(addr, 1) == bios[addr - 0xc0000]);
                    assert((bm_pflash_code_ptr(addr, NULL) == NULL) == read);
                }
            }
        }
        bm_pflash_pam_write(reg, 0);
    }
    bm_pflash_pam_write(0x5a, 0x12);
    assert(bm_pflash_code_ptr(0xc0000, &len) == rom && len == 0x4000);
    assert(bm_pflash_init_seabios(bios + n - 65536, 65536));
    assert(!bm_pflash_pam_read(0x5a) && flash_byte(0xeffff) == 0xff);
    assert(flash_byte(0xf0000) == bios[n - 65536] && flash_byte(RESET) == 0xea);
    bm_pflash_shutdown();
    free(bios);
    puts("PASS SeaBIOS: real ROM, reset aliases, code spans and all 13 PAM sub-regions");
}

#define LFB  0xf9000000ULL
#define REGS 0xfea00000ULL
#define ROM  0xfeac0000ULL
#define VGA  (REGS + 0x400)
#define VBE  (REGS + 0x500)
#define EXT  (REGS + 0x600)

static void pci_tests(const uint8_t *rom, size_t len) {
    assert(bm_bochs_vga_active() && bm_bochs_vga_pci_hit(0, 5, 0));
    assert(!bm_bochs_vga_pci_hit(1, 5, 0) && !bm_bochs_vga_pci_hit(0, 5, 1));
    assert(!bm_bochs_vga_pci_hit(0, 4, 0));
    assert(bm_bochs_vga_pci_read(0, 2) == 0x1234 && bm_bochs_vga_pci_read(2, 2) == 0x1111);
    assert(bm_bochs_vga_pci_read(8, 4) == 0x03000002 && bm_bochs_vga_pci_read(0xe, 1) == 0);
    assert(bm_bochs_vga_pci_read(0x2c, 4) == 0x11001af4);
    bm_bochs_vga_pci_write(0, 4, 0);
    assert(bm_bochs_vga_pci_read(0, 4) == 0x11111234);
    assert(bm_bochs_vga_pci_read(0x10, 4) == 0xfd000008);
    assert(bm_bochs_vga_pci_read(0x18, 4) == 0xfeb80000);
    assert(!bm_bochs_vga_pci_read(0x30, 4));
    assert(bm_bochs_vga_lfb_gpa() == 0xfd000000 && bm_bochs_vga_lfb_size() == 0x1000000);
    bm_bochs_vga_pci_write(0x10, 4, 0xffffffff);
    bm_bochs_vga_pci_write(0x18, 4, 0xffffffff);
    bm_bochs_vga_pci_write(0x30, 4, 0xfffffffe);
    assert(bm_bochs_vga_pci_read(0x10, 4) == 0xff000008);
    assert(bm_bochs_vga_pci_read(0x18, 4) == 0xfffff000);
    assert(bm_bochs_vga_pci_read(0x30, 4) == 0xffff0000);
    bm_bochs_vga_pci_write(0x10, 4, LFB | 0xffff);
    bm_bochs_vga_pci_write(0x18, 2, 0);
    bm_bochs_vga_pci_write(0x1a, 2, REGS >> 16);
    bm_bochs_vga_pci_write(0x30, 4, ROM);
    assert(bm_bochs_vga_pci_read(0x10, 4) == (LFB | 8) && bm_bochs_vga_lfb_gpa() == LFB);
    assert(bm_bochs_vga_pci_read(0x18, 4) == REGS && bm_bochs_vga_pci_read(0x30, 4) == ROM);
    assert(!bm_bochs_vga_mmio_hit(0xfd000000) && !bm_bochs_vga_mmio_hit(0xfeb80000));
    assert(bm_bochs_vga_mmio_hit(LFB) && bm_bochs_vga_mmio_hit(LFB + 0xffffff));
    assert(!bm_bochs_vga_mmio_hit(LFB + 0x1000000) && bm_bochs_vga_mmio_hit(REGS + 0xfff));
    assert(!bm_bochs_vga_mmio_hit(REGS + 0x1000) && !bm_bochs_vga_mmio_hit(ROM));
    bm_bochs_vga_pci_write(0x30, 1, 1);
    assert(bm_bochs_vga_mmio_hit(ROM) && bm_bochs_vga_mmio_hit(ROM + 0xffff));
    assert(!bm_bochs_vga_mmio_hit(ROM + 0x10000));
    assert(bm_bochs_vga_mmio_read(ROM, 2) == 0xaa55);
    bm_bochs_vga_mmio_write(ROM, 2, 0);
    for (size_t i = 0; i < len; ++i) assert(bm_bochs_vga_mmio_read(ROM + i, 1) == rom[i]);
    assert(bm_bochs_vga_mmio_read(ROM + 0xffff, 1) == 0xff);
    uint8_t src[32], dst[32];
    for (unsigned i = 0; i < sizeof src; ++i) src[i] = (uint8_t)(i + 1);
    assert(bm_bochs_vga_transfer(LFB + 4095, src, sizeof src, true));
    assert(bm_bochs_vga_transfer(LFB + 4095, dst, 16, false));
    assert(bm_bochs_vga_transfer(LFB + 4095 + 16, dst + 16, 16, false));
    assert(!memcmp(dst, src, sizeof src));
    assert(!bm_bochs_vga_transfer(LFB + bm_bochs_vga_lfb_size() - 1, src, 2, true));
    assert(!bm_bochs_vga_transfer(REGS, dst, 16, false));
    assert(!bm_bochs_vga_transfer(ROM, src, 16, true));
    bm_bochs_vga_pci_write(4, 2, 1);
    assert(!bm_bochs_vga_mmio_hit(ROM) && !bm_bochs_vga_mmio_hit(LFB) && !bm_bochs_vga_mmio_hit(REGS));
    assert(!bm_bochs_vga_transfer(LFB, dst, sizeof dst, false));
    bm_bochs_vga_pci_write(4, 2, 2);
    assert(bm_bochs_vga_mmio_hit(ROM) && !bm_bochs_vga_io_hit(0x1ce));
    bm_bochs_vga_pci_write(4, 2, 3);
    bm_bochs_vga_pci_write(0x30, 4, 0);
    assert(!bm_bochs_vga_mmio_hit(ROM));
}

static void set_vbe(uint16_t reg, uint16_t val) {
    bm_bochs_vga_io_write(0x1ce, 2, reg);
    bm_bochs_vga_io_write(0x1cf, 2, val);
}

static uint16_t get_vbe(uint16_t reg) {
    bm_bochs_vga_io_write(0x1ce, 2, reg);
    assert(bm_bochs_vga_io_read(0x1ce, 2) == reg);
    return bm_bochs_vga_io_read(0x1cf, 2);
}

static void register_tests(void) {
    assert(bm_bochs_vga_io_hit(0x1ce) && bm_bochs_vga_io_hit(0x1cf) && bm_bochs_vga_io_hit(0x1d0));
    assert(bm_bochs_vga_io_hit(0x3c0) && bm_bochs_vga_io_hit(0x3df) && !bm_bochs_vga_io_hit(0x3e0));
    const unsigned ports[] = { 0x3c4, 0x3ce, 0x3d4 };
    for (int i = 0; i < 3; ++i) {
        unsigned port = ports[i], off = port - 0x3c0;
        bm_bochs_vga_mmio_write(VGA + off, 2, 0x5a02);
        assert(bm_bochs_vga_io_read(port + 1, 1) == 0x5a);
        bm_bochs_vga_io_write(port, 2, 0x7703);
        assert(bm_bochs_vga_mmio_read(VGA + off, 2) == 0x7703);
        bm_bochs_vga_io_write(port, 1, 2);
        assert(bm_bochs_vga_mmio_read(VGA + off + 1, 1) == 0x5a);
    }
    unsigned status = bm_bochs_vga_mmio_read(VGA + 0x1a, 1);
    assert((bm_bochs_vga_io_read(0x3da, 1) ^ status) == 9);
    assert(bm_bochs_vga_mmio_read(VGA + 0x1a, 1) == status);
    bm_bochs_vga_io_write(0x3c0, 1, 5);
    bm_bochs_vga_mmio_write(VGA, 1, 0x39);
    bm_bochs_vga_io_write(0x3c0, 1, 2);
    bm_bochs_vga_io_read(0x3da, 1);
    bm_bochs_vga_mmio_write(VGA, 1, 5);
    assert(bm_bochs_vga_io_read(0x3c1, 1) == 0x39);
    bm_bochs_vga_mmio_write(VGA + 8, 1, 7);
    bm_bochs_vga_io_write(0x3c9, 1, 63);
    bm_bochs_vga_io_write(0x3c9, 1, 0);
    bm_bochs_vga_io_write(0x3c9, 1, 63);
    assert(bm_bochs_vga_io_read(0x3c8, 1) == 8);
    bm_bochs_vga_io_write(0x3c7, 1, 7);
    assert(bm_bochs_vga_mmio_read(VGA + 9, 1) == 63);
    assert(!bm_bochs_vga_mmio_read(VGA + 9, 1) && bm_bochs_vga_mmio_read(VGA + 9, 1) == 63);

    assert(bm_bochs_vga_mmio_read(EXT, 4) == 8 && bm_bochs_vga_mmio_read(EXT + 4, 4) == 0x1e1e1e1e);
    bm_bochs_vga_mmio_write(EXT + 4, 4, 0xbebebebe);
    assert(bm_bochs_vga_mmio_read(EXT + 4, 4) == 0xbebebebe);
    bm_bochs_vga_mmio_write(EXT + 4, 4, 0x1e1e1e1e);
    assert(get_vbe(0) == 0xb0c5 && bm_bochs_vga_mmio_read(VBE, 2) == 0xb0c5);
    assert(get_vbe(10) == 256);
    bm_bochs_vga_mmio_write(VBE + 2, 4, (600U << 16) | 800);
    bm_bochs_vga_mmio_write(VBE + 6, 2, 16);
    set_vbe(4, 0x20);
    assert(get_vbe(1) == 2560 && get_vbe(2) == 1600 && get_vbe(3) == 32);
    assert(bm_bochs_vga_mmio_read(VBE + 2, 2) == 2560);
    bm_bochs_vga_io_write(0x1ce, 2, 4);
    bm_bochs_vga_io_write(0x1d0, 2, 0);
    assert(get_vbe(1) == 800 && get_vbe(2) == 600 && get_vbe(3) == 16);
    assert(bm_bochs_vga_io_read(0x1d0, 2) == 16);
    set_vbe(5, 7);
    assert(bm_bochs_vga_mmio_read(VBE + 10, 2) == 7);
}

static void mode_test(unsigned w, unsigned h, unsigned bpp, uint32_t value, uint32_t color) {
    uint32_t x, y, depth, dst[2][3];
    set_vbe(4, 0);
    assert(!bm_bochs_vga_mode(NULL, NULL, NULL));
    set_vbe(1, w);
    set_vbe(2, h);
    set_vbe(3, bpp);
    set_vbe(4, 0x41);
    assert(bm_bochs_vga_mode(&x, &y, &depth) && x == w && y == h && depth == bpp);
    assert(get_vbe(6) == w && get_vbe(7) >= h);
    unsigned bytes = (bpp + 7) / 8;
    assert(!bm_bochs_vga_mmio_read(LFB, 4));
    uint64_t bottom_right = LFB + (w * (h / 2) + w / 2) * bytes;
    bm_bochs_vga_mmio_write(LFB, bytes, value);
    bm_bochs_vga_mmio_write(bottom_right, bytes, value);
    assert(bm_bochs_vga_mmio_read(bottom_right, bytes) == value);
    assert(le(bm_bochs_vga_vram_ptr(), bytes) == value);
    memset(dst, 0xaa, sizeof(dst));
    assert(bm_bochs_vga_blit_fb(&dst[0][0], 2, 2, 3));
    assert(dst[0][0] == color && dst[1][1] == color && !dst[0][1] && !dst[1][0]);
    assert(dst[0][2] == 0xaaaaaaaa && dst[1][2] == 0xaaaaaaaa);
    set_vbe(4, 0);
    set_vbe(4, 0xc1);
    assert(bm_bochs_vga_mmio_read(LFB, bytes) == value);
}

static void bochs_tests(void) {
    size_t len;
    uint8_t *rom = load("firmware/vgabios-stdvga.bin", &len);
    assert(len < 65536 && len >= 512 && rom[0] == 0x55 && rom[1] == 0xaa);
    assert(bm_bochs_vga_init(0, rom, len));
    pci_tests(rom, len);
    register_tests();
    mode_test(640, 480, 8, 7, 0xff00ff);
    mode_test(640, 480, 15, 0x7c00, 0xff0000);
    mode_test(640, 480, 16, 0x07e0, 0x00ff00);
    mode_test(800, 600, 24, 0x5a3210, 0x5a3210);
    mode_test(1024, 768, 32, 0xaa123456, 0x123456);
    uint32_t dst;
    set_vbe(6, 1100);
    set_vbe(8, 7);
    set_vbe(9, 2);
    bm_bochs_vga_mmio_write(LFB + 4 * (2200 + 7), 4, 0x12345600);
    bm_bochs_vga_mmio_write(EXT + 4, 4, 0xbebebebe);
    assert(bm_bochs_vga_blit_fb(&dst, 1, 1, 1) && dst == 0x563412);
    set_vbe(9, 0xffff);
    assert(!bm_bochs_vga_blit_fb(&dst, 1, 1, 1));
    set_vbe(9, 0);
    set_vbe(8, 0xffff);
    assert(!bm_bochs_vga_blit_fb(&dst, 1, 1, 1));
    assert(bm_bochs_vga_init(12, NULL, 0) && bm_bochs_vga_pci_hit(0, 12, 0));
    assert(!bm_bochs_vga_pci_hit(0, 5, 0));
    bm_bochs_vga_shutdown();
    assert(!bm_bochs_vga_active() && !bm_bochs_vga_vram_ptr() && !bm_bochs_vga_io_hit(0x3da));
    free(rom);
    puts("PASS Bochs VGA: PCI BARs, real StdVGA ROM, DAC, VGA I/O, VBE, endian and five LFB depths");
}

int main(void) {
    fwcfg_tests();
    ovmf_tests();
    seabios_tests();
    bochs_tests();
    puts("Lane 1 PASS");
    return 0;
}
C

clang -O2 -march=armv8.5-a+crc -ffixed-x18 -pthread -D_GNU_SOURCE \
    -Wall -Wextra -Werror -Wformat -Wsign-compare -Wunused-function -Wunused-parameter \
    -Ivmm/linux_compat -Ivmm -Ikmod \
    vmm/bm_fwcfg.c vmm/bm_pflash.c vmm/bm_bochs_vga.c "$tmp/test.c" -o "$tmp/test"
"$tmp/test"
