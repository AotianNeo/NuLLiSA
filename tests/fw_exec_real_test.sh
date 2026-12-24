#!/bin/sh
set -eu
if [ ! -f /ws/vmm/bm_fw_exec.c ]; then
    root=$(cd "$(dirname "$0")/.." && pwd)
    exec docker run --rm -v "$root:/ws" -v "$root/build:/out" chimeravm-builder:arm64 \
        sh /ws/tests/fw_exec_real_test.sh "$@"
fi
cd /ws
tmp=$(mktemp -d /tmp/fw-exec.XXXXXX)
trap 'rm -rf "$tmp"' EXIT
# Exercise edge cases independently of which paths the staged images use.
cat > "$tmp/probe.s" <<'ASM'
.intel_syntax noprefix
.code16
.global _start
_start:
    mov sp, 0x7000
    mov word ptr [0x80], offset real_irq
    sti
    hlt
    cli
    cmp di, 1
    jne fail16
    mov cx, 3
    mov bx, 16
bits:
    bts word ptr [0x3000], bx
    mov al, 42
    aam
    aad
    loop bits
    cmp ax, 42
    jne fail16
    cmp dword ptr [0x3002], 1
    jne fail16

    # Overwrite the immediate of a cached instruction.
    mov cx, 2
patch:
    mov al, 1
    inc byte ptr [patch+1]
    loop patch
    cmp al, 2
    jne fail16

    # Fetch the same CS:IP from ROM and shadow RAM.
    .byte 0x9a
    .word 0, 0xf000
    cmp ax, 0x1111
    jne fail16
    mov dx, 0xcf8
    mov eax, 0x80000058
    out dx, eax
    mov dx, 0xcfd
    mov al, 0x30
    out dx, al
    .byte 0x9a
    .word 0, 0xf000
    cmp ax, 0x2222
    jne fail16

    lgdt [gdtr]
    mov eax, cr0
    or al, 1
    mov cr0, eax
    .byte 0xea
    .word protected_mode, 8
real_irq:
    inc di
    iret
fail16:
    cli
    hlt
gdtr:
    .word 23
    .long gdt + 0x55000000
gdt:
    .quad 0, 0xcf9b000000ffff, 0xcf93000000ffff

.code32
protected_mode:
    mov ax, 16
    mov ds, ax
    mov ss, ax
    mov es, ax
    lidt [idtr]
    int 3
    cmp edi, 2
    jne fail32
    fninit
    fld1
    fistp dword ptr [0x3100]
    cmp dword ptr [0x3100], 1
    jne fail32
    pcmpeqb xmm0, xmm0
    pslldq xmm0, 3
    fxsave [0x3200]
    pxor xmm0, xmm0
    fxrstor [0x3200]
    pmovmskb eax, xmm0
    cmp eax, 0xfff8
    jne fail32

    # The harness supplies three independent sets of page tables. The
    # 4 KiB cases split an unaligned access across noncontiguous frames.
    mov eax, 0x10
    mov cr4, eax
    mov eax, 0x8000
    mov cr3, eax
    mov eax, cr0
    bts eax, 31
    mov cr0, eax
    mov dword ptr [0x401ffe], 0x12345678
    cmp dword ptr [0x401ffe], 0x12345678
    jne fail32
    btr eax, 31
    mov cr0, eax

    mov ebx, 0x20
    mov cr4, ebx
    mov ebx, 0xa020
    mov cr3, ebx
    bts eax, 31
    mov cr0, eax
    cmp dword ptr [0x201ffe], 0x12345678
    jne fail32
    btr eax, 31
    mov cr0, eax

    mov ebx, 0xd000
    mov cr3, ebx
    mov ecx, 0xc0000080
    mov eax, 0x100
    xor edx, edx
    wrmsr
    mov eax, cr0
    bts eax, 31
    mov cr0, eax
    cmp dword ptr [0x40001ffe], 0x12345678
    jne fail32
    cmp dword ptr [0x40210ffc], 0x56780000
    jne fail32
    mov eax, 0x600dcafe
fail32:
    cli
    hlt
pm_irq:
    inc edi
    iretd
idtr:
    .word 31
    .long idt
idt:
    .zero 24
    .word pm_irq, 8, 0x8e00, 0
ASM
clang --target=i386-unknown-none-elf -c "$tmp/probe.s" -o "$tmp/probe.o"
ld.lld -m elf_i386 -Ttext=0x1000 --oformat=binary "$tmp/probe.o" -o "$tmp/probe.bin"

cat > "$tmp/real.c" <<'EOF'
#include "bm_fw_exec.h"
#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t B;
typedef uint32_t U;
typedef uint64_t Q;
enum { RAM = 256 << 20, VARS = 0x84000, SECTORS = 16 * 63 * 16 };
#define FOUR_G (1ULL << 32)
#define MARKER "SEABIOS_MBR_OK\n"
int bm_fw_test_continue(B *, Q, const BmFwExecOps *, void *, BmBiosCpu *, Q, BmFwExecStats *);

typedef struct {
    bool ovmf, stop, reset_fetch, shadow, identified, read_mbr, flash_status;
    B *ram, *rom, *vars;
    Q base;
    B config[12][256], rtc[128], index, pic[2], pic_base[2], icw[2];
    Q mtrr[256];
    U addr, timer, ticks, pit, latch, irq_ticks;
    B p61, p92, kbc, kdata, kstatus, kbat, uart[8];
    B ide[8], id[512], *disk, *pio;
    U left;
    B fw[40][512];
    U length[40], selector, pos, dma_hi;
    char debug[262144], e9[256], serial[4096];
    size_t used, bytes, tx;
} Board;

static U load(const void *p, int n) {
    U v = 0;
    memcpy(&v, p, n);
    return v;
}
static void save(void *p, U v, int n) {
    memcpy(p, &v, n);
}
static void be32(B *p, U v) {
    save(p, __builtin_bswap32(v), 4);
}
static U getbe(const B *p) {
    return __builtin_bswap32(load(p, 4));
}

static void pci(Board *b, int devfn, U id, U cls) {
    B *p = b->config[devfn];
    save(p, id, 4);
    save(p + 8, cls << 8, 4);
}
static void devices(Board *b) {
    pci(b, 0, 0x12378086, 0x060000);
    pci(b, 8, 0x70008086, 0x060100);
    b->config[8][14] = 0x80;
    pci(b, 9, 0x70108086, 0x010180);
    save(b->config[9] + 0x20, 0xc001, 4);
    b->config[9][0x41] = 0x80;
    pci(b, 11, 0x71138086, 0x068000);
    save(b->config[11] + 0x40, 0x601, 4);
    b->config[11][0x80] = 1;
    B *r = b->rtc;
    r[6] = 5;
    r[7] = 0x24;
    r[8] = 0x12;
    r[9] = 0x26;
    r[10] = 0x26;
    r[11] = 2;
    r[13] = 0x80;
    r[0x14] = 0x06;
    r[0x32] = 0x20;
    r[0x38] = 0x02;
    r[0x3d] = 0x02;
    save(r + 0x15, 640, 2);
    save(r + 0x17, 65535, 2);
    save(r + 0x30, 65535, 2);
    save(r + 0x34, (RAM - (16 << 20)) >> 16, 2);
    // Above-4G memory and additional processors are both zero.
    b->pic[0] = b->pic[1] = 255;
    b->pic_base[0] = 8;
    b->pic_base[1] = 0x70;
    b->p92 = 2;
}
static U pam(Board *b, Q g) {
    U slice = (g - 0xc0000) >> 14;
    if (slice >= 12)
        return b->config[0][0x59] >> 4;
    return b->config[0][0x5a + slice / 2] >> ((slice & 1) * 4);
}
static bool read_ram(void *opaque, Q g) {
    Board *b = opaque;
    bool enable = pam(b, g) & 1;
    if (enable && g >= 0xf0000)
        b->shadow = true;
    return enable;
}
static bool write_ram(void *opaque, Q g) {
    return pam(opaque, g) & 2;
}

static const B *fetch(void *opaque, Q g, size_t n) {
    Board *b = opaque;
    if (g == 0xfffffff0)
        b->reset_fetch = true;
    if (!b->ovmf && g >= 0xc0000 && g < 0x100000)
        g += 0xfff00000;
    if (g >= b->base && g <= FOUR_G - n)
        return b->rom + (g - b->base);
    if (b->ovmf && g >= 0xffc00000 && g <= b->base - n && !b->flash_status)
        return b->vars + (g - 0xffc00000);
    return NULL;
}
static Q mem_read(void *opaque, Q g, int n) {
    Board *b = opaque;
    const B *p = fetch(b, g, n);
    if (p) {
        Q v = 0;
        memcpy(&v, p, n);
        return v;
    }
    if (b->ovmf && g >= 0xffc00000 && g < b->base)
        return 0x80;
    if (g >= 0xa0000 && g < 0xc0000) {
        Q v = 0;
        memcpy(&v, b->ram + g, n);
        return v;
    }
    if ((g & ~4095ULL) == 0xfee00000)
        return g == 0xfee00030 ? 0x50014 : 0;
    return UINT64_MAX;
}
static void mem_write(void *opaque, Q g, int n, Q v) {
    Board *b = opaque;
    if (g >= 0xa0000 && g < 0xc0000)
        memcpy(b->ram + g, &v, n);
    if (b->ovmf && g >= 0xffc00000 && g < b->base) {
        if ((B)v == 0xff)
            b->flash_status = false;
        if ((B)v == 0x70 || (B)v == 0x50)
            b->flash_status = true;
    }
}

static void fw_item(Board *b, U key, const void *data, U size) {
    assert(key < 40 && size <= 512);
    memcpy(b->fw[key], data, size);
    b->length[key] = size;
}
static void fw_file(Board *b, const char *name, const void *data, U size) {
    B *dir = b->fw[0x19];
    U count = getbe(dir);
    B *file = dir + 4 + count * 64;
    be32(dir, count + 1);
    be32(file, size);
    file[5] = 0x20 + count;
    strcpy((char *)file + 8, name);
    b->length[0x19] = 4 + (count + 1) * 64;
    fw_item(b, 0x20 + count, data, size);
}
static void fw_init(Board *b) {
    fw_item(b, 0, "QEMU", 4);
    fw_item(b, 1, &(U){3}, 4);
    fw_item(b, 3, &(Q){RAM}, 8);
    fw_item(b, 5, &(U){1}, 2);
    fw_item(b, 0xf, &(U){1}, 2);
    fw_item(b, 0xe, &(U){0}, 2);
    // QEMU reports one below-4G RAM extent. Firmware carves out the legacy holes.
    B e820[20] = {0};
    save(e820 + 8, RAM, 4);
    save(e820 + 16, 1, 4);
    fw_file(b, "etc/e820", e820, sizeof e820);
    fw_file(b, "etc/boot-fail-wait", &(U){0}, 4);
    fw_file(b, "etc/show-boot-menu", &(U){0}, 2);
    const char order[] = "/pci@i0cf8/ide@1,1/drive@0/disk@0\nHALT\n";
    fw_file(b, "bootorder", order, sizeof order);
}
static void select_fw(Board *b, U key) {
    b->selector = key;
    b->pos = 0;
}
static B fw_byte(Board *b) {
    U key = b->selector, pos = b->pos++;
    return key < 40 && pos < b->length[key] ? b->fw[key][pos] : 0;
}
static void dma(Board *b, U ptr) {
    if (b->dma_hi || ptr > RAM - 16)
        return;
    B *cmd = b->ram + ptr;
    U control = getbe(cmd), length = getbe(cmd + 4), dst = getbe(cmd + 12);
    if (control & 8)
        select_fw(b, control >> 16);
    if (control & 4)
        b->pos += length;
    if (control & 2) {
        if (getbe(cmd + 8) || dst > RAM || length > RAM - dst) {
            be32(cmd, 1);
            return;
        }
        for (U i = 0; i < length; i++)
            b->ram[dst + i] = fw_byte(b);
    }
    be32(cmd, control & 16 ? 1 : 0);
}

static void disk_init(Board *b) {
    b->disk = calloc(SECTORS, 512);
    assert(b->disk);
    // CLI, DS=0, SI points past the code, LODSB until NUL. OUT E9 and COM1, then stop.
    const B mbr[] = {0xfa, 0x31, 0xc0, 0x8e, 0xd8, 0xbe, 0x00, 0x7c, 0xfc, 0xac,
                     0x84, 0xc0, 0x74, 0x08, 0xe6, 0xe9, 0xba, 0xf8, 0x03, 0xee,
                     0xeb, 0xf3, 0xba, 0x01, 0x05, 0xb0, 0x55, 0xee, 0xf4};
    memcpy(b->disk, mbr, sizeof mbr);
    b->disk[6] = sizeof mbr;
    memcpy(b->disk + sizeof mbr, MARKER, sizeof MARKER);
    b->disk[510] = 0x55;
    b->disk[511] = 0xaa;
    B *id = b->id;
    save(id, 0x40, 2);
    save(id + 2, 16, 2);
    save(id + 6, 16, 2);
    save(id + 12, 63, 2);
    const char model[] = "ChimeraVM PIO Disk";
    memset(id + 54, ' ', 40);
    for (U i = 0; i < sizeof model - 1; i++)
        id[54 + (i ^ 1)] = model[i];
    save(id + 94, 0x8010, 2);
    save(id + 98, 0x200, 2);
    save(id + 120, SECTORS, 4);
    save(id + 160, 0x7e, 2);
    save(id + 166, 0x4400, 2);
    save(id + 200, SECTORS, 4);
    b->ide[7] = 0x50;
    b->ide[2] = b->ide[3] = 1;
}
static void ata(Board *b, B cmd) {
    B *r = b->ide;
    b->left = 0;
    r[7] = 0x50;
    switch (cmd) {
    case 0xec:
        b->identified = true;
        b->pio = b->id;
        b->left = 512;
        break;
    case 0x20:
    case 0x24: {
        U lba = load(r + 3, 3), count = r[2] ? r[2] : 256;
        if (!(r[6] & 64))
            lba = ((load(r + 4, 2) * 16 + (r[6] & 15)) * 63 + r[3]) - 1;
        else if (cmd == 0x20)
            lba |= (r[6] & 15) << 24;
        if (lba >= SECTORS || count > SECTORS - lba) {
            r[7] = 0x51;
            break;
        }
        if (!lba)
            b->read_mbr = true;
        b->pio = b->disk + 512 * lba;
        b->left = 512 * count;
        break;
    }
    case 0xc6:
    case 0x91:
    case 0xe7: break;
    case 0x90: r[1] = 1; break;
    case 0xe5: r[2] = 255; break;
    default: r[1] = 4; r[7] = 0x51;
    }
    if (b->left)
        r[7] |= 8;
}
static U config(Board *b, U p, int n, bool write, U x) {
    U dev = (b->addr >> 8) & 0xffff, off = (b->addr & 252) + (p & 3);
    if (!(b->addr >> 31) || (dev != 0 && dev != 8 && dev != 9 && dev != 11) || off + n > 256)
        return ~0u;
    B *r = b->config[dev] + off;
    if (write && off >= 4 && (off < 8 || off >= 0x10)) {
        if ((off >= 0x10 && off < 0x28) || off == 0x30) {
            if (dev == 9 && off == 0x20)
                save(r, (x & 0xfffffff0) | 1, 4);
        } else
            save(r, x, n);
    }
    return load(r, n);
}
static U io_read(void *opaque, uint16_t p, int n) {
    Board *b = opaque;
    if (p >= 0xcfc && p <= 0xcff)
        return config(b, p, n, false, 0);
    if (p >= 0x3f8 && p <= 0x3ff) {
        if (p == 0x3fd)
            return 0x60;
        if (p == 0x3fa)
            return b->uart[1] & 2 ? 2 : 1; // TX holding register empty interrupt
        if (p == 0x3fe) {
            B m = b->uart[4];
            return m & 16 ? ((m & 2) << 3) | ((m & 1) << 5) | ((m & 12) << 4) : 0xb0;
        }
        if (p == 0x3f9 && !(b->uart[3] & 128))
            return b->uart[1] & 15;
        return b->uart[p & 7];
    }
    if (p >= 0x1f0 && p <= 0x1f7) {
        if (b->ide[6] & 16)
            return p == 0x1f6 ? b->ide[6] : 0;
        if (p == 0x1f0 && b->left >= (U)n) {
            U v = load(b->pio, n);
            b->pio += n;
            b->left -= n;
            if (!b->left)
                b->ide[7] = 0x50;
            return v;
        }
        return b->ide[p & 7];
    }
    U pm = load(b->config[11] + 0x40, 4) & 0xffc0;
    if (pm && p == pm + 8)
        return (b->timer += 357) & 0xffffff;
    switch (p) {
    case 0xb3: return 0; // APM status, no outstanding SMI
    case 0x402: return 0xe9;
    case 0xcf8: return b->addr;
    case 0x70: return b->index;
    case 0x71: return b->rtc[b->index & 127];
    case 0x511: {
        U x = 0;
        for (int i = 0; i < n; i++)
            x |= (U)fw_byte(b) << (8 * i);
        return x;
    }
    case 0x514: return 0x554d4551;
    case 0x518: return 0x20474643;
    case 0x40:
    case 0x41:
    case 0x42:
        if (!b->latch)
            b->pit -= 119;
        b->latch ^= 1;
        return b->latch ? b->pit & 255 : (b->pit >> 8) & 255;
    case 0x61: return (b->p61 & 15) | ((++b->ticks & 1) ? 0x30 : 0);
    case 0x20:
    case 0xa0: return 0;
    case 0x21:
    case 0xa1: return b->pic[p >> 7];
    case 0x64: return b->kstatus;
    case 0x60: {
        B data = b->kdata;
        if (b->kbat) {
            b->kdata = 0xaa;
            b->kbat = 0;
        } else
            b->kstatus = 0;
        return data;
    }
    case 0x92: return b->p92;
    case 0x3f6: return b->ide[6] & 16 ? 0 : b->ide[7];
    case 0x170 ... 0x177:
    case 0x376: return 0;
    default: return ~0u;
    }
}
static void io_write(void *opaque, uint16_t p, int n, U x) {
    Board *b = opaque;
    if (p >= 0xcfc && p <= 0xcff) {
        config(b, p, n, true, x);
        return;
    }
    if (p >= 0x3f8 && p <= 0x3ff) {
        if (p == 0x3f8 && !(b->uart[3] & 128) && b->tx + 1 < sizeof b->serial)
            b->serial[b->tx++] = x;
        b->uart[p & 7] = x;
        return;
    }
    if (p >= 0x1f0 && p <= 0x1f7) {
        if (p == 0x1f7)
            ata(b, x);
        else if (p == 0x1f6 || !(b->ide[6] & 16))
            b->ide[p & 7] = x;
        return;
    }
    switch (p) {
    case 0x3f6:
        if (x & 4) {
            memset(b->ide, 0, 8);
            b->ide[1] = b->ide[2] = b->ide[3] = 1;
            b->ide[7] = 0x50;
        }
        break;
    case 0xe9:
        if (b->bytes + 1 < sizeof b->e9)
            b->e9[b->bytes++] = x;
        break;
    case 0x501:
        if (x == 0x55)
            b->stop = true;
        break;
    case 0xcf8: b->addr = x; break;
    case 0x70: b->index = x; break;
    case 0x71: b->rtc[b->index & 127] = x; break;
    case 0x510: select_fw(b, x); break;
    case 0x514: b->dma_hi = __builtin_bswap32(x); break;
    case 0x518: dma(b, __builtin_bswap32(x)); break;
    case 0x43: b->latch = 0; break;
    case 0x61: b->p61 = x; break;
    case 0x20:
    case 0xa0:
        if (x & 16)
            b->icw[p >> 7] = 3;
        break;
    case 0x21:
    case 0xa1: {
        int i = p >> 7;
        if (b->icw[i]) {
            if (b->icw[i] == 3)
                b->pic_base[i] = x;
            b->icw[i]--;
        } else
            b->pic[i] = x;
        break;
    }
    case 0x64:
        b->kbc = x;
        if (x == 0xaa || x == 0xab || x == 0xa9 || x == 0x20) {
            b->kstatus = 1;
            b->kdata = x == 0xaa ? 0x55 : x == 0x20 ? 0x47 : 0;
        }
        break;
    case 0x60:
        if (b->kbc != 0x60) {
            b->kdata = 0xfa;
            b->kbat = x == 0xff;
            b->kstatus = b->kbc == 0xd4 ? 0x21 : 1;
        }
        b->kbc = 0;
        break;
    case 0x92: b->p92 = x; break;
    }
}

static void cpuid(void *opaque, U leaf, U sub, U r[4]) {
    (void)opaque;
    (void)sub;
    switch (leaf) {
    case 0:
        r[0] = 7;
        r[1] = 0x756e6547;
        r[2] = 0x6c65746e;
        r[3] = 0x49656e69;
        break;
    case 1:
        r[0] = 0x306a9;
        r[1] = 0x10800;
        r[2] = 1;
        r[3] = 0x078bfbff;
        break;
    case 0x80000000: r[0] = 0x80000008; break;
    case 0x80000001: r[3] = 0x20100800; break;
    case 0x80000008: r[0] = 0x3024; break;
    }
}
static Q msr(void *opaque, U id) {
    Board *b = opaque;
    if (id >= 0x200 && id <= 0x2ff)
        return b->mtrr[id - 0x200];
    return id == 0xfe ? 0x508 : 0;
}
static void set_msr(void *opaque, U id, Q v) {
    Board *b = opaque;
    if (id >= 0x200 && id <= 0x2ff)
        b->mtrr[id - 0x200] = v;
}
static int poll_irq(void *opaque, bool hlt) {
    Board *b = opaque;
    if (!b->ovmf && !(b->pic[0] & 1) && (hlt || ++b->irq_ticks >= 100000)) {
        b->irq_ticks = 0;
        return b->pic_base[0];
    }
    return -1;
}
static void debug(void *opaque, char ch) {
    Board *b = opaque;
    if (b->used + 1 >= sizeof b->debug) {
        b->stop = true;
        return;
    }
    b->debug[b->used++] = ch;
    putchar(ch);
    if (ch == '\n' && strstr(b->debug, "ASSERT "))
        b->stop = true;
    if (b->ovmf && ch == '\n') {
        const char *ipl = strstr(b->debug, "DxeIpl.efi");
        if (ipl && strstr(ipl, "Install PPI:"))
            b->stop = true;
    }
}
static bool stop(void *opaque) {
    return ((Board *)opaque)->stop;
}
static const BmFwExecOps ops = {.mem_read = mem_read,
                                .mem_write = mem_write,
                                .fetch_rom = fetch,
                                .is_low_ram_read = read_ram,
                                .is_low_ram_write = write_ram,
                                .io_read = io_read,
                                .io_write = io_write,
                                .cpuid = cpuid,
                                .rdmsr = msr,
                                .wrmsr = set_msr,
                                .poll_irq = poll_irq,
                                .on_debugcon = debug,
                                .should_stop = stop};
static void report(int rc, const BmBiosCpu *cpu, const BmFwExecStats *s) {
    printf("\nstatus=%d steps=%" PRIu64 " cache hits=%" PRIu64 " misses=%" PRIu64
           " (%.2f%%) CS:EIP=%04x:%08x\n",
           rc, s->steps, s->cache_hits, s->cache_misses, 100. * s->cache_hits / (s->steps ? s->steps : 1),
           cpu->s[1].sel, cpu->ip);
    printf("EAX=%08x EBX=%08x ECX=%08x EDX=%08x ESP=%08x EBP=%08x ESI=%08x EDI=%08x\n", cpu->r[0],
           cpu->r[3], cpu->r[1], cpu->r[2], cpu->r[4], cpu->r[5], cpu->r[6], cpu->r[7]);
}
static bool mapped(Board *b, U cr3, Q ip) {
    Q table = cr3 & ~4095u;
    if (!table)
        return false;
    for (int shift = 39; shift >= 12; shift -= 9) {
        if (table > RAM - 4096)
            return false;
        Q entry;
        memcpy(&entry, b->ram + table + ((ip >> shift) & 511) * 8, 8);
        if (!(entry & 1))
            return false;
        table = entry & 0xffffffffff000ULL;
        if (shift == 12 || (shift < 39 && (entry & 128)))
            return (table >> shift) == (ip >> shift);
    }
    return false;
}
static int test(bool ovmf) {
    const char *path = ovmf ? "firmware/ovmf_code.fd" : "firmware/seabios.bin";
    printf("Booting %s\n", path);
    Board *b = calloc(1, sizeof *b);
    assert(b);
    b->ovmf = ovmf;
    size_t len = ovmf ? 3653632 : 262144;
    b->base = FOUR_G - len;
    b->rom = malloc(len);
    b->ram = calloc(1, RAM);
    b->vars = malloc(VARS);
    assert(b->ram && b->rom && b->vars);
    memset(b->vars, 255, VARS);
    FILE *f = fopen(path, "rb");
    assert(f && fread(b->rom, 1, len, f) == len && fgetc(f) == EOF);
    fclose(f);
    devices(b);
    fw_init(b);
    disk_init(b);
    BmBiosCpu cpu;
    BmFwExecStats s;
    int rc = bm_fw_exec_run_stats(b->ram, RAM, &ops, b, &cpu, 50000000, &s);
    report(rc, &cpu, &s);
    bool ok = b->reset_fetch;
    if (!ovmf) {
        printf("PAM=%d IDENTIFY=%d LBA0=%d E9=%s\n", b->shadow, b->identified, b->read_mbr, b->e9);
        ok = ok && rc == BM_FW_STOPPED && b->stop && b->shadow && b->identified && b->read_mbr &&
             strstr(b->debug, "SeaBIOS (version") && strstr(b->e9, MARKER) && strstr(b->serial, MARKER) &&
             !memcmp(b->ram + 0x7c00, b->disk, 512) && cpu.s[1].base + cpu.ip >= 0x7c00 &&
             cpu.s[1].base + cpu.ip < 0x7e00;
    } else {
        Q ip = s.handoff_rip;
        printf("handoff RIP=%#" PRIx64 " (%s) CR0=%#x CR3=%#x EFER=%#" PRIx64 " CS.attr=%#x\n", ip,
               ip < RAM           ? "RAM"
               : ip >= 0xffc00000 ? "Flash"
                                  : "MMIO",
               cpu.cr[0], cpu.cr[3], cpu.efer, cpu.s[1].attr);
        ok = ok && rc == BM_FW_HANDOFF_LONG64 && ip && ip == cpu.ip && (ip < RAM || ip >= b->base) &&
             (cpu.cr[0] & 0x80000001u) == 0x80000001u && (cpu.cr[4] & 32) && (cpu.efer & 1024) &&
             (cpu.s[1].attr & 0x2000) && mapped(b, cpu.cr[3], ip);
        if (ok) {
            puts("Continuing X64 from the returned handoff for SEC/PEI proof");
            rc = bm_fw_test_continue(b->ram, RAM, &ops, b, &cpu, 5000000000ULL, &s);
            report(rc, &cpu, &s);
            const char *ipl = strstr(b->debug, "DxeIpl.efi");
            ok = rc == BM_FW_STOPPED && !strstr(b->debug, "ASSERT ") &&
                 strstr(b->debug, "SecCoreStartupWithStack(") && strstr(b->debug, "PeiCore.efi") &&
                 strstr(b->debug, "PlatformPei.efi") && ipl && strstr(ipl, "Install PPI:");
        }
    }
    printf("%s %s\n", ok ? "PASS" : "FAIL", path);
    free(b->disk);
    free(b->rom);
    free(b->vars);
    free(b->ram);
    free(b);
    return !ok;
}
static int wake(void *opaque, bool halted) {
    Board *b = opaque;
    if (!halted)
        return -1;
    // A nested run during HLT must leave the suspended CPU and cache intact.
    BmBiosCpu nested;
    assert(bm_fw_exec_run(b->ram, 1 << 20, &ops, b, &nested, 2) == BM_FW_MAX_STEPS);
    assert(nested.ip == 0x1000 && nested.s[1].base == 0);
    return 0x20;
}
static void probe(const char *path) {
    Board *b = calloc(1, sizeof *b);
    assert(b);
    B *ram = b->ram = calloc(1, 1 << 20);
    b->rom = calloc(1, 0x40000);
    assert(ram && b->rom);
    b->base = 0xfffc0000;
    BmFwExecOps bus = ops;
    bus.poll_irq = wake;
    BmBiosCpu cpu;
    BmFwExecStats s;
    assert(bm_fw_exec_run(ram, 1 << 20, &bus, b, &cpu, 0) == BM_FW_MAX_STEPS);
    assert(cpu.ip == 0xfff0 && cpu.s[1].base == 0xffff0000 && cpu.s[1].sel == 0xf000 &&
           cpu.cr[0] == 0x60000010 && cpu.f == 2 && cpu.r[2] == 0x600 && cpu.apic == 0xfee00900 &&
           cpu.dr[6] == 0xffff0ff0 && cpu.dr[7] == 0x400 && cpu.fcw == 0x37f && cpu.xcr0 == 1);
    // A near jump at reset stays at the top of flash, then a far jump reloads CS.
    memcpy(b->rom + 0x3fff0, (B[]){0xeb, 0xee}, 2);
    memcpy(b->rom + 0x3ffe0, (B[]){0xea, 0, 0x10, 0, 0}, 5);
    memcpy(b->rom + 0x30000, (B[]){0xb8, 0x11, 0x11, 0xcb}, 4);
    memcpy(ram + 0xf0000, (B[]){0xb8, 0x22, 0x22, 0xcb}, 4);
    FILE *f = fopen(path, "rb");
    assert(f && fread(ram + 0x1000, 1, 4096, f) > 0 && feof(f));
    fclose(f);
    save(ram + 0x8000, 0x83, 4);
    save(ram + 0x8004, 0x9003, 4);
    save(ram + 0xa020, 0xb001, 4);
    save(ram + 0xb000, 0x83, 4);
    save(ram + 0xb008, 0xc003, 4);
    save(ram + 0xd000, 0xe003, 4);
    save(ram + 0xe000, 0x83, 4);
    save(ram + 0xe008, 0xf003, 4);
    save(ram + 0xf000, 0xc003, 4);
    save(ram + 0xf008, 0x83, 4);
    save(ram + 0x9004, 0x10003, 4);
    save(ram + 0x9008, 0x12003, 4);
    save(ram + 0xc008, 0x10003, 4);
    save(ram + 0xc010, 0x12003, 4);
    int rc = bm_fw_exec_run_stats(ram, 1 << 20, &bus, b, &cpu, 512, &s);
    if (rc != BM_FW_STOPPED || cpu.r[0] != 0x600dcafe) {
        report(rc, &cpu, &s);
        fprintf(stderr, "probe failed in CS=%x, CR0=%x CR3=%x\n", cpu.s[1].sel, cpu.cr[0], cpu.cr[3]);
        exit(1);
    }
    assert(s.cache_hits && load(ram + 0x10ffe, 2) == 0x5678 && load(ram + 0x12000, 2) == 0x1234);
    // Test the read fallback without a direct ROM pointer and the 8042 reset command.
    bus.fetch_rom = NULL;
    memcpy(b->rom + 0x3fff0, (B[]){0xb0, 0xfe, 0xe6, 0x64}, 4);
    assert(bm_fw_exec_run(ram, 1 << 20, &bus, b, &cpu, 2) == BM_FW_RESET && b->kbc == 0xfe);
    free(b->rom);
    free(ram);
    free(b);
    puts("PASS reset, reentrancy, IRQ/IRET, SMC, PAM, bit operations, x87/SSE, legacy/PAE/IA-32e paging");
}
int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IONBF, 0);
    if (argc < 2 || argc > 3 || (argc == 3 && strcmp(argv[2], "sea") && strcmp(argv[2], "ovmf"))) {
        fprintf(stderr, "usage: fw_exec_real_test.sh [sea|ovmf]\n");
        return 2;
    }
    probe(argv[1]);
    int failed = 0;
    if (argc == 2 || !strcmp(argv[2], "sea"))
        failed |= test(false);
    if (argc == 2 || !strcmp(argv[2], "ovmf"))
        failed |= test(true);
    return failed;
}
EOF
compile() {
    clang -O2 -Wall -Wextra -Werror -Wformat -Wsign-compare -Wunused-function -Wunused-parameter \
        -DZYDIS_STATIC_BUILD -DZYCORE_STATIC_BUILD -I/ws/vmm -I/ws/kmod \
        -I/ws/vendor_hh/CEngine/include -I/ws/vendor_hh/CEngine/third_party/zydis "$@"
}
compile -c vmm/bm_fw_exec.c -o "$tmp/engine.o"
# Link the unmodified production entry points and a separate test-only
# continuation. The latter is invoked only after checking the returned CPU.
compile -DBM_FW_EXEC_TEST_X64 \
    -c vmm/bm_fw_exec.c -o "$tmp/continue.o"
compile "$tmp/real.c" "$tmp/engine.o" "$tmp/continue.o" /out/vmm_obj/z_Zydis.o -lm -o "$tmp/real"
timeout 240 "$tmp/real" "$tmp/probe.bin" "$@"
