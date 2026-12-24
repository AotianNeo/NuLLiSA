#include "../kmod/bm_ram_map.h"
// Single BSP interpreter, stopped before the first instruction in 64-bit CS.
#include "bm_bios_csm.h"
#include "../vendor_hh/CEngine/include/xstate.h"
#include "bm_host_ahci.h"
#include "bm_pc.h"
#include "shell_font.h"
#include "Zydis.h"
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <setjmp.h>
#include <pthread.h>
typedef uint32_t U;
typedef uint64_t Q;
typedef uint8_t B;
static U get(const void *p, int n) {
    U v = 0;
    memcpy(&v, p, n);
    return v;
}
static struct {
    U lba, addr, count, media;
} cd;
// Read only the removable-media fallback path from the embedded EFI FAT volume.
// Every offset is relative to the catalog image, with a bounded walk for cycles.
typedef struct {
    Q first, bytes, fat, fat_bytes, root, base;
    U cluster, entries, bits;
} Fat;
static bool fetch(const Fat *f, Q off, U len, B *dst) {
    if (off > f->bytes || len > f->bytes - off)
        return false;
    while (len) {
        B block[2048];
        U n = 2048 - off % 2048;
        if (n > len)
            n = len;
        if (!bm_host_ahci_read(2, f->first + off / 2048, 1, block))
            return false;
        memcpy(dst, block + off % 2048, n);
        dst += n;
        off += n;
        len -= n;
    }
    return true;
}
static U fat_next(const Fat *f, U cl) {
    B buf[4];
    Q off = (Q)cl * f->bits / 8;
    U n = f->bits == 32 ? 4 : 2;
    if (off + n > f->fat_bytes || !fetch(f, f->fat + off, n, buf))
        return 0;
    U value = get(buf, n);
    if (f->bits == 12)
        value = (value >> (cl % 2 * 4)) & 4095;
    return value & 0xfffffff;
}
static U fallback(Q lba, B *dst, U cap, const char *leaf) {
    B buf[512];
    Q blocks = bm_host_ahci_port_sectors(2);
    if (!lba || lba >= blocks)
        return 0;
    Fat f = {.first = lba, .bytes = (blocks - lba) * 2048};
    if (!fetch(&f, 0, 512, buf))
        return 0;
    U bps = get(buf + 11, 2), spc = buf[13], reserved = get(buf + 14, 2), fats = buf[16],
      roots = get(buf + 17, 2), total = get(buf + 19, 2), len = get(buf + 22, 2);
    if (!total)
        total = get(buf + 32, 4);
    if (!len)
        len = get(buf + 36, 4);
    if (!reserved || !len || !fats || !spc || bps < 512 || bps > 4096 || (bps & (bps - 1)) ||
        (spc & (spc - 1)) || (Q)total * bps > f.bytes)
        return 0;
    f.bytes = (Q)total * bps;
    f.fat = (Q)reserved * bps;
    f.fat_bytes = (Q)len * bps;
    f.root = f.fat + fats * f.fat_bytes;
    f.base = f.root + ((roots * 32 + bps - 1) / bps) * bps;
    if (f.base >= f.bytes)
        return 0;
    f.cluster = spc * bps;
    Q count = (f.bytes - f.base) / f.cluster;
    if (count > 0xffffff5)
        return 0;
    f.entries = count + 2;
    f.bits = count < 4085 ? 12 : count < 65525 ? 16 : 32;
    U cl = roots ? 0 : get(buf + 44, 4), sz = 0;
    const char *names[] = {"EFI        ", "BOOT       ", leaf};
    for (int i = 0; i < 3; i++) {
        bool found = false;
        for (U walks = 0; walks < 128 && !found; walks++) {
            if ((cl && cl < 2) || cl >= f.entries || (!cl && (i || !roots)))
                return 0;
            Q p = cl ? f.base + (Q)(cl - 2) * f.cluster : f.root;
            U n = cl ? f.cluster : roots * 32;
            for (U j = 0; j < n && !found; j += 512) {
                if (!fetch(&f, p + j, 512, buf))
                    return 0;
                for (U k = 0; k < 512; k += 32) {
                    B *e = buf + k;
                    if (!*e)
                        return 0;
                    if ((e[11] & 8) || memcmp(e, names[i], 11) || !!(e[11] & 16) != (i < 2))
                        continue;
                    cl = get(e + 26, 2);
                    if (f.bits == 32)
                        cl |= get(e + 20, 2) << 16;
                    sz = get(e + 28, 4);
                    found = true;
                    break;
                }
            }
            if (!found) {
                if (!cl)
                    return 0;
                cl = fat_next(&f, cl);
                if (cl < 2)
                    return 0;
            }
        }
        if (!found)
            return 0;
    }
    if (sz < 256 || sz > cap)
        return 0;
    for (U done = 0; done < sz;) {
        U n = sz - done;
        if (n > f.cluster)
            n = f.cluster;
        if (cl < 2 || cl >= f.entries || !fetch(&f, f.base + (Q)(cl - 2) * f.cluster, n, dst + done))
            return 0;
        done += n;
        if (done < sz)
            cl = fat_next(&f, cl);
    }
    U pe = get(dst + 60, 4);
    return !memcmp(dst, "MZ", 2) && pe <= sz - 256 && !memcmp(dst + pe, "PE\0\0\x64\x86", 6) &&
                   get(dst + pe + 24, 2) == 523
               ? sz
               : 0;
}
static U catalog(int drive, B *dst, U cap, const char *leaf) {
    if (drive != 128 && drive != 224)
        return 0;
    B b[2048];
    if (drive == 128) {
        if (!bm_host_ahci_port_sectors(1) || !bm_host_ahci_read(1, 0, 1, b) || get(b + 510, 2) != 0xaa55)
            return false;
        for (int i = 0; i < 440; i++)
            if (b[i])
                return true;
        for (int i = 446; i < 510; i += 16)
            if (b[i] == 128 && b[i + 4] != 238)
                return true;
        return false;
    }
    if (bm_host_ahci_port_blocksize(2) != 2048 || bm_host_ahci_port_sectors(2) <= 17 ||
        !bm_host_ahci_read(2, 17, 1, b) || memcmp(b, "\0CD001\1EL TORITO SPECIFICATION", 30))
        return false;
    U l = get(b + 71, 4);
    if (!bm_host_ahci_read(2, l, 1, b) || b[0] != 1 || get(b + 30, 2) != 0xaa55)
        return false;
    unsigned short sum = 0;
    for (int i = 0; i < 32; i += 2)
        sum += get(b + i, 2);
    if (sum)
        return false;
    int platform = b[1], left = 1;
    for (int i = 32; i < 2048; i += 32) {
        B *p = b + i;
        if (!left) {
            if (*p != 0x90 && *p != 0x91)
                break;
            platform = p[1];
            left = get(p + 2, 2);
            continue;
        }
        left--;
        if (*p != 136)
            continue;
        if (dst) {
            if (platform == 239 && !p[1]) {
                U sz = fallback(get(p + 8, 4), dst, cap, leaf);
                if (sz)
                    return sz;
            }
            continue;
        }
        if (platform || p[1] > 3)
            continue;
        cd.media = p[1];
        cd.addr = get(p + 2, 2) * 16;
        if (!cd.addr)
            cd.addr = 0x7c00;
        cd.count = cd.media ? 1 : get(p + 6, 2);
        cd.lba = get(p + 8, 4);
        return cd.count && cd.addr >= 0x500 && cd.addr + cd.count * 512 <= 0x9fc00 &&
               (Q)cd.lba + (cd.count + 3) / 4 <= bm_host_ahci_port_sectors(2);
    }
    return false;
}
bool bm_bios_probe(int drive) { return catalog(drive, NULL, 0, NULL); }
U bm_bios_cd_efi(B *dst, U cap) { return catalog(224, dst, cap, "BOOTX64 EFI"); }
U bm_bios_cd_grub(B *dst, U cap) { return catalog(224, dst, cap, "GRUBX64 EFI"); }
static B *ram;
static U *fb, w, h;
static Q size;
static _Thread_local unsigned sipi_id;
static _Thread_local bool (*sipi_abort)(unsigned);
static _Thread_local bool sipi_halted;
static BmBiosCpu c;
static jmp_buf stop;
static int drive, key, mods, mode, page, err;
static bool timer_pending, keyboard_pending;
static U ticks;
static uint16_t keys[32];
static U head, tail;
static B crt_index, palette[256][3], dac_index, dac_part;
static void palette_reset(void);
static bool a20, kbc;
static Q epoch, frame;
static U start;
#define A c.r[0]
#define C c.r[1]
#define D c.r[2]
#define R c.r[3]
#define S c.r[4]
#define P c.r[5]
#define I c.r[6]
#define J c.r[7]
#define F c.f
#define lo(x) ((x) & 255)
#define hi(x) (((x) >> 8) & 255)
#define word(x) ((x) & 65535)
#define put(x, v, n) ((x) = ((x) & ~mask(n)) | ((U)(v) & mask(n)))
#define ax(v) put(A, v, 2)
#define ah(v) (A = (A & ~0xff00u) | (lo((U)(v)) << 8))
static U mask(int n) { return n >= 4 ? ~0u : (1u << (8 * n)) - 1; }
static void fail(void) { longjmp(stop, 1); }
extern const uint8_t *bm_pflash_code_ptr(uint64_t gpa, size_t *len_out) __attribute__((weak));
static void *phys(Q p, U n) {
    if (!a20)
        p &= ~(1ULL << 20);
    if (bm_span(p,n,size))
        return ram + p;
    if (p >= 0xfd000000 && p - 0xfd000000 <= 4ULL * w * h && n <= 4ULL * w * h - (p - 0xfd000000))
        return (B *)fb + (p - 0xfd000000);
    fail();
    return NULL;
}
static const void *phys_r(Q p, U n) {
    if (!a20)
        p &= ~(1ULL << 20);
    if (bm_span(p, n, size))
        return ram + p;
    if (p >= 0xfd000000 && p - 0xfd000000 <= 4ULL * w * h && n <= 4ULL * w * h - (p - 0xfd000000))
        return (B *)fb + (p - 0xfd000000);
    if (bm_pflash_code_ptr) {
        size_t span = 0;
        const uint8_t *rp = bm_pflash_code_ptr(p, &span);
        if (rp && span >= n)
            return rp;
    }
    fail();
    return NULL;
}
static Q table(Q p, int n) {
    Q x = 0;
    memcpy(&x, phys_r(p, n), n);
    if (!(x & 1))
        fail();
    return x;
}
// Legacy, PAE and IA-32e compatibility walks, including large pages.
static Q translate(U p) {
    if (!(c.cr[0] >> 31))
        return p;
    bool pae = c.cr[4] & 32;
    Q t = c.cr[3];
    if (pae) {
        if (c.efer & 1024)
            t = table((t & ~4095ULL), 8);
        t = table((t & ((c.efer & 1024) ? 0xffffffffff000ULL : 0xffffffe0ULL)) + 8 * (p >> 30), 8);
    }
    int sh = pae ? 21 : 22, n = pae ? 8 : 4;
    t = table((t & 0xffffffffff000ULL) + n * ((p >> sh) & (pae ? 511 : 1023)), n);
    if (t & 128)
        return (t & 0xffffffffff000ULL & (~0ULL << sh)) | (p & ((1u << sh) - 1));
    return (table((t & 0xffffffffff000ULL) + n * ((p >> 12) & (pae ? 511 : 1023)), n) & 0xffffffffff000ULL) |
           (p & 4095);
}
static Q rd(U p, int n) {
    if ((U)n > 8)
        fail();
    Q v = 0;
    if ((p & 4095) + n > 4096) {
        for (int i = 0; i < n; i++)
            v |= rd(p + i, 1) << (8 * i);
    } else
        memcpy(&v, phys_r(translate(p), n), n);
    return v;
}
static void wr(U p, Q x, int n) {
    if ((U)n > 8)
        fail();
    if ((p & 4095) + n > 4096) {
        for (int i = 0; i < n; i++)
            wr(p + i, x >> (8 * i), 1);
    } else
        memcpy(phys(translate(p), n), &x, n);
}
// Reloading a real-mode selector changes only its base and visible selector.
static void seg(int i, uint16_t sel) {
    BiosSegment *s = c.s + i;
    s->sel = sel;
    if (!(c.cr[0] & 1)) {
        s->base = sel * 16;
        return;
    }
    if (!(sel & ~3)) {
        *s = (BiosSegment){.sel = sel};
        return;
    }
    U off = sel & ~7;
    if (off + 7 > ((sel & 4) ? c.s[6].limit : c.gl))
        fail();
    Q d = rd(((sel & 4) ? c.s[6].base : c.gdt) + off, 8);
    s->base = ((d >> 16) & 0xffffff) | ((d >> 32) & 0xff000000);
    s->attr = d >> 40;
    s->limit = word(d) | ((d >> 32) & 0xf0000);
    if (s->attr & 32768)
        s->limit = (s->limit << 12) | 4095;
    if (!(s->attr & 128))
        fail();
}
static Q now(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000ULL + t.tv_nsec;
}
static U colour(U x) {
    U v = x & 8 ? 85 : 0;
    return (v * 0x10101) + ((x & 1) ? 170 : 0) + ((x & 2) ? 43520 : 0) + ((x & 4) ? 11141120 : 0);
}
static void palette_reset(void) {
    for (int i = 0; i < 256; i++) {
        U rgb = colour(i);
        for (int j = 0; j < 3; j++)
            palette[i][j] = (rgb >> (16 - 8 * j)) & 255;
    }
}
static U rgb(B x) { return (palette[x][0] << 16) | (palette[x][1] << 8) | palette[x][2]; }
static U screen(void) { return 0xb8000 + page * 4096; }
static U cursor(void) {
    U q = get(ram + 0x450 + 2 * page, 2);
    return (hi(q) % 25) * 80 + lo(q) % 80;
}
static void locate(U q) { wr(0x450 + page * 2, (q / 80 << 8) | (q % 80), 2); }
// The monitor traps the graphics aperture only for a legacy boot. Text
// pages stay in shared RAM, so normal character writes need no exits.
static struct {
    B plane[4][65536], latch[4], gc[256], seq[256], crt[256], attr[32];
    B gi, si, ai, read_dac, read_part, misc, mask;
    bool attr_data, dirty;
} vga;
static void vga_reset(void) {
    memset(&vga, 0, sizeof vga);
    vga.seq[2] = 15;
    vga.mask = vga.gc[8] = 255;
    vga.gc[6] = 0x0e;
    for (int i = 0; i < 16; i++)
        vga.attr[i] = i;
    vga.dirty = true;
}
bool bm_bios_vga_io(uint16_t port, int size, bool write, U *value) {
    if (port < 0x3c0 || port > 0x3df || size < 1 || size > 4)
        return false;
    U result = 0;
    for (int i = 0; i < size; i++, port++) {
        B x = *value >> (8 * i), r = 0;
        if (write)
            vga.dirty = true;
        switch (port) {
        case 0x3c0:
            if (write) {
                if (!vga.attr_data)
                    vga.ai = x & 31;
                else
                    vga.attr[vga.ai] = x;
                vga.attr_data = !vga.attr_data;
            }
            r = vga.ai;
            break;
        case 0x3c1:
            r = vga.attr[vga.ai];
            break;
        case 0x3c2:
            if (write)
                vga.misc = x;
            break;
        case 0x3cc:
            r = vga.misc;
            break;
        case 0x3c4:
            if (write)
                vga.si = x;
            r = vga.si;
            break;
        case 0x3c5:
            if (write)
                vga.seq[vga.si] = x;
            r = vga.seq[vga.si];
            break;
        case 0x3c6:
            if (write)
                vga.mask = x;
            r = vga.mask;
            break;
        case 0x3c7:
            if (write) {
                vga.read_dac = x;
                vga.read_part = 0;
            }
            break;
        case 0x3c8:
            if (write) {
                dac_index = x;
                dac_part = 0;
            }
            r = dac_index;
            break;
        case 0x3c9:
            if (write) {
                palette[dac_index][dac_part++] = (x & 63) * 255 / 63;
                if (dac_part == 3) {
                    dac_index++;
                    dac_part = 0;
                }
            } else {
                r = palette[vga.read_dac][vga.read_part++] >> 2;
                if (vga.read_part == 3) {
                    vga.read_dac++;
                    vga.read_part = 0;
                }
            }
            break;
        case 0x3ce:
            if (write)
                vga.gi = x;
            r = vga.gi;
            break;
        case 0x3cf:
            if (write) {
                vga.gc[vga.gi] = x;
                if (vga.gi == 6)
                    mode = (x & 1) ? 18 : 3;
            }
            r = vga.gc[vga.gi];
            break;
        case 0x3d4:
            if (write)
                crt_index = x;
            r = crt_index;
            break;
        case 0x3d5:
            if (write) {
                vga.crt[crt_index] = x;
                if (crt_index == 14 || crt_index == 15) {
                    U pos = ((vga.crt[14] << 8) | vga.crt[15]) % 2000;
                    ram[0x450 + page * 2] = pos % 80;
                    ram[0x451 + page * 2] = pos / 80;
                }
            }
            r = vga.crt[crt_index];
            break;
        case 0x3da:
            vga.attr_data = false;
            r = now() % 16666667 < 1400000 ? 9 : 0;
            break;
        }
        result |= (U)r << (8 * i);
    }
    if (!write)
        *value = result;
    return true;
}
Q bm_bios_vga_mem(U off, int size, bool write, Q value) {
    Q result = 0;
    B *gc = vga.gc;
    for (int j = 0; j < size && j < 8 && off < 65536; j++, off++) {
        if (!write) {
            B match = 255;
            for (int i = 0; i < 4; i++) {
                B b = vga.latch[i] = vga.plane[i][off];
                if (gc[7] & (1 << i))
                    match &= (gc[2] & (1 << i)) ? b : ~b;
            }
            result |= (Q)((gc[5] & 8) ? match : vga.latch[gc[4] & 3]) << (j * 8);
            continue;
        }
        B data = value >> (j * 8), rot = gc[3] & 7;
        data = (data >> rot) | (data << (8 - rot));
        for (int i = 0; i < 4; i++) {
            unsigned bit = 1u << i;
            if (!(vga.seq[2] & bit))
                continue;
            B src = data, old = vga.latch[i], bits = gc[8], set = (gc[0] & bit) ? 255 : 0;
            switch (gc[5] & 3) {
            case 0:
                if (gc[1] & bit)
                    src = set;
                break;
            case 1:
                vga.plane[i][off] = old;
                continue;
            case 2:
                src = (data & bit) ? 255 : 0;
                break;
            case 3:
                bits &= data;
                src = set;
                break;
            }
            switch ((gc[3] >> 3) & 3) {
            case 1:
                src &= old;
                break;
            case 2:
                src |= old;
                break;
            case 3:
                src ^= old;
                break;
            }
            vga.plane[i][off] = (src & bits) | (old & ~bits);
        }
        vga.dirty = true;
    }
    return result;
}
static void planar_frame(void) {
    if (!vga.dirty)
        return;
    vga.dirty = false;
    U base = (vga.crt[12] << 8) | vga.crt[13];
    U stride = vga.crt[19] ? 2 * vga.crt[19] : 80;
    for (U y = 0; y < 480; y++) {
        U *dst = fb + ((h - 480) / 2 + y) * w + (w - 640) / 2;
        for (U x = 0; x < 640; x++) {
            U offset = (base + y * stride + x / 8) & 65535;
            B index = 0;
            for (int i = 0; i < 4; i++)
                index |= ((vga.plane[i][offset] >> (7 - x % 8)) & 1) << i;
            dst[x] = rgb(vga.attr[index] & vga.mask);
        }
    }
}

void bm_text_scanout(const uint8_t *cells, uint32_t *dst, unsigned width, unsigned height) {
    if (width < 640 || height < 400) return;
    for (unsigned i = 0; i < 2000; ++i) {
        unsigned ch = cells[2*i], color = cells[2*i+1];
        for (unsigned y = 0; y < 16; ++y) {
            unsigned bits = mono[ch >= 32 && ch <= 126 ? ch-32 : 0][y];
            uint32_t *row = dst + ((height-400)/2 + i/80*16 + y)*width
                                + (width-640)/2 + i%80*8;
            for (unsigned x = 0; x < 8; ++x)
                row[x] = colour((bits & (128u >> x)) ? color & 15 : color >> 4);
        }
    }
}

void bm_bios_render(void) {
    if (mode == 18) planar_frame();
    if (mode == 3 && w >= 640 && h >= 400) {
        static char previous[2000];
        char text[2000];
        U pos = cursor();
        for (U q = 0; q < 2000; q++) {
            U ch = ram[screen() + 2 * q], at = ram[screen() + 2 * q + 1];
            text[q] = ch >= 32 && ch <= 126 ? ch : ' ';
            for (U y = 0; y < 16; y++) {
                B bits = mono[ch >= 32 && ch <= 126 ? ch - 32 : 0][y];
                if (q == pos && y >= 14 && !(ram[0x461] & 32))
                    bits = 255;
                U *d = fb + ((h - 400) / 2 + q / 80 * 16 + y) * w + (w - 640) / 2 + q % 80 * 8;
                for (int x = 0; x < 8; x++)
                    d[x] = rgb((bits & (128 >> x)) ? at & 15 : at >> 4);
            }
        }
        if (memcmp(previous, text, sizeof text)) {
            memcpy(previous, text, sizeof text);
            fprintf(stderr, "[VGA] B8000\n");
            for (int row = 0; row < 25; row++) {
                char *line = text + 80 * row;
                int len = 80;
                while (len && line[len-1] == ' ') len--;
                if (len) fprintf(stderr, "%02d %.*s\n", row, len, line);
            }
        }
    }
}
static void poll_io(bool force) {
    Q t = now();
    U next = ((t - epoch) / 54925493) % 1573040;
    if (next != ticks) {
        timer_pending = true;
        ticks = next;
    }
    memcpy(ram + 0x46c, &next, 4);
    int k = bm_bios_key(&mods);
    if (k < 0)
        longjmp(stop, 2);
    if (k && tail - head < 32) {
        keys[tail++ % 32] = k;
        keyboard_pending = true;
    }
    key = tail != head ? keys[head % 32] : 0;
    ram[0x417] = mods;
    if (!force && t - frame < 33000000)
        return;
    frame = t;
    // Avoid a full DRM copy while the loader is decompressing files.
    static B last[4000], last_palette[16][3];
    static U last_cursor, last_mode;
    U caret = cursor() | (ram[0x461] << 16);
    if (!force && mode == 3 && last_mode == (U)mode && caret == last_cursor &&
        !memcmp(last,ram+screen(),sizeof last) && !memcmp(last_palette,palette,sizeof last_palette))
        return;
    last_mode = mode;
    if (mode == 3) {
        memcpy(last,ram+screen(),sizeof last);
        memcpy(last_palette,palette,sizeof last_palette);
        last_cursor = caret;
    }
    bm_bios_render();
    if (mode == 19 && w >= 640 && h >= 400) {
        for (U y = 0; y < 400; y++)
            for (U x = 0; x < 640; x++)
                fb[(y + (h - 400) / 2) * w + (w - 640) / 2 + x] = rgb(ram[0xa0000 + (y / 2) * 320 + x / 2]);
    }
    bm_bios_display();
}
static void scroll(int top, int left, int bottom, int right, int lines, int attr) {
    if (bottom > 24)
        bottom = 24;
    if (right > 79)
        right = 79;
    if (!lines)
        lines = 25;
    for (int i = 0; i <= bottom - top; i++) {
        int y = lines > 0 ? top + i : bottom - i;
        for (int x = left; x <= right; x++) {
            U p = screen() + 2 * (80 * y + x);
            wr(p, y + lines < top || y + lines > bottom ? 32 + 256 * attr : rd(p + 160 * lines, 2), 2);
        }
    }
}
static void tty(B ch, int attr) {
    U q = cursor();
    fputc(ch, stderr);
    if (ch == 13)
        q -= q % 80;
    else if (ch == 10)
        q += 80;
    else if (ch == 8) {
        if (q)
            q--;
    } else if (ch != 7) {
        wr(screen() + 2 * q, ch + 256 * attr, attr ? 2 : 1);
        q++;
    }
    if (q >= 2000) {
        scroll(0, 0, 24, 79, 1, 7);
        q -= 80;
    }
    locate(q);
}
static void video(void) {
    U p = c.s[0].base + word(J), fn = hi(A);
    if (fn == 79) {
        U id = word(C) & 0x3fff;
        switch (lo(A)) {
        case 0:
            memset(phys(p, 256), 0, 256);
            wr(p, 0x41534556, 4);
            wr(p + 4, 0x200, 2);
            wr(p + 6, 0xf0001100, 4);
            wr(p + 14, 0xf0001110, 4);
            wr(p + 18, w * h / 16384, 2);
            break;
        case 1:
            if (id != 0x118 && id != 0x115 && id != 0x112)
                goto bad;
            memset(phys(p, 256), 0, 256);
            wr(p, 0x99, 2);
            wr(p + 16, w * 4, 2);
            wr(p + 18, id == 0x118 ? 1024 : id == 0x115 ? 800 : 640, 2);
            wr(p + 20, id == 0x118 ? 768 : id == 0x115 ? 600 : 480, 2);
            wr(p + 22, 0x20011008, 4);
            wr(p + 27, 6, 1);
            wr(p + 31, 0x1808000808081008ULL, 8);
            wr(p + 40, 0xfd000000, 4);
            break;
        case 2:
            id = word(R) & 0x3fff;
            if (id != 0x118 && id != 0x115 && id != 0x112)
                goto bad;
            mode = id;
            if (!(R & 32768))
                memset(fb, 0, w * h * 4);
            break;
        case 3:
            put(R, mode, 2);
            break;
        case 5:
            if (lo(R) || (!hi(R) && word(D)))
                goto bad;
            put(D, 0, 2);
            break;
        case 6:
            put(R, w * 4, 2);
            put(C, w, 2);
            put(D, h, 2);
            break;
        case 7:
            if (lo(R) == 1)
                C = D = 0;
            else if (word(C) || word(D))
                goto bad;
            break;
        default:
        bad:
            ax(0x14f);
            return;
        }
        ax(79);
        return;
    }
    switch (fn) {
    case 0:
        mode = A & 127;
        page = 0;
        ram[0x449] = mode;
        locate(0);
        if (!(A & 128))
            scroll(0, 0, 24, 79, 0, 7);
        break;
    case 1:
        wr(0x460, C, 2);
        break;
    case 2:
        wr(0x450 + 2 * (hi(R) & 7), D, 2);
        break;
    case 3:
        put(D, rd(0x450 + 2 * (hi(R) & 7), 2), 2);
        put(C, rd(0x460, 2), 2);
        break;
    case 5:
        ram[0x462] = page = A & 7;
        wr(0x44e, page * 4096, 2);
        break;
    case 6:
    case 7:
        scroll(hi(C), lo(C), hi(D), lo(D), fn == 6 ? (int)lo(A) : -(int)lo(A), hi(R));
        break;
    case 8:
        ax(rd(screen() + cursor() * 2, 2));
        break;
    case 9:
    case 10:
        for (U i = cursor(), n = word(C); i < 2000 && n; i++, n--)
            wr(screen() + 2 * i, lo(A) + (R << 8), fn == 9 ? 2 : 1);
        break;
    case 14:
        tty(A, 0);
        break;
    case 15:
        ax(80 * 256 + mode);
        R = (R & ~65280u) | (page << 8);
        break;
    case 16:
        if (lo(A) == 16) {
            B *entry = palette[lo(R)];
            entry[0] = hi(D) * 4;
            entry[1] = hi(C) * 4;
            entry[2] = lo(C) * 4;
        } else if (lo(A) == 18) {
            for (U i = 0; i < word(C) && i + word(R) < 256; i++)
                for (int j = 0; j < 3; j++)
                    palette[word(R) + i][j] = rd(p + 3 * i + j, 1) * 4;
        }
        break;
    case 17:
        if (lo(A) == 48) {
            seg(0, 0xf000);
            P = 0x2000;
            C = 16;
            D = 24;
        }
        break;
    case 18:
        if (lo(R) == 16) {
            R = 3;
            C = 0;
        }
        break;
    case 19: {
        U old = cursor();
        locate((hi(D) % 25) * 80 + lo(D) % 80);
        p = c.s[0].base + word(P);
        for (U i = 0; i < word(C); i++) {
            B ch = rd(p++, 1);
            tty(ch, A & 2 ? rd(p++, 1) : lo(R));
        }
        if (!(A & 1))
            locate(old);
        break;
    }
    case 26:
        put(A, 26, 1);
        R = 8;
        break;
    }
}
static void flag(U bit, bool v) { F = v ? F | bit : F & ~bit; }
static void disk(void) {
    bool floppy = drive == 224 && cd.media && lo(D) == 0, optical = lo(D) == 224;
    int port = floppy || optical ? 2 : 1, n = optical ? 2048 : 512, fn = hi(A);
    Q total = bm_host_ahci_port_sectors(port), lba = 0;
    U p = c.s[3].base + word(I), buf = c.s[0].base + word(R), count = lo(A), heads = floppy ? 2 : 255,
      sectors = floppy ? (cd.media == 1   ? 15
                          : cd.media == 2 ? 18
                                          : 36)
                       : 63;
    if (floppy)
        total = 160 * sectors;
    if (!total || (!floppy && !optical && lo(D) != 128))
        goto error;
    flag(1, 0);
    switch (fn) {
    case 0:
        break;
    case 1:
        ah(err);
        flag(1, err);
        return;
    case 8: {
        U x = total / (heads * sectors);
        x = x > 1024 ? 1023 : x ? x - 1 : 0;
        put(C, (x << 8) | ((x >> 2) & 192) | sectors, 2);
        put(D, ((heads - 1) << 8) | 1, 2);
        break;
    }
    case 21:
        ah(floppy ? 1 : 3);
        put(C, total >> 16, 2);
        put(D, total, 2);
        return;
    case 65:
        if (word(R) != 0x55aa)
            goto error;
        put(R, 0xaa55, 2);
        put(C, 7, 2);
        ah(0x30);
        return;
    case 72:
        if (rd(p, 2) < 26)
            goto error;
        if (rd(p, 2) >= 30) {
            wr(p, 30, 2);
            wr(p + 26, 0xffffffff, 4);
        } else
            wr(p, 26, 2);
        wr(p + 2, 2, 2);
        wr(p + 4, total / heads / sectors, 4);
        wr(p + 8, heads, 4);
        wr(p + 12, sectors, 4);
        wr(p + 16, total, 8);
        wr(p + 24, n, 2);
        break;
    case 75:
        if (!optical || lo(A) != 1)
            goto error;
        memset(phys(p, 19), 0, 19);
        wr(p, 19, 1);
        wr(p + 1, cd.media, 1);
        wr(p + 2, 224, 1);
        wr(p + 4, cd.lba, 4);
        wr(p + 12, cd.addr / 16, 2);
        wr(p + 14, cd.count, 2);
        break;
    case 66:
    case 67:
    case 2:
    case 3: {
        if (fn >= 66) {
            if (rd(p, 1) < 16)
                goto error;
            count = rd(p + 2, 2);
            buf = rd(p + 4, 2) + 16 * rd(p + 6, 2);
            lba = rd(p + 8, 8);
            if (rd(p + 4, 4) == 0xffffffff && rd(p, 1) >= 24) {
                Q addr = rd(p + 16, 8);
                if (addr >= size)
                    goto error;
                buf = addr;
            }
        } else {
            if (!(C & 63) || (C & 63) > sectors || hi(D) >= heads)
                goto error;
            lba = (((C & 192) * 4 + hi(C)) * heads + hi(D)) * sectors + (C & 63) - 1;
        }
        if (!count || count > 127 || lba >= total || count > total - lba)
            goto error;
        B *dst = phys(buf, count * n);
        if (fn == 3 || fn == 67) {
            if (port != 1 || !bm_host_ahci_write(1, lba, count, dst))
                goto error;
        } else if (floppy) {
            B block[2048];
            for (U i = 0; i < count; i++) {
                if (!bm_host_ahci_read(2, cd.lba + (lba + i) / 4, 1, block))
                    goto error;
                memcpy(dst + i * 512, block + 512 * ((lba + i) % 4), 512);
            }
        } else if (!bm_host_ahci_read(port, lba, count, dst))
            goto error;
        break;
    }
    default:
    error:
        err = 1;
        ah(1);
        flag(1, 1);
        return;
    }
    err = 0;
    ah(0);
}
static void system_int(void) {
    U p = c.s[0].base + word(J);
    static const U ranges[] = {0,        0x9fc00,  0xa0000,    0xf0000,   0x100000,
                               0x110000, 0x114000, 0x115000, 0x120000, 0xdf000000, 0xe0000000};
    static const B types[] = {1, 2, 2, 2, 2, 3, 4, 3, 1, 2};
    static const U optical_ranges[] = {0, 0x9fc00, 0xa0000, 0xf0000, 0x100000,
        0x120000, 0xdf000000, 0xdf004000, 0xdf005000, 0xe0000000};
    static const B optical_types[] = {1, 2, 2, 2, 2, 1, 3, 4, 2};
    bool optical = drive == 224 && size >= 0xe0000000ULL;
    const U *bounds = optical ? optical_ranges : ranges;
    const B *kind = optical ? optical_types : types;
    U entries = optical ? sizeof optical_types : sizeof types;
    while (entries && bounds[entries-1] >= bm_low(size)) entries--;
    U low_entries = entries;
    entries += bm_high(size) != 0;
    switch (word(A)) {
    case 0xe820:
        if (D != 0x534d4150 || C < 20 || R >= entries)
            break;
        if (R == low_entries) {
            wr(p, BM_HIGH_RAM_BASE, 8);
            wr(p + 8, bm_high(size), 8);
            wr(p + 16, 1, 4);
        } else {
            Q end = bounds[R+1] < bm_low(size) ? bounds[R+1] : bm_low(size);
            wr(p, bounds[R], 8);
            wr(p + 8, end - bounds[R], 8);
            wr(p + 16, kind[R], 4);
        }
        if (C >= 24)
            wr(p + 20, 1, 4);
        C = C >= 24 ? 24 : 20;
        A = D;
        R = R == 1 ? 3 : (R + 1) % entries;
        return;
    case 0xe801:
        A = C = 15360;
        R = D = (bm_low(size) - 0x2000000) >> 16;
        return;
    case 0x2400:
    case 0x2401:
        a20 = A & 1;
        ah(0);
        return;
    case 0x2402:
        ax(a20);
        return;
    case 0x2403:
        R = 3;
        ah(0);
        return;
    case 0xec00:
        ah(0);
        return;
    }
    switch (hi(A)) {
    case 0x88:
        ax(0xfc00);
        return;
    case 0xc0:
        seg(0, 0xf000);
        R = 0x1200;
        ah(0);
        return;
    case 0x86: {
        Q until = now() + 1000ULL * ((C << 16) | word(D));
        for (;;) {
            Q t = now();
            if (t >= until)
                break;
            usleep(until - t > 10000000 ? 10000 : (until - t) / 1000);
            poll_io(false);
        }
        ah(0);
        return;
    }
    case 0x87:
        p = c.s[0].base + word(I);
        {
            U src = rd(p + 18, 3) | (rd(p + 23, 1) << 24), dst = rd(p + 26, 3) | (rd(p + 31, 1) << 24);
            memmove(phys(dst, 2 * word(C)), phys_r(src, 2 * word(C)), 2 * word(C));
            ah(0);
            return;
        }
    }
    flag(1, 1);
    ah(0x86);
}
static U rtc(int n) {
    bm_pc_port_write(112, 1, n);
    return bm_pc_port_read(113, 1);
}
static void service(int v) {
    flag(1, 0);
    switch (v) {
    case 8:
    case 9:
    case 28:
        return;
    case 16:
        video();
        return;
    case 17:
        ax(rd(0x410, 2));
        return;
    case 18:
        ax(639);
        return;
    case 19:
        disk();
        return;
    case 21:
        system_int();
        return;
    case 22:
        poll_io(false);
        switch (hi(A) & 15) {
        case 0:
            while (!key) {
                usleep(5000);
                poll_io(false);
            }
            ax(key);
            head++;
            key = 0;
            return;
        case 1:
            flag(64, !key);
            if (key)
                ax(key);
            return;
        case 2:
            ax(mods);
            return;
        }
        break;
    case 24:
    case 25:
        fprintf(stderr, "[CSM] INT %02x -> Boot Picker\n", v);
        longjmp(stop, 2);
    case 26:
        switch (hi(A)) {
        case 0:
            poll_io(false);
            put(C, rd(0x46e, 2), 2);
            put(D, rd(0x46c, 2), 2);
            put(A, 0, 1);
            return;
        case 1:
            epoch = now() - ((C << 16) | word(D)) * 54925493ULL;
            return;
        case 2:
            C = rtc(4) << 8;
            C |= rtc(2);
            D = rtc(0) << 8;
            return;
        case 4:
            C = rtc(50) << 8;
            C |= rtc(9);
            D = rtc(8) << 8;
            D |= rtc(7);
            return;
        case 177: {
            int f = lo(A);
            ah(0);
            if (f == 1) {
                put(A, 1, 1);
                R = 0x210;
                C = 0;
                D = 0x20494350;
                return;
            }
            if (f == 2 || f == 3) {
                int skip = word(I);
                for (U i = 0; i < 256; i++) {
                    U addr = 0x80000000 | (i << 8);
                    U id = bm_pc_pci_cfg_io_at(addr, 0xcfc, 4, false, 0);
                    if (id != ~0u &&
                        (f == 2
                             ? id == ((C << 16) | word(D))
                             : (bm_pc_pci_cfg_io_at(addr + 8, 0xcfc, 4, false, 0) >> 8) == (C & 0xffffff)) &&
                        !skip--) {
                        R = i;
                        return;
                    }
                }
                ah(134);
                break;
            }
            if (f >= 8 && f <= 13) {
                int n = 1 << ((f - 8) % 3);
                U x = bm_pc_pci_cfg_io_at(0x80000000 | (word(R) << 8) | (J & 252), 0xcfc + (J & 3), n, f > 10,
                                          C);
                if (f <= 10)
                    put(C, x, n);
                return;
            }
            break;
        }
        }
        break;
    }
    flag(1, 1);
}
static U in(U p, int n) {
    if (p == 146)
        return a20 * 2;
    return bm_pc_port_read(p, n);
}
static void out(U p, int n, U x) {
    if (p == 0x3d4) {
        crt_index = x;
        if (n == 2)
            out(0x3d5, 1, x >> 8);
    } else if (p == 0x3d5 && (crt_index == 14 || crt_index == 15)) {
        U pos = cursor();
        locate((crt_index == 14 ? ((x << 8) | lo(pos)) : ((pos & 0xff00) | lo(x))) % 2000);
    } else if (p == 0x3c8) {
        dac_index = x;
        dac_part = 0;
    } else if (p == 0x3c9) {
        palette[dac_index][dac_part++] = x * 4;
        if (dac_part == 3) {
            dac_part = 0;
            dac_index++;
        }
    } else if (p == 146)
        a20 = x & 2;
    else if (p == 100 && x == 209)
        kbc = true;
    else if (p == 96 && kbc) {
        a20 = x & 2;
        kbc = false;
    } else if (p == 233)
        fputc(x, stderr);
    else
        bm_pc_port_write(p, n, x);
}
typedef ZydisDecodedOperand Op;
// Match instruction bytes on every hit, including after page remaps and self-modifying code.
typedef struct {
    ZydisDecodedInstruction ins;
    Op operands[ZYDIS_MAX_OPERAND_COUNT];
    B bytes[15], length;
    bool wide;
} DecodeEntry;
static DecodeEntry cache[4096], *decoded = cache;
#define z (decoded->ins)
#define o (decoded->operands)
static ZydisDecoder dec[2];
#define reg(x) ZYDIS_REGISTER_##x
static U rv(int r, bool set, U v) {
    if (!r)
        return 0;
    if (r >= reg(ES) && r <= reg(GS)) {
        r -= reg(ES);
        if (set)
            seg(r, v);
        return c.s[r].sel;
    }
    if (r >= reg(CR0) && r <= reg(CR4)) {
        r -= reg(CR0);
        if (set) {
            c.cr[r] = v;
            c.efer = (c.efer & ~1024ULL) | (((c.cr[0] >> 31) && (c.efer & 256) && (c.cr[4] & 32)) ? 1024 : 0);
        }
        return c.cr[r];
    }
    if (r >= reg(DR0) && r <= reg(DR7)) {
        r -= reg(DR0);
        if (set)
            c.dr[r] = v;
        return c.dr[r];
    }
    int n = r >= reg(EAX) ? 4 : r >= reg(AX) ? 2 : 1;
    r -= n == 4 ? reg(EAX) : n == 2 ? reg(AX) : reg(AL);
    if ((U)r >= 8)
        fail();
    if (n == 1 && r >= 4) {
        r -= 4;
        if (set)
            c.r[r] = (c.r[r] & ~65280u) | (lo(v) << 8);
        return hi(c.r[r]);
    }
    if (set)
        put(c.r[r], v, n);
    return c.r[r] & mask(n);
}
static U ea(Op a, bool base) {
    U x = rv(a.mem.base, 0, 0) + rv(a.mem.index, 0, 0) * a.mem.scale + a.mem.disp.value;
    if (z.address_width == 16)
        x = word(x);
    if (base && a.mem.segment >= reg(ES) && a.mem.segment <= reg(GS))
        x += c.s[a.mem.segment - reg(ES)].base;
    return x;
}
static U val(Op a) {
    switch (a.type) {
    case ZYDIS_OPERAND_TYPE_IMMEDIATE:
        return a.imm.value.u;
    case ZYDIS_OPERAND_TYPE_REGISTER:
        return rv(a.reg.value, 0, 0);
    case ZYDIS_OPERAND_TYPE_MEMORY:
        if (a.size > 32)
            fail();
        return rd(ea(a, true), a.size / 8);
    default:
        fail();
        return 0;
    }
}
static void store(Op a, U v) {
    if (a.type == ZYDIS_OPERAND_TYPE_REGISTER)
        rv(a.reg.value, 1, v);
    else if (a.type == ZYDIS_OPERAND_TYPE_MEMORY && a.size <= 32)
        wr(ea(a, true), v, a.size / 8);
    else
        fail();
}
static int stack(void) { return (c.s[2].attr & 0x4000) ? 4 : 2; }
static void push(U v, int n) {
    put(S, S - n, stack());
    wr(c.s[2].base + (S & mask(stack())), v, n);
}
static U pop(int n) {
    U x = rd(c.s[2].base + (S & mask(stack())), n);
    put(S, S + n, stack());
    return x;
}
static int32_t sx(U x, int n) { return n == 1 ? (int8_t)x : n == 2 ? (int16_t)x : (int32_t)x; }
static void szp(U v, int n) {
    flag(4, !__builtin_parity(lo(v)));
    flag(64, !(v & mask(n)));
    flag(128, sx(v, n) < 0);
}
static U mathop(U x, U y, int n, bool sub, bool carry) {
    U m = mask(n), s = m / 2 + 1;
    x &= m;
    y &= m;
    Q b = (Q)y + carry;
    U v = (sub ? x - b : x + b) & m;
    flag(1, sub ? x < b : x + b > m);
    flag(2048, (x ^ v) & (sub ? x ^ y : ~(x ^ y)) & s);
    flag(16, (x ^ y ^ v) & 16);
    szp(v, n);
    return v;
}
static bool cond(int code) {
    bool cf = F & 1, zf = F & 64, sf = F & 128, of = F & 2048;
    bool a[] = {of, cf, zf, cf || zf, sf, F & 4, sf != of, zf || sf != of};
    return a[(code >> 1) & 7] ^ (code & 1);
}
static void interrupt(U v) {
    if (c.cr[0] & 1) {
        if ((c.efer & 1024) || v * 8 + 7 > c.il)
            fail();
        Q gate = rd(c.idt + v * 8, 8);
        U type = (gate >> 40) & 15;
        if (!(gate & (1ULL << 47)) || (type != 6 && type != 7 && type != 14 && type != 15))
            fail();
        int width = type >= 14 ? 4 : 2;
        push(F, width);
        push(c.s[1].sel, width);
        push(c.ip, width);
        F &= ~(type & 1 ? 256 : 768);
        seg(1, gate >> 16);
        c.ip = word(gate) | (width == 4 ? (gate >> 32) & 0xffff0000 : 0);
        return;
    }
    if (v * 4 + 3 > c.il)
        fail();
    push(F, 2);
    push(c.s[1].sel, 2);
    push(c.ip, 2);
    F &= ~768;
    seg(1, rd(c.idt + 4 * v + 2, 2));
    c.ip = rd(c.idt + 4 * v, 2);
}
// Address size selects the index/count width independently of the data width.
static void strings(int op) {
    int n = (op & 1) ? z.operand_width / 8 : 1, a = z.address_width / 8, d = F & 1024 ? -n : n;
    bool rep = z.attributes & (7ULL << 28), ne = z.attributes & ZYDIS_ATTRIB_HAS_REPNE;
    int si = 3;
    for (int i = 0; i < 6; i++)
        if (z.attributes & (ZYDIS_ATTRIB_HAS_SEGMENT_CS << i))
            si = (int[]){1, 2, 3, 0, 4, 5}[i];
    U count = rep ? C & mask(a) : 1;
    while (count) {
        U src = c.s[si].base + (I & mask(a)), dst = c.s[0].base + (J & mask(a));
        bool cmp = false;
        switch (op & 254) {
        case 108:
            wr(dst, in(word(D), n), n);
            break;
        case 110:
            out(word(D), n, rd(src, n));
            break;
        case 164:
            wr(dst, rd(src, n), n);
            break;
        case 166:
            mathop(rd(src, n), rd(dst, n), n, true, false);
            cmp = true;
            break;
        case 170:
            wr(dst, A, n);
            break;
        case 172:
            put(A, rd(src, n), n);
            break;
        case 174:
            mathop(A, rd(dst, n), n, true, false);
            cmp = true;
            break;
        }
        if ((op & 254) == 110 || (op >= 164 && op <= 167) || (op & 254) == 172)
            put(I, I + d, a);
        if ((op & 254) != 110 && (op & 254) != 172)
            put(J, J + d, a);
        --count;
        if (rep)
            put(C, count, a);
        if (cmp && !!(F & 64) == ne)
            break;
        if (count && !(count & 4095))
            poll_io(false);
    }
}
#define M(x) ZYDIS_MNEMONIC_##x
#define K(x) case M(x)
#define X val(o[0])
#define Y val(o[1])
#define SET(v) store(o[0], v)
// Trap ROM entries after normal IVT dispatch so guest hooks can chain through them.
static void step(void) {
    start = c.ip;
    U pc = c.s[1].base + c.ip;
    if (!(c.cr[0] & 1) && pc == 0xc0040) {
        U sp = c.s[2].base + (S & mask(stack())) + 4;
        F = rd(sp, 2);
        service(16);
        wr(sp, F, 2);
        c.ip += 8; // IRET
        return;
    }
    if (!(c.cr[0] & 1) && c.s[1].sel == 0xf000 && c.ip >= 0x400 && c.ip < 0x800 && !(c.ip & 3) &&
        rd(pc, 1) == 241) {
        U sp = c.s[2].base + (S & mask(stack())) + 4;
        F = rd(sp, 2);
        service(rd(pc + 1, 1));
        wr(sp, F, 2);
        c.ip += 2;
        return;
    }
    bool wide = c.s[1].attr & 0x4000;
    B buf[15];
    int len = 4096 - (pc & 4095);
    if (len > 15)
        len = 15;
    decoded = &cache[(pc ^ (pc >> 12) ^ ((U)wide << 11)) & 4095];
    const B *code = phys_r(translate(pc), len);
    if (!decoded->length || decoded->wide != wide || decoded->length > len ||
        memcmp(code, decoded->bytes, decoded->length)) {
        decoded->length = 0;
        if (!ZYAN_SUCCESS(ZydisDecoderDecodeFull(&dec[wide], code, len, &z, o))) {
            if (len == 15)
                fail();
            memcpy(buf, code, len);
            memcpy(buf + len, phys_r(translate(pc + len), 15 - len), 15 - len);
            if (!ZYAN_SUCCESS(ZydisDecoderDecodeFull(&dec[wide], buf, 15, &z, o)))
                fail();
        } else {
            decoded->wide = wide;
            decoded->length = z.length;
            memcpy(decoded->bytes, code, z.length);
        }
    }
    c.ip += z.length;
    U op = z.opcode, m = z.mnemonic, x, y, v, p;
    int n = o[0].size / 8, b = z.operand_width / 8, a = z.address_width / 8;
    if (z.opcode_map == ZYDIS_OPCODE_MAP_DEFAULT &&
        ((op >= 164 && op <= 175 && op != 168 && op != 169) || (op >= 108 && op <= 111))) {
        strings(op);
        return;
    }
    if (z.meta.category == ZYDIS_CATEGORY_CMOV) {
        if (cond(op))
            SET(Y);
        return;
    }
    if (z.meta.category == ZYDIS_CATEGORY_SETCC) {
        SET(cond(op));
        return;
    }
    if (z.meta.category == ZYDIS_CATEGORY_COND_BR) {
        bool take;
        if (op >= 224 && op <= 227) {
            if (op != 227)
                put(C, C - 1, a);
            take = (C & mask(a)) != 0;
            if (op == 227)
                take = !take;
            else if (op != 226)
                take &= !!(F & 64) == (op == 225);
        } else
            take = cond(op);
        if (take)
            c.ip = (c.ip + X) & mask(b);
        return;
    }
    switch (m) {
        K(MOV) : K(MOVZX) : SET(Y);
        break;
        K(MOVSX) : SET(sx(Y, o[1].size / 8));
        break;
        K(LEA) : SET(ea(o[1], false));
        break;
        K(XCHG) : x = X;
        y = Y;
        SET(y);
        store(o[1], x);
        break;
        K(PUSH) : push(X, b);
        break;
        K(POP) : x = pop(b);
        SET(x);
        break;
        K(PUSHF) : K(PUSHFD) : push(F, b);
        break;
        K(POPF) : K(POPFD) : put(F, pop(b) | 2, b);
        break;
        K(PUSHA) : K(PUSHAD) : x = S;
        for (int i = 0; i < 8; i++)
            push(i == 4 ? x : c.r[i], b);
        break;
        K(POPA) : K(POPAD) : for (int i = 7; i >= 0; i--) {
            x = pop(b);
            if (i != 4)
                put(c.r[i], x, b);
        }
        break;
        K(LDS) : K(LES) : K(LSS) : K(LGS) : K(LFS) : p = ea(o[1], true);
        x = rd(p, b);
        seg(m == M(LDS) ? 3 : m == M(LES) ? 0 : m == M(LSS) ? 2 : m == M(LGS) ? 5 : 4, rd(p + b, 2));
        SET(x);
        break;
        K(AAA) : K(AAS) : x = (A & 15) > 9 || (F & 16);
        if (x)
            ax(A + (m == M(AAA) ? 262 : -262));
        A &= ~240u;
        flag(1, x);
        flag(16, x);
        break;
        K(DAA) : K(DAS) : x = lo(A);
        y = F & 1;
        v = (A & 15) > 9 || (F & 16);
        if (v)
            put(A, A + (m == M(DAA) ? 6 : -6), 1);
        flag(16, v);
        if (x > 153 || y) {
            put(A, A + (m == M(DAA) ? 96 : -96), 1);
            flag(1, 1);
        } else
            flag(1, m == M(DAS) && v && x < 6);
        szp(A, 1);
        break;
        K(AAM) : K(AAD) : x = buf[z.length - 1];
        if (m == M(AAM)) {
            if (!x)
                fail();
            ax((lo(A) / x << 8) | (lo(A) % x));
        } else
            ax(lo(hi(A) * x + A));
        szp(A, 1);
        break;
        K(XGETBV) : if (xcr_fault(c.cr[4], 0, C, 0, A, D)) fail();
        A = c.xcr0;
        D = c.xcr0 >> 32;
        break;
        K(XSETBV) : if (xcr_fault(c.cr[4], 0, C, 1, A, D)) fail();
        c.xcr0 = ((Q)D << 32) | A;
        break;
        K(CBW) : ax((int8_t)A);
        break;
        K(CWDE) : A = (int16_t)A;
        break;
        K(CWD) : put(D, -(A >> 15 & 1), 2);
        break;
        K(CDQ) : D = -(A >> 31);
        break;
        K(BSWAP) : SET(__builtin_bswap32(X));
        break;
        K(LAHF) : ah(F);
        break;
        K(SAHF) : F = (F & ~213u) | (hi(A) & 213);
        break;
        K(XLAT) : put(A, rd(ea(o[0], true) + lo(A), 1), 1);
        break;
        K(ADD) : K(ADC) : K(SUB) : K(SBB) : K(CMP) : K(XADD) : x = X;
        y = Y;
        v = mathop(x, y, n, m == M(SUB) || m == M(SBB) || m == M(CMP),
                   (m == M(ADC) || m == M(SBB)) && (F & 1));
        if (m == M(XADD) && o[0].type == ZYDIS_OPERAND_TYPE_REGISTER) {
            store(o[1], x);
            SET(v);
        } else {
            if (m != M(CMP))
                SET(v);
            if (m == M(XADD))
                store(o[1], x);
        }
        break;
        K(CMPXCHG) : x = X;
        if (mathop(A, x, n, true, 0))
            put(A, x, n);
        else
            SET(Y);
        break;
        K(AND) : K(OR) : K(XOR) : K(TEST) : x = X;
        y = Y;
        v = m == M(OR) ? x | y : m == M(XOR) ? x ^ y : x & y;
        F &= ~2049;
        szp(v, n);
        if (m != M(TEST))
            SET(v);
        break;
        K(INC) : K(DEC) : x = F & 1;
        if (sipi_id && (z.attributes & ZYDIS_ATTRIB_HAS_LOCK)) {
            if (n != 4 || o[0].type != ZYDIS_OPERAND_TYPE_MEMORY) fail();
            U addr = ea(o[0], true);
            if (addr & 3) fail();
            Q pa = translate(addr);
            if (!a20) pa &= ~(1ULL << 20);
            if (!bm_span(pa, 4, size)) fail();
            U old = __atomic_fetch_add((U *)(ram + pa), m == M(DEC) ? ~0U : 1U,
                                       __ATOMIC_SEQ_CST);
            (void)mathop(old, 1, n, m == M(DEC), 0);
        } else {
            SET(mathop(X, 1, n, m == M(DEC), 0));
        }
        flag(1, x);
        break;
        K(NOT) : SET(~X);
        break;
        K(NEG) : SET(mathop(0, X, n, 1, 0));
        break;
        K(MUL) : K(IMUL) : {
            int k = z.operand_count_visible;
            x = k == 1 ? A : k == 2 ? X : Y;
            y = k == 1 ? X : k == 2 ? Y : val(o[2]);
            Q prod = m == M(MUL) ? (Q)(x & mask(n)) * y : (Q)((int64_t)sx(x, n) * sx(y, n));
            bool ov = m == M(MUL) ? prod > mask(n) : prod != (Q)(int64_t)sx(prod, n);
            flag(1, ov);
            flag(2048, ov);
            if (k > 1)
                SET(prod);
            else if (n == 1)
                ax(prod);
            else {
                put(A, prod, n);
                put(D, prod >> (8 * n), n);
            }
            break;
        }
        K(DIV) : K(IDIV) : {
            Q num = n == 1 ? word(A) : ((Q)(D & mask(n)) << (8 * n)) | (A & mask(n));
            x = X;
            if (!x)
                fail();
            Q q = num / x, r = num % x;
            if (m == M(IDIV)) {
                int64_t t = n == 4 ? (int64_t)num : sx(num, n * 2), d = sx(x, n);
                if (t == INT64_MIN && d == -1)
                    fail();
                q = t / d;
                r = t % d;
                if (q != (Q)(int64_t)sx(q, n))
                    fail();
            } else if (q > mask(n))
                fail();
            if (n == 1)
                ax((r << 8) | lo(q));
            else {
                put(A, q, n);
                put(D, r, n);
            }
            break;
        }
        K(SHL) : K(SHR) : K(SAR) : K(ROL) : K(ROR) : K(RCL) : K(RCR) : K(SHLD) : K(SHRD) : {
            bool dbl = m == M(SHLD) || m == M(SHRD),
                 left = m == M(SHL) || m == M(ROL) || m == M(RCL) || m == M(SHLD),
                 rot = m == M(ROL) || m == M(ROR) || m == M(RCL) || m == M(RCR);
            int count = val(o[dbl ? 2 : 1]) & 31;
            if (!count)
                break;
            v = X;
            y = dbl ? Y : 0;
            U s = 8 * n - 1;
            while (count--) {
                U cf = left ? v >> s : v & 1, add = dbl                          ? (left ? y >> s : y & 1)
                                                    : m == M(SAR)                ? v >> s
                                                    : m == M(RCL) || m == M(RCR) ? F & 1
                                                    : rot                        ? cf
                                                                                 : 0;
                v = left ? ((v << 1) | add) & mask(n) : (v >> 1) | (add << s);
                y = left ? (y << 1) & mask(n) : y >> 1;
                flag(1, cf);
            }
            flag(2048, ((v >> s) ^ (left          ? F
                                    : m == M(SHR) ? X >> s
                                    : m == M(SAR) ? v >> s
                                                  : v >> (s - 1))) &
                           1);
            if (!rot)
                szp(v, n);
            SET(v);
            break;
        }
        K(BT) : K(BTS) : K(BTR) : K(BTC) : y = Y;
        if (o[0].type == ZYDIS_OPERAND_TYPE_MEMORY && o[1].type == ZYDIS_OPERAND_TYPE_REGISTER)
            o[0].mem.disp.value += (sx(y, n) >> (n == 2 ? 4 : 5)) * n;
        x = X;
        v = 1u << (y & (n * 8 - 1));
        flag(1, x & v);
        if (m != M(BT))
            SET(m == M(BTS) ? x | v : m == M(BTR) ? x & ~v : x ^ v);
        break;
        K(BSF) : K(BSR) : y = Y;
        flag(64, !y);
        if (y)
            SET(m == M(BSF) ? __builtin_ctz(y) : 31 - __builtin_clz(y));
        break;
        K(CALL) : K(JMP) : {
            bool far = z.meta.branch_type == ZYDIS_BRANCH_TYPE_FAR;
            if (o[0].type == ZYDIS_OPERAND_TYPE_POINTER) {
                x = o[0].ptr.offset;
                y = o[0].ptr.segment;
            } else if (far) {
                p = ea(o[0], true);
                x = rd(p, b);
                y = rd(p + b, 2);
            } else {
                x = X;
                if (o[0].type == ZYDIS_OPERAND_TYPE_IMMEDIATE)
                    x += c.ip;
                y = 0;
            }
            if (m == M(CALL)) {
                if (far)
                    push(c.s[1].sel, b);
                push(c.ip, b);
            }
            if (far)
                seg(1, y);
            c.ip = x & mask(b);
            break;
        }
        K(RET) : c.ip = pop(b);
        if (z.meta.branch_type == ZYDIS_BRANCH_TYPE_FAR)
            seg(1, pop(b));
        if (z.operand_count_visible)
            put(S, S + X, stack());
        break;
        K(IRET) : K(IRETD) : c.ip = pop(b);
        seg(1, pop(b));
        put(F, pop(b) | 2, b);
        break;
        K(INT) : interrupt(X);
        break;
        K(INT3) : interrupt(3);
        break;
        K(INTO) : if (F & 2048) interrupt(4);
        break;
        K(ENTER) : push(P, b);
        x = S;
        y = Y & 31;
        if (y) {
            for (U i = 1; i < y; i++)
                push(rd(c.s[2].base + ((P - i * b) & mask(stack())), b), b);
            push(x, b);
        }
        put(P, x, b);
        put(S, S - X, stack());
        break;
        K(LEAVE) : put(S, P, stack());
        put(P, pop(b), b);
        break;
        K(CLC)
            : K(STC) : K(CLI) : K(STI) : K(CLD) : K(STD) : flag(op < 250   ? 1
                                                                : op < 252 ? 512
                                                                           : 1024,
                                                                op & 1);
        break;
        K(CMC) : F ^= 1;
        break;
        K(LGDT) : K(LIDT) : p = ea(o[0], true);
        x = rd(p, 2);
        y = rd(p + 2, b == 2 ? 3 : 4);
        if (m == M(LGDT)) {
            c.gdt = y;
            c.gl = x;
        } else {
            c.idt = y;
            c.il = x;
        }
        break;
        K(SGDT) : K(SIDT) : p = ea(o[0], true);
        wr(p, m == M(SGDT) ? c.gl : c.il, 2);
        wr(p + 2, m == M(SGDT) ? c.gdt : c.idt, 4);
        break;
        K(LLDT) : K(LTR) : seg(m == M(LTR) ? 7 : 6, X);
        break;
        K(STR) : K(SLDT) : SET(c.s[m == M(STR) ? 7 : 6].sel);
        break;
        K(SMSW) : SET(c.cr[0]);
        break;
        K(LMSW) : c.cr[0] = (c.cr[0] & ~14u) | (X & 15);
        break;
        K(CLTS) : c.cr[0] &= ~8;
        break;
        K(RDMSR) : K(WRMSR) : {
            Q t = ((Q)D << 32) | A;
            bool write = m == M(WRMSR);
            if (C == 0xc0000080) {
                if (write)
                    c.efer = (t & ~1024ULL) | (c.efer & 1024);
                else
                    t = c.efer;
            } else if (C == 27) {
                if (write) {
                    c.apic = t;
                    bm_pc_wrmsr(C, t);
                } else
                    t = c.apic;
            } else if (write)
                bm_pc_wrmsr(C, t);
            else if (!bm_pc_rdmsr(C, &t))
                t = 0;
            if (!write) {
                A = t;
                D = t >> 32;
            }
            break;
        }
        K(CPUID) : {
            U r[4];
            bm_pc_cpuid(A, C, r);
            if (sipi_id && A == 1) r[1] = (r[1] & 0xffffffU) | (sipi_id << 24);
            if (sipi_id && A == 0xb) r[3] = sipi_id;
            if (A == 1 && (r[2] & (1u << 26)) && (c.cr[4] & (1u << 18))) r[2] |= 1u << 27;
            if (A == 13 && !C && r[0]) xstate_cpuid(0, c.xcr0, r);
            A = r[0];
            R = r[1];
            C = r[2];
            D = r[3];
            break;
        }
        K(RDTSC) : {
            Q t = bm_pc_cntvct();
            A = t;
            D = t >> 32;
            break;
        }
        K(IN) : SET(in(Y, n));
        break;
        K(OUT) : out(X, o[1].size / 8, Y);
        break;
        K(FNINIT) : c.fcw = 895;
        c.fsw = 0;
        break;
        K(FNSTCW) : SET(c.fcw);
        break;
        K(FLDCW) : c.fcw = X;
        break;
        K(FNSTSW) : SET(c.fsw);
        break;
        K(HLT) :
        if (sipi_id && !(F & 512)) { sipi_halted = true; break; }
        poll_io(true);
        usleep(1000);
        if (!(F & 512))
            c.ip = start;
        break;
        K(NOP)
            : K(PAUSE)
            : K(INVD)
            : K(CLFLUSH) : K(WBINVD) : K(INVLPG) : K(MFENCE) : K(LFENCE) : K(SFENCE) : K(FWAIT) : K(FNCLEX) : break;
    default:
        fail();
    }
}
int bm_bios_csm_run(B *r, Q bytes, U *video_fb, U width, U height, int dl, BmBiosCpu *result) {
    if (!r || !result || !video_fb || width != 1024 || height != 768 || bytes < 0x120000 ||
        !bm_bios_probe(dl))
        return 0;
    ram = r;
    size = bytes;
    fb = video_fb;
    w = width;
    h = height;
    drive = dl;
    c = (BmBiosCpu){.dr = {[6] = 0xffff0ff0, [7] = 1024},
                    .f = 514,
                    .cr = {0x10},
                    .il = 1023,
                    .fcw = 895,
                    .xcr0 = 1,
                    .apic = 0xfee00900};
    head = tail = ticks = 0;
    timer_pending = keyboard_pending = false;
    crt_index = dac_index = dac_part = 0;
    palette_reset();
    mode = 3;
    vga_reset();
    page = key = mods = err = 0;
    epoch = now();
    frame = 0;
    kbc = false;
    a20 = true;
    for (int i = 0; i < 6; i++)
        c.s[i] = (BiosSegment){0, 65535, 0, i == 1 ? 155 : 147};
    memset(r, 0, 0x500);
    memset(r + 0x9fc00, 0, 1024);
    memset(fb, 0, w * h * 4);
    for (U i = 0; i < 256; i++) {
        wr(i * 4, 0xf0000400 + i * 4, 4);
        wr(0xf0400 + i * 4, 0xcf00f1 + (i << 8), 4);
    }
    // XP VideoPortInt10 interprets the IVT target itself after LONG64.
    // Supply executable 16-bit code for text/planar set and query, and
    // report unsupported VBE functions. The CSM uses its full handler.
    static const B video_rom[512] = {
        0x55,0xaa,1,0xcb,
        [0x40] = 0x80,0xfc,0x4f,0x75,0x04,0xb8,0x4f,0x01,0xcf,
        0x80,0xfc,0x0f,0x75,0x0e,0x1e,0x31,0xc0,0x8e,0xd8,0xa0,0x49,0x04,0xb4,0x50,0x30,0xff,0x1f,0xcf,
        0x84,0xe4,0x75,0x1f,0x1e,0x52,0x50,0x31,0xd2,0x8e,0xda,0x24,0x7f,0xa2,0x49,0x04,
        0xba,0xce,0x03,0x3c,0x12,0xb8,0x06,0x0e,0x75,0x03,0xb8,0x06,0x05,0xef,0x58,0x5a,0x1f,0xb0,0x30,0xcf
    };
    memcpy(r + 0xc0000, video_rom, sizeof video_rom);
    for (U i = 0; i < sizeof video_rom; ++i)
        r[0xc01ff] -= video_rom[i];
    wr(0x40, 0xc0000040, 4);
    // SMBIOS 2.7 entry point and minimal BIOS information / end records.
    static const B records[] = {
        0, 0x12, 0, 0, 1, 2, 0, 0xf0, 3, 0, 8,0,0,0,0,0,0,0,
        'C','h','i','m','e','r','a','V','M',0,'C','S','M',0,
        '1','2','/','2','2','/','2','0','2','6',0,0,127,4,1,0,0,0
    };
    B *sm = r+0xf3000;
    memset(sm,0,32);
    memcpy(sm,"_SM_",4);
    sm[5]=31; sm[6]=2; sm[7]=7; sm[8]=sizeof records-6;
    memcpy(sm+16,"_DMI_",5);
    sm[22]=sizeof records;
    wr(0xf3018,0xf3100,4);
    sm[28]=2; sm[30]=0x27;
    memcpy(sm+256,records,sizeof records);
    for(int i=16;i<31;i++) if(i!=21)sm[21]-=sm[i];
    for(int i=0;i<31;i++) if(i!=4)sm[4]-=sm[i];
    memcpy(r + 0xf1100, "ChimeraVM", 10);
    wr(0xf1110, 0x01150118, 4);
    wr(0xf1114, 0xffff0112, 4);
    wr(0xf1200, 0xfc0008, 4);
    memcpy(r + 0xf2200, mono, sizeof mono);
    r[0x9fc00]=1;
    wr(0x40e, 0x9fc0, 2);
    wr(0x410, 0x21, 2);
    wr(0x413, 639, 2);
    wr(0x41a, 0x001e001e, 4);
    wr(0x449, 3, 1);
    wr(0x44a, 80, 2);
    wr(0x44c, 4096, 2);
    wr(0x463, 0x3d4, 2);
    wr(0x484, 24, 1);
    wr(0x485, 16, 2);
    wr(0x475, !!bm_host_ahci_port_sectors(1), 1);
    scroll(0, 0, 24, 79, 0, 7);
    S = 0x7c00;
    D = dl;
    c.ip = 0x7c00;
    if (dl == 128) {
        if (!bm_host_ahci_read(1, 0, 1, r + c.ip))
            return 0;
    } else {
        if (cd.media)
            D = 0;
        seg(1, cd.addr >> 4);
        c.ip = 0;
        for (U i = 0; i < cd.count; i += 4) {
            B tmp[2048];
            if (!bm_host_ahci_read(2, cd.lba + i / 4, 1, tmp))
                return 0;
            memcpy(r + cd.addr + i * 512, tmp, cd.count - i >= 4 ? 2048 : 512 * (cd.count - i));
        }
    }
    ZydisDecoderInit(dec, ZYDIS_MACHINE_MODE_LEGACY_16, ZYDIS_STACK_WIDTH_16);
    ZydisDecoderInit(dec + 1, ZYDIS_MACHINE_MODE_LEGACY_32, ZYDIS_STACK_WIDTH_32);
    if (!memcmp(r + 0xf0000, "RSD PTR ", 8))
        memcpy(r + 0x9fc10, r + 0xf0000, 36);
    bm_bios_io(true);
    bm_pc_port_write(0x21, 1, 0xf8); // BIOS timer, keyboard and slave cascade

    fprintf(stderr, "[CSM] boot %04x:%04x DL=%02x\n", c.s[1].sel, c.ip, D);
    int rc = setjmp(stop);
    if (!rc) {
        for (U i = 0;; i++) {
            if (i && !(i & 0xffffff))
                fprintf(stderr, "[CSM] %uM %04x:%x cr0=%x\n", i >> 20, c.s[1].sel, c.ip, c.cr[0]);
            if (!(i & 4095))
                poll_io(false);
            if ((F & 512) && !(c.cr[0] & 1) && (timer_pending || keyboard_pending)) {
                U irq = timer_pending ? 8 : 9;
                if (timer_pending)
                    timer_pending = false;
                else
                    keyboard_pending = false;
                if (!(in(33, 1) & (1u << (irq - 8))) && rd(c.idt + irq * 4, 4) != 0xf0000400 + irq * 4)
                    interrupt(irq);
                else if (irq == 8 && !(in(33, 1) & 1) && rd(c.idt + 112, 4) != 0xf0000470)
                    interrupt(28); // Default IRQ0 chains to the DOS user timer hook.
            }
            step();
            if ((c.cr[0] & 0x80000001) == 0x80000001 && (c.efer & 1024) && (c.s[1].attr & 8192)) {
                *result = c;
                poll_io(true);
                bm_pc_port_write(0x21, 1, 0xff);
                bm_bios_io(false);
                fprintf(stderr, "[CSM] LONG64 rip=%x cr3=%x efer=%llx\n", c.ip, c.cr[3],
                        (unsigned long long)c.efer);
                return BIOS_HANDOFF_LONG64;
            }
        }
    }
    if (rc == 1)
        fprintf(stderr, "[CSM] unsupported instruction or memory fault %04x:%x opcode=%x\n", c.s[1].sel,
                start, z.opcode);
    bm_pc_port_write(0x21, 1, 0xff);
    bm_bios_io(false);
    return BIOS_RETURN_TO_PICKER;
}

// Resume without BIOS POST, IVT installation, media probing or VGA writes.
static pthread_mutex_t csm_real_lock = PTHREAD_MUTEX_INITIALIZER;
static int real_to_long_locked(B *r, Q bytes, U vector, BmBiosCpu *result, bool ap) {
    if (!r || !result || !vector || vector >= 0x100000 || vector >= bytes) return 0;
    ram = r;
    size = bytes;
    a20 = true;
    err = 0;
    c = (BmBiosCpu){.ip = vector & 15, .f = 2, .cr = {0x10}, .il = 1023,
                    .fcw = 895, .xcr0 = 1, .apic = 0xfee00900,
                    .dr = {[6] = 0xffff0ff0, [7] = 1024}};
    if (ap) {
        c.cr[0] = 0x60000010;
        c.apic = 0xfee00800;
    }
    for (int i = 0; i < 6; ++i) c.s[i].limit = 0xffff;
    seg(1, vector >> 4);
    ZydisDecoderInit(dec, ZYDIS_MACHINE_MODE_LEGACY_16, ZYDIS_STACK_WIDTH_16);
    ZydisDecoderInit(dec + 1, ZYDIS_MACHINE_MODE_LEGACY_32, ZYDIS_STACK_WIDTH_32);
    if (!setjmp(stop)) {
        for (U i = 0; i < 10000000; ++i) {
            if (ap && sipi_abort && sipi_abort(sipi_id)) return BIOS_AP_CANCELLED;
            step();
            if (ap && sipi_halted) { *result = c; return BIOS_AP_PARKED; }
            if ((c.cr[0] & 0x80000001) == 0x80000001 && (c.efer & 0x500) == 0x500 &&
                (c.s[1].attr & 8192)) {
                *result = c;
                return BIOS_HANDOFF_LONG64;
            }
        }
    }
    fprintf(stderr, "[%s] transition fault %04x:%x opcode=%x gdt=%llx gl=%x cr0=%x\n",
            ap ? "SMP" : "ACPI-S3", c.s[1].sel, start, z.opcode,
            (unsigned long long)c.gdt, c.gl, c.cr[0]);
    return BIOS_RETURN_TO_PICKER;
}

static int real_to_long(B *r, Q bytes, U vector, BmBiosCpu *result, bool ap) {
    pthread_mutex_lock(&csm_real_lock);
    int rc = real_to_long_locked(r, bytes, vector, result, ap);
    pthread_mutex_unlock(&csm_real_lock);
    return rc;
}

int bm_bios_csm_wake_s3(B *r, Q bytes, U vector, BmBiosCpu *result) {
    return real_to_long(r, bytes, vector, result, false);
}
int bm_csm_sipi(B *r, Q bytes, U vector, BmBiosCpu *result,
                unsigned id, bool (*cancel)(unsigned)) {
    sipi_id = id;
    sipi_abort = cancel;
    sipi_halted = false;
    int rc = real_to_long(r, bytes, vector, result, true);
    sipi_id = 0;
    sipi_abort = NULL;
    return rc;
}

// Continue a flat protected-mode loader across CR0.PG=0 without BIOS POST.
int bm_csm_resume32(B *memory, Q bytes, BmBiosCpu *state) {
    ram = memory;
    size = bytes;
    a20 = true;
    err = 0;
    c = *state;
    ZydisDecoderInit(dec, ZYDIS_MACHINE_MODE_LEGACY_16, ZYDIS_STACK_WIDTH_16);
    ZydisDecoderInit(dec + 1, ZYDIS_MACHINE_MODE_LEGACY_32, ZYDIS_STACK_WIDTH_32);
    if (!setjmp(stop)) {
        for (int i = 0; i < 6; i++) seg(i, c.s[i].sel);
        if (!(c.s[1].attr & 0x4000)) return 0;
        for (U i = 0; i < 10000000; i++) {
            step();
            if (!(c.cr[0] & 1)) return 0;
            if ((c.efer & 1024) && (c.s[1].attr & 8192)) {
                *state = c;
                return BIOS_HANDOFF_LONG64;
            }
        }
    }
    fprintf(stderr, "[EFI32] fault %04x:%x opcode=%x\n", c.s[1].sel, start, z.opcode);
    return 0;
}
