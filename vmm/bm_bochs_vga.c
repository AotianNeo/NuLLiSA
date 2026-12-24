/* PCI stdvga. The legacy port and BAR2 interfaces share register state. */
#include "bm_bochs_vga.h"
#include "bm_lock.h"
#include <stdlib.h>
#include <string.h>

#define LFB_SIZE BM_BOCHS_VGA_BAR0_SIZE
#define REG_SIZE BM_BOCHS_VGA_BAR2_SIZE
#define ROM_SIZE BM_BOCHS_VGA_ROM_SIZE
#define PCI_IO  1
#define PCI_MEM 2
#define DISPI_INDEX 0x1ce
#define DISPI_DATA  0x1cf
#define DISPI_ALT   0x1d0
#define MAX_X 2560
#define MAX_Y 1600
#define ENABLED 0x01
#define GETCAPS 0x20
#define LFB_ENABLED 0x40
#define NOCLEARMEM 0x80
#define ENDIAN_LE 0x1e1e1e1eU
#define ENDIAN_BE 0xbebebebeU

enum { ID, XRES, YRES, BPP, ENABLE, BANK, VIRT_WIDTH, VIRT_HEIGHT, X_OFFSET,
       Y_OFFSET, VIDEO_MEMORY_64K, NUM_REGS };

static BmSpinLock lock = PTHREAD_MUTEX_INITIALIZER;
static struct {
    uint8_t dev;
    uint8_t *vram, *rom, *direct;
    size_t direct_len;
    uint32_t pci[64];
    uint16_t index, dispi[NUM_REGS];
    uint32_t endian;
    uint8_t ports[32], seq[256], gc[256], crtc[256], attr[32];
    bool attr_data;
    uint8_t dac[256][3], dac_read, dac_write, dac_component, dac_state;
} vga;

static uint32_t lfb_base(void) {
    return vga.pci[0x10 / 4] & ~(LFB_SIZE - 1);
}

static unsigned bytes_per_pixel(void) {
    return (vga.dispi[BPP] + 7U) / 8;
}

static void update_height(void) {
    unsigned stride = vga.dispi[VIRT_WIDTH] * bytes_per_pixel();
    unsigned height = stride ? LFB_SIZE / stride : 0;
    vga.dispi[VIRT_HEIGHT] = height > UINT16_MAX ? UINT16_MAX : height;
}

static void reset(void) {
    free(vga.vram);
    free(vga.rom);
    memset(&vga, 0, sizeof(vga));
}

bool bm_bochs_vga_init(uint8_t dev, const uint8_t *rom, size_t len) {
    if (dev > 31 || len > ROM_SIZE || (len && !rom)) return false;
    uint8_t *vram = calloc(1, LFB_SIZE);
    uint8_t *image = len ? malloc(ROM_SIZE) : NULL;
    if (!vram || (len && !image)) {
        free(vram);
        free(image);
        return false;
    }
    if (len) {
        memcpy(image, rom, len);
        memset(image + len, 0xff, ROM_SIZE - len);
    }
    bm_spin_lock(&lock);
    reset();
    vga.dev = dev ? dev : BM_BOCHS_VGA_DEFAULT_DEV;
    vga.vram = vram;
    vga.rom = image;
    vga.pci[0] = 0x11111234;
    vga.pci[1] = PCI_IO | PCI_MEM;
    vga.pci[2] = 0x03000002;
    vga.pci[0x10 / 4] = BM_BOCHS_VGA_BAR0_DEFAULT | 8;
    vga.pci[0x18 / 4] = BM_BOCHS_VGA_BAR2_DEFAULT;
    vga.pci[0x2c / 4] = 0x11001af4;
    vga.dispi[ID] = 0xb0c5;
    vga.dispi[XRES] = vga.dispi[VIRT_WIDTH] = 640;
    vga.dispi[YRES] = 480;
    vga.dispi[BPP] = 32;
    vga.dispi[VIDEO_MEMORY_64K] = LFB_SIZE >> 16;
    update_height();
    vga.endian = ENDIAN_LE;
    vga.ports[6] = 0xff; /* DAC pixel mask */
    vga.ports[2] = 1;    /* color emulation */
    bm_spin_unlock(&lock);
    return true;
}

void bm_bochs_vga_shutdown(void) {
    bm_spin_lock(&lock);
    reset();
    bm_spin_unlock(&lock);
}

bool bm_bochs_vga_active(void) {
    bm_spin_lock(&lock);
    bool active = vga.vram != NULL;
    bm_spin_unlock(&lock);
    return active;
}

bool bm_bochs_vga_pci_hit(uint8_t bus, uint8_t dev, uint8_t fn) {
    bm_spin_lock(&lock);
    bool hit = vga.vram && !bus && dev == vga.dev && !fn;
    bm_spin_unlock(&lock);
    return hit;
}

static bool io_size(int size) {
    return size == 1 || size == 2 || size == 4;
}

uint32_t bm_bochs_vga_pci_read(uint32_t reg, int size) {
    if (!io_size(size) || reg > sizeof(vga.pci) - size) return UINT32_MAX;
    bm_spin_lock(&lock);
    uint32_t value = 0;
    for (int i = 0; i < size; ++i) {
        uint32_t pos = reg + i;
        uint8_t byte = vga.vram ? vga.pci[pos / 4] >> (8 * (pos % 4)) : 0xff;
        value |= (uint32_t)byte << (8 * i);
    }
    bm_spin_unlock(&lock);
    return value;
}

/* Fixed BAR address bits implement PCI sizing probes and alignment. */
static uint32_t pci_write_mask(uint32_t reg) {
    switch (reg) {
    case 0x04: return 0x407;
    case 0x0c: return 0xffff;
    case 0x10: return ~(LFB_SIZE - 1);
    case 0x18: return ~(REG_SIZE - 1);
    case 0x30: return vga.rom ? ~(ROM_SIZE - 1) | 1U : 0;
    case 0x3c: return 0xff;
    default: return 0;
    }
}

void bm_bochs_vga_pci_write(uint32_t reg, int size, uint32_t val) {
    if (!io_size(size) || reg > sizeof(vga.pci) - size) return;
    bm_spin_lock(&lock);
    for (int i = 0; vga.vram && i < size; ++i) {
        uint32_t pos = reg + i, shift = 8 * (pos % 4);
        uint32_t mask = pci_write_mask(pos & ~3U) & (0xffU << shift);
        uint32_t *word = &vga.pci[pos / 4];
        *word = (*word & ~mask) | (((val >> (8 * i)) << shift) & mask);
    }
    bm_spin_unlock(&lock);
}

static uint16_t dispi_read(unsigned index) {
    if (vga.dispi[ENABLE] & GETCAPS) {
        if (index == XRES) return MAX_X;
        if (index == YRES) return MAX_Y;
        if (index == BPP) return 32;
    }
    return index < NUM_REGS ? vga.dispi[index] : 0;
}

static void dispi_write(unsigned index, uint16_t val) {
    switch (index) {
    case ID:
        if (val >= 0xb0c0 && val <= 0xb0c5) vga.dispi[ID] = val;
        break;
    case XRES:
        if (val && val <= MAX_X) {
            vga.dispi[XRES] = vga.dispi[VIRT_WIDTH] = val;
            update_height();
        }
        break;
    case YRES:
        if (val && val <= MAX_Y) vga.dispi[YRES] = val;
        break;
    case BPP:
        if (val == 8 || val == 15 || val == 16 || val == 24 || val == 32) {
            vga.dispi[BPP] = val;
            update_height();
        }
        break;
    case ENABLE:
        if ((val & ENABLED) && !(vga.dispi[ENABLE] & ENABLED)) {
            if (!(val & NOCLEARMEM)) {
                memset(vga.vram, 0, LFB_SIZE);
                if (vga.direct && vga.direct_len) memset(vga.direct, 0, vga.direct_len);
            }
            vga.dispi[X_OFFSET] = vga.dispi[Y_OFFSET] = 0;
        }
        vga.dispi[ENABLE] = val & (ENABLED | GETCAPS | LFB_ENABLED | NOCLEARMEM);
        break;
    case BANK:
        vga.dispi[BANK] = val % (LFB_SIZE >> 16);
        break;
    case VIRT_WIDTH:
        if (val >= vga.dispi[XRES]) {
            vga.dispi[index] = val;
            update_height();
        }
        break;
    case X_OFFSET: case Y_OFFSET:
        vga.dispi[index] = val;
        break;
    default: break;
    }
}

static void dac_next(uint8_t *index) {
    if (++vga.dac_component == 3) {
        vga.dac_component = 0;
        ++*index;
    }
}

static uint8_t port_read(unsigned port) {
    uint8_t *p = vga.ports;
    switch (port) {
    case 0x3c1: return vga.attr[p[0] & 31];
    case 0x3c2: return 0x10;
    case 0x3c5: return vga.seq[p[4]];
    case 0x3c7: return vga.dac_state;
    case 0x3c8: return vga.dac_write;
    case 0x3c9: {
        uint8_t part = vga.dac[vga.dac_read][vga.dac_component];
        dac_next(&vga.dac_read);
        return part;
    }
    case 0x3cc: return p[2];
    case 0x3cf: return vga.gc[p[0xe]];
    case 0x3d5: return vga.crtc[p[0x14]];
    case 0x3da:
        vga.attr_data = false;
        p[0x1a] ^= 0x09; /* display disable and vertical retrace */
        return p[0x1a];
    default: return p[port - 0x3c0];
    }
}

static void port_write(unsigned port, uint8_t val) {
    uint8_t *p = vga.ports;
    switch (port) {
    case 0x3c0:
        if (vga.attr_data) vga.attr[p[0] & 31] = val;
        else p[0] = val;
        vga.attr_data = !vga.attr_data;
        break;
    case 0x3c5: vga.seq[p[4]] = val; break;
    case 0x3c7: vga.dac_read = val; vga.dac_component = 0; vga.dac_state = 3; break;
    case 0x3c8: vga.dac_write = val; vga.dac_component = 0; vga.dac_state = 0; break;
    case 0x3c9:
        vga.dac[vga.dac_write][vga.dac_component] = val & 63;
        dac_next(&vga.dac_write);
        break;
    case 0x3cf: vga.gc[p[0xe]] = val; break;
    case 0x3d5: vga.crtc[p[0x14]] = val; break;
    case 0x3da: p[0xa] = val; break;
    default: p[port - 0x3c0] = val; break;
    }
}

static bool io_enabled(uint16_t port) {
    return vga.vram && (vga.pci[1] & PCI_IO) &&
           ((port >= DISPI_INDEX && port <= DISPI_ALT) || (port >= 0x3c0 && port <= 0x3df));
}

bool bm_bochs_vga_io_hit(uint16_t port) {
    bm_spin_lock(&lock);
    bool hit = io_enabled(port);
    bm_spin_unlock(&lock);
    return hit;
}

uint32_t bm_bochs_vga_io_read(uint16_t port, int size) {
    if (!io_size(size)) return 0;
    bm_spin_lock(&lock);
    uint32_t val = 0;
    if (io_enabled(port)) {
        if (port == DISPI_INDEX) val = vga.index;
        else if (port == DISPI_DATA || port == DISPI_ALT) val = dispi_read(vga.index);
        else for (int i = 0; i < size && port + i <= 0x3df; ++i)
            val |= (uint32_t)port_read(port + i) << (8 * i);
    }
    bm_spin_unlock(&lock);
    return size == 1 ? val & 0xff : val;
}

void bm_bochs_vga_io_write(uint16_t port, int size, uint32_t val) {
    if (!io_size(size)) return;
    bm_spin_lock(&lock);
    if (io_enabled(port)) {
        if (size == 1) val &= 0xff;
        if (port == DISPI_INDEX) vga.index = val;
        else if (port == DISPI_DATA || port == DISPI_ALT) dispi_write(vga.index, val);
        else for (int i = 0; i < size && port + i <= 0x3df; ++i)
            port_write(port + i, val >> (8 * i));
    }
    bm_spin_unlock(&lock);
}

/* BAR2 contains a byte-wide legacy port alias, 16-bit DISPI registers
 * and two 32-bit QEMU extension registers. */
static uint8_t reg_read(unsigned off) {
    if (off >= 0x400 && off < 0x420) return port_read(0x3c0 + off - 0x400);
    if (off >= 0x500 && off < 0x520)
        return dispi_read((off - 0x500) / 2) >> (8 * (off & 1));
    if (off >= 0x600 && off < 0x608)
        return (off < 0x604 ? 8U : vga.endian) >> (8 * (off & 3));
    return 0;
}

static void reg_write(unsigned off, int size, uint64_t val) {
    uint32_t endian = vga.endian;
    for (int i = 0; i < size; ++i, ++off, val >>= 8) {
        if (off >= 0x400 && off < 0x420) {
            port_write(0x3c0 + off - 0x400, val);
        } else if (off >= 0x500 && off < 0x500 + NUM_REGS * 2) {
            unsigned index = (off - 0x500) / 2;
            /* Apply a word atomically, especially on mode changes. */
            if (!(off & 1) && i + 1 < size) {
                dispi_write(index, val);
                ++i;
                ++off;
                val >>= 8;
            } else {
                unsigned shift = (off & 1) * 8;
                uint16_t word = vga.dispi[index] & ~(0xffU << shift);
                dispi_write(index, word | ((val & 0xff) << shift));
            }
        } else if (off >= 0x604 && off < 0x608) {
            unsigned shift = (off - 0x604) * 8;
            endian = (endian & ~(0xffU << shift)) | ((uint32_t)(val & 0xff) << shift);
        }
    }
    if (endian == ENDIAN_LE || endian == ENDIAN_BE) vga.endian = endian;
}

typedef enum { NONE, LFB, REGS, ROM } Region;

static Region decode(uint64_t gpa, unsigned size, unsigned *off) {
    if (!vga.vram || !(vga.pci[1] & PCI_MEM)) return NONE;
    uint32_t regs = vga.pci[0x18 / 4], rom = vga.pci[0x30 / 4];
    if (gpa - lfb_base() <= LFB_SIZE - size) {
        *off = gpa - lfb_base();
        return LFB;
    }
    if (gpa - regs <= REG_SIZE - size) {
        *off = gpa - regs;
        return REGS;
    }
    if ((rom & 1) && vga.rom && gpa - (rom & ~1U) <= ROM_SIZE - size) {
        *off = gpa - (rom & ~1U);
        return ROM;
    }
    return NONE;
}

static inline uint8_t *lfb_ptr(size_t off, size_t n) {
    if (vga.direct && off <= vga.direct_len && n <= vga.direct_len - off)
        return vga.direct + off;
    return vga.vram + off;
}

static inline uint8_t lfb_read_byte(size_t off) {
    if (vga.direct && off < vga.direct_len) return vga.direct[off];
    return vga.vram[off];
}

static inline void lfb_write_byte(size_t off, uint8_t b) {
    vga.vram[off] = b;
    if (vga.direct && off < vga.direct_len) vga.direct[off] = b;
}

bool bm_bochs_vga_transfer(uint64_t gpa, void *bytes, unsigned n, bool wr) {
    if (!n || n > 32) return false;
    bm_spin_lock(&lock);
    unsigned off;
    bool ok = decode(gpa, n, &off) == LFB;
    if (ok) {
        uint8_t *buf = bytes;
        if (wr) {
            for (unsigned i = 0; i < n; ++i) lfb_write_byte((size_t)off + i, buf[i]);
        } else {
            for (unsigned i = 0; i < n; ++i) buf[i] = lfb_read_byte((size_t)off + i);
        }
    }
    bm_spin_unlock(&lock);
    return ok;
}

bool bm_bochs_vga_mmio_hit(uint64_t gpa) {
    unsigned off;
    bm_spin_lock(&lock);
    bool hit = decode(gpa, 1, &off) != NONE;
    bm_spin_unlock(&lock);
    return hit;
}

uint64_t bm_bochs_vga_mmio_read(uint64_t gpa, int size) {
    if (size < 1 || size > 8) return 0;
    bm_spin_lock(&lock);
    unsigned off;
    Region region = decode(gpa, size, &off);
    uint64_t val = 0;
    for (int i = 0; i < size; ++i) {
        uint8_t byte = 0xff;
        if (region == LFB) byte = *lfb_ptr((size_t)off + i, 1);
        if (region == REGS) byte = reg_read(off + i);
        if (region == ROM) byte = vga.rom[off + i];
        val |= (uint64_t)byte << (8 * i);
    }
    bm_spin_unlock(&lock);
    return val;
}

void bm_bochs_vga_mmio_write(uint64_t gpa, int size, uint64_t val) {
    if (size < 1 || size > 8) return;
    bm_spin_lock(&lock);
    unsigned off;
    Region region = decode(gpa, size, &off);
    if (region == LFB) {
        for (int i = 0; i < size; ++i) {
            uint8_t b = (uint8_t)(val >> (8 * i));
            vga.vram[off + i] = b;
            if (vga.direct && (size_t)off + i < vga.direct_len)
                vga.direct[off + i] = b;
        }
    } else if (region == REGS) {
        reg_write(off, size, val);
    }
    bm_spin_unlock(&lock);
}

uint64_t bm_bochs_vga_lfb_gpa(void) {
    bm_spin_lock(&lock);
    uint64_t base = lfb_base();
    bm_spin_unlock(&lock);
    return base;
}

uint32_t bm_bochs_vga_lfb_size(void) {
    return LFB_SIZE;
}

uint8_t *bm_bochs_vga_vram_ptr(void) {
    bm_spin_lock(&lock);
    uint8_t *ptr = vga.direct ? vga.direct : vga.vram;
    bm_spin_unlock(&lock);
    return ptr;
}

void bm_bochs_vga_set_direct_vram(uint8_t *ptr, size_t len) {
    bm_spin_lock(&lock);
    if (len > LFB_SIZE) len = LFB_SIZE;
    if (ptr && len && vga.vram && ptr != vga.direct)
        memcpy(ptr, vga.vram, len);
    vga.direct = ptr;
    vga.direct_len = ptr ? len : 0;
    bm_spin_unlock(&lock);
}

static bool mode_valid(void) {
    const uint16_t *r = vga.dispi;
    return vga.vram && (r[ENABLE] & ENABLED) &&
           r[X_OFFSET] + r[XRES] <= r[VIRT_WIDTH] &&
           r[Y_OFFSET] + r[YRES] <= r[VIRT_HEIGHT];
}

bool bm_bochs_vga_mode(uint32_t *w, uint32_t *h, uint32_t *bpp) {
    bm_spin_lock(&lock);
    if (w) *w = vga.dispi[XRES];
    if (h) *h = vga.dispi[YRES];
    if (bpp) *bpp = vga.dispi[BPP];
    bool valid = mode_valid();
    bm_spin_unlock(&lock);
    return valid;
}

static uint32_t pixel(const uint8_t *p, unsigned bpp, bool be) {
    if (bpp == 8) {
        const uint8_t *rgb = vga.dac[*p & vga.ports[6]];
        return ((rgb[0] * 255 / 63) << 16) | ((rgb[1] * 255 / 63) << 8) | (rgb[2] * 255 / 63);
    }
    if (bpp == 15 || bpp == 16) {
        unsigned v = be ? (p[0] << 8) | p[1] : p[0] | (p[1] << 8);
        unsigned mask = bpp == 15 ? 31 : 63;
        unsigned r = (v >> (bpp - 5)) & 31, g = (v >> 5) & mask, b = v & 31;
        return ((r * 255 / 31) << 16) | ((g * 255 / mask) << 8) | (b * 255 / 31);
    }
    if (be) {
        if (bpp == 32) ++p;
        return (p[0] << 16) | (p[1] << 8) | p[2];
    }
    return (p[2] << 16) | (p[1] << 8) | p[0];
}

bool bm_bochs_vga_blit_fb(uint32_t *dst, uint32_t w, uint32_t h, uint32_t pitch) {
    if (!dst || !w || !h || pitch < w || (uint64_t)pitch * h > SIZE_MAX / 4) return false;
    bm_spin_lock(&lock);
    bool valid = mode_valid();
    if (valid) {
        const uint16_t *r = vga.dispi;
        unsigned bytes = bytes_per_pixel(), stride = r[VIRT_WIDTH] * bytes;
        size_t base_off = (size_t)r[Y_OFFSET] * stride + (size_t)r[X_OFFSET] * bytes;
        bool be = vga.endian == ENDIAN_BE;
        for (uint32_t y = 0; y < h; ++y) {
            size_t row_off = base_off + (size_t)(((uint64_t)y * r[YRES] / h) * stride);
            uint32_t *out = dst + (size_t)y * pitch;
            if (vga.direct && row_off + stride <= vga.direct_len) {
                const uint8_t *row = vga.direct + row_off;
                for (uint32_t x = 0; x < w; ++x)
                    out[x] = pixel(row + ((uint64_t)x * r[XRES] / w) * bytes, r[BPP], be);
            } else if (!vga.direct || row_off >= vga.direct_len) {
                const uint8_t *row = vga.vram + row_off;
                for (uint32_t x = 0; x < w; ++x)
                    out[x] = pixel(row + ((uint64_t)x * r[XRES] / w) * bytes, r[BPP], be);
            } else {
                for (uint32_t x = 0; x < w; ++x) {
                    size_t poff = row_off + (size_t)(((uint64_t)x * r[XRES] / w) * bytes);
                    uint8_t px[4] = {0, 0, 0, 0};
                    for (unsigned b = 0; b < bytes && poff + b < LFB_SIZE; ++b)
                        px[b] = lfb_read_byte(poff + b);
                    out[x] = pixel(px, r[BPP], be);
                }
            }
        }
    }
    bm_spin_unlock(&lock);
    return valid;
}
