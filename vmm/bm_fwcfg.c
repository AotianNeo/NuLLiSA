/* QEMU fw_cfg v2. Port values are little-endian, directory and DMA fields
 * are big-endian. The selector and cursor are shared by PIO and DMA. */
#include "bm_fwcfg.h"
#include "bm_lock.h"
#include "bm_ram_map.h"
#include <endian.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    uint8_t *data;
    uint32_t len;
    bool owned, writable;
    bm_fwcfg_write_cb_t write_cb;
    void *opaque;
} Entry;

typedef struct {
    uint32_t size;
    uint16_t select, reserved;
    char name[56];
} FileRecord;
_Static_assert(sizeof(FileRecord) == 64, "fw_cfg directory entry");

typedef struct {
    uint32_t count;
    FileRecord files[];
} Directory;

static BmSpinLock lock = PTHREAD_MUTEX_INITIALIZER;
static struct {
    uint8_t *ram;
    uint64_t low, high;
    Entry standard[FW_CFG_FILE_FIRST];
    uint64_t values[FW_CFG_FILE_FIRST];
    Entry *files;
    Directory *dir;
    uint32_t count, capacity;
    uint16_t selector;
    uint32_t offset;
    uint8_t dma_addr[8], ramfb_wire[28];
    BmRamfbCfg fb;
} cfg;

static uint32_t get_be32(const uint8_t *p) {
    uint32_t n;
    memcpy(&n, p, sizeof(n));
    return be32toh(n);
}

static uint64_t get_be64(const uint8_t *p) {
    uint64_t n;
    memcpy(&n, p, sizeof(n));
    return be64toh(n);
}

static uint8_t *guest_ptr(uint64_t gpa, uint64_t len) {
    if (!cfg.ram || !len ||
        bm_gpa_range_contiguous_len(gpa, len, cfg.low, cfg.high) != len)
        return NULL;
    return cfg.ram + bm_gpa_to_ram_off(gpa, cfg.low, cfg.high);
}

static void set_value(uint16_t key, uint64_t value, uint32_t len) {
    cfg.values[key] = htole64(value);
    cfg.standard[key] = (Entry){ .data = (uint8_t *)&cfg.values[key], .len = len };
}

/* Keep selectors stable for callers, sorting only the wire directory. */
static uint16_t add_file(const char *name, Entry entry) {
    if (!cfg.standard[FW_CFG_ID].data || !name || !*name ||
        strlen(name) >= sizeof(((FileRecord *)0)->name) || (!entry.data && entry.len))
        return 0;

    uint32_t pos = 0;
    for (; pos < cfg.count; ++pos) {
        int cmp = strcmp(name, cfg.dir->files[pos].name);
        if (!cmp) return 0;
        if (cmp < 0) break;
    }
    if (cfg.count == cfg.capacity) {
        /* Bits 14 and 15 of selectors are reserved for fw_cfg flags. */
        if (cfg.count >= 0x4000 - FW_CFG_FILE_FIRST) return 0;
        uint32_t cap = cfg.capacity ? cfg.capacity * 2 : 16;
        if (cap > 0x4000 - FW_CFG_FILE_FIRST) cap = 0x4000 - FW_CFG_FILE_FIRST;
        Entry *files = realloc(cfg.files, cap * sizeof(Entry));
        if (!files) return 0;
        cfg.files = files;
        Directory *dir = realloc(cfg.dir, sizeof(Directory) + cap * sizeof(FileRecord));
        if (!dir) return 0;
        cfg.dir = dir;
        cfg.capacity = cap;
    }
    uint16_t key = FW_CFG_FILE_FIRST + cfg.count;
    FileRecord *record = &cfg.dir->files[pos];
    memmove(record + 1, record, (cfg.count - pos) * sizeof(*record));
    *record = (FileRecord){ .size = htobe32(entry.len), .select = htobe16(key) };
    strcpy(record->name, name);
    cfg.files[cfg.count++] = entry;
    cfg.dir->count = htobe32(cfg.count);
    cfg.standard[FW_CFG_FILE_DIR] = (Entry){
        .data = (uint8_t *)cfg.dir, .len = sizeof(Directory) + cfg.count * sizeof(*record)
    };
    return key;
}

uint16_t bm_fwcfg_add_file_cb(const char *name, void *buf, uint32_t len, bool writable,
                              bm_fwcfg_write_cb_t write_cb, void *opaque) {
    bm_spin_lock(&lock);
    uint16_t key = add_file(name, (Entry){ .data = buf, .len = len, .writable = writable,
                                           .write_cb = write_cb, .opaque = opaque });
    bm_spin_unlock(&lock);
    return key;
}

uint16_t bm_fwcfg_add_file(const char *name, const void *data, uint32_t len) {
    if (!data && len) return 0;
    uint8_t *copy = len ? malloc(len) : NULL;
    if (len && !copy) return 0;
    if (len) memcpy(copy, data, len);
    bm_spin_lock(&lock);
    uint16_t key = add_file(name, (Entry){ .data = copy, .len = len, .owned = true });
    bm_spin_unlock(&lock);
    if (!key) free(copy);
    return key;
}

/* DRM fourcc codes, with little-endian pixels in guest RAM. */
#define XR24 0x34325258U
#define AR24 0x34325241U
#define XB24 0x34324258U
#define RG16 0x36314752U
#define RG24 0x34324752U

static unsigned pixel_size(uint32_t fourcc) {
    switch (fourcc) {
    case XR24: case AR24: case XB24: return 4;
    case RG16: return 2;
    case RG24: return 3;
    default: return 0;
    }
}

static void ramfb_write(void *opaque, uint32_t offset, uint32_t len) {
    const uint8_t *p = opaque;
    if (offset + len != sizeof(cfg.ramfb_wire)) return;
    cfg.fb = (BmRamfbCfg){
        .addr = get_be64(p), .fourcc = get_be32(p + 8), .flags = get_be32(p + 12),
        .width = get_be32(p + 16), .height = get_be32(p + 20), .stride = get_be32(p + 24)
    };
    uint64_t row = (uint64_t)cfg.fb.width * pixel_size(cfg.fb.fourcc);
    if (!row || row > UINT32_MAX || !cfg.fb.height) return;
    if (!cfg.fb.stride) cfg.fb.stride = row;
    if (cfg.fb.stride < row) return;
    uint64_t span = (uint64_t)(cfg.fb.height - 1) * cfg.fb.stride + row;
    cfg.fb.configured = guest_ptr(cfg.fb.addr, span) != NULL;
}

static void reset(void) {
    for (uint32_t i = 0; i < cfg.count; ++i)
        if (cfg.files[i].owned) free(cfg.files[i].data);
    free(cfg.files);
    free(cfg.dir);
    memset(&cfg, 0, sizeof(cfg));
}

bool bm_fwcfg_init(uint8_t *ram, uint64_t ram_size, uint16_t ncpus, uint16_t max_cpus) {
    bm_spin_lock(&lock);
    reset();
    cfg.ram = ram;
    cfg.low = bm_low(ram_size);
    cfg.high = bm_high(ram_size);
    set_value(FW_CFG_SIGNATURE, 0x554d4551, 4);
    set_value(FW_CFG_ID, 3, 4);
    set_value(FW_CFG_RAM_SIZE, cfg.low + cfg.high, 8);
    set_value(FW_CFG_NOGRAPHIC, 0, 2);
    set_value(FW_CFG_NB_CPUS, ncpus, 2);
    set_value(FW_CFG_BOOT_DEVICE, 'c', 2);
    set_value(FW_CFG_NUMA, 0, 8);
    set_value(FW_CFG_IRQ0_OVERRIDE, 1, 4);
    set_value(FW_CFG_MAX_CPUS, max_cpus, 2);
    bool ok = add_file("etc/ramfb", (Entry){
        .data = cfg.ramfb_wire, .len = sizeof(cfg.ramfb_wire), .writable = true,
        .write_cb = ramfb_write, .opaque = cfg.ramfb_wire
    }) != 0;
    if (!ok) reset();
    bm_spin_unlock(&lock);
    return ok;
}

void bm_fwcfg_shutdown(void) {
    bm_spin_lock(&lock);
    reset();
    bm_spin_unlock(&lock);
}

void bm_fwcfg_set_boot_device(uint16_t dev) {
    bm_spin_lock(&lock);
    set_value(FW_CFG_BOOT_DEVICE, dev, 2);
    bm_spin_unlock(&lock);
}

void bm_fwcfg_set_nographic(uint16_t val) {
    bm_spin_lock(&lock);
    set_value(FW_CFG_NOGRAPHIC, val, 2);
    bm_spin_unlock(&lock);
}

static Entry *current(void) {
    if (cfg.selector < FW_CFG_FILE_FIRST) return &cfg.standard[cfg.selector];
    uint32_t index = cfg.selector - FW_CFG_FILE_FIRST;
    return index < cfg.count ? &cfg.files[index] : NULL;
}

static void select_entry(uint16_t key) {
    cfg.selector = key;
    cfg.offset = 0;
}

static bool write_entry(Entry *e, const uint8_t *src, uint32_t len) {
    if (!e || !e->writable || len > e->len - cfg.offset) return false;
    memmove(e->data + cfg.offset, src, len);
    if (e->write_cb) e->write_cb(e->opaque, cfg.offset, len);
    cfg.offset += len;
    return true;
}

static bool transfer(uint32_t control, uint32_t len, uint64_t addr) {
    uint16_t op = control & 0xffff;
    if (op & FW_CFG_DMA_CTL_SELECT) {
        select_entry(control >> 16);
        op &= ~FW_CFG_DMA_CTL_SELECT;
    }
    if (!op) return true;
    if (op != FW_CFG_DMA_CTL_READ && op != FW_CFG_DMA_CTL_SKIP &&
        op != FW_CFG_DMA_CTL_WRITE) return false;
    if (!len) return true;

    Entry *e = current();
    uint32_t avail = e ? e->len - cfg.offset : 0;
    uint32_t n = len < avail ? len : avail;
    if (op != FW_CFG_DMA_CTL_SKIP) {
        uint8_t *data = guest_ptr(addr, len);
        if (!data) return false;
        if (op == FW_CFG_DMA_CTL_WRITE) return write_entry(e, data, len);
        if (n) memmove(data, e->data + cfg.offset, n);
        if (len > n) memset(data + n, 0, len - n);
    }
    cfg.offset += n;
    return true;
}

static void run_dma(uint64_t addr) {
    uint8_t *desc = guest_ptr(addr, 16);
    bool ok = desc && transfer(get_be32(desc), get_be32(desc + 4), get_be64(desc + 8));
    uint32_t status = htobe32(ok ? 0 : FW_CFG_DMA_CTL_ERROR);
    if (!desc) desc = guest_ptr(addr, sizeof(status));
    if (desc) {
        __atomic_thread_fence(__ATOMIC_RELEASE);
        memcpy(desc, &status, sizeof(status));
    }
}

bool bm_fwcfg_io_hit(uint16_t port) {
    return port == FW_CFG_PORT_SEL || port == FW_CFG_PORT_DATA ||
           (port >= FW_CFG_PORT_DMA && port < FW_CFG_PORT_DMA + 8);
}

static bool dma_port(uint16_t port, int size) {
    return (size == 1 || size == 2 || size == 4) &&
           port >= FW_CFG_PORT_DMA && port + size <= FW_CFG_PORT_DMA + 8;
}

uint32_t bm_fwcfg_io_read(uint16_t port, int size) {
    uint32_t value = 0;
    bm_spin_lock(&lock);
    if (port == FW_CFG_PORT_DATA && size == 1) {
        Entry *e = current();
        if (e && cfg.offset < e->len) value = e->data[cfg.offset++];
    } else if (dma_port(port, size)) {
        const char *p = &"QEMU CFG"[port - FW_CFG_PORT_DMA];
        for (int i = 0; i < size; ++i) value |= (uint32_t)p[i] << (8 * i);
    }
    bm_spin_unlock(&lock);
    return value;
}

void bm_fwcfg_io_write(uint16_t port, int size, uint32_t val) {
    bm_spin_lock(&lock);
    if (port == FW_CFG_PORT_SEL && size == 2) {
        select_entry(val);
    } else if (port == FW_CFG_PORT_DATA && size == 1) {
        uint8_t byte = val;
        write_entry(current(), &byte, 1);
    } else if (dma_port(port, size)) {
        int off = port - FW_CFG_PORT_DMA;
        if (off == 0 && size == 4) memset(cfg.dma_addr + 4, 0, 4);
        for (int i = 0; i < size; ++i) cfg.dma_addr[off + i] = val >> (8 * i);
        if (off + size == 8) {
            run_dma(get_be64(cfg.dma_addr));
            memset(cfg.dma_addr, 0, sizeof(cfg.dma_addr));
        }
    }
    bm_spin_unlock(&lock);
}

bool bm_fwcfg_get_ramfb(BmRamfbCfg *out) {
    bm_spin_lock(&lock);
    if (out) *out = cfg.fb;
    bool ready = cfg.fb.configured;
    bm_spin_unlock(&lock);
    return ready;
}

static uint32_t ramfb_pixel(const uint8_t *p, uint32_t fourcc) {
    if (fourcc == RG16) {
        unsigned v = p[0] | (p[1] << 8);
        unsigned r = v >> 11, g = (v >> 5) & 63, b = v & 31;
        return ((r * 255 / 31) << 16) | ((g * 255 / 63) << 8) | (b * 255 / 31);
    }
    if (fourcc == XB24) return (p[0] << 16) | (p[1] << 8) | p[2];
    return (p[2] << 16) | (p[1] << 8) | p[0];
}

bool bm_fwcfg_blit_ramfb(uint32_t *dst, uint32_t w, uint32_t h, uint32_t pitch) {
    if (!dst || !w || !h || pitch < w || (uint64_t)pitch * h > SIZE_MAX / 4) return false;
    bm_spin_lock(&lock);
    BmRamfbCfg fb = cfg.fb;
    if (fb.configured) {
        unsigned bytes = pixel_size(fb.fourcc);
        const uint8_t *base = guest_ptr(fb.addr, 1); /* full span checked on configuration */
        if (fb.width == w && fb.height == h && (fb.fourcc == XR24 || fb.fourcc == AR24)) {
            if (fb.stride == (uint64_t)pitch * 4U) {
                memcpy(dst, base, (size_t)h * fb.stride);
            } else {
                for (uint32_t y = 0; y < h; ++y)
                    memcpy(dst + (size_t)y * pitch, base + (size_t)y * fb.stride, (size_t)w * 4U);
            }
        } else {
            for (uint32_t y = 0; y < h; ++y) {
                const uint8_t *row = base + ((uint64_t)y * fb.height / h) * fb.stride;
                uint32_t *out = dst + (size_t)y * pitch;
                for (uint32_t x = 0; x < w; ++x)
                    out[x] = ramfb_pixel(row + ((uint64_t)x * fb.width / w) * bytes, fb.fourcc);
            }
        }
    }
    bm_spin_unlock(&lock);
    return fb.configured;
}
