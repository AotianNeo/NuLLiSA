/* The OVMF CODE and VARS chips have independent Intel command state.
 * SeaBIOS uses a plain ROM with a second decode below 1 MiB. */
#include "bm_pflash.h"
#include "bm_lock.h"
#include <stdlib.h>
#include <string.h>

#define TOP        0x100000000ULL
#define LOW_TOP    0x100000U
#define SECTOR     4096U
#define BUF_SIZE   64U
#define SR_READY   0x80
#define SR_ERASE   0x20
#define SR_PROGRAM 0x10
#define SR_LOCKED  0x02

typedef enum { ARRAY, STATUS, QUERY, ID } ReadMode;
typedef enum { IDLE, PROGRAM, ERASE, BUFFER_COUNT, BUFFER_DATA, BUFFER_CONFIRM } Cycle;

typedef struct {
    uint8_t *data;
    size_t len;
    bool readonly;
    ReadMode mode;
    Cycle cycle;
    uint8_t status, cfi[0x40];
    size_t sector, line;
    unsigned remaining;
    uint8_t buffer[BUF_SIZE];
} Chip;

static BmSpinLock lock = PTHREAD_MUTEX_INITIALIZER;
static struct {
    enum { OFF, OVMF, SEABIOS } type;
    Chip code, vars;
    uint8_t pam[7];
} flash;

static void init_chip(Chip *chip, uint8_t *data, size_t len, bool readonly) {
    *chip = (Chip){ .data = data, .len = len, .readonly = readonly, .status = SR_READY };
    if (!len) return;
    uint8_t *q = chip->cfi;
    memcpy(q + 0x10, "QRY", 3);
    q[0x13] = 1;       /* Intel extended command set */
    q[0x15] = 0x31;
    q[0x1b] = 0x27;    /* Vcc 2.7 to 3.6 V */
    q[0x1c] = 0x36;
    q[0x1f] = 6;
    q[0x20] = 6;
    q[0x21] = 9;
    /* Split firmware images need not be powers of two. Describe the
     * enclosing address width, and give the actual erase geometry below. */
    for (size_t n = len - 1; n; n >>= 1) ++q[0x27];
    q[0x28] = 2;
    q[0x2a] = 6;       /* 2^6 bytes per write buffer */
    q[0x2c] = 1;
    size_t last = (len - 1) / SECTOR;
    q[0x2d] = last;
    q[0x2e] = last >> 8;
    q[0x2f] = SECTOR / 256;
    memcpy(q + 0x31, "PRI10", 5);
}

static void reset(void) {
    free(flash.code.data);
    free(flash.vars.data);
    memset(&flash, 0, sizeof(flash));
}

static bool load_images(const uint8_t *code, size_t code_len, const uint8_t *vars,
                        size_t vars_len, bool ovmf) {
    if (!code || !code_len || code_len > BM_PFLASH_SIZE ||
        vars_len > BM_PFLASH_SIZE - code_len) return false;
    if (ovmf && !vars_len) vars_len = BM_PFLASH_SIZE - code_len;
    uint8_t *rom = malloc(code_len);
    uint8_t *nv = vars_len ? malloc(vars_len) : NULL;
    if (!rom || (vars_len && !nv)) {
        free(rom);
        free(nv);
        return false;
    }
    memcpy(rom, code, code_len);
    if (vars_len) {
        if (vars) memcpy(nv, vars, vars_len);
        else memset(nv, 0xff, vars_len);
    }
    bm_spin_lock(&lock);
    reset();
    flash.type = ovmf ? OVMF : SEABIOS;
    init_chip(&flash.code, rom, code_len, true);
    init_chip(&flash.vars, nv, vars_len, false);
    bm_spin_unlock(&lock);
    return true;
}

bool bm_pflash_init_ovmf(const uint8_t *code, size_t code_len,
                         const uint8_t *vars, size_t vars_len) {
    return load_images(code, code_len, vars, vars_len, true);
}

bool bm_pflash_init_seabios(const uint8_t *bios, size_t len) {
    return load_images(bios, len, NULL, 0, false);
}

void bm_pflash_shutdown(void) {
    bm_spin_lock(&lock);
    reset();
    bm_spin_unlock(&lock);
}

bool bm_pflash_active(void) {
    bm_spin_lock(&lock);
    bool active = flash.type != OFF;
    bm_spin_unlock(&lock);
    return active;
}

bool bm_pflash_is_ovmf(void) {
    bm_spin_lock(&lock);
    bool ovmf = flash.type == OVMF;
    bm_spin_unlock(&lock);
    return ovmf;
}

bool bm_pflash_is_seabios(void) {
    bm_spin_lock(&lock);
    bool seabios = flash.type == SEABIOS;
    bm_spin_unlock(&lock);
    return seabios;
}

bool bm_pflash_code_is_array(void) {
    bm_spin_lock(&lock);
    bool arr = flash.type == OVMF && flash.code.mode == ARRAY;
    bm_spin_unlock(&lock);
    return arr;
}

bool bm_pflash_vars_is_array(void) {
    bm_spin_lock(&lock);
    bool arr = flash.type == OVMF && flash.vars.len > 0 && flash.vars.mode == ARRAY;
    bm_spin_unlock(&lock);
    return arr;
}

static Chip *high_chip(uint64_t gpa, size_t *offset);

bool bm_pflash_vars_copy_sector(uint64_t gpa, void *dst_4k) {
    bm_spin_lock(&lock);
    size_t off = 0;
    Chip *chip = high_chip(gpa, &off);
    bool ok = false;
    if (flash.type == OVMF && chip == &flash.vars) {
        size_t sec = off & ~(size_t)(SECTOR - 1);
        if (sec + SECTOR <= chip->len) {
            memcpy(dst_4k, chip->data + sec, SECTOR);
            ok = true;
        }
    }
    bm_spin_unlock(&lock);
    return ok;
}

static bool low_window(uint64_t gpa) {
    return gpa >= BM_PFLASH_LOW_BASE && gpa < LOW_TOP;
}

bool bm_pflash_mmio_hit(uint64_t gpa) {
    return (low_window(gpa) || (gpa >= BM_PFLASH_BASE && gpa < TOP)) && bm_pflash_active();
}

uint8_t bm_pflash_pam_read(uint8_t reg) {
    bm_spin_lock(&lock);
    uint8_t value = reg >= 0x59 && reg <= 0x5f ? flash.pam[reg - 0x59] : 0;
    bm_spin_unlock(&lock);
    return value;
}

void bm_pflash_pam_write(uint8_t reg, uint8_t val) {
    bm_spin_lock(&lock);
    if (flash.type != OFF && reg >= 0x59 && reg <= 0x5f)
        flash.pam[reg - 0x59] = val & (reg == 0x59 ? 0x30 : 0x33);
    bm_spin_unlock(&lock);
}

static unsigned pam_bits(uint64_t gpa) {
    if (!low_window(gpa)) return 0;
    if (gpa >= 0xf0000) return flash.pam[0] >> 4;
    unsigned block = (gpa - BM_PFLASH_LOW_BASE) >> 14;
    return (flash.pam[1 + block / 2] >> (4 * (block & 1))) & 3;
}

bool bm_pflash_low_is_ram_read(uint64_t gpa) {
    bm_spin_lock(&lock);
    bool ram = (pam_bits(gpa) & 1) != 0;
    bm_spin_unlock(&lock);
    return ram;
}

bool bm_pflash_low_is_ram_write(uint64_t gpa) {
    bm_spin_lock(&lock);
    bool ram = (pam_bits(gpa) & 2) != 0;
    bm_spin_unlock(&lock);
    return ram;
}

static const uint8_t *low_rom(uint64_t gpa) {
    if (flash.type != SEABIOS || !low_window(gpa) || LOW_TOP - gpa > flash.code.len)
        return NULL;
    return flash.code.data + (flash.code.len - (LOW_TOP - gpa));
}

const uint8_t *bm_pflash_code_ptr(uint64_t gpa, size_t *len_out) {
    bm_spin_lock(&lock);
    const uint8_t *ptr = NULL;
    size_t span = 0;
    if (gpa >= TOP - flash.code.len && gpa < TOP && flash.code.mode == ARRAY) {
        span = TOP - gpa;
        ptr = flash.code.data + (flash.code.len - span);
    } else if (!(pam_bits(gpa) & 1) && (ptr = low_rom(gpa))) {
        span = LOW_TOP - gpa;
        /* A direct instruction fetch must stop before any RAM shadow. */
        for (uint64_t next = (gpa | 0x3fff) + 1; next < LOW_TOP; next += 0x4000) {
            if (pam_bits(next) & 1) {
                span = next - gpa;
                break;
            }
        }
    }
    if (len_out) *len_out = span;
    bm_spin_unlock(&lock);
    return ptr;
}

const uint8_t *bm_pflash_vars_data(size_t *len_out) {
    bm_spin_lock(&lock);
    if (len_out) *len_out = flash.vars.len;
    const uint8_t *data = flash.vars.data;
    bm_spin_unlock(&lock);
    return data;
}

static Chip *high_chip(uint64_t gpa, size_t *offset) {
    uint64_t code_base = TOP - flash.code.len;
    uint64_t vars_base = code_base - flash.vars.len;
    if (gpa < vars_base || gpa >= TOP) return NULL;
    if (gpa >= code_base) {
        *offset = gpa - code_base;
        return &flash.code;
    }
    *offset = gpa - vars_base;
    return &flash.vars;
}

static uint8_t read_byte(uint64_t gpa) {
    if (low_window(gpa)) {
        const uint8_t *p = low_rom(gpa);
        return p ? *p : 0xff;
    }
    size_t off;
    Chip *chip = high_chip(gpa, &off);
    if (!chip) return 0xff;
    switch (chip->mode) {
    case STATUS: return chip->status;
    case QUERY:
        off %= SECTOR;
        return off < sizeof(chip->cfi) ? chip->cfi[off] : 0;
    case ID:
        off %= SECTOR;
        return off == 0 ? 0x89 : off == 1 ? 0x18 : 0;
    case ARRAY: return chip->data[off];
    }
    return 0xff;
}

uint64_t bm_pflash_low_rom_read(uint64_t gpa, int size) {
    if (size < 1 || size > 8) return 0;
    bm_spin_lock(&lock);
    uint64_t value = 0;
    for (int i = 0; i < size; ++i) {
        const uint8_t *p = low_rom(gpa + i);
        value |= (uint64_t)(p ? *p : 0xff) << (8 * i);
    }
    bm_spin_unlock(&lock);
    return value;
}

bool bm_pflash_array_read(uint64_t gpa, void *dst, size_t n) {
    bm_spin_lock(&lock);
    size_t off;
    Chip *chip = high_chip(gpa, &off);
    bool ok = chip && chip->mode == ARRAY && n <= chip->len - off;
    if (ok) memcpy(dst, chip->data + off, n);
    bm_spin_unlock(&lock);
    return ok;
}

uint64_t bm_pflash_read(uint64_t gpa, int size) {
    if (size < 1 || size > 8) return 0;
    bm_spin_lock(&lock);
    size_t off;
    Chip *chip = high_chip(gpa, &off);
    uint64_t value = 0;
    if (chip && chip->mode == ID && size >= 2) {
        /* x16 bus reads return the full Intel IDs. */
        off %= SECTOR;
        if (off == 0) value = 0x0089;
        if (off == 1 || off == 2) value = 0x8918;
    } else if (chip && chip->mode == STATUS) {
        value = chip->status;
    } else {
        for (int i = 0; i < size; ++i)
            value |= (uint64_t)read_byte(gpa + i) << (8 * i);
    }
    bm_spin_unlock(&lock);
    return value;
}

static void finish(Chip *chip, uint8_t errors) {
    chip->cycle = IDLE;
    chip->mode = STATUS;
    chip->status = SR_READY | errors;
}

static void command(Chip *chip, size_t off, uint8_t cmd) {
    chip->sector = off & ~(size_t)(SECTOR - 1);
    switch (cmd) {
    case 0x00: chip->mode = ARRAY; break;
    case 0x98: chip->mode = QUERY; break;
    case 0x90: chip->mode = ID; break;
    case 0x70: chip->mode = STATUS; break;
    case 0x50: chip->cycle = IDLE; chip->status = 0; chip->mode = ARRAY; break;
    case 0x10: case 0x40:
        chip->cycle = PROGRAM;
        chip->mode = STATUS;
        break;
    case 0x20:
        chip->cycle = ERASE;
        chip->mode = STATUS;
        break;
    case 0xe8:
        chip->cycle = BUFFER_COUNT;
        chip->mode = STATUS;
        chip->status = SR_READY;
        break;
    default: finish(chip, SR_PROGRAM | SR_ERASE); break;
    }
}

static void chip_write(Chip *chip, size_t off, unsigned size, uint64_t val) {
    uint8_t cmd = val;
    size_t sector = off & ~(size_t)(SECTOR - 1);
    if (size > chip->len - off) {
        finish(chip, SR_PROGRAM);
        return;
    }
    /* Read Array cancels a pending setup or confirm. In a data cycle
     * 0xff is payload and must still consume one write. */
    if (cmd == 0xff && chip->cycle != PROGRAM && chip->cycle != BUFFER_DATA) {
        chip->cycle = IDLE;
        chip->mode = ARRAY;
        return;
    }
    switch (chip->cycle) {
    case IDLE:
        command(chip, off, cmd);
        break;
    case PROGRAM:
        if (chip->readonly) {
            finish(chip, SR_LOCKED | SR_PROGRAM);
            break;
        }
        /* Programming can only clear bits. A new command can follow
         * immediately even though the read side still reports status. */
        for (unsigned i = 0; i < size; ++i) chip->data[off + i] &= val >> (8 * i);
        finish(chip, 0);
        break;
    case ERASE:
        if (cmd != 0xd0 || sector != chip->sector) {
            finish(chip, SR_ERASE | SR_PROGRAM);
        } else if (chip->readonly) {
            finish(chip, SR_LOCKED | SR_ERASE);
        } else {
            size_t left = chip->len - sector;
            memset(chip->data + sector, 0xff, left < SECTOR ? left : SECTOR);
            finish(chip, 0);
        }
        break;
    case BUFFER_COUNT:
        if (cmd >= BUF_SIZE || sector != chip->sector) {
            finish(chip, SR_PROGRAM);
            break;
        }
        chip->remaining = cmd + 1;
        chip->line = SIZE_MAX;
        memset(chip->buffer, 0xff, sizeof(chip->buffer));
        chip->cycle = BUFFER_DATA;
        break;
    case BUFFER_DATA:
        if (chip->line == SIZE_MAX) chip->line = off & ~(size_t)(BUF_SIZE - 1);
        if (sector != chip->sector || off < chip->line || off + size > chip->line + BUF_SIZE) {
            finish(chip, SR_PROGRAM);
            break;
        }
        for (unsigned i = 0; i < size; ++i)
            chip->buffer[off - chip->line + i] &= val >> (8 * i);
        if (!--chip->remaining) chip->cycle = BUFFER_CONFIRM;
        break;
    case BUFFER_CONFIRM:
        if (cmd != 0xd0 || sector != chip->sector) {
            finish(chip, SR_PROGRAM | SR_ERASE);
        } else if (chip->readonly) {
            finish(chip, SR_LOCKED | SR_PROGRAM);
        } else {
            for (size_t i = 0; i < BUF_SIZE && chip->line + i < chip->len; ++i)
                chip->data[chip->line + i] &= chip->buffer[i];
            finish(chip, 0);
        }
        break;
    }
}

void bm_pflash_write(uint64_t gpa, int size, uint64_t val) {
    if (size < 1 || size > 8) return;
    bm_spin_lock(&lock);
    size_t off;
    Chip *chip = high_chip(gpa, &off);
    if (chip && flash.type == OVMF) chip_write(chip, off, size, val);
    bm_spin_unlock(&lock);
}
