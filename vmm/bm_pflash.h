#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BM_PFLASH_BASE     0xffc00000ULL
#define BM_PFLASH_SIZE     0x00400000U
#define BM_PFLASH_LOW_BASE 0x000c0000U
#define BM_PFLASH_LOW_SIZE 0x00040000U

/* Firmware images are copied on initialization. */
bool     bm_pflash_init_ovmf(const uint8_t *code_buf, size_t code_len,
                             const uint8_t *vars_buf, size_t vars_len);
bool     bm_pflash_init_seabios(const uint8_t *bios_buf, size_t bios_len);
void     bm_pflash_shutdown(void);
bool     bm_pflash_active(void);
bool     bm_pflash_is_ovmf(void);
bool     bm_pflash_is_seabios(void);
bool     bm_pflash_code_is_array(void);
bool     bm_pflash_vars_is_array(void);
bool     bm_pflash_vars_copy_sector(uint64_t gpa, void *dst_4k);
bool     bm_pflash_mmio_hit(uint64_t gpa);
bool     bm_pflash_array_read(uint64_t gpa, void *dst, size_t n);
uint64_t bm_pflash_read(uint64_t gpa, int size);
void     bm_pflash_write(uint64_t gpa, int size, uint64_t val);

/* Route shadowed accesses to guest RAM in the caller. low_rom_read
 * always reads the original ROM, including while shadowing is enabled. */
bool     bm_pflash_low_is_ram_read(uint64_t gpa);
bool     bm_pflash_low_is_ram_write(uint64_t gpa);
uint64_t bm_pflash_low_rom_read(uint64_t gpa, int size);
uint8_t  bm_pflash_pam_read(uint8_t reg);
void     bm_pflash_pam_write(uint8_t reg, uint8_t val);

/* Borrowed pointers until reinit/shutdown. Quiesce guest writes before
 * copying VARS for persistence. code_ptr returns the remaining ROM span. */
const uint8_t *bm_pflash_code_ptr(uint64_t gpa, size_t *len_out);
const uint8_t *bm_pflash_vars_data(size_t *len_out);
