#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BM_BOCHS_VGA_DEFAULT_DEV  5
#define BM_BOCHS_VGA_BAR0_DEFAULT 0xfd000000U
#define BM_BOCHS_VGA_BAR0_SIZE    0x01000000U
#define BM_BOCHS_VGA_BAR2_DEFAULT 0xfeb80000U
#define BM_BOCHS_VGA_BAR2_SIZE    0x00001000U
#define BM_BOCHS_VGA_ROM_SIZE     0x00010000U

/* Slot zero selects the default slot. The optional ROM is copied. */
bool     bm_bochs_vga_init(uint8_t pci_dev, const uint8_t *rom_buf, size_t rom_len);
void     bm_bochs_vga_shutdown(void);
bool     bm_bochs_vga_active(void);
bool     bm_bochs_vga_pci_hit(uint8_t bus, uint8_t dev, uint8_t fn);
uint32_t bm_bochs_vga_pci_read(uint32_t reg, int size);
void     bm_bochs_vga_pci_write(uint32_t reg, int size, uint32_t val);
bool     bm_bochs_vga_io_hit(uint16_t port);
uint32_t bm_bochs_vga_io_read(uint16_t port, int size);
void     bm_bochs_vga_io_write(uint16_t port, int size, uint32_t val);
bool     bm_bochs_vga_mmio_hit(uint64_t gpa);
uint64_t bm_bochs_vga_mmio_read(uint64_t gpa, int size);
void     bm_bochs_vga_mmio_write(uint64_t gpa, int size, uint64_t val);
bool bm_bochs_vga_transfer(uint64_t gpa, void *bytes, unsigned n, bool wr);
uint64_t bm_bochs_vga_lfb_gpa(void);
uint32_t bm_bochs_vga_lfb_size(void);
/* Borrowed until shutdown/reinit. Synchronize direct accesses with blits. */
uint8_t *bm_bochs_vga_vram_ptr(void);
void     bm_bochs_vga_set_direct_vram(uint8_t *ptr, size_t len);
bool     bm_bochs_vga_mode(uint32_t *w, uint32_t *h, uint32_t *bpp);
bool     bm_bochs_vga_blit_fb(uint32_t *dst_fb, uint32_t fb_w, uint32_t fb_h, uint32_t dst_pitch_px);
