#pragma once
#include <stdint.h>
#include <stdbool.h>

#define BM_HOST_HDA_BAR0      0x14008000ULL
#define BM_HDA_BAR0_DEFAULT   0xFEBF4000ULL
#define BM_HDA_BAR0_SIZE      0x00004000ULL /* 16 KiB */

bool     bm_hda_init(uint8_t *ram, uint64_t ram_size, uint64_t ram_pa);
bool     bm_hda_guest_parked(void);
bool     bm_hda_ready(void);
uint32_t bm_hda_pci_read(uint32_t reg, int size);
void     bm_hda_pci_write(uint32_t reg, int size, uint32_t val);
bool     bm_hda_mmio_hit(uint64_t gpa);
uint64_t bm_hda_mmio_read(uint64_t gpa, int size);
void     bm_hda_mmio_write(uint64_t gpa, int size, uint64_t val);
void     bm_hda_poll(void);
bool     bm_hda_irq_pending(void);
void     bm_hda_set_irq_notify(void (*fn)(void));
void     bm_hda_dump_stats(void);
