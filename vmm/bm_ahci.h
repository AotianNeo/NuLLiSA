#pragma once
#include <stdint.h>
#include <stdbool.h>

#define BM_AHCI_BAR5_DEFAULT 0xFEBF0000ULL
#define BM_AHCI_BAR5_SIZE    0x2000ULL

void     bm_ahci_init(uint8_t *guest_ram, uint64_t guest_ram_size);
uint32_t bm_ahci_pci_read(uint32_t reg, int size);
void     bm_ahci_pci_write(uint32_t reg, int size, uint32_t val);
uint64_t bm_ahci_bar5_addr(void);
bool     bm_ahci_mmio_hit(uint64_t gpa);
uint64_t bm_ahci_mmio_read(uint64_t gpa, int size);
void     bm_ahci_mmio_write(uint64_t gpa, int size, uint64_t val);
bool     bm_ahci_irq_pending(void);
uint32_t bm_ahci_is(void);
void     bm_ahci_dump_stats(void);
