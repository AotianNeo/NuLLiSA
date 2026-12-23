#pragma once
#include <stdint.h>
#include <stdbool.h>

#define BM_E1000_BAR0_DEFAULT 0xFEB00000ULL
#define BM_E1000_BAR0_SIZE    0x00020000ULL /* 128 KiB */
#define BM_E1000_BAR1_DEFAULT 0x0000C000U
#define BM_E1000_BAR1_SIZE    0x00000040U   /* 64 B I/O */

void     bm_e1000_init(uint8_t *ram, uint64_t ram_size, const uint8_t mac[6]);
void     bm_e1000_set_irq_notify(void (*fn)(void));
uint32_t bm_e1000_pci_read(uint32_t reg, int size);
void     bm_e1000_pci_write(uint32_t reg, int size, uint32_t val);
bool     bm_e1000_mmio_hit(uint64_t gpa);
uint64_t bm_e1000_mmio_read(uint64_t gpa, int size);
void     bm_e1000_mmio_write(uint64_t gpa, int size, uint64_t val);
bool     bm_e1000_io_hit(uint16_t port);
uint32_t bm_e1000_io_read(uint16_t port, int size);
void     bm_e1000_io_write(uint16_t port, int size, uint32_t val);
void     bm_e1000_poll(void);
bool     bm_e1000_irq_pending(void);
void     bm_e1000_dump_stats(void);
