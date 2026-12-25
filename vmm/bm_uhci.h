#pragma once
#include <stdbool.h>
#include <stdint.h>

#define BM_UHCI_BAR4_DEFAULT 0xC040U
#define BM_UHCI_BAR4_SIZE    32U
#define BM_UHCI_GSI          5U

void bm_uhci_init(uint8_t *ram, uint64_t ram_size);
bool bm_uhci_ready(void);
bool bm_uhci_configured(void);
bool bm_uhci_enumerating(void);

uint32_t bm_uhci_pci_read(uint32_t reg, int size);
void bm_uhci_pci_write(uint32_t reg, int size, uint32_t val);

bool bm_uhci_io_hit(uint16_t port);
uint32_t bm_uhci_io_read(uint16_t port, int size);
void bm_uhci_io_write(uint16_t port, int size, uint32_t val);

void bm_uhci_seed_abs(uint16_t x, uint16_t y);
bool bm_uhci_mouse_abs(uint8_t buttons, uint16_t x, uint16_t y, int8_t wheel);
void bm_uhci_poll(void);
bool bm_uhci_irq_pending(void);
void bm_uhci_dump_stats(void);
