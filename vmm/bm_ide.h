#pragma once
#include <stdbool.h>
#include <stdint.h>
void bm_ide_init(uint8_t *ram, uint64_t bytes);
bool bm_ide_enabled(void);
uint32_t bm_ide_irq_mask(void);
void bm_ide_ack_edge(int index);
uint32_t bm_ide_config(unsigned reg, int size, bool write, uint32_t value);
bool bm_ide_io(uint16_t port, int size, bool write, uint32_t *value);
