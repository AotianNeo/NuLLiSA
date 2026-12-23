#pragma once
#include <stdint.h>
#include <stdbool.h>
bool bm_hda_pt_init(int fd, uint8_t *ram, uint64_t size, uint64_t pa, uint8_t *arena,
                    uint64_t arena_pa, uint64_t bytes, void (*notify)(void));
uint32_t bm_hda_pt_pci_id(void);
bool bm_hda_pt_active(void);
uint64_t bm_hda_pt_read(unsigned off, int size);
void bm_hda_pt_write(unsigned off, int size, uint64_t val);
bool bm_hda_pt_irq_pending(void);
void bm_hda_pt_dump_stats(void);
void bm_hda_shutdown(void);
