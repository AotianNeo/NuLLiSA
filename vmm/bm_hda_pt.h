#pragma once
#include <stdint.h>
#include <stdbool.h>
void bm_hda_pt_set_ram_layout(uint64_t ram_bytes, uint64_t below_4g, bool packed_va);
bool bm_hda_pt_probe_host(int fd, uint32_t *pci_id_out);
bool bm_hda_pt_init(int fd, uint8_t *ram, uint64_t size, uint64_t pa, uint8_t *arena,
                    uint64_t arena_pa, uint64_t bytes, void (*notify)(void));
void bm_hda_pt_reset_guest(void);
uint32_t bm_hda_pt_pci_id(void);
bool bm_hda_pt_active(void);
uint64_t bm_hda_pt_read(unsigned off, int size);
void bm_hda_pt_write(unsigned off, int size, uint64_t val);
bool bm_hda_pt_irq_pending(void);
void bm_hda_pt_dump_stats(void);
void bm_hda_shutdown(void);
