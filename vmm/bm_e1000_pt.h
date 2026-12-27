#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Dedicated 0000:01:00.0 -> 0:3.0, level GSI 10 (OR with other sources).
 * Init unbinds e1000e. Requires coherent, identity-mapped DMA, trusted guest,
 * and a private page-aligned arena of at least 256 KiB until shutdown.
 * Serialize lifecycle calls and initialize before generic PCI discovery. */
bool bm_e1000_pt_init(int dev_fd, uint8_t *ram, uint64_t ram_size, uint64_t ram_pa,
                      uint8_t *arena_va, uint64_t arena_pa, uint64_t arena_size);
bool bm_e1000_pt_reset(void);
void bm_e1000_pt_shutdown(void);
bool bm_e1000_pt_active(void);
bool bm_e1000_pt_host_bdf(uint32_t *dom, uint8_t *bus, uint8_t *dev, uint8_t *fn);
uint32_t bm_e1000_pt_pci_read(uint32_t reg, int size);
void bm_e1000_pt_pci_write(uint32_t reg, int size, uint32_t val);
bool bm_e1000_pt_mmio_hit(uint64_t gpa);
uint64_t bm_e1000_pt_mmio_read(uint64_t gpa, int size);
void bm_e1000_pt_mmio_write(uint64_t gpa, int size, uint64_t val);
bool bm_e1000_pt_io_hit(uint16_t port);
uint32_t bm_e1000_pt_io_read(uint16_t port, int size);
void bm_e1000_pt_io_write(uint16_t port, int size, uint32_t val);
void bm_e1000_pt_poll(void);
bool bm_e1000_pt_irq_pending(void);
void bm_e1000_pt_set_irq_notify(void (*fn)(void));
void bm_e1000_pt_dump_stats(void);
void bm_e1000_pt_set_ram_layout(uint64_t ram_bytes, uint64_t below_4g, bool packed_va);
void bm_e1000_pt_set_pci_state(uint16_t cmd_reg);
bool bm_e1000_pt_probe_host(int dev_fd, uint32_t *pci_id_out);
void bm_e1000_pt_reset_guest(void);
uint64_t bm_e1000_pt_reg_read(unsigned off, int size);
void bm_e1000_pt_reg_write(unsigned off, int size, uint64_t val);
uint32_t bm_e1000_pt_io_reg_read(unsigned off, int size);
void bm_e1000_pt_io_reg_write(unsigned off, int size, uint32_t val);
