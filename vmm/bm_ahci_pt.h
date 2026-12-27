#pragma once
#include <stdbool.h>
#include <stdint.h>

#define BM_AHCI_PT_GUEST_DEV 2U
#define BM_AHCI_PT_GSI 11U
#define BM_AHCI_PT_PORT_BYTES (1024U + 32U * 4096U)

/* Serialize lifecycle at the ExitBootServices boundary, after closing host
 * BlockIO and before guest PCI enumeration. Requires coherent identity DMA,
 * a dedicated host IRQ (MSI or exclusive INTx) and a private contiguous arena disjoint from guest RAM.
 * Ports 1..31, at most eight selected. Port zero is always reserved.
 * Register the notification callback before starting guest vCPUs. */
void bm_ahci_pt_set_ram_layout(uint64_t ram_bytes, uint64_t below_4g, bool packed_va);
void bm_ahci_pt_set_pci_state(uint16_t cmd_reg, bool msi_enabled);
bool bm_ahci_pt_probe_host(int fd);
bool bm_ahci_pt_init(int fd, uint8_t *ram, uint64_t ram_size, uint64_t ram_pa, uint8_t *arena_va,
                     uint64_t arena_pa, uint64_t arena_bytes, uint32_t expose_port_mask);
void bm_ahci_pt_reset_guest(void);
void bm_ahci_pt_shutdown(void);
bool bm_ahci_pt_active(void);
uint32_t bm_ahci_pt_port_mask(void);
uint32_t bm_ahci_pt_port_sig(unsigned port);
bool bm_ahci_pt_host_bdf(uint32_t *domain, uint8_t *bus, uint8_t *dev, uint8_t *fn);
uint32_t bm_ahci_pt_pci_read(uint32_t reg, int size);
void bm_ahci_pt_pci_write(uint32_t reg, int size, uint32_t val);
uint64_t bm_ahci_pt_bar5_addr(void);
bool bm_ahci_pt_mmio_hit(uint64_t gpa);
uint64_t bm_ahci_pt_mmio_read(uint64_t gpa, int size);
void bm_ahci_pt_mmio_write(uint64_t gpa, int size, uint64_t val);
uint64_t bm_ahci_pt_reg_read(unsigned off, int size);
void bm_ahci_pt_reg_write(unsigned off, int size, uint64_t val);
bool bm_ahci_pt_irq_pending(void);
void bm_ahci_pt_set_irq_notify(void (*notify)(void));
bool bm_ahci_pt_needs_poll(void);
void bm_ahci_pt_poll(void);
void bm_ahci_pt_bind_fast_issued(uint32_t *issued_arr);
void bm_ahci_pt_dump_stats(void);
