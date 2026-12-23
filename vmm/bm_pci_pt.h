#pragma once
#include <stdbool.h>
#include <stdint.h>

/*
 * bm_pci_pt.h — Host PCI auto-discovery and safe BAR MMIO passthrough engine
 * for ChimeraVM-Linux (/dev/chimeravm CHIMERA_IOC_SCAN_PCI / PCI_CFG / MAP_BAR).
 *
 * Guest PCI slots start at 0:5.0 (avoiding 0:0.0 440FX, 0:1.0 PIIX3,
 * 0:2.0 AHCI, 0:3.0 E1000, 0:4.0 UHCI, 0:4.1 HDA).
 * Guest BAR GPA windows reside inside [0xE0000000, 0xF0000000), below 4 GiB
 * and strictly disjoint from RAM/FB (0xFD000000), E1000 (0xFEB00000),
 * AHCI (0xFEBF0000), HDA (0xFEBF4000), IOAPIC (0xFEC00000), LAPIC (0xFEE00000).
 */

#define BM_PCI_PT_GPA_BASE  0xE0000000ULL
#define BM_PCI_PT_GPA_LIMIT 0xF0000000ULL
#define BM_PCI_PT_FIRST_DEV 5U

/* Register an explicit opt-in host PCI device ("B:D.F" or "DDDD:BB:DD.F").
 * Must be called before bm_pci_pt_init(). Safe to call multiple times. */
void     bm_pci_pt_add_optin(const char *bdf);

/* Exclude a host BDF handled by a dedicated passthrough engine (e.g. bm_svga3_pt).
 * Must be called before bm_pci_pt_init(). */
void     bm_pci_pt_exclude_bdf(uint32_t domain, uint8_t bus, uint8_t dev, uint8_t fn);

/* Reserve a GPA aperture [lo, hi) owned by a dedicated passthrough engine. */
void     bm_pci_pt_reserve_gpa(uint64_t lo, uint64_t hi);

/* Scan all host PCI devices via CHIMERA_IOC_SCAN_PCI, log full inventory,
 * and map eligible unbound (or explicitly opted-in) MMIO BARs. */
void     bm_pci_pt_init(int dev_fd, uint8_t *ram, uint64_t ram_size, uint64_t ram_pa);

/* PCI config space dispatch for assigned virtual slots (0:5.0+). */
bool     bm_pci_pt_pci_hit(uint8_t bus, uint8_t dev, uint8_t fn);
uint32_t bm_pci_pt_pci_read(uint8_t bus, uint8_t dev, uint8_t fn, uint32_t reg, int size);
void     bm_pci_pt_pci_write(uint8_t bus, uint8_t dev, uint8_t fn, uint32_t reg, int size, uint32_t val);

/* BAR MMIO dispatch for mapped host BAR windows inside [0xE0000000, 0xF0000000). */
bool     bm_pci_pt_mmio_hit(uint64_t gpa);
uint64_t bm_pci_pt_mmio_read(uint64_t gpa, int size);
void     bm_pci_pt_mmio_write(uint64_t gpa, int size, uint64_t val);

/* Diagnostics & active slot count. */
void     bm_pci_pt_dump_stats(void);
int      bm_pci_pt_slot_count(void);
