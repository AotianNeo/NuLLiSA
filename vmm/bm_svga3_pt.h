#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "../kmod/bm_svga_port.h"

void bm_svga3_bind_selector(BmSvgaSelector *s);
void bm_svga3_selector_cpu(unsigned cpu);

/*
 * bm_svga3_pt.h — WHQL-clean SVGA2 (15ad:0405, SUBSYS_040515AD, REV_00) facade
 * over real VMware Fusion ARM64 SVGA3 (15ad:0406) hardware passthrough with
 * shadow GPA->HPA translation (zero IOMMU/SMMU, zero INF edits, zero testsigning).
 *
 * Guest PCI slot: 0:5.0 (INTA# -> GSI 10, matches DSDT _PRT).
 *   BAR0 (0x10): 16 B I/O ports (default 0xD000..0xD00F, INDEX/VALUE/BIOS/IRQSTATUS)
 *   BAR1 (0x14): 128 MiB 32-bit pref MEM -> real SVGA3 BAR2 WC VRAM (0xE8000000..0xEFFFFFFF)
 *   BAR2 (0x18): 2 MiB 32-bit MEM -> virtual RAM-backed FIFO (0xE0000000..0xE01FFFFF)
 *
 * BM_SVGA3_BAR0_GPA/MAX and BM_SVGA3_BAR2_GPA/MAX alias the two guest MEM windows
 * so existing chimeravm_vmm.c bm_pci_pt_reserve_gpa() calls reserve them verbatim.
 */

#define BM_SVGA3_GUEST_DEV     5U
#define BM_SVGA3_GUEST_GSI     16U
#define BM_SVGA2_IO_BASE       0xD000U
#define BM_SVGA2_IO_SIZE       0x0010U
#define BM_SVGA2_FIFO_SIZE     0x00200000U /* 2 MiB virtual FIFO */
#define BM_SVGA3_BAR0_GPA      0xE0000000ULL /* Virtual FIFO aperture (PCI BAR2) */
#define BM_SVGA3_BAR0_MAX      0x00200000ULL
#define BM_SVGA3_BAR2_GPA      0xE8000000ULL /* Real SVGA3 VRAM aperture (PCI BAR1) */
#define BM_SVGA3_BAR2_MAX      0x08000000ULL

/* Unbind host vmwgfx (CHIMERA_BAR_MAP_F_ALLOW_GPU_UNBIND | F_BUS_MASTER),
 * map real SVGA3 BAR0/BAR2, keep HW at SVGA_ID_3, expose 15ad:0405 facade,
 * start CTX_0 for internal UPDATE repaints, and start IRQ forwarder thread. */
void     bm_svga3_pt_set_ram_layout(uint64_t ram_bytes, uint64_t below_4g, bool packed_va);
void     bm_svga3_pt_set_msi_enabled(bool enabled);
bool     bm_svga3_pt_probe_host(int dev_fd, uint64_t *bar2_len_out, bool *bar2_pref_out,
                                uint32_t *dom, uint8_t *bus, uint8_t *dev, uint8_t *fn);
void     bm_svga3_pt_set_guest_bars(uint16_t cmd_reg, uint16_t io_base,
                                    uint64_t bar1_gpa, uint64_t bar2_gpa);
bool     bm_svga3_pt_init(int dev_fd, uint8_t *ram, uint64_t ram_size, uint64_t ram_pa,
                          uint8_t *dma_va, uint64_t dma_pa, uint64_t dma_size,
                          uint32_t scr_w, uint32_t scr_h);
void     bm_svga3_pt_shutdown(void);
void     bm_svga3_pt_reset_guest(void);
bool     bm_svga3_pt_active(void);
void     bm_svga3_pt_set_guest_hidden(bool hidden);
bool     bm_svga3_pt_guest_visible(void);
bool     bm_svga3_pt_host_bdf(uint32_t *dom, uint8_t *bus, uint8_t *dev, uint8_t *fn);

/* Guest PCI config space (0:5.0). */
bool     bm_svga3_pt_pci_hit(uint8_t bus, uint8_t dev, uint8_t fn);
uint32_t bm_svga3_pt_pci_read(uint8_t bus, uint8_t dev, uint8_t fn, uint32_t reg, int size);
void     bm_svga3_pt_pci_write(uint8_t bus, uint8_t dev, uint8_t fn, uint32_t reg, int size, uint32_t val);

/* Guest BAR0 I/O ports (+0 INDEX, +1 VALUE, +2 BIOS, +8 IRQSTATUS). */
bool     bm_svga3_pt_io_hit(uint16_t port);
uint32_t bm_svga3_pt_io_read(uint16_t port, int size);
void     bm_svga3_pt_io_write(uint16_t port, int size, uint32_t val);
uint32_t bm_svga3_pt_io_read_rel(uint32_t off, int size);
void     bm_svga3_pt_io_write_rel(uint32_t off, int size, uint32_t val);

/* Guest BAR1 (VRAM -> real SVGA3 BAR2) & BAR2 (virtual 2 MiB FIFO) MMIO. */
void bm_svga3_pt_suspend(void);
void bm_svga3_pt_resume(void);
bool bm_svga3_pt_store(uint64_t gpa, const void *src, int size);
bool     bm_svga3_pt_mmio_hit(uint64_t gpa);
uint64_t bm_svga3_pt_mmio_read(uint64_t gpa, int size);
void     bm_svga3_pt_mmio_write(uint64_t gpa, int size, uint64_t val);
uint64_t bm_svga3_pt_vram_read(uint64_t off, int size);
void     bm_svga3_pt_vram_write(uint64_t off, int size, uint64_t val);
uint64_t bm_svga3_pt_fifo_read(uint64_t off, int size);
void     bm_svga3_pt_fifo_write(uint64_t off, int size, uint64_t val);

/* Mirror linear UEFI/GOP framebuffer into real SVGA3 BAR2 + SVGA_CMD_UPDATE before guest takes over. */
uint8_t *bm_svga3_pt_bar2_ptr(void);
uint32_t bm_svga3_pt_bar2_pitch(void);
void     bm_svga3_pt_blit_fb(const uint32_t *src_fb, uint32_t w, uint32_t h, uint32_t src_pitch_px);

/* Sweep in-flight shadow command buffers and check GSI 10 IRQ line. */
void     bm_svga3_pt_poll(void);
bool     bm_svga3_pt_irq_pending(void);
void     bm_svga3_pt_set_irq_notify(void (*fn)(void));
void     bm_svga3_pt_dump_stats(void);
bool bm_svga3_guest_display(void);
