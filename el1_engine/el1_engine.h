/*
 * el1_engine.h — Linux ARM64 EL1 (/dev/chimeravm) backend extensions for QEMU HVDBT.
 *
 * Implements the standard engine_api.h interface with zero EL2/KVM or Swift dependencies.
 * QEMU allocates its main guest RAM ("pc.ram") through engine_el1_alloc_guest_ram() so
 * both QEMU TCG/devices and the EL1 monitor share the exact same contiguous CMA memory
 * with zero copies.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Returns true if /dev/chimeravm is present and accessible. */
bool engine_el1_available(void);

/* Maximum contiguous guest RAM size (bytes) reserved by /dev/chimeravm CMA, or 0 if unavailable. */
uint64_t engine_el1_ram_size_cap(void);

/*
 * Maps `size` bytes of contiguous /dev/chimeravm CMA guest RAM into the process address space
 * for use as QEMU's primary guest RAM ("pc.ram"). Subsequent engine_create() calls pass this
 * pointer as EngineConfig.ram_host to attach the EL1 monitor directly to it.
 *
 * Returns NULL if /dev/chimeravm is unavailable or `size` exceeds the kernel CMA pool.
 */
void *engine_el1_alloc_guest_ram(uint64_t size);

/*
 * Maps `size` bytes of contiguous /dev/chimeravm CMA framebuffer memory (CHIMERA_MMAP_FB_OFF)
 * for use as QEMU's PCI VGA VRAM ("vga.vram"). Subsequent engine_map_direct() calls bind
 * this host pointer directly into the EL1 monitor's hardware page tables (PI_DIRECT) for
 * native-bandwidth guest framebuffer writes with zero HC_MMIO / TCG fallback exits.
 */
void *engine_el1_alloc_vram(uint64_t size);

/* ---- True VMware Fusion ARM64 SVGA3 (15ad:0406) hardware passthrough bridge ---- */

/* Read-only PCI probe (never unbinds vmwgfx). Safe during Boot Picker preload. */
bool engine_el1_svga3_probe(uint64_t *vram_size_out, bool *vram_pref_out);

/* Unbind host vmwgfx, map real SVGA3 BAR0/BAR2, bind EL1 selector, start IRQ/VSync threads. */
bool engine_el1_svga3_activate(uint32_t scr_w, uint32_t scr_h,
                               void (*irq_cb)(void *opaque), void *irq_opaque);
void engine_el1_svga3_shutdown(void);
void engine_el1_svga3_reset_guest(void);
bool engine_el1_svga3_active(void);
bool engine_el1_svga3_guest_display(void);
void engine_el1_svga3_blit_fb(const uint32_t *src_fb, uint32_t w, uint32_t h, uint32_t src_pitch_px);
void engine_el1_svga3_set_bars(uint16_t cmd_reg, uint16_t io_base, uint64_t bar1_gpa, uint64_t bar2_gpa);
void engine_el1_svga3_set_msi(bool enabled);
bool engine_el1_svga3_irq_pending(void);
void engine_el1_svga3_poll(void);
uint32_t engine_el1_svga3_io_read(uint32_t off, int size);
void     engine_el1_svga3_io_write(uint32_t off, int size, uint32_t val);
uint64_t engine_el1_svga3_vram_read(uint64_t off, int size);
void     engine_el1_svga3_vram_write(uint64_t off, int size, uint64_t val);
uint64_t engine_el1_svga3_fifo_read(uint64_t off, int size);
void     engine_el1_svga3_fifo_write(uint64_t off, int size, uint64_t val);

/* ---- True Intel/VMware HDA (class 04:03:00) hardware passthrough bridge ---- */
bool     engine_el1_hda_probe(uint32_t *pci_id_out);
bool     engine_el1_hda_activate(void (*irq_cb)(void *opaque), void *irq_opaque);
void     engine_el1_hda_shutdown(void);
void     engine_el1_hda_reset_guest(void);
bool     engine_el1_hda_active(void);
uint32_t engine_el1_hda_pci_id(void);
bool     engine_el1_hda_irq_pending(void);
uint64_t engine_el1_hda_mmio_read(uint32_t off, int size);
void     engine_el1_hda_mmio_write(uint32_t off, int size, uint64_t val);
void     engine_el1_hda_set_bar0(uint64_t bar0_gpa, bool mem_en, bool msi_en);

/* ---- True VMware VMXNET3 (15ad:07b0) NIC hardware passthrough bridge ---- */
bool     engine_el1_vmxnet3_probe(void);
bool     engine_el1_vmxnet3_activate(void (*irq_vec_cb)(void *opaque, unsigned vec), void *irq_opaque);
void     engine_el1_vmxnet3_shutdown(void);
void     engine_el1_vmxnet3_reset_guest(void);
bool     engine_el1_vmxnet3_active(void);
bool     engine_el1_vmxnet3_irq_pending(void);
uint32_t engine_el1_vmxnet3_bar_read(unsigned bar_idx, uint32_t off, int size);
void     engine_el1_vmxnet3_bar_write(unsigned bar_idx, uint32_t off, int size, uint32_t val);
void     engine_el1_vmxnet3_set_bars(uint64_t bar0_gpa, uint64_t bar1_gpa, bool mem_en);

/* ---- True VMware SATA AHCI (00:11.0, 15ad:07e0) hardware passthrough bridge ---- */
bool     engine_el1_ahci_probe(void);
bool     engine_el1_ahci_activate(uint32_t expose_port_mask,
                                  void (*irq_cb)(void *opaque), void *irq_opaque);
void     engine_el1_ahci_shutdown(void);
void     engine_el1_ahci_reset_guest(void);
bool     engine_el1_ahci_active(void);
uint32_t engine_el1_ahci_port_mask(void);
uint32_t engine_el1_ahci_port_sig(unsigned port);
void     engine_el1_ahci_set_pci_state(uint16_t cmd_reg, bool msi_enabled);
void     engine_el1_ahci_set_bar5(uint64_t bar5_gpa, bool mem_en);
bool     engine_el1_ahci_irq_pending(void);
bool     engine_el1_ahci_needs_poll(void);
void     engine_el1_ahci_poll(void);
uint64_t engine_el1_ahci_reg_read(uint32_t off, int size);
void     engine_el1_ahci_reg_write(uint32_t off, int size, uint64_t val);

/* ---- True NVMe (class 01:08:02) hardware passthrough bridge ---- */
bool     engine_el1_nvme_probe(uint32_t *pci_id_out, uint32_t *bar0_len_out);
bool     engine_el1_nvme_activate(void (*irq_vec_cb)(void *opaque, unsigned vec), void *irq_opaque);
void     engine_el1_nvme_shutdown(void);
void     engine_el1_nvme_reset_guest(void);
bool     engine_el1_nvme_active(void);
bool     engine_el1_nvme_irq_pending(void);
uint32_t engine_el1_nvme_bar0_size(void);
uint64_t engine_el1_nvme_bar_read(unsigned bar_idx, uint32_t off, int size);
void     engine_el1_nvme_bar_write(unsigned bar_idx, uint32_t off, int size, uint64_t val);

/* ---- True xHCI USB (class 0c:03:30) hardware passthrough bridge ---- */
bool     engine_el1_xhci_probe(uint32_t *pci_id_out, uint32_t *bar0_len_out);
bool     engine_el1_xhci_activate(void (*irq_vec_cb)(void *opaque, unsigned vec), void *irq_opaque);
void     engine_el1_xhci_shutdown(void);
void     engine_el1_xhci_reset_guest(void);
bool     engine_el1_xhci_active(void);
bool     engine_el1_xhci_irq_pending(void);
uint32_t engine_el1_xhci_bar0_size(void);
uint64_t engine_el1_xhci_bar_read(unsigned bar_idx, uint32_t off, int size);
void     engine_el1_xhci_bar_write(unsigned bar_idx, uint32_t off, int size, uint64_t val);

/* ---- True Intel E1000/E1000E (8086:10d3/100f/100e) NIC hardware passthrough bridge ---- */
bool     engine_el1_e1000_probe(uint32_t *pci_id_out);
bool     engine_el1_e1000_activate(void (*irq_cb)(void *opaque), void *irq_opaque);
void     engine_el1_e1000_shutdown(void);
void     engine_el1_e1000_reset_guest(void);
bool     engine_el1_e1000_active(void);
void     engine_el1_e1000_set_pci_state(uint16_t cmd_reg);
bool     engine_el1_e1000_irq_pending(void);
void     engine_el1_e1000_poll(void);
uint64_t engine_el1_e1000_mmio_read(uint32_t off, int size);
void     engine_el1_e1000_mmio_write(uint32_t off, int size, uint64_t val);
uint32_t engine_el1_e1000_io_read(uint32_t off, int size);
void     engine_el1_e1000_io_write(uint32_t off, int size, uint32_t val);

#ifdef __cplusplus
}
#endif
