#pragma once
#include <stdint.h>
#include <stdbool.h>

#define BM_PC_IRQ_IDE0 (1U << 5)
#define BM_PC_IRQ_IDE1 (1U << 6)
#define BM_PC_IRQ_AHCI   (1U << 0)
#define BM_PC_IRQ_E1000  (1U << 1)
#define BM_PC_IRQ_SVGA3  (1U << 2)
#define BM_PC_IRQ_HDA    (1U << 3)
#define BM_PC_IRQ_UHCI   (1U << 4)

void bm_pc_init(void);
void bm_pc_fw_cmos(uint64_t low, uint64_t high, uint32_t ncpu);
void bm_pc_reset_phase(bool enabled);
void bm_pc_set_firmware_pic(bool enabled);
void bm_pc_set_fast_io(void *ptr);
void bm_pc_set_pm_tmr_port(uint16_t port);
void bm_pc_dump_fast_io(void);
void bm_pc_set_cpu_count(int ncpus);
void bm_pc_set_avx2(bool requested);
void bm_pc_cpuid(uint32_t leaf, uint32_t subleaf, uint32_t out[4]);
void bm_pc_bind_msr_table(uint64_t *values, uint8_t *valid, uint32_t count);
bool bm_pc_rdmsr(uint32_t msr, uint64_t *val);
bool bm_pc_wrmsr(uint32_t msr, uint64_t val);
uint32_t bm_pc_pci_addr(void);
uint32_t bm_pc_pci_cfg_io_at(uint32_t cf8, uint16_t port, int size, bool is_write, uint32_t val);
void bm_pc_set_pci_addr(uint32_t val);
uint32_t bm_pc_port_read(uint16_t port, int size);
void bm_pc_port_write(uint16_t port, int size, uint32_t val);
uint64_t bm_pc_mmio_read(uint64_t gpa, int size);
void bm_pc_mmio_write(uint64_t gpa, int size, uint64_t val);
uint64_t bm_pc_cntvct(void);
uint64_t bm_pc_cntfrq(void);
uint64_t bm_pc_tsc_base(void);
void bm_pc_stall_us(uint64_t us);
uint32_t bm_pc_ioapic_redir_lo(int gsi);
uint32_t bm_pc_ioapic_redir_hi(int gsi);
uint32_t bm_pc_poll_irq(bool if_open);
uint32_t bm_pc_poll_irq_ex(bool if_open, uint64_t *redir_out);
uint32_t bm_pc_poll_irq_devs(bool if_open, uint32_t dev_irq_mask, uint64_t *redir_out);
uint32_t bm_pc_next_timer_us(void);
uint32_t bm_pc_next_timer_us_devs(uint32_t dev_irq_mask);
void bm_pc_kbd_push_byte(uint8_t b);
void bm_pc_mouse_push_rel(uint8_t buttons, int dx, int dy, int wheel);
void bm_pc_dump_ps2(void);
void bm_pc_dump_stats(void);

void bm_engine_request_s3(void);
void bm_pc_signal_s3_wake(void);
