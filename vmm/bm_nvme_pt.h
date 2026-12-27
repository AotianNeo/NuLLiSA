#pragma once
#include "bm_shadow_pt.h"
bool bm_nvme_pt_init(ShadowArgs args);
void bm_nvme_pt_shutdown(void);
void bm_nvme_pt_dump(void);
void bm_nvme_pt_set_ram_layout(uint64_t ram_bytes, uint64_t below_4g, bool packed_va);
void bm_nvme_pt_set_signal_vec(void (*fn)(void *opaque, unsigned vec), void *opaque);
bool bm_nvme_pt_probe_host(int dev_fd, uint32_t *pci_id_out, uint32_t *bar0_len_out);
void bm_nvme_pt_reset_guest(void);
bool bm_nvme_pt_active(void);
bool bm_nvme_pt_irq_pending(void);
uint32_t bm_nvme_pt_bar0_size(void);
uint64_t bm_nvme_pt_bar_access(unsigned bar, unsigned off, unsigned size, bool write, uint64_t val);
