#pragma once
#include "bm_shadow_pt.h"
void bm_vmxnet3_pt_set_ram_layout(uint64_t ram_bytes, uint64_t below_4g, bool packed_va);
void bm_vmxnet3_pt_set_signal_vec(void (*fn)(void *opaque, unsigned vec), void *opaque);
bool bm_vmxnet3_pt_probe_host(int fd);
bool bm_vmxnet3_pt_init(ShadowArgs args);
void bm_vmxnet3_pt_reset_guest(void);
bool bm_vmxnet3_pt_active(void);
bool bm_vmxnet3_pt_irq_pending(void);
uint32_t bm_vmxnet3_pt_bar_access(unsigned bar_idx, unsigned off, unsigned size, bool wr, uint32_t val);
void bm_vmxnet3_pt_dump_stats(void);
void bm_vmxnet3_pt_shutdown(void);
