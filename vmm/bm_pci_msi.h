#pragma once
#include <stdbool.h>
#include <stdint.h>
/* Multi-vector endpoint. Optional MSI-X table at BAR+0, PBA at +0x800.
 * The caller must reserve a dedicated 4 KiB BAR before advertising it. */
typedef int (*MsiPost)(uint32_t vector, uint64_t route);
void bm_msi_init_n(unsigned slot,unsigned next,int bar,unsigned nvecs,MsiPost post);
bool bm_msi_signal_vec(unsigned slot,unsigned vec_idx);
void bm_msi_init(unsigned slot, unsigned next, int bar, MsiPost post);
bool bm_msi_enabled(unsigned slot);
bool bm_msi_signal(unsigned slot);
bool bm_msi_cfg(unsigned slot,unsigned reg,unsigned size,bool write,uint32_t *value);
bool bm_msix_mmio(unsigned slot,unsigned off,unsigned size,bool write,uint32_t *value);
void bm_msi_dump(void);
int bm_irq_pick(unsigned mask, const unsigned *tpr, unsigned count, unsigned cursor);
void bm_pin_worker(unsigned core);
