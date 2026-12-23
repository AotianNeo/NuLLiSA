#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint64_t cr0, cr3, cr4, efer;
    uint64_t gdtr_base;
    uint16_t gdtr_limit;
    uint64_t idtr_base;
    uint16_t idtr_limit;
    uint16_t cs, ds;
    uint64_t rsp, rip;
    uint64_t gpr[16];
} BmSipiState;

void bm_gicv3_init_cpu(int cpu, uint64_t gicr_base);
void bm_gicv3_send_sgi(uint64_t mpidr, uint32_t intid);
bool bm_psci_cpu_on(uint64_t mpidr, uint64_t entry_pa, uint64_t context_id);
bool bm_sipi_emulate_trampoline(uint8_t *ram, uint64_t ram_size, uint64_t start_gpa, BmSipiState *out);
