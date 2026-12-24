#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bm_bios_csm.h"

typedef enum {
    BM_FW_OK = 0,
    BM_FW_HANDOFF_LONG64 = 1,
    BM_FW_STOPPED = 2,
    BM_FW_MAX_STEPS = 3,
    BM_FW_RESET = 4,
    BM_FW_FAULT = -1,
} BmFwExecStatus;

/* Memory and fetch callbacks take physical addresses. A fetch pointer only
 * needs to remain valid until the next callback. poll_irq returns -1 if idle. */
typedef struct {
    uint64_t (*mem_read)(void *opaque, uint64_t gpa, int size);
    void (*mem_write)(void *opaque, uint64_t gpa, int size, uint64_t val);
    const uint8_t *(*fetch_rom)(void *opaque, uint64_t gpa, size_t len);
    bool (*is_low_ram_read)(void *opaque, uint64_t gpa);
    bool (*is_low_ram_write)(void *opaque, uint64_t gpa);
    uint32_t (*io_read)(void *opaque, uint16_t port, int size);
    void (*io_write)(void *opaque, uint16_t port, int size, uint32_t val);
    uint64_t (*rdmsr)(void *opaque, uint32_t msr);
    void (*wrmsr)(void *opaque, uint32_t msr, uint64_t val);
    void (*cpuid)(void *opaque, uint32_t leaf, uint32_t subleaf, uint32_t regs[4]);
    int (*poll_irq)(void *opaque, bool hlt);
    void (*on_debugcon)(void *opaque, char ch);
    bool (*should_stop)(void *opaque);
} BmFwExecOps;

typedef struct {
    uint64_t steps;
    uint64_t cache_hits;
    uint64_t cache_misses;
    uint64_t handoff_rip;
    uint64_t fault_pc;
    uint32_t fault_cs;
    uint32_t fault_eip;
    uint32_t fault_opcode;
    char fault_reason[96];
} BmFwExecStats;

/* Start from reset. ram_top is the exclusive GPA top of the packed RAM
 * allocation (bm_top(bytes)). max_steps counts instructions, including HLT. */
int bm_fw_exec_run(uint8_t *ram, uint64_t ram_top, const BmFwExecOps *ops,
                   void *opaque, BmBiosCpu *out_cpu, uint64_t max_steps);

int bm_fw_exec_run_stats(uint8_t *ram, uint64_t ram_top, const BmFwExecOps *ops,
                         void *opaque, BmBiosCpu *out_cpu, uint64_t max_steps,
                         BmFwExecStats *out_stats);
