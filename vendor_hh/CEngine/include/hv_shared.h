#pragma once
#include "engine_abi.h"
typedef struct {
    uint64_t apic_assist_msr;
    uint64_t stat_msr_time_ref;
    uint64_t stat_msr_ref_tsc_w;
    uint64_t stat_msr_eoi;
    uint64_t stat_lazy_eoi_retired;
    uint64_t stat_msr_tpr_r;
    uint64_t stat_msr_tpr_w;
    uint64_t stat_msr_icr_r;
    uint64_t stat_msr_icr_w;
    uint64_t stat_msr_apic_assist_w;
    uint64_t stat_msr_vp_index;
    uint64_t stat_msr_guest_os_id_w;
    uint64_t stat_msr_hypercall_w;
    uint64_t stat_hc_spinwait;
    uint64_t stat_hc_flush_space;
    uint64_t stat_hc_flush_list;
    uint64_t stat_hc_flush_space_ex;
    uint64_t stat_hc_flush_list_ex;
    uint64_t stat_hc_flush_gva_reps;
    uint64_t stat_hc_unknown;
    uint64_t stat_timer_message;
    uint64_t stat_hc_send_ipi, stat_hc_send_ipi_ex, stat_stimer_fire;
} HvCpuShared __attribute__((aligned(64)));

typedef struct {
    uint64_t magic;
    uint32_t version;
    uint32_t enabled;
    uint32_t feat_eax;
    uint32_t feat_edx;
    uint32_t enlighten_eax;
    uint32_t spinlock_attempts;
    uint64_t guest_os_id;
    uint64_t hypercall_msr;
    uint64_t ref_tsc_msr;
    uint32_t tsc_seq;
    uint32_t fast_stimer_ctl; // bit 0: EL1 direct-mode STIMER enabled; bits 31:1: VM reset generation
    HvCpuShared cpu[MAX_VCPUS];
    /* Single writer per VP. Low ten bits are vector and shorthand. */
    uint64_t icr[MAX_VCPUS][7];
    uint32_t stimer0_config[MAX_VCPUS];
} HvSharedBlock;

_Static_assert(sizeof(HvCpuShared)==192 && sizeof(HvSharedBlock)<=4096,"Hyper-V mailbox");
