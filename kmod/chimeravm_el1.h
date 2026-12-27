#pragma once
#ifdef __KERNEL__
#include <linux/ioctl.h>
#include <linux/types.h>
#else
#include <stdint.h>
#include <sys/ioctl.h>
typedef uint8_t  __u8;
typedef uint16_t __u16;
typedef uint32_t __u32;
typedef uint64_t __u64;
#endif

#include "chimera_limits.h"
#define CHIMERA_MAX_PCI_DEVS  32
#define CHIMERA_MAX_BAR_MAPS  16
#define CHIMERA_MAX_IRQ_SLOTS 16
#define CHIMERA_IOC_MAGIC     'C'

/* Optional flags passed in chimera_bar_map.pad (default 0 never unbinds) */
#define CHIMERA_BAR_MAP_F_ALLOW_NVME_UNBIND (1U << 4)
#define CHIMERA_BAR_MAP_F_ALLOW_XHCI_UNBIND (1U << 5)
#define CHIMERA_BAR_MAP_F_UNBIND           (1U << 0)
#define CHIMERA_BAR_MAP_F_ALLOW_GPU_UNBIND (1U << 1)
#define CHIMERA_BAR_MAP_F_ALLOW_AHCI_UNBIND (1U << 3)
#define CHIMERA_BAR_MAP_F_BUS_MASTER       (1U << 2)

#define CHIMERA_IRQ_OP_ENABLE  0U
#define CHIMERA_IRQ_OP_WAIT    1U
#define CHIMERA_IRQ_OP_DISABLE 2U
#define CHIMERA_IRQ_OP_UNMASK 3U
#define CHIMERA_IRQ_OP_RETURN_SHADOW 4U
#define CHIMERA_IRQ_OP_RETURN_HDA CHIMERA_IRQ_OP_RETURN_SHADOW

#define CHIMERA_VMW_BD_MAX_BUF (4U * 1024U * 1024U) /* 4 MiB == KMALLOC_MAX_SIZE (order 10, contiguous) */

#define CHIMERA_INFO_F_ENTSO      (1U << 0)
#define CHIMERA_INFO_F_COLD_CLEAN (1U << 1)

struct chimera_info {
    __u64 ram_pa;
    __u64 ram_size;
    __u64 priv_pa;
    __u64 priv_size;
    __u64 priv_upper_pa; /* second GiB, including DMA arenas */
    __u64 fb_gpa;
    __u64 fb_pa;
    __u64 fb_size;
    __u32 max_vcpus;
    __u32 has_entso; /* bit 0 = CHIMERA_INFO_F_ENTSO, bit 1 = CHIMERA_INFO_F_COLD_CLEAN */
};

struct chimera_setup {
    __u64 mon_vectors_va;
    __u64 mon_init_va;
    __u64 fb_pa;
    __u64 fb_size;
    __u32 num_vcpus;
    __u32 below_4g_mb; /* 0 = default BM_LOW_RAM_LIMIT (3584 MiB); else low RAM cap in MiB */
};

struct chimera_run {
    __u32 cpu_id;
    __u32 pad;
    __u64 exit_code;
};

struct chimera_pci_bar {
    __u64 start;
    __u64 len;
    __u32 flags;
    __u32 pad;
};

struct chimera_pci_dev {
    __u32 domain;
    __u8  bus, dev, fn, irq;
    __u16 vendor, device, subsys_vendor, subsys_device;
    __u32 class_code;
    __u8  rev, hdr_type, in_use, pad;
    char  driver[32];
    struct chimera_pci_bar bar[6];
};

struct chimera_pci_list {
    __u32 count;
    __u32 pad;
    struct chimera_pci_dev devs[CHIMERA_MAX_PCI_DEVS];
};

struct chimera_pci_cfg {
    __u32 domain;
    __u8  bus, dev, fn, size;
    __u32 reg;
    __u32 val;
    __u32 is_write;
    __u32 pad;
};

struct chimera_bar_map {
    __u32 domain;
    __u8  bus, dev, fn, bar_idx;
    __u64 mmap_off;
    __u64 phys_start;
    __u64 len;
    __u32 is_io;
    __u32 pad;
};

struct chimera_irq_ctl {
    __u32 domain;
    __u8  bus, dev, fn, pad;
    __u32 op;
    __u32 count;
    __u32 timeout_ms;
    __u32 rsvd;
};

struct chimera_vmw_bd {
    __u32 port;     /* +0x00: 0x5658 (LB) or 0x5659 (HB) */
    __u32 is_write; /* +0x04: HB only: 1=OUT (host reads user_buf), 0=IN (host writes user_buf) */
    __u32 eax;      /* +0x08: forced to 0x564D5868 on input; returns x0 */
    __u32 ebx;      /* +0x0C: x1 in/out */
    __u32 ecx;      /* +0x10: x2 in/out */
    __u32 edx;      /* +0x14: (edx & 0xFFFF0000) | port in; returns x3 */
    __u32 esi;      /* +0x18: LB: x4; HB OUT: ignored (0 on out); HB IN: cookie_high */
    __u32 edi;      /* +0x1C: LB: x5; HB OUT: cookie_low; HB IN: ignored (0 on out) */
    __u32 ebp;      /* +0x20: LB: x6; HB OUT: cookie_high; HB IN: cookie_low */
    __u32 buf_len;  /* +0x24: HB byte count (<= CHIMERA_VMW_BD_MAX_BUF) */
    __u32 pad;      /* +0x28: reserved (0) */
    __u64 user_buf; /* +0x30: HB userspace VA (copied via kernel linear-map bounce buffer) */
}; /* sizeof == 0x38 (56 B) */

#define CHIMERA_IOC_GET_INFO  _IOR(CHIMERA_IOC_MAGIC, 1, struct chimera_info)
#define CHIMERA_IOC_SETUP_MON _IOW(CHIMERA_IOC_MAGIC, 2, struct chimera_setup)
#define CHIMERA_IOC_RUN       _IOWR(CHIMERA_IOC_MAGIC, 3, struct chimera_run)
#define CHIMERA_IOC_RESET_CPU _IOW(CHIMERA_IOC_MAGIC, 4, __u32)
#define CHIMERA_IOC_SCAN_PCI  _IOR(CHIMERA_IOC_MAGIC, 5, struct chimera_pci_list)
#define CHIMERA_IOC_PCI_CFG   _IOWR(CHIMERA_IOC_MAGIC, 6, struct chimera_pci_cfg)
#define CHIMERA_IOC_MAP_BAR   _IOWR(CHIMERA_IOC_MAGIC, 7, struct chimera_bar_map)
#define CHIMERA_IOC_IRQ_CTL   _IOWR(CHIMERA_IOC_MAGIC, 8, struct chimera_irq_ctl)
#define CHIMERA_IOC_VMW_BD    _IOWR(CHIMERA_IOC_MAGIC, 9, struct chimera_vmw_bd)

/* mmap() offset cookies (page-aligned) */
#define CHIMERA_MMAP_HIGH_OFF   0x600000000ULL
#define CHIMERA_MMAP_RAM_OFF    0x000000000ULL
#define CHIMERA_MMAP_PRIV_HI    0x300000000ULL
#define CHIMERA_MMAP_PRIV_OFF   0x200000000ULL
#define CHIMERA_MMAP_FB_OFF     0x400000000ULL
#define CHIMERA_MMAP_BAR_BASE   0x800000000ULL
#define CHIMERA_MMAP_BAR_STRIDE 0x200000000ULL
#define CHIMERA_MMAP_BAR_OFF(i) (CHIMERA_MMAP_BAR_BASE + ((__u64)(i) * CHIMERA_MMAP_BAR_STRIDE))

/* Shared EL1<->kernel<->EL0 HC_IRQ fast-skip control block (at PRIV + OFF_MON_DATA + 0x83200) */
#define CHIMERA_IRQ_FAST_OFF   0x83200ULL
#define CHIMERA_IRQ_FAST_MAGIC 0x4952514641535431ULL /* "IRQFAST1" */

struct chimera_irq_fast {
    __u64 magic;               /* +0x000: CHIMERA_IRQ_FAST_MAGIC (store RELEASE after init) */
    __u32 enabled;             /* +0x008: 0=off, 1=kernel-skip HC_IRQ enabled */
    __u32 force_el0;           /* +0x00C: VMM sets non-zero when device/input/SVGA3/IRQ needs EL0 now */
    __u64 poll_interval_ticks; /* +0x010: max cntvct_el0 ticks between EL0 HC_IRQ on cpu0 (0=skip unless flagged) */
    __u32 need_el0_mask;       /* +0x018: bit (1U << cpu_id) kicks that vCPU out to EL0 now */
    __u32 max_retries;         /* +0x01C: cap on consecutive skips (0 -> default 64, capped at 256) */
    __u64 last_el0_tick[CHIMERA_MAX_VCPUS]; /* +0x020..+0x09F: cntvct_el0 of last EL0 HC_IRQ return */
    __u64 skip_cnt[CHIMERA_MAX_VCPUS];      /* +0x0A0..+0x11F: kernel-skipped HC_IRQ count per vCPU */
    __u64 el0_cnt[CHIMERA_MAX_VCPUS];       /* +0x120..+0x19F: EL0-returned HC_IRQ count per vCPU */
}; /* sizeof == 0x1A0 (416 B), occupies OFF_MON_DATA + [0x83200, 0x833A0) */

#define CHIMERA_IOC_KICK_VCPU _IOW(CHIMERA_IOC_MAGIC, 10, __u32)
#define CHIMERA_HLT_FAST_OFF 0x83400ULL
#define CHIMERA_HLT_FAST_MAGIC 0x484c5431U
#define CH_HC_HLT 11ULL
#define CH_CTX_OFF_REQ_A1 344ULL
#define CH_CTX_OFF_REQ_R1 392ULL
#define CH_CTX_OFF_APIC_IRR 4968ULL
#define CH_CTX_OFF_HOST_IRR 5064ULL
#define CH_HC_MMIO 6
#define CH_HC_PORT 7
#define CH_HC_RDMSR 8
#define CH_HC_CPUID 10
#define CH_HC_YIELD 20
#define CH_HC_IPI 27
#define CH_HALTED 572
#define CH_TABLE_OFF 0x84000
#define CH_TABLE_MAGIC 0x33414843
struct chimera_fast_tables {
    __u32 magic, count;
    struct { __u32 leaf, sub, out[4]; } cpuid[64];
    __u64 msr[0x700];
    __u8 valid[0x700];
    struct { __u64 yld, ipi, id, rd; } stat[CHIMERA_MAX_VCPUS];
    __u64 ahci_bar5_gpa;
    __u32 ahci_port_mask;
    __u32 ahci_pad;
    __u32 ahci_issued[32];
    __u64 ahci_fast_reads;
};
_Static_assert(sizeof(struct chimera_fast_tables) <= 0x8000, "fast tables");
struct chimera_hlt_fast {

    __u32 magic, enabled, force_el0_mask, ap_max_hlt_us;
    __u32 bsp_max_hlt_us, bsp_allow_kern_hlt;
    __u64 bsp_next_timer_tick;
    __u64 kern_hlt_cnt[CHIMERA_MAX_VCPUS], el0_hlt_cnt[CHIMERA_MAX_VCPUS];
    __u64 direct_irq_wake_cnt, direct_kick_wake_cnt;
    __u64 total_sleep_us[CHIMERA_MAX_VCPUS];
    __u32 park_req;
    __u64 bsp_work, bsp_host, bsp_force, bsp_local;
};
_Static_assert(CHIMERA_IRQ_FAST_OFF + sizeof(struct chimera_irq_fast) <= CHIMERA_HLT_FAST_OFF &&
               sizeof(struct chimera_hlt_fast) <= 0x400, "monitor mailbox overlap");
#define CH_HC_IRQ                  12ULL
#define CH_CTX_OFF_REQ_A0          336ULL
#define CH_CTX_OFF_REQ_R0          384ULL
#define CH_CTX_OFF_STOP_REQ        4964ULL
#define CH_CTX_OFF_IRQ_LINE        6420ULL
