#include <linux/dma-map-ops.h>
#include <linux/iommu.h>
// SPDX-License-Identifier: GPL-2.0
/*
 * chimeravm_el1_main.c — ARM64 EL1 bare-metal monitor host driver for ChimeraVM-Linux.
 *
 * Exposes /dev/chimeravm (zero EL2/KVM requirement):
 *   - Allocates contiguous 2 MiB-aligned guest RAM + PRIV (2048 MiB) via CMA.
 *   - Maps RAM and PRIV into userspace VMM via mmap().
 *   - Builds host_ttbr0 (PRIV_VA + RAM_ALIAS_VA + optional fb_pa NC mapping).
 *   - Runs monitor.elf directly in EL1 inside ioctl(CHIMERA_IOC_RUN), seamlessly
 *     returning to Linux kernel/userspace on every hostcall() or host IRQ (HC_IRQ).
 */
#include <linux/module.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/mm.h>
#include <linux/cma.h>
#include <linux/dma-map-ops.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/io.h>
#include <linux/pci.h>
#include <linux/device.h>
#include <linux/string.h>
#include <linux/interrupt.h>
#include <linux/wait.h>
#include <linux/completion.h>
#include <linux/kthread.h>
#include <linux/atomic.h>
#include <linux/jiffies.h>
#include <linux/sched.h>
#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/sched/signal.h>
#include <linux/memblock.h>
#include <linux/version.h>
#include <asm/arch_timer.h>
#include <asm/neon.h>
#include <asm/cacheflush.h>
#include <asm/cputype.h>
#include <asm/sysreg.h>
#include <asm/pgtable-prot.h>
#include <asm/mmu_context.h>
#include "chimeravm_el1.h"
#include "bm_svga_port.h"

extern bool chimera_asid_split;

/* Must match vendor_hh/CEngine/include/engine_abi.h */
#define CH_PRIV_VA      0xF00000000000ULL
#define CH_RAM_ALIAS_VA 0xF10000000000ULL
#define CH_PRIV_SIZE    (2ULL << 30)
#include "bm_ram_map.h"
extern struct cma *chimera_private_cma;
static unsigned int requested_mb;
static int __init __maybe_unused guest_size_arg(char *arg)
{
    return !kstrtouint(arg, 10, &requested_mb);
}
__setup("chimeravm_ram_mb=", guest_size_arg);
#define CH_FB_SIZE      (16ULL << 20)
#define CH_OFF_MON_TEXT 0ULL
#define CH_OFF_MON_DATA (2ULL << 20)
#define CH_OFF_STUBS    (4ULL << 20)
#define CH_OFF_CC       (6ULL << 20)
#define CH_CC_SIZE      (248ULL << 20)
#define CH_OFF_STUBS_HI (CH_OFF_CC + CH_CC_SIZE)
#define CH_OFF_CTX      (784ULL << 20)
#define CH_CTX_SLOT     (64ULL << 10)
#define CH_OFF_MON_CPU  (CH_OFF_MON_DATA + (1ULL << 20))
#define CH_OFF_PT       (256ULL << 20)
#define CH_OFF_PIC_TBL  (CH_OFF_CTX + (1ULL << 20))
#define CH_OFF_FEX_L1   (CH_OFF_CTX + (4ULL << 20))
#define CH_OFF_HASH     (1024ULL << 20)
#define CH_OFF_RSTACKS  (CH_OFF_HASH + (256ULL * (1ULL << 20)))
#define CH_OFF_STUBS2   (1408ULL << 20)
#define CH_OFF_CC2      (1410ULL << 20)
#define CH_OFF_STUBS2_HI (CH_OFF_CC2 + CH_CC_SIZE)
#define CH_BM_ENV_OFF      (CH_OFF_MON_DATA + 0x82000ULL)
#define CH_BM_IRQ_FAST_OFF (CH_OFF_MON_DATA + CHIMERA_IRQ_FAST_OFF)
#define CH_BM_TRAMP_OFF    (CH_OFF_MON_TEXT + 0x1F0000ULL)
#define CH_FB_GPA          0xFD000000ULL

/* Must match vendor_hh/CEngine/include/engine_abi.h (verified on ARM64 Linux LP64) */
#define CH_IRQ_FAST_DEFAULT_RETRIES 64U
#define CH_IRQ_FAST_MAX_RETRIES     256U

extern char chimera_tramp_start[];
extern char chimera_tramp_enter[];
extern char chimera_tramp_hostcall[];
extern char chimera_tramp_end[];
extern void chimera_tramp_save_fp(void *fp_dst);

typedef u64 (*chimera_enter_fn)(u64 cpu_id, u64 env_va);

struct ch_cpu_save {
    u64 linux_sp;           /* +0x00 */
    u64 linux_ttbr0;        /* +0x08 */
    u64 linux_ttbr1;        /* +0x10 */
    u64 linux_vbar;         /* +0x18 */
    u64 linux_tcr;          /* +0x20 */
    u64 linux_mair;         /* +0x28 */
    u64 linux_sctlr;        /* +0x30 */
    u64 linux_tpidr;        /* +0x38 */
    u64 linux_cpacr;        /* +0x40 */
    u64 linux_cntkctl;      /* +0x48 */
    u64 mon_sp;             /* +0x50 */
    u64 mon_ttbr0;          /* +0x58 */
    u64 mon_ttbr1;          /* +0x60 */
    u64 mon_x18;            /* +0x68 */
    u64 mon_fpcr;           /* +0x70 */
    u64 mon_fpsr;           /* +0x78 */
    u64 mon_tpidr;          /* +0x80 */
    u64 initialized;        /* +0x88 */
    u64 exit_code;          /* +0x90 */
    u64 mon_init_va;        /* +0x98 */
    u64 ctx_va;             /* +0xA0 */
    u64 init_mon_sp;        /* +0xA8 */
    u64 linux_pan;          /* +0xB0 */
    u64 linux_mdscr;        /* +0xB8 */
    u64 mon_mdscr;          /* +0xC0 */
    u64 linux_cntv_ctl;     /* +0xC8 */
    u64 linux_cntv_cval;    /* +0xD0 */
    u64 linux_tcr2;         /* +0xD8 */
    u64 mon_fp_saved;       /* +0xE0 */
    u64 last_el1_skip_tick; /* +0xE8 */
    u64 el1_skip_streak;    /* +0xF0 */
    u64 el1_skip_cnt;       /* +0xF8 */
};
static_assert(sizeof(struct ch_cpu_save) == 0x100, "ch_cpu_save must be 256B");

struct ch_env {
    u64 hostcall_fn;
    u64 ram_pa;
    u64 priv_pa;
    u64 fb_gpa;
    u64 fb_pa;
    u64 fb_size;
    u64 host_ttbr0;
    u64 mon_vectors;
    u64 mon_tcr;
    u64 mon_mair;
    u64 mon_sctlr;
    u64 has_entso;
    u64 rom_gpa;
    u64 rom_pa;
    u64 rom_size;
    u64 debugcon_silent;
    u64 ram_below_4g;    /* +0x80: low RAM ceiling before 4 GiB PCI hole (0 = BM_LOW_RAM_LIMIT) */
    u64 zero_tlbi;       /* +0x88: 1 = ASID-isolated zero-TLBI world switch active */
    u64 zero_tlbi_tcr;   /* +0x90: live Linux TCR_EL1 at setup */
    u64 zero_tlbi_mair;  /* +0x98: live Linux MAIR_EL1 at setup */
    u64 zero_tlbi_sctlr; /* +0xA0: live Linux SCTLR_EL1 at setup */
    u64 zero_tlbi_flags; /* +0xA8: diagnostic bitmask */
    u64 el1_shash_hits;  /* +0xB0: EL1 32MB shared hash table hit counter */
    u64 rsvd[9];         /* aligns cpu[0] at +0x100 */
    struct ch_cpu_save cpu[CHIMERA_MAX_VCPUS];
};
static_assert(sizeof(struct ch_env) == 0x1100, "ch_env must end at 0x83100");

struct chimera_bar_slot {
    bool active;
    bool enabled_by_us;
    bool master_by_us;
    bool is_prefetch;
    u32 domain;
    u8 bus, dev, fn, bar_idx;
    phys_addr_t phys_start; /* page-aligned PA for io_remap_pfn_range */
    u64 map_len;            /* page-aligned length */
    u64 raw_start;
    u64 raw_len;
    u64 cookie;
    struct pci_dev *pdev;
};

struct chimera_irq_slot {
    bool active;
    bool is_svga3;
    bool is_ahci;
    bool exclusive_intx;
    bool host_msi;
    atomic_t masked;
    u32 domain;
    u8 bus, dev, fn;
    int irq;
    struct pci_dev *pdev;
    void __iomem * __rcu fast_bar0;
    void __iomem *svga_bar0; /* BAR0 MMIO slice for SVGA3 IRQ_STATUS (0x148) W1C */
    void __iomem * __rcu fast_bar5;
    void __iomem *ahci_bar5; /* BAR5 MMIO slice for AHCI fast reads */
    atomic_t count;
    atomic_t status_latch;
    atomic_t waiters;
    wait_queue_head_t wq;
};

// Each translation miss drops and republishes its task. Keep unrelated
// vCPUs from bouncing the same lock and task-pointer cache line.
struct chimera_runner {
    spinlock_t lock;
    struct task_struct *task;
} ____cacheline_aligned_in_smp;
struct chimera_dev {
    struct chimera_runner runner[CHIMERA_MAX_VCPUS];
    wait_queue_head_t vcpu_wq[CHIMERA_MAX_VCPUS];
    atomic64_t vcpu_wake_seq[CHIMERA_MAX_VCPUS];
    u32 hlt_poll_ns[CHIMERA_MAX_VCPUS];
    atomic_t in_enter[CHIMERA_MAX_VCPUS];
    unsigned long enter_jiffies[CHIMERA_MAX_VCPUS];
    u64 enter_cnt[CHIMERA_MAX_VCPUS];
    int enter_pcpu[CHIMERA_MAX_VCPUS];
    u64 last_exit[CHIMERA_MAX_VCPUS];
    struct page *ram_page;
    struct page *priv_page, *priv_upper;
    phys_addr_t priv_upper_pa;
    struct page *fb_page;
    phys_addr_t ram_pa;
    phys_addr_t priv_pa;
    void *ram_va;
    void *priv_va;
    u64 ram_size;
    u64 priv_size;
    u64 fb_pa;
    u64 fb_size;
    u64 host_ttbr0;
    u64 pt_cursor;
    u64 has_entso;
    bool zero_tlbi;
    bool ready;
    bool cold_clean;
    bool mem_mapped;
    struct completion mem_ready;
    int mem_err;
    struct chimera_bar_slot bar_slots[CHIMERA_MAX_BAR_MAPS];
    struct chimera_irq_slot irq_slots[CHIMERA_MAX_IRQ_SLOTS];
    atomic_t open_cnt;
    struct mutex lock;
};

static struct chimera_dev *g_dev;

/* Allocate 4 KiB page-table pages from PRIV + OFF_MON_DATA + 768 KiB (matches bm_engine.c) */
static u64 pt_alloc(struct chimera_dev *d)
{
    u64 off = d->pt_cursor;
    d->pt_cursor += 4096ULL;
    memset((u8 *)d->priv_va + off, 0, 4096);
    return off;
}

static u64 *pt_slot(struct chimera_dev *d, u64 tbl_off, int idx)
{
    return (u64 *)((u8 *)d->priv_va + tbl_off) + idx;
}

static u64 build_host_tables(struct chimera_dev *d, u64 low_limit)
{
    const u64 valid  = 0x3ULL;
    const u64 pte_ng = 1ULL << 11;
    const u64 block  = 0x401ULL | (3ULL << 8) | pte_ng; /* AF=1, SH=IS, nG=1, Attr0=WB */
    const u64 uxn    = 1ULL << 54;
    const u64 pxn    = 1ULL << 53;
    const u64 apEL1RW = 0ULL;
    const u64 apEL0RW = 1ULL << 6;
    const u64 apEL1RO = 2ULL << 6;
    const u64 apEL0RO = 3ULL << 6;
    /* Under FEAT_S1PIE (Linux TCR2_EL1.PIE=1, e.g. QEMU -cpu max / ARMv8.9+),
     * PTE_DBM (bit 51) is PTE_WRITE in PIR_EL1 index generation:
     *   UXN|PXN|AP1=0 -> idx 0xC (PIE_R, RO!), whereas UXN|PXN|DBM|AP1=0 -> idx 0xE (PIE_RW).
     * When S1PIE is absent (e.g. Apple Silicon Fusion), pie_wr stays 0 (bit-for-bit unchanged). */
    const bool has_s1pie = ((read_sysreg_s(SYS_ID_AA64MMFR3_EL1) &
                             ID_AA64MMFR3_EL1_S1PIE_MASK) != 0);
    const u64 pie_wr = has_s1pie ? (1ULL << 51) : 0ULL;
    const u64 off_ctx_end    = CH_OFF_CTX + (3ULL << 20);
    const u64 off_fex_l1_end = CH_OFF_FEX_L1 + (2ULL << 20);
    const u64 max_views      = 256ULL;
    const u64 rstack_bytes   = 16ULL << 10;
    const u64 rstack_slot    = 32ULL << 10;

    d->pt_cursor = CH_OFF_PT; /* matches engine_abi.h OFF_PT & bm_engine.c (avoids overflowing into OFF_MON_CPU!) */

    u64 privL1 = pt_alloc(d);
    u64 privL2 = pt_alloc(d);
    u64 privL2Hi = pt_alloc(d);
    *pt_slot(d, privL1, (int)((CH_PRIV_VA >> 30) & 0x1FF)) = (d->priv_pa + privL2) | valid;
    *pt_slot(d, privL1, (int)((CH_PRIV_VA >> 30) & 0x1FF) + 1) = (d->priv_pa + privL2Hi) | valid;

    /* Match ChimeraVM-BareMetal bm_engine.c:1150-1170 verbatim */
    for (u64 off = 0; off < d->priv_size; off += (2ULL << 20)) {
        u64 tbl = (off < (1ULL << 30)) ? privL2 : privL2Hi;
        int idx = (int)((off >> 21) & 0x1FF);
        u64 attr;
        if (off >= CH_OFF_MON_TEXT && off < CH_OFF_MON_DATA)
            attr = block | apEL1RO | uxn;              /* EL1 RX */
        else if ((off >= CH_OFF_STUBS && off < CH_OFF_CC + CH_CC_SIZE) ||
                 (off >= CH_OFF_STUBS2 && off < CH_OFF_CC2 + CH_CC_SIZE))
            attr = block | apEL1RW | pxn;              /* CC0/CC1: EL1 RW + EL0 XO */
        else if ((off >= CH_OFF_CTX && off < off_ctx_end) ||
                 (off >= CH_OFF_FEX_L1 && off < off_fex_l1_end))
            attr = block | apEL0RW | uxn | pxn;        /* CTX + PIC + FEX_L1 */
        else if (off >= CH_OFF_HASH && off < CH_OFF_RSTACKS)
            attr = block | apEL0RO | uxn | pxn;        /* HASH */
        else
            attr = block | apEL1RW | uxn | pxn | pie_wr; /* MON_DATA / PT / BLOCKS / PCMAP */

        if (off == CH_OFF_STUBS || off == CH_OFF_STUBS_HI ||
            off == CH_OFF_STUBS2 || off == CH_OFF_STUBS2_HI)
            attr = block | apEL1RO | pxn;              /* STUBS: EL1 RO + EL0 XO */

        *pt_slot(d, tbl, idx) = (off < SZ_1G ? d->priv_pa + off : d->priv_upper_pa + (off - SZ_1G)) | attr;
    }

    /* Return stacks: 4 KiB L3 guard page (unmapped) + 16 KiB EL0 RW per view & vCPU */
    for (u64 vc = 0; vc < (u64)CHIMERA_MAX_VCPUS; vc++) {
        u64 rstackL3 = 0;
        u64 base = CH_OFF_RSTACKS + vc * max_views * rstack_slot;
        for (u64 page = 0; page < max_views * rstack_slot; page += 4096ULL) {
            if ((page % (2ULL << 20)) == 0) {
                u64 off = base + page;
                u64 tbl = (off < (1ULL << 30)) ? privL2 : privL2Hi;
                rstackL3 = pt_alloc(d);
                *pt_slot(d, tbl, (int)((off >> 21) & 0x1FF)) = (d->priv_pa + rstackL3) | valid;
            }
            if ((page % rstack_slot) >= (rstack_slot - rstack_bytes)) {
                *pt_slot(d, rstackL3, (int)((page >> 12) & 0x1FF)) =
                    (d->priv_upper_pa + (base - SZ_1G) + page) | valid | (1ULL << 10) | (3ULL << 8) | pte_ng | apEL0RW | uxn | pxn;
            }
        }
    }

    u64 ramL1 = pt_alloc(d);
    u64 low_bytes = d->ram_size < low_limit ? d->ram_size : low_limit;
    u64 high_bytes = d->ram_size > low_limit ? (d->ram_size - low_limit) : 0ULL;
    u64 ram_top = high_bytes ? (BM_HIGH_RAM_BASE + high_bytes) : low_bytes;
    for (u64 gb = 0; gb < (ram_top + (1ULL << 30) - 1) >> 30; gb++) {
        u64 ramL2 = pt_alloc(d);
        u64 lim = ram_top - (gb << 30);
        if (lim > (1ULL << 30)) lim = 1ULL << 30;
        for (u64 off = 0; off < lim; off += (2ULL << 20)) {
            u64 pa = bm_gpa_to_hpa((gb << 30) + off, d->ram_pa, low_bytes, high_bytes);
            if (!pa) continue;
            *pt_slot(d, ramL2, (int)(off >> 21)) =
                pa | block | apEL1RW | uxn | pxn;
        }
        *pt_slot(d, ramL1, (int)(((CH_RAM_ALIAS_VA + (gb << 30)) >> 30) & 0x1FF)) =
            (d->priv_pa + ramL2) | valid;
    }

    /* Monitor handoff slot at OFF_MON_DATA + 512 KiB */
    u64 *handoff = (u64 *)((u8 *)d->priv_va + CH_OFF_MON_DATA + (1ULL << 19));
    handoff[2] = 0; /* live block count, reset with the shadow pool */
    handoff[0] = (d->priv_pa + privL1) | valid;
    handoff[1] = (d->priv_pa + ramL1) | valid;

    /* hostRoot: ONLY maps PRIV_VA and RAM_ALIAS_VA (no 0..64G identity clutter needed under Linux!) */
    u64 hostRoot = pt_alloc(d);
    *pt_slot(d, hostRoot, (int)((CH_PRIV_VA >> 39) & 0x1FF)) = (d->priv_pa + privL1) | valid;
    *pt_slot(d, hostRoot, (int)((CH_RAM_ALIAS_VA >> 39) & 0x1FF)) = (d->priv_pa + ramL1) | valid;
    return (d->priv_pa + hostRoot) | (0xFFFFULL << 48);
}

static bool probe_apple_entso(void)
{
    u64 midr = read_cpuid_id();
    u32 impl = (u32)((midr >> 24) & 0xFFU);
    return (impl == 0x61U); /* Apple Silicon implementer code */
}

#define CH_SVGA3_VENDOR_ID       0x15adU
#define CH_SVGA3_DEVICE_ID       0x0406U
#define CH_SVGA3_REG_ENABLE      0x004U /* SVGA_REG_ENABLE = 1, offset 1 * 4 */
#define CH_SVGA3_REG_CONFIG_DONE 0x050U /* SVGA_REG_CONFIG_DONE = 20, offset 20 * 4 */
#define CH_SVGA3_REG_IRQMASK     0x084U /* SVGA_REG_IRQMASK = 33, offset 33 * 4 */
#define CH_SVGA3_REG_IRQ_STATUS  0x148U /* SVGA_REG_IRQ_STATUS = 82, offset 82 * 4 */

#define CH_VMW_BD_MAGIC   0x564D5868ULL
#define CH_VMW_PORT_LB    0x5658U
#define CH_VMW_PORT_HB    0x5659U
#define CH_X86_IO_MAGIC   0x86ULL
#define CH_X86_IO_W7_DIR  (1ULL << 2)
#define CH_X86_IO_W7_WITH (1ULL << 3)
#define CH_X86_IO_W7_STR  (1ULL << 4)
#define CH_X86_IO_W7_SZ32 (2ULL << 0)

static long chimera_ioc_vmw_bd(unsigned long arg)
{
    struct chimera_vmw_bd b;
    void *kbuf = NULL;
    register u64 x0 asm("x0");
    register u64 x1 asm("x1");
    register u64 x2 asm("x2");
    register u64 x3 asm("x3");
    register u64 x4 asm("x4");
    register u64 x5 asm("x5");
    register u64 x6 asm("x6");
    register u64 x7 asm("x7");

    if (copy_from_user(&b, (void __user *)arg, sizeof(b)))
        return -EFAULT;
    if (b.port != CH_VMW_PORT_LB && b.port != CH_VMW_PORT_HB)
        return -EINVAL;

    if (b.port == CH_VMW_PORT_HB) {
        static_assert(CHIMERA_VMW_BD_MAX_BUF <= KMALLOC_MAX_SIZE,
                      "CHIMERA_VMW_BD_MAX_BUF exceeds KMALLOC_MAX_SIZE");
        if (b.buf_len > CHIMERA_VMW_BD_MAX_BUF)
            return -EINVAL;
        if (b.buf_len > 0) {
            if (!b.user_buf)
                return -EINVAL;
            /* Contiguous linear-map VA matching vmwgfx_msg.c:335,540 (safe for Fusion ARM64 HB). */
            kbuf = kzalloc(b.buf_len, GFP_KERNEL | __GFP_NOWARN);
            if (!kbuf)
                return -ENOMEM;
            if (b.is_write &&
                copy_from_user(kbuf, (const void __user *)(uintptr_t)b.user_buf,
                               b.buf_len)) {
                kfree(kbuf);
                return -EFAULT;
            }
        }

        /*
         * Exact ground-truth mapping from drivers/gpu/drm/vmwgfx/vmwgfx_msg_arm64.h
         * and vmwgfx_msg.c:163-170,212-219:
         *   HB OUT (is_write=1): x4=kbuf,        x5=cookie_lo(edi), x6=cookie_hi(ebp), x7=STR|WITH (0x18)
         *   HB IN  (is_write=0): x4=cookie_hi(esi), x5=kbuf,        x6=cookie_lo(ebp), x7=STR|WITH|DIR (0x1C)
         */
        x0 = CH_VMW_BD_MAGIC;
        x1 = (u64)b.ebx;
        x2 = (u64)b.ecx;
        x3 = (u64)((b.edx & 0xFFFF0000U) | CH_VMW_PORT_HB);
        if (b.is_write) {
            x4 = (u64)(uintptr_t)kbuf;
            x5 = (u64)b.edi;
            x6 = (u64)b.ebp;
            x7 = (CH_X86_IO_MAGIC << 32) | CH_X86_IO_W7_STR | CH_X86_IO_W7_WITH;
        } else {
            x4 = (u64)b.esi;
            x5 = (u64)(uintptr_t)kbuf;
            x6 = (u64)b.ebp;
            x7 = (CH_X86_IO_MAGIC << 32) | CH_X86_IO_W7_STR | CH_X86_IO_W7_WITH |
                 CH_X86_IO_W7_DIR;
        }
    } else {
        x0 = CH_VMW_BD_MAGIC;
        x1 = (u64)b.ebx;
        x2 = (u64)b.ecx;
        x3 = (u64)((b.edx & 0xFFFF0000U) | CH_VMW_PORT_LB);
        x4 = (u64)b.esi;
        x5 = (u64)b.edi;
        x6 = (u64)b.ebp;
        x7 = (CH_X86_IO_MAGIC << 32) | CH_X86_IO_W7_WITH | CH_X86_IO_W7_DIR |
             CH_X86_IO_W7_SZ32;
    }

    /* Normal syscall process context: TTBR1_EL1 live, local IRQs enabled. */
    asm volatile("mrs xzr, mdccsr_el0"
                 : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3),
                   "+r"(x4), "+r"(x5), "+r"(x6)
                 : "r"(x7)
                 : "memory");

    b.eax = (u32)x0;
    b.ebx = (u32)x1;
    b.ecx = (u32)x2;
    b.edx = (u32)x3;
    b.ebp = (u32)x6;
    if (b.port == CH_VMW_PORT_HB) {
        /* Never leak kernel linear-map bounce VA back to userspace. */
        if (b.is_write) {
            b.esi = 0;
            b.edi = (u32)x5;
        } else {
            b.esi = (u32)x4;
            b.edi = 0;
            if (b.buf_len > 0 &&
                copy_to_user((void __user *)(uintptr_t)b.user_buf, kbuf,
                             b.buf_len)) {
                kfree(kbuf);
                return -EFAULT;
            }
        }
        kfree(kbuf);
    } else {
        b.esi = (u32)x4;
        b.edi = (u32)x5;
    }

    if (copy_to_user((void __user *)arg, &b, sizeof(b)))
        return -EFAULT;
    return 0;
}

static bool chimera_is_shadow_dma_pt(const struct pci_dev *pdev)
{
    return pdev->class == 0x010802 || pdev->class == 0x0c0330 ||
           (pdev->vendor == 0x15ad && pdev->device == 0x07b0) ||
           pdev->class == 0x040300 || pdev->class == 0x010601 ||
           (pdev->class == 0x020000 && pdev->vendor == 0x8086 && pdev->device == 0x10d3);
}

static bool chimera_is_protected_drv(const char *name, bool allow_gpu_unbind,
                                     bool allow_ahci_unbind, bool allow_nvme_unbind, bool allow_xhci_unbind)
{
    if (!name || !name[0])
        return false;
    if ((!allow_ahci_unbind && !strcmp(name, "ahci")) ||
        !strcmp(name, "pcieport") ||
        (!allow_nvme_unbind && !strcmp(name, "nvme")) ||
        (!allow_xhci_unbind && !strcmp(name, "xhci_hcd")) ||
        !strcmp(name, "virtio-pci"))
        return true;
    if (!allow_gpu_unbind &&
        (!strcmp(name, "vmwgfx") ||
         !strcmp(name, "simple-framebuffer")))
        return true;
    return false;
}

static struct chimera_hlt_fast *hlt_ctrl(struct chimera_dev *d)
{
    return (void *)((u8 *)d->priv_va + CH_OFF_MON_DATA + CHIMERA_HLT_FAST_OFF);
}

static bool hlt_work(struct chimera_dev *d, struct chimera_irq_fast *q,
                     struct chimera_hlt_fast *h, u8 *ctx, u32 cpu)
{
    return !READ_ONCE(d->ready) || signal_pending(current) || smp_load_acquire(&h->park_req) ||
        smp_load_acquire((u32 *)(ctx + CH_CTX_OFF_STOP_REQ)) ||
        ((smp_load_acquire(&q->need_el0_mask) | smp_load_acquire(&h->force_el0_mask)) & BIT(cpu)) ||
        (!cpu && (!READ_ONCE(h->bsp_allow_kern_hlt) || smp_load_acquire(&q->force_el0)));
}

static bool hlt_irq(u8 *ctx)
{
    if (smp_load_acquire((u32 *)(ctx + CH_CTX_OFF_IRQ_LINE)))
        return true;
    for (int i = 0; i < 8; i++)
        if (smp_load_acquire((u32 *)(ctx + CH_CTX_OFF_HOST_IRR) + i))
            return true;
    return false;
}

static void spill_monitor_fp(struct chimera_dev *d, struct ch_cpu_save *cs)
{
    if (cs->initialized && !cs->mon_fp_saved) {
        u64 msp = cs->mon_sp;
        if (msp >= CH_PRIV_VA && msp - CH_PRIV_VA <= d->priv_size - 512ULL) {
            chimera_tramp_save_fp((u8 *)d->priv_va + (msp - CH_PRIV_VA));
            cs->mon_fp_saved = 1;
        }
    }
}

/* Return the subset that still needs the userspace wake path. A runner
 * may be in HLT, between monitor entries or executing translated code.
 * Publish the IRR before either wake. Never send an SGI under a slot lock. */
static u32 kick_runners(struct chimera_dev *d, u32 mask, bool force)
{
    struct task_struct *tasks[CHIMERA_MAX_VCPUS] = {};
    struct chimera_hlt_fast *h = hlt_ctrl(d);
    bool hlt_fast = (smp_load_acquire(&h->magic) == CHIMERA_HLT_FAST_MAGIC &&
                     READ_ONCE(h->enabled) && !smp_load_acquire(&h->park_req));
    u32 missing = mask;

    // A virtual SGI can take a host exit. Announce the whole batch
    // before issuing any SGI, so a busy first target cannot delay the
    // wake sequence of later targets. Include fallback and park races.
    for (int i = 0; i < CHIMERA_MAX_VCPUS; ++i)
        if (mask & BIT(i)) atomic64_inc(&d->vcpu_wake_seq[i]);
    // Pairs with prepare_to_wait's state barrier before the final
    // sequence/IRR check. Never skip the increment on an empty queue.
    smp_mb();
    for (int i = 0; i < CHIMERA_MAX_VCPUS; ++i)
        if ((mask & BIT(i)) && waitqueue_active(&d->vcpu_wq[i]))
            wake_up_interruptible(&d->vcpu_wq[i]);
    for (int i = 0; i < CHIMERA_MAX_VCPUS; ++i) {
        if (!(mask & BIT(i))) continue;
        spin_lock(&d->runner[i].lock);
        if (d->runner[i].task && READ_ONCE(d->ready) && (force || !smp_load_acquire(&h->park_req))) {
            tasks[i] = d->runner[i].task;
            get_task_struct(tasks[i]);
            missing &= ~BIT(i);
        }
        spin_unlock(&d->runner[i].lock);
    }
    for (int i = 0; i < CHIMERA_MAX_VCPUS; ++i) {
        if (!(mask & BIT(i))) continue;
        if (tasks[i]) {
            if (hlt_fast)
                atomic64_inc((atomic64_t *)&h->direct_kick_wake_cnt);
            kick_process(tasks[i]);
            put_task_struct(tasks[i]);
        }
    }
    return missing;
}

static bool fast_ipi(struct chimera_dev *d, struct chimera_irq_fast *q, u32 cpu, u64 mask)
{
    (void)q;
    return !kick_runners(d, (u32)mask & ~BIT(cpu), false);
}

static bool fast_call(struct chimera_dev *d, struct chimera_irq_fast *q,
                      u8 *ctx, u32 cpu, u64 code)
{
    struct chimera_fast_tables *t = (void *)((u8 *)d->priv_va + CH_OFF_MON_DATA + CH_TABLE_OFF);
    u64 *a = (u64 *)(ctx + CH_CTX_OFF_REQ_A0), *r = (u64 *)(ctx + CH_CTX_OFF_REQ_R0);
    u32 key = READ_ONCE(a[0]);
    if (!READ_ONCE(d->ready) || signal_pending(current) ||
        smp_load_acquire(&t->magic) != CH_TABLE_MAGIC) return false;
    switch (code) {
    case CH_HC_MMIO: {
        u64 gpa = READ_ONCE(a[0]);
        u64 sz = READ_ONCE(a[1]);
        u64 dir = READ_ONCE(a[2]);
        u64 b5 = smp_load_acquire(&t->ahci_bar5_gpa);
        if ((dir != 0 && dir != 1) || !b5 || gpa < b5 || (sz != 4 && sz != 2 && sz != 1) ||
            gpa + sz > b5 + 0x2000ULL)
            return false;
        {
            u32 o = (u32)(gpa - b5);
            u32 mask_lane = (sz == 4 && !(o & 3U)) ? 0xFFFFFFFFU
                          : (sz == 2 && !(o & 1U)) ? 0xFFFFU
                          : (sz == 1) ? 0xFFU : 0U;
            u32 ao = o & ~3U;
            u32 pmask = READ_ONCE(t->ahci_port_mask);
            u32 val = 0;
            void __iomem *bar = NULL;
            if (!mask_lane || !pmask)
                return false;
            if (dir == 1) {
                /* Kernel fast-write for pure W1C port status registers (PxIS/PxSERR/PxSNTF)
                 * ONLY when the port has zero in-flight issued commands (no refresh/complete race). */
                if (sz != 4 || (o & 3U) || ao < 0x100U || ao >= 0x1100U)
                    return false;
                {
                    u32 pi = (ao - 0x100U) >> 7;
                    u32 pr = (ao - 0x100U) & 0x7FU;
                    u32 wv = (u32)READ_ONCE(a[3]);
                    u32 pb = 0x100U + (pi << 7);
                    if (!(pmask & BIT(pi)))
                        return false;
                    if (pr != 0x10U && pr != 0x30U && pr != 0x3CU)
                        return false;
                    if (READ_ONCE(t->ahci_issued[pi]) != 0U)
                        return false;
                    rcu_read_lock();
                    for (unsigned int i = 0; i < ARRAY_SIZE(d->irq_slots); ++i) {
                        bar = rcu_dereference(d->irq_slots[i].fast_bar5);
                        if (bar) break;
                    }
                    if (!bar) {
                        rcu_read_unlock();
                        return false;
                    }
                    if (pr == 0x10U) {
                        /* Defer to userspace if hardware still has active CI/SACT or PIO-setup bit-1 fixup. */
                        if (readl(bar + pb + 0x38U) || readl(bar + pb + 0x34U) ||
                            ((wv & 1U) && !(wv & 2U) && (readl(bar + ao) & 2U))) {
                            rcu_read_unlock();
                            return false;
                        }
                    }
                    writel(wv, bar + ao);
                    rcu_read_unlock();
                    atomic64_inc((atomic64_t *)&t->ahci_fast_reads);
                    return true;
                }
            }
            rcu_read_lock();
            for (unsigned int i = 0; i < ARRAY_SIZE(d->irq_slots); ++i) {
                bar = rcu_dereference(d->irq_slots[i].fast_bar5);
                if (bar) break;
            }
            if (!bar) {
                rcu_read_unlock();
                return false;
            }
            if (ao == 0x00U) {
                val = (readl(bar + 0x00U) | BIT(31)) & ~(BIT(6) | BIT(7) | BIT(16) | BIT(17));
            } else if (ao == 0x04U || ao == 0x10U) {
                val = readl(bar + ao);
            } else if (ao == 0x0CU) {
                val = readl(bar + 0x0CU) & pmask;
            } else if (ao == 0x08U) {
                /* Read IS FIRST, then verify no port with in-flight issued commands has completed
                 * (prevents TOCTOU where IS reports completion before userspace refresh() copies PRDBC). */
                val = readl(bar + 0x08U) & pmask;
                {
                    u32 bits = pmask;
                    while (bits) {
                        u32 pi = __ffs(bits);
                        bits &= bits - 1;
                        u32 iss = READ_ONCE(t->ahci_issued[pi]);
                        if (iss) {
                            if (val & BIT(pi)) {
                                rcu_read_unlock();
                                return false;
                            }
                            {
                                u32 pb = 0x100U + (pi << 7);
                                u32 ci = readl(bar + pb + 0x38U);
                                u32 sa = readl(bar + pb + 0x34U);
                                if (iss & ~(ci | sa)) {
                                    rcu_read_unlock();
                                    return false;
                                }
                            }
                        }
                    }
                }
            } else if (ao >= 0x100U && ao < 0x1100U) {
                u32 pi = (ao - 0x100U) >> 7;
                u32 pr = (ao - 0x100U) & 0x7FU;
                if (!(pmask & BIT(pi))) {
                    val = 0;
                } else if (pr < 0x10U) {
                    rcu_read_unlock();
                    return false;
                } else if (pr == 0x10U) { /* PxIS */
                    u32 iss = READ_ONCE(t->ahci_issued[pi]);
                    val = readl(bar + ao);
                    if (iss) {
                        if (val != 0U) {
                            rcu_read_unlock();
                            return false;
                        }
                        {
                            u32 pb = 0x100U + (pi << 7);
                            u32 ci = readl(bar + pb + 0x38U);
                            u32 sa = readl(bar + pb + 0x34U);
                            if (iss & ~(ci | sa)) {
                                rcu_read_unlock();
                                return false;
                            }
                        }
                    }
                    if ((val & 3U) == 3U) {
                        rcu_read_unlock();
                        return false;
                    }
                } else if (pr == 0x34U || pr == 0x38U) { /* PxSACT / PxCI */
                    u32 pb = 0x100U + (pi << 7);
                    u32 iss = READ_ONCE(t->ahci_issued[pi]);
                    u32 ci = readl(bar + pb + 0x38U);
                    u32 sa = readl(bar + pb + 0x34U);
                    if (iss & ~(ci | sa)) {
                        rcu_read_unlock();
                        return false;
                    }
                    val = (pr == 0x38U) ? ci : sa;
                } else if (pr == 0x14U || pr == 0x18U || pr == 0x20U || pr == 0x24U ||
                           pr == 0x28U || pr == 0x2CU || pr == 0x30U || pr == 0x3CU) {
                    val = readl(bar + ao);
                } else {
                    val = 0;
                }
            } else {
                val = 0;
            }
            rcu_read_unlock();
            r[0] = (u64)((val >> ((o & 3U) * 8U)) & mask_lane);
            atomic64_inc((atomic64_t *)&t->ahci_fast_reads);
            return true;
        }
    }
    case CH_HC_PORT: {
        BmSvgaSelector *s = (void *)((u8 *)d->priv_va + CH_OFF_MON_DATA + BM_SELECTOR_OFF);
        u32 idx;
        // Preserve the BSP's pending device poll on a port exit.
        if (!cpu && q && smp_load_acquire(&q->force_el0)) return false;
        if (!a[2] && bm_uhci_fast_read(s, key, a[1], &r[0])) return true;
        {
            u32 svga_port = smp_load_acquire(&s->svga_port);
            if (!svga_port) svga_port = BM_SELECTOR_PORT;
            if (key != svga_port + 1 || a[1] != 4 ||
                cpu >= BM_SELECTOR_CPUS || smp_load_acquire(&s->enabled) != BM_SELECTOR_MAGIC ||
                !READ_ONCE(s->slot[cpu].pending)) return false;
        }
        idx = READ_ONCE(s->slot[cpu].index);
        if (a[2]) return bm_svga_shadow_write(s, cpu, idx, (u32)a[3]);
        // SVGA3 uses direct MMIO offsets. Never issue a physical INDEX
        // write or read a guest-virtualized register through this path.
        switch (idx) {
        case 1: case 4: case 5: case 15: case 16: case 21:
        case 31: case 43: case 44: case 50: case 51: case 55: case 56: case 57: case 81:
            break;
        default: return false;
        }
        rcu_read_lock();
        for (unsigned int i = 0; i < ARRAY_SIZE(d->irq_slots); ++i) {
            void __iomem *bar = rcu_dereference(d->irq_slots[i].fast_bar0);
            if (!bar) continue;
            r[0] = readl(bar + idx * 4);
            WRITE_ONCE(s->slot[cpu].pending, 0);
            s->slot[cpu].bar_reads++;
            rcu_read_unlock();
            return true;
        }
        rcu_read_unlock();
        return false;
    }
    case CH_HC_IPI:
        if (READ_ONCE(a[1]) || !fast_ipi(d, q, cpu, READ_ONCE(a[0]))) return false;
        t->stat[cpu].ipi++;
        return true;
    case CH_HC_CPUID:
        for (unsigned int i = 0; i < min_t(u32, READ_ONCE(t->count), ARRAY_SIZE(t->cpuid)); i++) {
            if (key != t->cpuid[i].leaf || (u32)a[1] != t->cpuid[i].sub) continue;
            for (int j = 0; j < 4; j++) r[j] = t->cpuid[i].out[j];
            if (key == 1) r[1] = (r[1] & 0xffffff) | (cpu << 24);
            if (key == 11 || key == 0x1f) r[3] = cpu;
            t->stat[cpu].id++;
            return true;
        }
        return false;
    case CH_HC_RDMSR:
        if (key >= ARRAY_SIZE(t->valid) || !t->valid[key]) return false;
        r[0] = smp_load_acquire(&t->msr[key]);
        if (key == 16) r[0] = arch_timer_read_cntvct_el0() * 125 / 3 - r[0];
        r[1] = 0;
        t->stat[cpu].rd++;
        return true;
    }
    return false;
}

/* True consumes HLT. Completed waits needing service use HC_IRQ, which
 * has the same r0 sentinel and never performs a second idle wait. */
static bool handle_hlt(struct chimera_dev *d, struct ch_cpu_save *cs,
                       struct chimera_irq_fast *q, u8 *ctx, u32 cpu, u64 *code)
{
    struct chimera_hlt_fast *h = hlt_ctrl(d);
    u64 now, deadline, poll = 0, timer = 0, seq, ns, begin;
    u32 us, freq = arch_timer_get_cntfrq();

    if (smp_load_acquire(&h->magic) != CHIMERA_HLT_FAST_MAGIC)
        return false;
    if (!READ_ONCE(h->enabled) || !freq || hlt_work(d,q,h,ctx,cpu)) {
        if (!cpu) {
            if (READ_ONCE(q->force_el0)) h->bsp_force++;
            else h->bsp_work++;
        }
        h->el0_hlt_cnt[cpu]++;
        return false;
    }
    if (hlt_irq(ctx)) {
        /* New host posts need only the monitor merge, no EL0 polling. */
        if (!cpu) h->bsp_host++;
        WRITE_ONCE(*(u64 *)(ctx + CH_CTX_OFF_REQ_R1), 0);
        smp_store_release((u64 *)(ctx + CH_CTX_OFF_REQ_R0), ~0ULL);
        return true;
    }
    /* Local IRR was priority-checked in SVC_HLT. Count, never veto. */
    if (!cpu)
        for (int w = 0; w < 8; ++w)
            if (READ_ONCE(((u32 *)(ctx + CH_CTX_OFF_APIC_IRR))[w])) {
                h->bsp_local++;
                break;
            }
    // Anchor the host sleep at the point where the remaining time is
    // measured. Spilling FP or being preempted must not restart that wait.
    begin = ktime_get_ns();
    now = arch_timer_read_cntvct_el0();
    deadline = READ_ONCE(*(u64 *)(ctx + CH_CTX_OFF_REQ_A1));
    us = cpu ? READ_ONCE(h->ap_max_hlt_us) : READ_ONCE(h->bsp_max_hlt_us);
    ns = (u64)(us ?: (cpu ? 200000 : 10000)) * NSEC_PER_USEC;
    if (!cpu) {
        u64 interval = READ_ONCE(q->poll_interval_ticks);
        if (interval)
            poll = READ_ONCE(q->last_el0_tick[0]) + interval;
        timer = READ_ONCE(h->bsp_next_timer_tick);
        if (poll && (!deadline || poll < deadline)) deadline = poll;
        if (timer && (!deadline || timer < deadline)) deadline = timer;
    }
    if (deadline)
        ns = deadline <= now ? 0 : min_t(u64, ns,
             mul_u64_u32_div(min_t(u64, deadline - now, (u64)freq * 5), NSEC_PER_SEC, freq));
    if (ns) {
        DEFINE_WAIT(wait);
        ktime_t expires = ns_to_ktime(begin + ns);
        u32 budget = READ_ONCE(d->hlt_poll_ns[cpu]) ?: 16000;
        u64 poll_end = begin + min_t(u64, ns, budget);

        seq = atomic64_read(&d->vcpu_wake_seq[cpu]);
        smp_mb();
        spill_monitor_fp(d, cs);
        kernel_neon_end();
        // With Linux IRQs and preemption enabled, absorb very short
        // idle gaps without a sleep/wake context switch. A reschedule,
        // new work or an interrupt always takes priority.
        while (!need_resched() && ktime_get_ns() < poll_end &&
               atomic64_read(&d->vcpu_wake_seq[cpu]) == seq &&
               !hlt_work(d,q,h,ctx,cpu) && !hlt_irq(ctx))
            cpu_relax();
        if (atomic64_read(&d->vcpu_wake_seq[cpu]) == seq &&
            !hlt_work(d,q,h,ctx,cpu) && !hlt_irq(ctx) &&
            ktime_before(ktime_get(), expires)) {
            for (;;) {
                ktime_t at;
                prepare_to_wait(&d->vcpu_wq[cpu], &wait, TASK_INTERRUPTIBLE);
                at = ktime_get();
                if (atomic64_read(&d->vcpu_wake_seq[cpu]) != seq ||
                    hlt_work(d,q,h,ctx,cpu) || hlt_irq(ctx) ||
                    !ktime_before(at, expires))
                    break;
                if (!schedule_hrtimeout_range(&expires, 0, HRTIMER_MODE_ABS))
                    break;
            }
            finish_wait(&d->vcpu_wq[cpu], &wait);
        }
        // Track short wake bursts independently on each CPU. Avoid
        // extending the busy wait for repeated long idle intervals.
        u64 elapsed = ktime_get_ns() - begin;
        if (elapsed <= 300000 && elapsed >= budget / 2 && budget < 250000)
            WRITE_ONCE(d->hlt_poll_ns[cpu], budget * 2);
        else if (elapsed > 1500000 && budget > 16000)
            WRITE_ONCE(d->hlt_poll_ns[cpu], budget / 2);
        kernel_neon_begin();
        h->total_sleep_us[cpu] += (ktime_get_ns() - begin) / NSEC_PER_USEC;
    }
    h->kern_hlt_cnt[cpu]++;
    WRITE_ONCE(*(u64 *)(ctx + CH_CTX_OFF_REQ_R1), 0);
    smp_store_release((u64 *)(ctx + CH_CTX_OFF_REQ_R0), ~0ULL);
    now = arch_timer_read_cntvct_el0();
    if (hlt_work(d,q,h,ctx,cpu) || (poll && now >= poll) || (timer && now >= timer)) {
        *code = CH_HC_IRQ;
        WRITE_ONCE(q->last_el0_tick[cpu], now);
        return false;
    }
    return true;
}

static irqreturn_t chimera_irq_isr(int irq, void *dev_id)
{
    struct chimera_irq_slot *sl = (struct chimera_irq_slot *)dev_id;

    (void)irq;
    if (!READ_ONCE(sl->active))
        return IRQ_NONE;

    if (sl->is_svga3 && sl->svga_bar0) {
        u32 st = readl(sl->svga_bar0 + CH_SVGA3_REG_IRQ_STATUS);
        if (!st)
            return IRQ_NONE;
        writel(st, sl->svga_bar0 + CH_SVGA3_REG_IRQ_STATUS); /* W1C prevents level-IRQ storm */
        atomic_or((int)st, &sl->status_latch);
    }

    /* Mask exclusive level interrupts until userspace acknowledges the device. */
    if (sl->exclusive_intx && !atomic_xchg(&sl->masked, 1))
        disable_irq_nosync(irq);
    atomic_inc(&sl->count);
    /* The worker publishes descriptor and latch updates before kicking the
     * selected vCPU. An earlier BSP kick races DMA and duplicates every IRQ. */
    wake_up_interruptible(&sl->wq);
    return IRQ_HANDLED;
}

static void chimera_svga3_quiesce_mmio(struct pci_dev *pdev,
                                       void __iomem *bar0,
                                       bool disable_display)
{
    u16 cmd = 0;
    u32 st;

    if (!pdev || !bar0)
        return;
    if (pci_read_config_word(pdev, PCI_COMMAND, &cmd) != PCIBIOS_SUCCESSFUL ||
        !(cmd & PCI_COMMAND_MEMORY))
        return;
    writel(0, bar0 + CH_SVGA3_REG_IRQMASK);
    st = readl(bar0 + CH_SVGA3_REG_IRQ_STATUS);
    if (st)
        writel(st, bar0 + CH_SVGA3_REG_IRQ_STATUS);
    if (disable_display) {
        writel(0, bar0 + CH_SVGA3_REG_CONFIG_DONE);
        writel(0, bar0 + CH_SVGA3_REG_ENABLE);
    }
    /* Flush posted BAR0 writes before freeing IRQ or re-binding vmwgfx. */
    (void)readl(bar0 + CH_SVGA3_REG_IRQ_STATUS);
}

static void chimera_irq_slot_free(struct chimera_irq_slot *sl, bool quiesce_display)
{
    if (!sl->pdev && !sl->active)
        return;

    WRITE_ONCE(sl->active, false);
    if (sl->is_svga3 || sl->is_ahci) {
        if (sl->is_svga3)
            RCU_INIT_POINTER(sl->fast_bar0, NULL);
        if (sl->is_ahci)
            RCU_INIT_POINTER(sl->fast_bar5, NULL);
        synchronize_rcu();
    }
    wake_up_interruptible_all(&sl->wq);
    if (sl->is_svga3 && sl->svga_bar0 && sl->pdev && !sl->pdev->driver)
        chimera_svga3_quiesce_mmio(sl->pdev, sl->svga_bar0, quiesce_display);
    if (sl->irq > 0 && sl->exclusive_intx) {
        pci_intx(sl->pdev, 0);
        synchronize_irq(sl->irq);
        if (atomic_xchg(&sl->masked, 0))
            enable_irq(sl->irq);
    }
    if (sl->irq > 0)
        free_irq(sl->irq, sl);
    if (sl->host_msi) {
        pci_free_irq_vectors(sl->pdev);
        devres_release_group(&sl->pdev->dev, sl);
        sl->host_msi = false;
    }
    if (sl->svga_bar0) {
        iounmap(sl->svga_bar0);
        sl->svga_bar0 = NULL;
    }
    if (sl->ahci_bar5) {
        iounmap(sl->ahci_bar5);
        sl->ahci_bar5 = NULL;
    }
    if (sl->pdev) {
        pci_dev_put(sl->pdev);
        sl->pdev = NULL;
    }
    sl->irq = 0;
    sl->is_svga3 = false;
    sl->is_ahci = false;
}

static void chimera_release_resources(struct chimera_dev *d)
{
    int i;
    bool svga_quiesced = false;

    mutex_lock(&d->lock);
    smp_store_release(&d->ready, false);
    if (READ_ONCE(d->mem_mapped))
        WRITE_ONCE(d->cold_clean, false);

    for (i = 0; i < CHIMERA_MAX_IRQ_SLOTS; i++) {
        struct chimera_irq_slot *sl = &d->irq_slots[i];
        if (sl->active || sl->pdev) {
            if (sl->is_svga3 && sl->svga_bar0 && sl->pdev && !sl->pdev->driver)
                svga_quiesced = true;
            chimera_irq_slot_free(sl, true);
        }
    }

    for (i = 0; i < CHIMERA_MAX_BAR_MAPS; i++) {
        struct chimera_bar_slot *sl = &d->bar_slots[i];
        if (sl->active && sl->pdev) {
            struct pci_dev *pdev = sl->pdev;
            bool has_drv;

            device_lock(&pdev->dev);
            has_drv = (pdev->driver != NULL);
            device_unlock(&pdev->dev);

            if (!has_drv) {
                if (!svga_quiesced &&
                    pdev->vendor == CH_SVGA3_VENDOR_ID &&
                    pdev->device == CH_SVGA3_DEVICE_ID &&
                    sl->bar_idx == 0 &&
                    sl->raw_start &&
                    sl->raw_len >= (CH_SVGA3_REG_IRQ_STATUS + 4)) {
                    void __iomem *bar0 = ioremap(
                        (resource_size_t)sl->raw_start,
                        min_t(resource_size_t, (resource_size_t)sl->raw_len, 0x1000));
                    if (bar0) {
                        chimera_svga3_quiesce_mmio(pdev, bar0, true);
                        iounmap(bar0);
                        svga_quiesced = true;
                    }
                }
                if (sl->master_by_us)
                    pci_clear_master(pdev);
                if (sl->enabled_by_us)
                    pci_disable_device(pdev);
            }
            pci_dev_put(pdev);
        }
        memset(sl, 0, sizeof(*sl));
    }
    mutex_unlock(&d->lock);
    pr_info("chimeravm_el1: released PCI/BAR/IRQ slots (svga_quiesced=%u)\n",
            svga_quiesced ? 1U : 0U);
}

static long chimera_ioc_irq_ctl(struct chimera_dev *d, unsigned long arg)
{
    struct chimera_irq_ctl c;
    struct chimera_irq_slot *sl = NULL;
    int i;

    if (copy_from_user(&c, (void __user *)arg, sizeof(c)))
        return -EFAULT;
    if (c.dev >= 32 || c.fn >= 8)
        return -EINVAL;

    switch (c.op) {
    case CHIMERA_IRQ_OP_ENABLE: {
        struct pci_dev *pdev;
        bool is_svga3, is_ahci, has_drv;
        void __iomem *bar0 = NULL;
        void __iomem *bar5 = NULL;
        int ret, free_idx = -1;

        mutex_lock(&d->lock);
        for (i = 0; i < CHIMERA_MAX_IRQ_SLOTS; i++) {
            struct chimera_irq_slot *s = &d->irq_slots[i];
            if (s->active && s->domain == c.domain && s->bus == c.bus &&
                s->dev == c.dev && s->fn == c.fn) {
                c.pad = s->host_msi;
                c.count = (u32)atomic_read(&s->count);
                c.rsvd  = (u32)atomic_read(&s->status_latch);
                mutex_unlock(&d->lock);
                if (copy_to_user((void __user *)arg, &c, sizeof(c)))
                    return -EFAULT;
                return 0;
            }
            if (!s->active && !s->pdev && free_idx < 0 &&
                atomic_read(&s->waiters) == 0)
                free_idx = i;
        }
        if (free_idx < 0) {
            mutex_unlock(&d->lock);
            return -ENOSPC;
        }

        pdev = pci_get_domain_bus_and_slot((int)c.domain, (u8)c.bus,
                                           PCI_DEVFN(c.dev, c.fn));
        if (!pdev) {
            mutex_unlock(&d->lock);
            return -ENODEV;
        }
        if (pdev->irq <= 0 && !chimera_is_shadow_dma_pt(pdev)) {
            pci_dev_put(pdev);
            mutex_unlock(&d->lock);
            return -EINVAL;
        }

        device_lock(&pdev->dev);
        has_drv = (pdev->driver != NULL);
        device_unlock(&pdev->dev);

        is_svga3 = (pdev->vendor == CH_SVGA3_VENDOR_ID &&
                    pdev->device == CH_SVGA3_DEVICE_ID);
        is_ahci  = (pdev->class == 0x010601);
        if (chimera_is_shadow_dma_pt(pdev) && (has_drv || pci_dev_msi_enabled(pdev))) {
            pci_dev_put(pdev);
            mutex_unlock(&d->lock);
            return -EBUSY;
        }
        if (is_svga3) {
            resource_size_t b0_start, b0_len;
            unsigned long b0_flags;

            if (has_drv) {
                pr_warn("chimeravm_el1: refuse SVGA3 IRQ attach while host driver bound on %04x:%02x:%02x.%u\n",
                        c.domain, c.bus, c.dev, c.fn);
                pci_dev_put(pdev);
                mutex_unlock(&d->lock);
                return -EBUSY;
            }
            b0_start = pci_resource_start(pdev, 0);
            b0_len   = pci_resource_len(pdev, 0);
            b0_flags = pci_resource_flags(pdev, 0);
            if (!(b0_flags & IORESOURCE_MEM) || !b0_start ||
                b0_len < (CH_SVGA3_REG_IRQ_STATUS + 4)) {
                pci_dev_put(pdev);
                mutex_unlock(&d->lock);
                return -EINVAL;
            }
            bar0 = ioremap(b0_start, min_t(resource_size_t, b0_len, 0x1000));
            if (!bar0) {
                pci_dev_put(pdev);
                mutex_unlock(&d->lock);
                return -ENOMEM;
            }
        }
        if (is_ahci) {
            resource_size_t b5_start = pci_resource_start(pdev, 5);
            resource_size_t b5_len   = pci_resource_len(pdev, 5);
            unsigned long b5_flags   = pci_resource_flags(pdev, 5);
            if ((b5_flags & IORESOURCE_MEM) && b5_start && b5_len >= 0x180) {
                bar5 = ioremap(b5_start, min_t(resource_size_t, b5_len, 0x2000));
            }
        }

        sl = &d->irq_slots[free_idx];
        sl->domain    = c.domain;
        sl->bus       = c.bus;
        sl->dev       = c.dev;
        sl->fn        = c.fn;
        atomic_set(&sl->masked, 0);
        /* Fusion's SATA legacy line is shared. Keep the Windows-facing
         * INTx latch, but prefer a dedicated MSI for host completions. */
        /* MSI metadata is managed by devres even after vector teardown.
         * Scope it to this unbound owner so device_attach can probe again. */
        sl->host_msi = false;
        if ((chimera_is_shadow_dma_pt(pdev) || is_svga3) &&
            devres_open_group(&pdev->dev, sl, GFP_KERNEL)) {
            sl->host_msi = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_MSIX | PCI_IRQ_MSI) == 1;
            devres_close_group(&pdev->dev, sl);
            if (!sl->host_msi)
                devres_release_group(&pdev->dev, sl);
        }
        sl->irq = sl->host_msi ? pci_irq_vector(pdev, 0) : pdev->irq;
        sl->exclusive_intx = !sl->host_msi && chimera_is_shadow_dma_pt(pdev);
        sl->is_svga3  = is_svga3;
        sl->is_ahci   = (is_ahci && bar5 != NULL);
        sl->svga_bar0 = bar0;
        sl->ahci_bar5 = bar5;
        sl->pdev      = pdev;
        atomic_set(&sl->count, 0);
        atomic_set(&sl->status_latch, 0);
        WRITE_ONCE(sl->active, true);

        ret = request_irq(sl->irq, chimera_irq_isr, (sl->exclusive_intx || sl->host_msi) ? 0 : IRQF_SHARED,
                          "chimeravm_pt", sl);
        if (ret) {
            WRITE_ONCE(sl->active, false);
            if (sl->svga_bar0) {
                iounmap(sl->svga_bar0);
                sl->svga_bar0 = NULL;
            }
            if (sl->ahci_bar5) {
                iounmap(sl->ahci_bar5);
                sl->ahci_bar5 = NULL;
            }
            if (sl->host_msi) {
                pci_free_irq_vectors(sl->pdev);
                devres_release_group(&sl->pdev->dev, sl);
                sl->host_msi = false;
            }
            pci_dev_put(sl->pdev);
            sl->pdev = NULL;
            sl->irq = 0;
            sl->is_svga3 = false;
            mutex_unlock(&d->lock);
            return ret;
        }
        if (sl->is_svga3)
            rcu_assign_pointer(sl->fast_bar0, sl->svga_bar0);
        if (sl->is_ahci)
            rcu_assign_pointer(sl->fast_bar5, sl->ahci_bar5);
        if (sl->exclusive_intx)
            pci_intx(pdev, 1);
        if (num_online_cpus() >= 5 && (sl->exclusive_intx || sl->host_msi || is_svga3)) {
            int core = is_svga3 ? 1 : pdev->class == 0x020000 ? 2 :
                       pdev->class == 0x0c0330 && num_online_cpus() >= 6 ? 5 :
                       (pdev->class == 0x010601 || pdev->class == 0x010802) ? 4 : 3;
            int rc = irq_set_affinity(sl->irq, cpumask_of(core));
            pr_info("[AFFINITY] irq=%d cpu=%d rc=%d\n", sl->irq, core, rc);
        }
        pr_info("chimeravm_el1: IRQ_CTL enabled %04x:%02x:%02x.%u irq=%d svga3=%u\n",
                c.domain, c.bus, c.dev, c.fn, sl->irq, is_svga3 ? 1U : 0U);
        c.count = 0;
        c.pad = sl->host_msi;
        c.rsvd  = 0;
        mutex_unlock(&d->lock);
        if (copy_to_user((void __user *)arg, &c, sizeof(c)))
            return -EFAULT;
        return 0;
    }
    case CHIMERA_IRQ_OP_UNMASK:
        mutex_lock(&d->lock);
        for (i = 0; i < CHIMERA_MAX_IRQ_SLOTS; i++) {
            sl = &d->irq_slots[i];
            if (sl->active && sl->domain == c.domain && sl->bus == c.bus &&
                sl->dev == c.dev && sl->fn == c.fn && (sl->exclusive_intx || sl->host_msi)) {
                if (atomic_xchg(&sl->masked, 0))
                    enable_irq(sl->irq);
                mutex_unlock(&d->lock);
                return 0;
            }
        }
        mutex_unlock(&d->lock);
        return -ENOENT;
    case CHIMERA_IRQ_OP_RETURN_SHADOW:
        mutex_lock(&d->lock);
        for (i = 0; i < CHIMERA_MAX_BAR_MAPS; i++) {
            struct chimera_bar_slot *b = &d->bar_slots[i];
            if (b->active && b->domain == c.domain && b->bus == c.bus &&
                b->dev == c.dev && b->fn == c.fn && chimera_is_shadow_dma_pt(b->pdev)) {
                struct pci_dev *p = b->pdev;
                int j, ret;
                bool enabled = false, master = false;
                pci_dev_get(p);
                for (j = 0; j < CHIMERA_MAX_IRQ_SLOTS; ++j)
                    if (d->irq_slots[j].pdev == p)
                        chimera_irq_slot_free(&d->irq_slots[j], false);
                for (j = 0; j < CHIMERA_MAX_BAR_MAPS; ++j) {
                    b = &d->bar_slots[j];
                    if (!b->active || b->pdev != p) continue;
                    enabled |= b->enabled_by_us;
                    master |= b->master_by_us;
                    memset(b, 0, sizeof(*b));
                    pci_dev_put(p);
                }
                if (master) pci_clear_master(p);
                if (enabled) pci_disable_device(p);
                mutex_unlock(&d->lock);
                ret = device_attach(&p->dev);
                pci_dev_put(p);
                return ret > 0 ? 0 : (ret ? ret : -ENODEV);
            }
        }
        mutex_unlock(&d->lock);
        return -ENOENT;
    case CHIMERA_IRQ_OP_WAIT: {
        u32 last = c.count;
        long rc = 0;

        mutex_lock(&d->lock);
        for (i = 0; i < CHIMERA_MAX_IRQ_SLOTS; i++) {
            struct chimera_irq_slot *s = &d->irq_slots[i];
            if (s->active && s->domain == c.domain && s->bus == c.bus &&
                s->dev == c.dev && s->fn == c.fn) {
                sl = s;
                atomic_inc(&sl->waiters);
                break;
            }
        }
        mutex_unlock(&d->lock);

        if (!sl)
            return -ENOENT;

        if (c.timeout_ms > 0) {
            unsigned long tmo = msecs_to_jiffies(min_t(u32, c.timeout_ms, 60000U));
            rc = wait_event_interruptible_timeout(
                sl->wq,
                (u32)atomic_read(&sl->count) != last || !READ_ONCE(sl->active),
                tmo);
        }

        c.count = (u32)atomic_read(&sl->count);
        /* An interrupted wait must leave W1C causes for the retry. */
        if (rc != -ERESTARTSYS)
            c.rsvd = (u32)atomic_xchg(&sl->status_latch, 0);
        atomic_dec(&sl->waiters);

        if (rc == -ERESTARTSYS)
            return -EINTR;
        if (copy_to_user((void __user *)arg, &c, sizeof(c)))
            return -EFAULT;
        return 0;
    }
    case CHIMERA_IRQ_OP_DISABLE: {
        mutex_lock(&d->lock);
        for (i = 0; i < CHIMERA_MAX_IRQ_SLOTS; i++) {
            struct chimera_irq_slot *s = &d->irq_slots[i];
            if (s->active && s->domain == c.domain && s->bus == c.bus &&
                s->dev == c.dev && s->fn == c.fn) {
                sl = s;
                break;
            }
        }
        if (!sl) {
            mutex_unlock(&d->lock);
            return -ENOENT;
        }
        c.count = (u32)atomic_read(&sl->count);
        c.rsvd  = (u32)atomic_xchg(&sl->status_latch, 0);
        chimera_irq_slot_free(sl, false);
        pr_info("chimeravm_el1: IRQ_CTL disabled %04x:%02x:%02x.%u total=%u\n",
                c.domain, c.bus, c.dev, c.fn, c.count);
        mutex_unlock(&d->lock);
        if (copy_to_user((void __user *)arg, &c, sizeof(c)))
            return -EFAULT;
        return 0;
    }
    default:
        return -EINVAL;
    }
}

static long chimera_ioc_scan_pci(unsigned long arg)
{
    struct chimera_pci_list *list;
    struct pci_dev *pdev = NULL;
    u32 count = 0;

    list = kzalloc(sizeof(*list), GFP_KERNEL);
    if (!list)
        return -ENOMEM;

    for_each_pci_dev(pdev) {
        struct chimera_pci_dev *cd;
        int i;

        if (count >= CHIMERA_MAX_PCI_DEVS) {
            pci_dev_put(pdev);
            break;
        }
        cd = &list->devs[count++];
        cd->domain        = pdev->bus ? (u32)pci_domain_nr(pdev->bus) : 0;
        cd->bus           = pdev->bus ? pdev->bus->number : 0;
        cd->dev           = PCI_SLOT(pdev->devfn);
        cd->fn            = PCI_FUNC(pdev->devfn);
        cd->irq           = (pdev->irq > 0 && pdev->irq < 256) ? (u8)pdev->irq : 0;
        cd->vendor        = pdev->vendor;
        cd->device        = pdev->device;
        cd->subsys_vendor = pdev->subsystem_vendor;
        cd->subsys_device = pdev->subsystem_device;
        cd->class_code    = pdev->class;
        cd->rev           = pdev->revision;
        cd->hdr_type      = pdev->hdr_type;

        device_lock(&pdev->dev);
        if (pdev->driver) {
            cd->in_use = 1;
            if (pdev->driver->name)
                strscpy(cd->driver, pdev->driver->name, sizeof(cd->driver));
        }
        device_unlock(&pdev->dev);

        for (i = 0; i < 6; i++) {
            cd->bar[i].start = (u64)pci_resource_start(pdev, i);
            cd->bar[i].len   = (u64)pci_resource_len(pdev, i);
            cd->bar[i].flags = (u32)pci_resource_flags(pdev, i);
        }
    }

    list->count = count;
    if (copy_to_user((void __user *)arg, list, sizeof(*list))) {
        kfree(list);
        return -EFAULT;
    }
    kfree(list);
    return 0;
}

static long chimera_ioc_pci_cfg(unsigned long arg)
{
    struct chimera_pci_cfg c;
    struct pci_dev *pdev;
    int ret;

    if (copy_from_user(&c, (void __user *)arg, sizeof(c)))
        return -EFAULT;
    if (c.dev >= 32 || c.fn >= 8)
        return -EINVAL;
    if (c.size != 1 && c.size != 2 && c.size != 4)
        return -EINVAL;
    if (c.reg >= 4096 || (u64)c.reg + c.size > 4096)
        return -EINVAL;
    if ((c.size == 2 && (c.reg & 1)) || (c.size == 4 && (c.reg & 3)))
        return -EINVAL;

    pdev = pci_get_domain_bus_and_slot((int)c.domain, (u8)c.bus,
                                       PCI_DEVFN(c.dev, c.fn));
    if (!pdev)
        return -ENODEV;

    if (c.is_write) {
        switch (c.size) {
        case 1:
            ret = pci_write_config_byte(pdev, (int)c.reg, (u8)c.val);
            break;
        case 2:
            ret = pci_write_config_word(pdev, (int)c.reg, (u16)c.val);
            break;
        default:
            ret = pci_write_config_dword(pdev, (int)c.reg, c.val);
            break;
        }
    } else {
        u8 v8 = 0;
        u16 v16 = 0;
        u32 v32 = 0;
        c.val = 0;
        switch (c.size) {
        case 1:
            ret = pci_read_config_byte(pdev, (int)c.reg, &v8);
            c.val = v8;
            break;
        case 2:
            ret = pci_read_config_word(pdev, (int)c.reg, &v16);
            c.val = v16;
            break;
        default:
            ret = pci_read_config_dword(pdev, (int)c.reg, &v32);
            c.val = v32;
            break;
        }
    }
    pci_dev_put(pdev);

    if (ret != PCIBIOS_SUCCESSFUL)
        return pcibios_err_to_errno(ret);
    if (!c.is_write && copy_to_user((void __user *)arg, &c, sizeof(c)))
        return -EFAULT;
    return 0;
}

static long chimera_ioc_map_bar(struct chimera_dev *d, unsigned long arg)
{
    struct chimera_bar_map b;
    struct pci_dev *pdev;
    resource_size_t start, len;
    unsigned long flags;
    phys_addr_t phys_page;
    u64 page_off, map_len;
    char drv_name[32] = {0};
    bool has_drv = false;
    bool enabled_by_us = false;
    bool master_by_us = false;
    bool is_prefetch = false;
    bool allow_gpu_unbind = false, allow_ahci_unbind, allow_nvme_unbind, allow_xhci_unbind;
    bool detached = false;
    bool req_unbind = false;
    bool req_master = false;
    int i, slot_idx = -1;

    if (copy_from_user(&b, (void __user *)arg, sizeof(b)))
        return -EFAULT;
    if (b.dev >= 32 || b.fn >= 8 || b.bar_idx >= 6)
        return -EINVAL;
    allow_gpu_unbind = ((b.pad & CHIMERA_BAR_MAP_F_ALLOW_GPU_UNBIND) != 0);
    allow_ahci_unbind = ((b.pad & CHIMERA_BAR_MAP_F_ALLOW_AHCI_UNBIND) != 0);
    allow_nvme_unbind = b.pad & CHIMERA_BAR_MAP_F_ALLOW_NVME_UNBIND;
    allow_xhci_unbind = b.pad & CHIMERA_BAR_MAP_F_ALLOW_XHCI_UNBIND;
    req_unbind = allow_nvme_unbind || allow_xhci_unbind || allow_ahci_unbind || ((b.pad & (CHIMERA_BAR_MAP_F_UNBIND | CHIMERA_BAR_MAP_F_ALLOW_GPU_UNBIND)) != 0);
    req_master = ((b.pad & CHIMERA_BAR_MAP_F_BUS_MASTER) != 0);

    pdev = pci_get_domain_bus_and_slot((int)b.domain, (u8)b.bus,
                                       PCI_DEVFN(b.dev, b.fn));
    if (!pdev)
        return -ENODEV;

    /* Only direct, coherent, identity DMA can consume the CMA addresses. */
    if (chimera_is_shadow_dma_pt(pdev) && req_master &&
        (!dev_is_dma_coherent(&pdev->dev) || device_iommu_mapped(&pdev->dev) ||
         pdev->dev.dma_range_map || get_dma_ops(&pdev->dev))) {
        pci_dev_put(pdev);
        return -EOPNOTSUPP;
    }
    start = pci_resource_start(pdev, b.bar_idx);
    len   = pci_resource_len(pdev, b.bar_idx);
    flags = pci_resource_flags(pdev, b.bar_idx);
    is_prefetch = ((flags & IORESOURCE_PREFETCH) != 0);

    b.mmap_off   = 0;
    b.phys_start = (u64)start;
    b.len        = (u64)len;
    b.is_io      = (flags & IORESOURCE_IO) ? 1U : 0U;

    if (!(flags & IORESOURCE_MEM) || start == 0 || len == 0) {
        pci_dev_put(pdev);
        if (copy_to_user((void __user *)arg, &b, sizeof(b)))
            return -EFAULT;
        return -EINVAL;
    }

    phys_page = (phys_addr_t)start & PAGE_MASK;
    page_off  = (u64)start & ~PAGE_MASK;
    if (len > (~0ULL - page_off - (PAGE_SIZE - 1))) {
        pci_dev_put(pdev);
        return -EINVAL;
    }
    map_len = PAGE_ALIGN(page_off + (u64)len);

    device_lock(&pdev->dev);
    if (pdev->driver) {
        has_drv = true;
        if (pdev->driver->name)
            strscpy(drv_name, pdev->driver->name, sizeof(drv_name));
    }
    device_unlock(&pdev->dev);

    if (has_drv && req_unbind) {
        if (chimera_is_protected_drv(drv_name, allow_gpu_unbind, allow_ahci_unbind, allow_nvme_unbind, allow_xhci_unbind)) {
            pr_warn("chimeravm_el1: refuse unbind of protected drv=%s for %04x:%02x:%02x.%u (allow_gpu=%u)\n",
                    drv_name, b.domain, b.bus, b.dev, b.fn,
                    allow_gpu_unbind ? 1U : 0U);
            pci_dev_put(pdev);
            return -EBUSY;
        }
        pr_info("chimeravm_el1: unbinding drv=%s from %04x:%02x:%02x.%u on explicit request (allow_gpu=%u)\n",
                drv_name, b.domain, b.bus, b.dev, b.fn,
                allow_gpu_unbind ? 1U : 0U);
        device_release_driver(&pdev->dev);
        device_lock(&pdev->dev);
        has_drv = (pdev->driver != NULL);
        detached = !has_drv;
        if (detached)
            drv_name[0] = '\0';
        else if (req_master) {
            device_unlock(&pdev->dev);
            pci_dev_put(pdev);
            return -EBUSY;
        }
        device_unlock(&pdev->dev);
    }

    mutex_lock(&d->lock);
    for (i = 0; i < CHIMERA_MAX_BAR_MAPS; i++) {
        struct chimera_bar_slot *sl = &d->bar_slots[i];
        if (sl->active && sl->domain == b.domain && sl->bus == b.bus &&
            sl->dev == b.dev && sl->fn == b.fn && sl->bar_idx == b.bar_idx) {
            slot_idx = i;
            break;
        }
    }
    if (slot_idx < 0) {
        for (i = 0; i < CHIMERA_MAX_BAR_MAPS; i++) {
            if (!d->bar_slots[i].active) {
                slot_idx = i;
                break;
            }
        }
    }
    if (slot_idx < 0) {
        mutex_unlock(&d->lock);
        if (detached && device_attach(&pdev->dev) <= 0)
            pr_warn("chimeravm_el1: driver restore failed for %s\n", pci_name(pdev));
        pci_dev_put(pdev);
        return -ENOSPC;
    }

    if (!has_drv) {
        if (!pci_is_enabled(pdev)) {
            int err = pci_enable_device_mem(pdev);
            if (err) {
                mutex_unlock(&d->lock);
                if (detached && device_attach(&pdev->dev) <= 0)
                    pr_warn("chimeravm_el1: driver restore failed for %s\n", pci_name(pdev));
                pci_dev_put(pdev);
                return err;
            }
            enabled_by_us = true;
        }
        if (req_master) {
            pci_set_master(pdev);
            master_by_us = true;
        }
    } else if (req_master) {
        pr_warn("chimeravm_el1: skip pci_set_master while drv=%s bound on %04x:%02x:%02x.%u\n",
                drv_name, b.domain, b.bus, b.dev, b.fn);
    }

    if (!d->bar_slots[slot_idx].active) {
        d->bar_slots[slot_idx].active        = true;
        d->bar_slots[slot_idx].enabled_by_us = enabled_by_us;
        d->bar_slots[slot_idx].master_by_us  = master_by_us;
        d->bar_slots[slot_idx].is_prefetch   = is_prefetch;
        d->bar_slots[slot_idx].domain        = b.domain;
        d->bar_slots[slot_idx].bus           = b.bus;
        d->bar_slots[slot_idx].dev           = b.dev;
        d->bar_slots[slot_idx].fn            = b.fn;
        d->bar_slots[slot_idx].bar_idx       = b.bar_idx;
        d->bar_slots[slot_idx].phys_start    = phys_page;
        d->bar_slots[slot_idx].map_len       = map_len;
        d->bar_slots[slot_idx].raw_start     = (u64)start;
        d->bar_slots[slot_idx].raw_len       = (u64)len;
        d->bar_slots[slot_idx].cookie        = CHIMERA_MMAP_BAR_OFF(slot_idx);
        d->bar_slots[slot_idx].pdev          = pdev; /* takes ownership of ref */
    } else {
        d->bar_slots[slot_idx].enabled_by_us |= enabled_by_us;
        d->bar_slots[slot_idx].master_by_us  |= master_by_us;
        d->bar_slots[slot_idx].is_prefetch    = is_prefetch;
        d->bar_slots[slot_idx].phys_start     = phys_page;
        d->bar_slots[slot_idx].map_len        = map_len;
        d->bar_slots[slot_idx].raw_start      = (u64)start;
        d->bar_slots[slot_idx].raw_len        = (u64)len;
        pci_dev_put(pdev);
    }

    b.mmap_off = d->bar_slots[slot_idx].cookie;
    mutex_unlock(&d->lock);

    if (has_drv)
        pr_info("chimeravm_el1: mapped BAR%u of %04x:%02x:%02x.%u (pa=%pa len=0x%llx cookie=0x%llx prot=%s, in_use by %s)\n",
                b.bar_idx, b.domain, b.bus, b.dev, b.fn,
                &start, (u64)len, b.mmap_off, is_prefetch ? "wc" : "device", drv_name);
    else
        pr_info("chimeravm_el1: mapped BAR%u of %04x:%02x:%02x.%u (pa=%pa len=0x%llx cookie=0x%llx prot=%s master=%u)\n",
                b.bar_idx, b.domain, b.bus, b.dev, b.fn,
                &start, (u64)len, b.mmap_off, is_prefetch ? "wc" : "device",
                master_by_us ? 1U : 0U);

    if (copy_to_user((void __user *)arg, &b, sizeof(b)))
        return -EFAULT;
    return 0;
}

static int chimera_wait_mem(struct chimera_dev *d)
{
    if (!completion_done(&d->mem_ready)) {
        if (wait_for_completion_killable(&d->mem_ready))
            return -EINTR;
    }
    return d->mem_err;
}

static long chimera_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    struct chimera_dev *d = g_dev;
    switch (cmd) {
    case CHIMERA_IOC_KICK_VCPU: {
        u32 mask;
        if (copy_from_user(&mask, (void __user *)arg, sizeof(mask)))
            return -EFAULT;
        return kick_runners(d, mask, true) ? -EAGAIN : 0;
    }
    case CHIMERA_IOC_GET_INFO: {
        int err = chimera_wait_mem(d);
        if (err)
            return err;
        struct chimera_info info = {
            .ram_pa    = d->ram_pa,
            .ram_size  = d->ram_size,
            .priv_pa   = d->priv_pa,
            .priv_upper_pa = d->priv_upper_pa,
            .priv_size = d->priv_size,
            .fb_gpa    = CH_FB_GPA,
            .fb_pa     = d->fb_pa,
            .fb_size   = d->fb_size,
            .max_vcpus = CHIMERA_MAX_VCPUS,
            .has_entso = (u32)(d->has_entso ? CHIMERA_INFO_F_ENTSO : 0U) |
                         (READ_ONCE(d->cold_clean) ? CHIMERA_INFO_F_COLD_CLEAN : 0U),
        };
        if (copy_to_user((void __user *)arg, &info, sizeof(info)))
            return -EFAULT;
        return 0;
    }
    case CHIMERA_IOC_SETUP_MON: {
        struct chimera_setup s;
        size_t tramp_len, enter_off, hc_off;
        u8 *tramp_dst;
        struct ch_env *env;
        u64 ips = read_sysreg(id_aa64mmfr0_el1) & 0xFULL;
        if (ips > 5ULL) ips = 5ULL; /* cap at 48-bit PA */
        u32 i;

        if (copy_from_user(&s, (void __user *)arg, sizeof(s)))
            return -EFAULT;
        if (s.num_vcpus < 1 || s.num_vcpus > CHIMERA_MAX_VCPUS)
            return -EINVAL;
        if (chimera_wait_mem(d))
            return d->mem_err ?: -EINTR;

        mutex_lock(&d->lock);
        WRITE_ONCE(d->cold_clean, false);
        if (s.fb_pa && s.fb_size) {
            d->fb_pa = s.fb_pa;
            d->fb_size = s.fb_size;
        }
        {
            u64 low_limit = s.below_4g_mb ? ((u64)s.below_4g_mb << 20) : BM_LOW_RAM_LIMIT;
            if (low_limit > BM_HIGH_RAM_BASE)
                low_limit = BM_HIGH_RAM_BASE;
            d->host_ttbr0 = build_host_tables(d, low_limit);

            tramp_len = (size_t)(chimera_tramp_end - chimera_tramp_start);
            enter_off = (size_t)(chimera_tramp_enter - chimera_tramp_start);
            hc_off    = (size_t)(chimera_tramp_hostcall - chimera_tramp_start);
            tramp_dst = (u8 *)d->priv_va + CH_BM_TRAMP_OFF;
            memcpy(tramp_dst, chimera_tramp_start, tramp_len);
            /* Ensure trampoline is visible to EL1 I-cache */
            caches_clean_inval_pou((unsigned long)tramp_dst,
                                   (unsigned long)(tramp_dst + tramp_len + 64));
            caches_clean_inval_pou((unsigned long)d->priv_va + CH_OFF_MON_TEXT,
                                   (unsigned long)d->priv_va + CH_OFF_MON_DATA);

            env = (struct ch_env *)((u8 *)d->priv_va + CH_BM_ENV_OFF);
            memset(env, 0, sizeof(*env));
            env->hostcall_fn  = CH_PRIV_VA + CH_BM_TRAMP_OFF + hc_off;
            env->ram_pa       = d->ram_pa;
            env->priv_pa      = d->priv_pa;
            env->fb_gpa       = CH_FB_GPA;
            env->fb_pa        = d->fb_pa;
            env->fb_size      = d->fb_size;
            env->host_ttbr0   = d->host_ttbr0;
            env->mon_vectors  = s.mon_vectors_va;
            env->mon_tcr      = (16ULL | (16ULL << 16) | (3ULL << 12) | (1ULL << 10) | (1ULL << 8)) |
                                ((3ULL << 28) | (1ULL << 26) | (1ULL << 24) | (2ULL << 30) |
                                 (ips << 32) | (1ULL << 36));
            env->mon_mair     = 0x00000044FFULL; /* Attr0=WB, Attr1=NC, Attr2=Dev-nGnRnE */
            env->mon_sctlr    = 0x30D00800ULL | 1ULL | (1ULL << 2) | (1ULL << 12) |
                                (1ULL << 6) | (1ULL << 11) | (1ULL << 22) | (1ULL << 23);
            env->has_entso    = d->has_entso;
            env->ram_below_4g = low_limit;
            {
                u64 cur_tcr = read_sysreg(tcr_el1);
                u64 cur_mair = read_sysreg(mair_el1);
                u64 cur_sctlr = read_sysreg(sctlr_el1);
                bool has_s1pie = ((read_sysreg_s(SYS_ID_AA64MMFR3_EL1) &
                                   ID_AA64MMFR3_EL1_S1PIE_MASK) != 0);
                bool tcr_ok = ((cur_tcr & 0x3FULL) == 16ULL) &&          /* T0SZ=16 (48b) */
                              (((cur_tcr >> 16) & 0x3FULL) == 16ULL) &&  /* T1SZ=16 (48b) */
                              (((cur_tcr >> 14) & 0x3ULL) == 0ULL) &&    /* TG0=4K */
                              (((cur_tcr >> 30) & 0x3ULL) == 2ULL) &&    /* TG1=4K */
                              ((cur_tcr & (1ULL << 36)) != 0ULL) &&      /* AS=16-bit */
                              ((cur_tcr & (1ULL << 22)) != 0ULL) &&      /* A1=TTBR1 ASID */
                              ((cur_tcr & (1ULL << 37)) == 0ULL) &&      /* TBI0=0 */
                              ((cur_tcr & (1ULL << 38)) == 0ULL) &&      /* TBI1=0 */
                              ((cur_tcr & ((1ULL << 55) | (1ULL << 56))) == 0ULL); /* E0PD0/1=0 */
                bool mair_ok = ((cur_mair & 0xFFULL) == 0xFFULL);
                bool sctlr_ok = ((cur_sctlr & ((1ULL << 19) | (1ULL << 24) | (1ULL << 25))) == 0ULL);
                d->zero_tlbi = arm64_use_ng_mappings && chimera_asid_split &&
                               !has_s1pie && tcr_ok && mair_ok && sctlr_ok;
                env->zero_tlbi       = d->zero_tlbi ? 1ULL : 0ULL;
                env->zero_tlbi_tcr   = cur_tcr;
                env->zero_tlbi_mair  = cur_mair;
                env->zero_tlbi_sctlr = cur_sctlr;
                env->zero_tlbi_flags = (arm64_use_ng_mappings ? 1ULL : 0ULL) |
                                       (chimera_asid_split ? 2ULL : 0ULL) |
                                       (has_s1pie ? 4ULL : 0ULL) |
                                       (tcr_ok ? 8ULL : 0ULL) |
                                       (mair_ok ? 16ULL : 0ULL) |
                                       (sctlr_ok ? 32ULL : 0ULL);
                env->el1_shash_hits  = 0ULL;
                pr_notice("chimeravm_el1: zero_tlbi=%u flags=0x%llx tcr=0x%llx mair=0x%llx sctlr=0x%llx\n",
                          d->zero_tlbi ? 1U : 0U, env->zero_tlbi_flags, cur_tcr, cur_mair, cur_sctlr);
            }
        }

        for (i = 0; i < s.num_vcpus; i++) {
            env->cpu[i].mon_init_va = s.mon_init_va;
            env->cpu[i].ctx_va      = CH_PRIV_VA + CH_OFF_CTX + (u64)i * CH_CTX_SLOT;
            env->cpu[i].init_mon_sp = CH_PRIV_VA + CH_OFF_MON_CPU + (u64)i * CH_CTX_SLOT + CH_CTX_SLOT - 16ULL;
        }
        (void)enter_off;
        dsb(sy);
        isb();
        smp_store_release(&d->ready, true);
        mutex_unlock(&d->lock);
        pr_info("chimeravm_el1: mon ready vcpus=%u ram_pa=%pa priv_pa=%pa entso=%llu\n",
                s.num_vcpus, &d->ram_pa, &d->priv_pa, d->has_entso);
        return 0;
    }
    case CHIMERA_IOC_RUN: {
        struct chimera_run r;
        unsigned long flags;
        u64 saved_ttbr0, exit_code;
        chimera_enter_fn enter_fn;
        size_t enter_off;
        struct ch_env *env;
        struct ch_cpu_save *cs;
        struct chimera_irq_fast *irqf;
        u8 *ctx_k;
        u32 retries = 0;

        if (!d->ready)
            return -EINVAL;
        if (copy_from_user(&r, (void __user *)arg, sizeof(r)))
            return -EFAULT;
        if (r.cpu_id >= CHIMERA_MAX_VCPUS)
            return -EINVAL;

        enter_off = (size_t)(chimera_tramp_enter - chimera_tramp_start);
        enter_fn = (chimera_enter_fn)(CH_PRIV_VA + CH_BM_TRAMP_OFF + enter_off);
        env = (struct ch_env *)((u8 *)d->priv_va + CH_BM_ENV_OFF);
        cs = &env->cpu[r.cpu_id];
        irqf = (struct chimera_irq_fast *)((u8 *)d->priv_va + CH_BM_IRQ_FAST_OFF);
        ctx_k = (u8 *)d->priv_va + CH_OFF_CTX + (u64)r.cpu_id * CH_CTX_SLOT;

        /*
         * Hold kernel_neon_begin() (TIF_KERNEL_FPSTATE) across the entire in-kernel
         * HC_IRQ fast-skip loop: Linux 6.12 fpsimd_thread_switch() and softirq
         * nesting automatically preserve Q0..Q31 across local_irq_restore() and
         * cond_resched(), avoiding 1,024 B NEON spill/fill + kernel_neon_end/begin
         * thrashing on every skipped HC_IRQ!
         */
        spin_lock(&d->runner[r.cpu_id].lock);
        d->runner[r.cpu_id].task = current;
        spin_unlock(&d->runner[r.cpu_id].lock);
        kernel_neon_begin();
        for (;;) {
            local_irq_save(flags);

            /* Switch TTBR0 to host_ttbr0 (maps PRIV_VA + RAM_ALIAS_VA) while TTBR1 stays Linux.
             * In zero_tlbi mode (TCR_A1=1), tag TTBR1 with reserved ASID 0xFFFF during host_ttbr0
             * so PRIV_VA/RAM_ALIAS_VA never alias or pollute Linux user process ASIDs (0..0x7FFF). */
            saved_ttbr0 = read_sysreg(ttbr0_el1);
            if (d->zero_tlbi) {
                u64 saved_ttbr1 = read_sysreg(ttbr1_el1);
                cpu_set_reserved_ttbr0();
                write_sysreg((saved_ttbr1 & ~(0xFFFFULL << 48)) | (0xFFFFULL << 48), ttbr1_el1);
                isb();
                write_sysreg(d->host_ttbr0, ttbr0_el1);
                isb();

                WRITE_ONCE(d->enter_pcpu[r.cpu_id], smp_processor_id());
                WRITE_ONCE(d->enter_jiffies[r.cpu_id], jiffies);
                atomic_set(&d->in_enter[r.cpu_id], 1);

                exit_code = enter_fn((u64)r.cpu_id, CH_PRIV_VA + CH_BM_ENV_OFF);

                atomic_set(&d->in_enter[r.cpu_id], 0);
                WRITE_ONCE(d->last_exit[r.cpu_id], exit_code);
                d->enter_cnt[r.cpu_id]++;

                cpu_set_reserved_ttbr0();
                write_sysreg(saved_ttbr1, ttbr1_el1);
                isb();
                write_sysreg(saved_ttbr0, ttbr0_el1);
                isb();
            } else {
                write_sysreg(d->host_ttbr0, ttbr0_el1);
                isb();

                WRITE_ONCE(d->enter_pcpu[r.cpu_id], smp_processor_id());
                WRITE_ONCE(d->enter_jiffies[r.cpu_id], jiffies);
                atomic_set(&d->in_enter[r.cpu_id], 1);

                exit_code = enter_fn((u64)r.cpu_id, CH_PRIV_VA + CH_BM_ENV_OFF);

                atomic_set(&d->in_enter[r.cpu_id], 0);
                WRITE_ONCE(d->last_exit[r.cpu_id], exit_code);
                d->enter_cnt[r.cpu_id]++;

                /* Restore Linux TTBR0 before opening IRQs so CONFIG_PREEMPT / ASID rollover is 100% safe */
                write_sysreg(saved_ttbr0, ttbr0_el1);
                isb();
            }

            local_irq_restore(flags);

            if (exit_code == CH_HC_YIELD) {
                struct chimera_fast_tables *t = (void *)((u8 *)d->priv_va + CH_OFF_MON_DATA + CH_TABLE_OFF);
                if (smp_load_acquire(&hlt_ctrl(d)->park_req))
                    smp_store_release((u32 *)(ctx_k + CH_CTX_OFF_STOP_REQ), 1);
                if (!READ_ONCE(d->ready) || signal_pending(current) ||
                    smp_load_acquire(&t->magic) != CH_TABLE_MAGIC) break;
                spill_monitor_fp(d, cs);
                kernel_neon_end();
                cond_resched();
                kernel_neon_begin();
                t->stat[r.cpu_id].yld++;
                continue;
            }
            if (exit_code == CH_HC_HLT) {
                if (handle_hlt(d, cs, irqf, ctx_k, r.cpu_id, &exit_code))
                    continue;
                break;
            }
            if (exit_code != CH_HC_IRQ) {
                if (fast_call(d, irqf, ctx_k, r.cpu_id, exit_code)) continue;
                break;
            }

            if (smp_load_acquire(&irqf->magic) != CHIMERA_IRQ_FAST_MAGIC ||
                !smp_load_acquire(&irqf->enabled))
                break;

            /* Reschedule cleanly outside IRQ-off section before re-checking wakeups */
            if (need_resched())
                cond_resched();

            {
                u64 now = arch_timer_read_cntvct_el0();
                u32 max_r = READ_ONCE(irqf->max_retries);
                u64 req_a0 = READ_ONCE(*(u64 *)(ctx_k + CH_CTX_OFF_REQ_A0));
                u32 stop_req = smp_load_acquire((u32 *)(ctx_k + CH_CTX_OFF_STOP_REQ));
                u32 irq_line = smp_load_acquire((u32 *)(ctx_k + CH_CTX_OFF_IRQ_LINE));
                u32 force_el0 = !r.cpu_id && smp_load_acquire(&irqf->force_el0);
                u32 need_mask = smp_load_acquire(&irqf->need_el0_mask);
                bool can_skip = true;

                if (max_r == 0)
                    max_r = CH_IRQ_FAST_DEFAULT_RETRIES;
                else if (max_r > CH_IRQ_FAST_MAX_RETRIES)
                    max_r = CH_IRQ_FAST_MAX_RETRIES;

                if ((retries >= max_r && !hlt_irq(ctx_k)) || signal_pending(current) || req_a0 != 0 ||
                    !READ_ONCE(d->ready) || smp_load_acquire(&hlt_ctrl(d)->park_req) ||
                    (smp_load_acquire(&hlt_ctrl(d)->force_el0_mask) & BIT(r.cpu_id)) ||
                    stop_req != 0 || irq_line != 0 || force_el0 != 0 ||
                    (need_mask & (1U << r.cpu_id)) != 0) {
                    can_skip = false;
                } else if (r.cpu_id == 0) {
                    u64 iv = READ_ONCE(irqf->poll_interval_ticks);
                    u64 last = READ_ONCE(irqf->last_el0_tick[0]);
                    if (iv != 0 && (last == 0 || (now - last) >= iv))
                        can_skip = false;
                }

                if (!can_skip) {
                    WRITE_ONCE(irqf->last_el0_tick[r.cpu_id], now);
                    WRITE_ONCE(irqf->el0_cnt[r.cpu_id],
                               READ_ONCE(irqf->el0_cnt[r.cpu_id]) + 1ULL);
                    break;
                }

                smp_store_release((u64 *)(ctx_k + CH_CTX_OFF_REQ_R0), ~0ULL);
                WRITE_ONCE(irqf->skip_cnt[r.cpu_id],
                           READ_ONCE(irqf->skip_cnt[r.cpu_id]) + 1ULL);
                retries++;
            }
        }

        /* If exiting to EL0 after a lazy-FP HC_IRQ exit, spill live Q0..Q31 to [mon_sp] now */
        spill_monitor_fp(d, cs);
        kernel_neon_end();

        spin_lock(&d->runner[r.cpu_id].lock);
        d->runner[r.cpu_id].task = NULL;
        spin_unlock(&d->runner[r.cpu_id].lock);
        r.exit_code = exit_code;
        if (copy_to_user((void __user *)arg, &r, sizeof(r)))
            return -EFAULT;
        return 0;
    }
    case CHIMERA_IOC_RESET_CPU: {
        u32 cid;
        struct ch_env *env;
        if (!d->ready)
            return -EINVAL;
        if (copy_from_user(&cid, (void __user *)arg, sizeof(cid)))
            return -EFAULT;
        if (cid >= CHIMERA_MAX_VCPUS)
            return -EINVAL;
        env = (struct ch_env *)((u8 *)d->priv_va + CH_BM_ENV_OFF);
        env->cpu[cid].initialized = 0;
        env->cpu[cid].mon_fp_saved = 0;
        env->cpu[cid].last_el1_skip_tick = 0;
        env->cpu[cid].el1_skip_streak = 0;
        return 0;
    }
    case CHIMERA_IOC_SCAN_PCI:
        return chimera_ioc_scan_pci(arg);
    case CHIMERA_IOC_PCI_CFG:
        return chimera_ioc_pci_cfg(arg);
    case CHIMERA_IOC_MAP_BAR:
        return chimera_ioc_map_bar(d, arg);
    case CHIMERA_IOC_IRQ_CTL:
        return chimera_ioc_irq_ctl(d, arg);
    case CHIMERA_IOC_VMW_BD:
        return chimera_ioc_vmw_bd(arg);
    default:
        return -ENOTTY;
    }
}

static int chimera_mmap(struct file *filp, struct vm_area_struct *vma)
{
    struct chimera_dev *d = g_dev;
    u64 off = (u64)vma->vm_pgoff << PAGE_SHIFT;
    u64 len = (u64)(vma->vm_end - vma->vm_start);
    phys_addr_t pa;

    if (off >= CHIMERA_MMAP_BAR_BASE &&
        off < CHIMERA_MMAP_BAR_OFF(CHIMERA_MAX_BAR_MAPS)) {
        u64 rel = off - CHIMERA_MMAP_BAR_BASE;
        u32 idx;
        bool is_prefetch;
        pgprot_t prot;
        int ret;

        if ((rel % CHIMERA_MMAP_BAR_STRIDE) != 0)
            return -EINVAL;
        idx = (u32)(rel / CHIMERA_MMAP_BAR_STRIDE);

        mutex_lock(&d->lock);
        if (!d->bar_slots[idx].active || len == 0 || len > d->bar_slots[idx].map_len) {
            mutex_unlock(&d->lock);
            return -EINVAL;
        }
        pa = d->bar_slots[idx].phys_start;
        is_prefetch = d->bar_slots[idx].is_prefetch;
        mutex_unlock(&d->lock);

        if (is_prefetch) {
#ifdef pgprot_writecombine
            prot = pgprot_writecombine(vma->vm_page_prot);
#else
            prot = pgprot_noncached(vma->vm_page_prot);
#endif
        } else {
#ifdef pgprot_device
            prot = pgprot_device(vma->vm_page_prot);
#else
            prot = pgprot_noncached(vma->vm_page_prot);
#endif
        }
        vm_flags_set(vma, VM_IO | VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP);
        vma->vm_page_prot = prot;
        ret = io_remap_pfn_range(vma, vma->vm_start, pa >> PAGE_SHIFT,
                                 len, prot);
        return ret;
    }

    if (off == CHIMERA_MMAP_FB_OFF && len <= d->fb_size) {
        pa = d->fb_pa;
    } else {
        int err = chimera_wait_mem(d);
        if (err)
            return err;
        if (off == CHIMERA_MMAP_RAM_OFF && len <= d->ram_size) {
            pa = d->ram_pa;
            WRITE_ONCE(d->mem_mapped, true);
        } else if (off == CHIMERA_MMAP_HIGH_OFF && d->ram_size > BM_LOW_RAM_LIMIT &&
                 len <= d->ram_size - BM_LOW_RAM_LIMIT) {
            pa = d->ram_pa + BM_LOW_RAM_LIMIT;
            WRITE_ONCE(d->mem_mapped, true);
        } else if (off == CHIMERA_MMAP_PRIV_OFF && len <= SZ_1G) {
            pa = d->priv_pa;
            WRITE_ONCE(d->mem_mapped, true);
        } else if (off == CHIMERA_MMAP_PRIV_HI && len <= SZ_1G) {
            pa = d->priv_upper_pa;
            WRITE_ONCE(d->mem_mapped, true);
        } else
            return -EINVAL;
    }

    return remap_pfn_range(vma, vma->vm_start, pa >> PAGE_SHIFT,
                           len, vma->vm_page_prot);
}

static int chimera_open(struct inode *inode, struct file *filp)
{
    struct chimera_dev *d = g_dev;
    (void)inode;
    if (!d)
        return -ENODEV;
    atomic_inc(&d->open_cnt);
    filp->private_data = d;
    return 0;
}

static int chimera_release(struct inode *inode, struct file *filp)
{
    struct chimera_dev *d = (struct chimera_dev *)filp->private_data;
    (void)inode;
    if (!d)
        return 0;
    if (atomic_dec_and_test(&d->open_cnt))
        chimera_release_resources(d);
    return 0;
}

static const struct file_operations chimera_fops = {
    .owner          = THIS_MODULE,
    .open           = chimera_open,
    .release        = chimera_release,
    .unlocked_ioctl = chimera_ioctl,
    .mmap           = chimera_mmap,
    .llseek         = noop_llseek,
};

static struct miscdevice chimera_misc = {
    .minor = MISC_DYNAMIC_MINOR,
    .name  = "chimeravm",
    .fops  = &chimera_fops,
    .mode  = 0600,
};

static int chimera_cma_worker(void *data)
{
    struct chimera_dev *d = (struct chimera_dev *)data;
    struct cma *cma = dev_get_cma_area(NULL);
    struct cma *aux = chimera_private_cma ?: cma;
    unsigned long ram_pages = 0;
    unsigned long priv_pages = SZ_1G >> PAGE_SHIFT;
    unsigned int align_2m = 9; /* 2 MiB = 2^9 * 4 KiB */

    while (d->ram_size >= (512ULL << 20)) {
        ram_pages = d->ram_size >> PAGE_SHIFT;
        d->ram_page = cma_alloc(cma, ram_pages, align_2m, false);
        if (d->ram_page) break;
        d->ram_size -= 128ULL << 20;
    }
    if (!d->ram_page) {
        pr_err("chimeravm_el1: cma_alloc(guest RAM) failed\n");
        d->mem_err = -ENOMEM;
        complete_all(&d->mem_ready);
        return 0;
    }
    d->priv_page = cma_alloc(cma, priv_pages, align_2m, false);
    if (!d->priv_page) {
        pr_err("chimeravm_el1: cma_alloc(lower PRIV 1024MB) failed\n");
        cma_release(cma, d->ram_page, ram_pages);
        d->ram_page = NULL;
        d->mem_err = -ENOMEM;
        complete_all(&d->mem_ready);
        return 0;
    }
    /* TTBRs, shadow pool, kernel access and contexts stay in lower PRIV.
     * Upper PRIV can use the other bank when the host has a PCI hole. */
    d->priv_upper = cma_alloc(aux, priv_pages, align_2m, false);
    if (!d->priv_upper) {
        cma_release(cma, d->priv_page, priv_pages);
        cma_release(cma, d->ram_page, ram_pages);
        d->priv_page = NULL;
        d->ram_page = NULL;
        d->mem_err = -ENOMEM;
        complete_all(&d->mem_ready);
        return 0;
    }
    d->priv_upper_pa = page_to_phys(d->priv_upper);
    d->ram_pa  = page_to_phys(d->ram_page);
    d->priv_pa = page_to_phys(d->priv_page);
    d->ram_va  = page_to_virt(d->ram_page);
    d->priv_va = page_to_virt(d->priv_page);
    if (!IS_ALIGNED(d->ram_pa | d->priv_pa | d->priv_upper_pa | d->ram_size | d->priv_size, SZ_2M)) {
        cma_release(aux, d->priv_upper, priv_pages);
        cma_release(cma, d->priv_page, priv_pages);
        cma_release(cma, d->ram_page, ram_pages);
        d->priv_upper = d->priv_page = d->ram_page = NULL;
        d->mem_err = -EINVAL;
        complete_all(&d->mem_ready);
        return 0;
    }
    WRITE_ONCE(d->cold_clean, true);
    d->mem_err = 0;
    complete_all(&d->mem_ready);
    pr_info("chimeravm_el1: CMA ready ram_pa=%pa (%lluMB) priv_pa=%pa (%lluMB) entso=%llu\n",
            &d->ram_pa, d->ram_size >> 20,
            &d->priv_pa, d->priv_size >> 20,
            d->has_entso);
    return 0;
}

static int chimera_wd_thread(void *arg)
{
    struct chimera_dev *d = arg;
    while (!kthread_should_stop()) {
        msleep(2000);
        if (!READ_ONCE(d->ready) || !d->priv_va || !d->priv_upper)
            continue;
        bool any_stuck = false;
        unsigned long now = jiffies;
        for (int i = 0; i < CHIMERA_MAX_VCPUS; i++) {
            if (atomic_read(&d->in_enter[i]) &&
                time_after(now, READ_ONCE(d->enter_jiffies[i]) + 3 * HZ)) {
                any_stuck = true;
                break;
            }
        }
        if (!any_stuck)
            continue;
        u32 smc_gate = READ_ONCE(*(u32 *)((u8 *)page_to_virt(d->priv_upper) + ((1856ULL - 1024ULL) << 20)));
        pr_emerg("chimeravm_wd: EL1 STUCK DETECTED smc_gate=0x%x\n", smc_gate);
        for (int i = 0; i < 8; i++) {
            int in_e = atomic_read(&d->in_enter[i]);
            u64 cnt = READ_ONCE(d->enter_cnt[i]);
            if (!in_e && !cnt)
                continue;
            u8 *ctx = (u8 *)d->priv_va + CH_OFF_CTX + (u64)i * CH_CTX_SLOT;
            u64 elr = READ_ONCE(*(u64 *)(ctx + 248));
            u64 esr = READ_ONCE(*(u64 *)(ctx + 264));
            u64 far = READ_ONCE(*(u64 *)(ctx + 272));
            u64 cr3 = READ_ONCE(*(u64 *)(ctx + 432));
            u32 stop_req = READ_ONCE(*(u32 *)(ctx + CH_CTX_OFF_STOP_REQ));
            u32 irq_line = READ_ONCE(*(u32 *)(ctx + CH_CTX_OFF_IRQ_LINE));
            unsigned long age_ms = in_e ? jiffies_to_msecs(now - READ_ONCE(d->enter_jiffies[i])) : 0;
            pr_emerg("  vcpu%d: in_el1=%d pcpu=%d age=%lums cnt=%llu last_hc=%llu elr=0x%llx esr=0x%llx far=0x%llx cr3=0x%llx stop=%u irql=%u\n",
                     i, in_e, READ_ONCE(d->enter_pcpu[i]), age_ms, cnt, READ_ONCE(d->last_exit[i]),
                     elr, esr, far, cr3, stop_req, irq_line);
        }
    }
    return 0;
}

static int __init chimera_init(void)
{
    int ret;
    struct cma *cma = dev_get_cma_area(NULL);
    struct cma *aux = chimera_private_cma ?: cma;
    struct task_struct *th;
    u64 host = (u64)totalram_pages() << PAGE_SHIFT;
    u64 reserve = host >= (9ULL << 30) ? (1536ULL << 20) : (1200ULL << 20);
    u64 target = requested_mb ? min_t(u64, requested_mb, 24576) :
                 (host >= (23ULL << 30) ? 16384 :
                  (host >= (15ULL << 30) ? 12288 :
                   (host >= (9ULL << 30) ? 8192 : 3584)));
    u64 budget;
    unsigned int align_2m = 9; /* 2 MiB = 2^9 * 4 KiB */

    g_dev = kzalloc(sizeof(*g_dev), GFP_KERNEL);
    if (!g_dev)
        return -ENOMEM;
    for (int i = 0; i < CHIMERA_MAX_VCPUS; i++) {
        init_waitqueue_head(&g_dev->vcpu_wq[i]);
        spin_lock_init(&g_dev->runner[i].lock);
        atomic64_set(&g_dev->vcpu_wake_seq[i], 0);
    }
    mutex_init(&g_dev->lock);
    init_completion(&g_dev->mem_ready);
    atomic_set(&g_dev->open_cnt, 0);
    {
        int i;
        for (i = 0; i < CHIMERA_MAX_IRQ_SLOTS; i++) {
            init_waitqueue_head(&g_dev->irq_slots[i].wq);
            atomic_set(&g_dev->irq_slots[i].count, 0);
            atomic_set(&g_dev->irq_slots[i].status_latch, 0);
            atomic_set(&g_dev->irq_slots[i].waiters, 0);
        }
    }

    g_dev->priv_size = CH_PRIV_SIZE;
    g_dev->has_entso = probe_apple_entso() ? 1ULL : 0ULL;

    if (!cma) {
        pr_err("chimeravm_el1: no default CMA area\n");
        kfree(g_dev);
        return -ENOMEM;
    }
    budget = min_t(u64, cma_get_size(cma) + (aux != cma ? SZ_1G + CH_FB_SIZE : 0), host > reserve ? host - reserve : 0);
    if (budget < CH_PRIV_SIZE + CH_FB_SIZE + (512ULL << 20)) {
        kfree(g_dev);
        return -ENOMEM;
    }
    g_dev->ram_size = round_down(min_t(u64, target << 20,
        budget - CH_PRIV_SIZE - CH_FB_SIZE - SZ_32M), 2ULL << 20);
    BUILD_BUG_ON(PAGE_SHIFT != 12);

    /* Allocate 8 MiB VFB synchronously (<1ms), register /dev/chimeravm immediately,
     * and run the multi-GiB RAM+PRIV CMA allocation asynchronously in parallel
     * with PCI/AHCI/xHCI/USB/DRM initcalls and /init startup. */
    g_dev->fb_page = cma_alloc(aux, CH_FB_SIZE >> PAGE_SHIFT, align_2m, false);
    if (!g_dev->fb_page) {
        pr_err("chimeravm_el1: cma_alloc(FB 8MB) failed\n");
        kfree(g_dev);
        return -ENOMEM;
    }
    g_dev->fb_pa   = page_to_phys(g_dev->fb_page);
    g_dev->fb_size = CH_FB_SIZE;
    memset(page_to_virt(g_dev->fb_page), 0, CH_FB_SIZE);

    ret = misc_register(&chimera_misc);
    if (ret) {
        cma_release(aux, g_dev->fb_page, CH_FB_SIZE >> PAGE_SHIFT);
        kfree(g_dev);
        return ret;
    }
    th = kthread_run(chimera_cma_worker, g_dev, "chimera_cma");
    if (IS_ERR(th)) {
        chimera_cma_worker(g_dev);
        if (g_dev->mem_err) {
            ret = g_dev->mem_err;
            misc_deregister(&chimera_misc);
            cma_release(aux, g_dev->fb_page, CH_FB_SIZE >> PAGE_SHIFT);
            kfree(g_dev);
            return ret;
        }
    }
    kthread_run(chimera_wd_thread, g_dev, "chimera_wd");
    pr_info("chimeravm_el1: loaded /dev/chimeravm (async CMA target=%lluMB entso=%llu)\n",
            g_dev->ram_size >> 20, g_dev->has_entso);
    return 0;
}

static void __exit chimera_exit(void)
{
    struct cma *cma = dev_get_cma_area(NULL);
    struct cma *aux = chimera_private_cma ?: cma;
    misc_deregister(&chimera_misc);
    if (g_dev) {
        wait_for_completion(&g_dev->mem_ready);
        chimera_release_resources(g_dev);
        if (g_dev->fb_page)
            cma_release(aux, g_dev->fb_page, CH_FB_SIZE >> PAGE_SHIFT);
        if (g_dev->priv_page)
            cma_release(cma, g_dev->priv_page, SZ_1G >> PAGE_SHIFT);
        if (g_dev->priv_upper)
            cma_release(aux, g_dev->priv_upper, SZ_1G >> PAGE_SHIFT);
        if (g_dev->ram_page)
            cma_release(cma, g_dev->ram_page, g_dev->ram_size >> PAGE_SHIFT);
        kfree(g_dev);
        g_dev = NULL;
    }
    pr_info("chimeravm_el1: unloaded\n");
}

module_init(chimera_init);
module_exit(chimera_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("ChimeraVM EL1 bare-metal monitor host driver");
