/*
 * chimeravm_tramp.S — Position-independent EL1 context-switch trampoline
 * copied to PRIV_VA + BM_TRAMP_OFF (0xF000_001F_0000, EL1-RX in all roots).
 *
 * BM_ENV_VA = 0xF000_0028_2000:
 *   +0x00: hostcall_fn   (tramp_hostcall VA inside PRIV_VA + BM_TRAMP_OFF)
 *   +0x08: ram_pa
 *   +0x10: priv_pa
 *   +0x18: fb_gpa
 *   +0x20: fb_pa
 *   +0x28: fb_size
 *   +0x30: host_ttbr0    (maps PRIV_VA + RAM_ALIAS_VA + fb_pa)
 *   +0x38: mon_vectors   (PRIV_VA + OFF_MON_TEXT)
 *   +0x40: mon_tcr
 *   +0x48: mon_mair
 *   +0x50: mon_sctlr
 *   +0x58: has_entso
 *   +0x100 + cpu_id * 0x100: ChimeraCpuSave
 *     +0x00: linux_sp
 *     +0x08: linux_ttbr0
 *     +0x10: linux_ttbr1
 *     +0x18: linux_vbar
 *     +0x20: linux_tcr
 *     +0x28: linux_mair
 *     +0x30: linux_sctlr
 *     +0x38: linux_tpidr
 *     +0x40: linux_cpacr
 *     +0x48: linux_cntkctl
 *     +0x50: mon_sp
 *     +0x58: mon_ttbr0
 *     +0x60: mon_ttbr1
 *     +0x68: mon_x18
 *     +0x70: mon_fpcr
 *     +0x78: mon_fpsr
 *     +0x80: mon_tpidr
 *     +0x88: initialized
 *     +0x90: exit_code
 *     +0x98: mon_init_va
 *     +0xA0: ctx_va
 *     +0xA8: init_mon_sp
 *     +0xB0: linux_pan
 *     +0xB8: linux_mdscr
 *     +0xC0: mon_mdscr
 *     +0xC8: linux_cntv_ctl
 *     +0xD0: linux_cntv_cval
 *     +0xD8: linux_tcr2
 *     +0xE0: mon_fp_saved       (1 = Q0..Q31 spilled at [mon_sp], 0 = live in HW regs)
 *     +0xE8: last_el1_skip_tick (cntvct_el0 of last zero-switch EL1 HC_IRQ skip)
 *     +0xF0: el1_skip_streak    (consecutive zero-switch EL1 skips, capped at 16)
 *     +0xF8: el1_skip_cnt       (total zero-switch EL1 skips on this vCPU)
 */
.section .text,"ax"
.globl chimera_tramp_start
.globl chimera_tramp_end
.globl chimera_tramp_save_fp
.align 4

chimera_tramp_start:

/*
 * Offset 0x00: tramp_enter(uint64_t cpu_id [x0], uint64_t env_va [x1])
 * Called from Linux kernel TTBR1 AFTER kernel switched TTBR0_EL1 = host_ttbr0
 * and disabled local IRQs (DAIF.I=1) + kernel_neon_begin().
 * Returns exit_code in x0 with TTBR0 still = host_ttbr0, TTBR1/VBAR/TCR/MAIR/
 * SCTLR/TPIDR/CPACR/CNTKCTL/SP/x19..x30 fully restored to Linux!
 */
.globl chimera_tramp_enter
chimera_tramp_enter:
    /* Save callee-saved Linux GPRs + LR on Linux stack (TTBR1 stays valid until switch below) */
    sub  sp, sp, #112
    stp  x19, x20, [sp, #0]
    stp  x21, x22, [sp, #16]
    stp  x23, x24, [sp, #32]
    stp  x25, x26, [sp, #48]
    stp  x27, x28, [sp, #64]
    stp  x29, x30, [sp, #80]
    /* x1 = env_va (BM_ENV_VA) */
    lsl  x9, x0, #8
    add  x9, x1, x9
    add  x9, x9, #0x100          /* x9 = &cpu[cpu_id] */

    mov  x10, sp
    str  x10, [x9, #0x00]        /* linux_sp */
    mrs  x10, ttbr1_el1
    str  x10, [x9, #0x10]
    mrs  x10, vbar_el1
    str  x10, [x9, #0x18]
    mrs  x10, tcr_el1
    str  x10, [x9, #0x20]
    mrs  x10, mair_el1
    str  x10, [x9, #0x28]
    mrs  x10, sctlr_el1
    str  x10, [x9, #0x30]
    mrs  x10, tpidr_el1
    str  x10, [x9, #0x38]
    mrs  x10, cpacr_el1
    str  x10, [x9, #0x40]
    mrs  x10, cntkctl_el1
    str  x10, [x9, #0x48]
    /* Save Linux debug & virtual timer state (monitor writes mdscr_el1 & cntv_cval/ctl_el0!) */
    mrs  x10, mdscr_el1
    str  x10, [x9, #0xB8]        /* linux_mdscr */
    mrs  x10, cntv_ctl_el0
    str  x10, [x9, #0xC8]        /* linux_cntv_ctl */
    mrs  x10, cntv_cval_el0
    str  x10, [x9, #0xD0]        /* linux_cntv_cval */

    /* Save & clear PAN if FEAT_PAN is present (monitor EL1 accesses EL0_RW slots directly) */
    mrs  x10, id_aa64mmfr1_el1
    ubfx x10, x10, #20, #4
    cbz  x10, 0f
    .inst 0xd538426a             /* mrs x10, pan (S3_0_C4_C2_3) */
    str  x10, [x9, #0xB0]        /* linux_pan */
    .inst 0xd500409f             /* msr pan, #0 */
0:

    /* Enable Apple Silicon EnTSO if flagged */
    ldr  x10, [x1, #0x58]
    cbz  x10, 1f
    mrs  x11, actlr_el1
    orr  x11, x11, #2
    msr  actlr_el1, x11
    isb
1:
    ldr  x12, [x1, #0x38]        /* mon_vectors */
    ldr  x13, [x1, #0x50]        /* mon_sctlr */
    ldr  x14, [x1, #0x88]        /* zero_tlbi */
    cbz  x14, Lenter_legacy_tlbi

    /* Zero-TLBI ASID-isolated fast entry: Linux & Monitor share TCR_EL1 (A1=1, 4K, 48-bit,
     * ASID16, TBI0=0) and MAIR Attr0=WB with disjoint Non-Global ASID spaces (Linux 0..0x7FFF,
     * Monitor 0x8001..0x8100, host_ttbr0 0xFFFF). Skip MAIR/TCR/TCR2/TLBI on warm resumes! */
    msr  vbar_el1, x12
    ldr  x14, [x9, #0x88]        /* initialized? */
    cbnz x14, Lenter_fast_warm
    isb
    tlbi vmalle1
    dsb  sy
    isb
Lenter_fast_warm:
    msr  sctlr_el1, x13
    mov  x10, #(3 << 20)
    msr  cpacr_el1, x10
    isb
    cbnz x14, Lresume_mon
    b    Lfirst_entry

Lenter_legacy_tlbi:
    ldr  x10, [x1, #0x40]        /* mon_tcr */
    ldr  x11, [x1, #0x48]        /* mon_mair */
    /* Save & clear TCR2_EL1 (FEAT_S1PIE/POE) if FEAT_TCR2 (ID_AA64MMFR3_EL1.TCRX) is present,
     * so monitor.elf's classic AP/UXN/PXN page tables are not interpreted via PIR_EL1/PIRE0_EL1. */
    mrs  x14, s3_0_c0_c7_3       /* id_aa64mmfr3_el1 */
    ubfx x14, x14, #0, #4        /* TCRX [3:0] */
    cbz  x14, 3f
    mrs  x14, s3_0_c2_c0_3       /* tcr2_el1 */
    str  x14, [x9, #0xD8]        /* linux_tcr2 */
    msr  s3_0_c2_c0_3, xzr       /* disable PIE/POE for monitor */
3:
    msr  mair_el1, x11
    msr  tcr_el1, x10
    msr  vbar_el1, x12
    isb
    tlbi vmalle1
    dsb  sy
    isb
    msr  sctlr_el1, x13
    isb
    mov  x10, #(3 << 20)
    msr  cpacr_el1, x10
    isb

    ldr  x14, [x9, #0x88]        /* initialized? */
    cbnz x14, Lresume_mon

Lfirst_entry:

    /* First entry: clear mdscr_el1 (keep Linux virtual timer ticking), jump to mon_init */
    msr  mdscr_el1, xzr
    isb
    ldr  x18, [x9, #0xA0]        /* ctx_va */
    ldr  x10, [x9, #0xA8]        /* init_mon_sp */
    mov  sp, x10
    msr  tpidr_el1, x10
    ldr  x14, [x9, #0xE0]        /* mon_fp_saved == 2 => preload q0..q15 from [init_mon_sp - 512] */
    cmp  x14, #2
    b.ne 2f
    sub  x11, x10, #512
    ldp  q0,  q1,  [x11, #0]
    ldp  q2,  q3,  [x11, #32]
    ldp  q4,  q5,  [x11, #64]
    ldp  q6,  q7,  [x11, #96]
    ldp  q8,  q9,  [x11, #128]
    ldp  q10, q11, [x11, #160]
    ldp  q12, q13, [x11, #192]
    ldp  q14, q15, [x11, #224]
    str  xzr, [x9, #0xE0]
2:
    ldr  x15, [x9, #0x98]        /* mon_init_va */
    br   x15

Lresume_mon:
    /* Restore monitor TTBR0/TTBR1, mdscr_el1, SP, TPIDR, x18, FPCR/FPSR.
     * For CNTV: clamp cntv_cval_el0 to min(c->apic_deadline_cnt, linux_cntv_cval)
     * whenever c->apic_deadline_cnt != 0 so sub-ms/1ms guest LAPIC timers fire on
     * time without starving Linux's CNTV scheduler tick or reloading a stale cval! */
    /* Switch TTBR1 (carries Monitor ASID under TCR_A1=1) BEFORE TTBR0 so host_ttbr0's
     * PRIV_VA/RAM_ALIAS_VA (identical to mon_ttbr0) never pollutes ASID 0xFFFF with guest VA. */
    ldr  x10, [x9, #0x58]        /* mon_ttbr0 */
    ldr  x11, [x9, #0x60]        /* mon_ttbr1 */
    msr  ttbr1_el1, x11
    isb
    msr  ttbr0_el1, x10
    isb
    ldr  x10, [x9, #0xC0]        /* mon_mdscr */
    msr  mdscr_el1, x10
    isb
    ldr  x10, [x9, #0x50]        /* mon_sp */
    mov  sp, x10
    ldr  x10, [x9, #0x80]        /* mon_tpidr */
    msr  tpidr_el1, x10
    ldr  x18, [x9, #0x68]        /* mon_x18 (EngineCtx*) */

    ldr  x12, [x18, #0x1408]     /* LAPIC */
    ldr  x13, [x18, #312]        /* standalone STIMER */
    cbz  x13, 91f
    cbz  x12, 90f
    cmp  x12, x13
    b.lo 91f
90: mov  x12, x13
91:
    cbz  x12, Lskip_mon_cval
    ldr  x13, [x9, #0xC8]        /* linux_cntv_ctl */
    ldr  x14, [x9, #0xD0]        /* linux_cntv_cval */
    and  x13, x13, #3
    cmp  x13, #1                 /* Linux CNTV armed (ENABLE=1, IMASK=0)? */
    b.ne 10f
    cmp  x12, x14
    csel x12, x12, x14, lo       /* min(apic_deadline_cnt, linux_cntv_cval) */
10:
    msr  cntv_cval_el0, x12
    mov  x13, #1
    msr  cntv_ctl_el0, x13
    isb
Lskip_mon_cval:

    ldr  x10, [x9, #0x70]        /* mon_fpcr */
    ldr  x11, [x9, #0x78]        /* mon_fpsr */
    msr  fpcr, x10
    msr  fpsr, x11
    ldr  x10, [x9, #0xE0]        /* mon_fp_saved? */
    cbz  x10, Lskip_fp_load      /* 0 = Q0..Q31 stayed live across in-kernel HC_IRQ skip */
    ldp  q0,  q1,  [sp, #0]
    ldp  q2,  q3,  [sp, #32]
    ldp  q4,  q5,  [sp, #64]
    ldp  q6,  q7,  [sp, #96]
    ldp  q8,  q9,  [sp, #128]
    ldp  q10, q11, [sp, #160]
    ldp  q12, q13, [sp, #192]
    ldp  q14, q15, [sp, #224]
    ldp  q16, q17, [sp, #256]
    ldp  q18, q19, [sp, #288]
    ldp  q20, q21, [sp, #320]
    ldp  q22, q23, [sp, #352]
    ldp  q24, q25, [sp, #384]
    ldp  q26, q27, [sp, #416]
    ldp  q28, q29, [sp, #448]
    ldp  q30, q31, [sp, #480]
Lskip_fp_load:
    add  sp, sp, #512
    ldp  x19, x20, [sp, #0]
    ldp  x21, x22, [sp, #16]
    ldp  x23, x24, [sp, #32]
    ldp  x25, x26, [sp, #48]
    ldp  x27, x28, [sp, #64]
    ldp  x29, x30, [sp, #80]
    add  sp, sp, #96
    ret

/*
 * Called directly by monitor.c: BM_ENV->hostcall_fn(x0 = code)
 * x18 = EngineCtx* (PRIV_VA + OFF_CTX + cpu_id * CTX_SLOT, 64 KiB stride).
 */
.align 4
.globl chimera_tramp_hostcall
chimera_tramp_hostcall:
    /* Fast path check for HC_IRQ (code == 12): uses ONLY caller-saved x9..x17,
     * preserving x0, x18 (EngineCtx*), x19..x30, sp, and Q0..Q31! */
    cmp  x0, #12
    b.ne Lhc_full_save

    /* Recover env_va = 0xF000_0028_2000 (x11), cpu_id (x15), &cpu[cpu_id] (x9) */
    movz x11, #0x2000
    movk x11, #0x0028, lsl #16
    movk x11, #0xF000, lsl #32
    ubfx x15, x18, #16, #4
    lsl  x9, x15, #8
    add  x9, x11, x9
    add  x9, x9, #0x100          /* x9 = &cpu[cpu_id] */

    /* Re-clamp CNTV to min(c->apic_deadline_cnt, linux_cntv_cval) BEFORE reading ISR_EL1:
     * apic_timer_check() in mon_irq() may have written cntv_ctl_el0=2 or a future deadline
     * past linux_cntv_cval. Restoring/clamping first ensures an expired linux_cntv_cval
     * asserts CNTV ISTATUS=1 -> ISR_EL1.I=1 so Linux's scheduler tick is never starved. */
    ldr  x12, [x18, #0x1408]     /* LAPIC */
    ldr  x13, [x18, #312]        /* standalone STIMER */
    cbz  x13, 91f
    cbz  x12, 90f
    cmp  x12, x13
    b.lo 91f
90: mov  x12, x13
91:
    ldr  x13, [x9, #0xC8]        /* linux_cntv_ctl */
    ldr  x14, [x9, #0xD0]        /* linux_cntv_cval */
    and  x16, x13, #3
    cmp  x16, #1
    b.ne 5f
    cbz  x12, 6f
    cmp  x12, x14
    csel x14, x12, x14, lo
6:
    msr  cntv_cval_el0, x14
    mov  x16, #1
    msr  cntv_ctl_el0, x16
    b    7f
5:
    cbz  x12, 8f
    msr  cntv_cval_el0, x12
    mov  x16, #1
    msr  cntv_ctl_el0, x16
    b    7f
8:
    msr  cntv_cval_el0, x14
    msr  cntv_ctl_el0, x13
7:
    isb

    /* If any hardware/vGIC IRQ line is still asserted to the core (ISR_EL1.I bit 7),
     * switch to Linux kernel so Linux GIC ISR acknowledges & EOIs it (still skipping 1 KiB NEON spill!). */
    mrs  x10, isr_el1
    tbnz x10, #7, Lhc_irq_save_no_fp

    /* Bound consecutive zero-switch skips (<= 16) and require >= 256 ticks (~10 us)
     * since last EL1 skip as an instant fuse-breaker against any sticky virtual IRQ. */
    ldr  x16, [x9, #0xF0]        /* el1_skip_streak */
    cmp  x16, #16
    b.hs Lhc_irq_save_no_fp
    isb
    mrs  x17, cntvct_el0         /* x17 = now */
    ldr  x10, [x9, #0xE8]        /* last_el1_skip_tick */
    sub  x10, x17, x10
    cmp  x10, #256
    b.lo Lhc_irq_save_no_fp

    /* EngineCtx checks: req_a[0] == 0, stop_requested == 0, irq_line == 0 */
    ldr  x10, [x18, #0x150]      /* req_a[0] */
    cbnz x10, Lhc_irq_save_no_fp
    add  x10, x18, #1, lsl #12
    add  x10, x10, #0x364        /* &c->stop_requested (+4964) */
    ldar w10, [x10]
    cbnz w10, Lhc_irq_save_no_fp
    add  x10, x18, #1, lsl #12
    add  x10, x10, #0x914        /* &c->irq_line (+6420) */
    ldar w10, [x10]
    cbnz w10, Lhc_irq_save_no_fp

    /* BmIrqFast checks at env_va + 0x1200 (OFF_MON_DATA + 0x83200) */
    add  x12, x11, #1, lsl #12
    add  x12, x12, #0x200        /* x12 = irqf */
    ldar x10, [x12]              /* irqf->magic */
    movz x13, #0x5431
    movk x13, #0x4153, lsl #16
    movk x13, #0x5146, lsl #32
    movk x13, #0x4952, lsl #48   /* 0x4952514641535431ULL */
    cmp  x10, x13
    b.ne Lhc_irq_save_no_fp
    add  x10, x12, #0x08
    ldar w10, [x10]              /* irqf->enabled */
    cbz  w10, Lhc_irq_save_no_fp
    add  x10, x12, #0x0C
    ldar w10, [x10]              /* irqf->force_el0 */
    cbnz w10, Lhc_irq_save_no_fp
    add  x10, x12, #0x18
    ldar w10, [x10]              /* irqf->need_el0_mask */
    mov  w13, #1
    lsl  w13, w13, w15
    tst  w10, w13
    b.ne Lhc_irq_save_no_fp

    /* On cpu_id == 0, enforce poll_interval_ticks */
    cbnz x15, 9f
    ldr  x13, [x12, #0x10]       /* poll_interval_ticks */
    cbz  x13, 9f
    ldr  x14, [x12, #0x20]       /* last_el0_tick[0] */
    cbz  x14, Lhc_irq_save_no_fp
    sub  x14, x17, x14
    cmp  x14, x13
    b.hs Lhc_irq_save_no_fp
9:
    /* Zero-world-switch EL1 HC_IRQ skip: 0 tlbi vmalle1, 0 NEON/GPR spill! */
    str  x17, [x9, #0xE8]        /* last_el1_skip_tick = now */
    add  x16, x16, #1
    str  x16, [x9, #0xF0]        /* el1_skip_streak++ */
    ldr  x10, [x9, #0xF8]
    add  x10, x10, #1
    str  x10, [x9, #0xF8]        /* el1_skip_cnt++ */

    mov  x10, #-1                /* ~0ULL */
    add  x13, x18, #0x180        /* &c->req_r[0] (+384) */
    stlr x10, [x13]

    add  x13, x12, x15, lsl #3
    ldr  x10, [x13, #0xA0]       /* irqf->skip_cnt[cpu_id] */
    add  x10, x10, #1
    str  x10, [x13, #0xA0]
    ret

Lhc_irq_save_no_fp:
    /* HC_IRQ returning to Linux kernel GIC ISR: reserve 512B FP frame without
     * spilling Q0..Q31 (protected by outer kernel_neon_begin() TIF_KERNEL_FPSTATE;
     * lazily spilled via chimera_tramp_save_fp() only if CHIMERA_IOC_RUN exits to EL0). */
    sub  sp, sp, #96
    stp  x19, x20, [sp, #0]
    stp  x21, x22, [sp, #16]
    stp  x23, x24, [sp, #32]
    stp  x25, x26, [sp, #48]
    stp  x27, x28, [sp, #64]
    stp  x29, x30, [sp, #80]
    sub  sp, sp, #512
    str  xzr, [x9, #0xE0]        /* mon_fp_saved = 0 */
    str  xzr, [x9, #0xF0]        /* el1_skip_streak = 0 */
    b    Lhc_common_save

Lhc_full_save:
    sub  sp, sp, #96
    stp  x19, x20, [sp, #0]
    stp  x21, x22, [sp, #16]
    stp  x23, x24, [sp, #32]
    stp  x25, x26, [sp, #48]
    stp  x27, x28, [sp, #64]
    stp  x29, x30, [sp, #80]
    sub  sp, sp, #512
    stp  q0,  q1,  [sp, #0]
    stp  q2,  q3,  [sp, #32]
    stp  q4,  q5,  [sp, #64]
    stp  q6,  q7,  [sp, #96]
    stp  q8,  q9,  [sp, #128]
    stp  q10, q11, [sp, #160]
    stp  q12, q13, [sp, #192]
    stp  q14, q15, [sp, #224]
    stp  q16, q17, [sp, #256]
    stp  q18, q19, [sp, #288]
    stp  q20, q21, [sp, #320]
    stp  q22, q23, [sp, #352]
    stp  q24, q25, [sp, #384]
    stp  q26, q27, [sp, #416]
    stp  q28, q29, [sp, #448]
    stp  q30, q31, [sp, #480]

    /* Recover env_va = 0xF000_0028_2000 and cpu_id = (x18 >> 16) & 0xF */
    movz x11, #0x2000
    movk x11, #0x0028, lsl #16
    movk x11, #0xF000, lsl #32
    ubfx x15, x18, #16, #4
    lsl  x9, x15, #8
    add  x9, x11, x9
    add  x9, x9, #0x100          /* x9 = &cpu[cpu_id] */
    mov  x10, #1
    str  x10, [x9, #0xE0]        /* mon_fp_saved = 1 */
    str  xzr, [x9, #0xF0]        /* el1_skip_streak = 0 */

Lhc_common_save:

    mov  x10, sp
    str  x10, [x9, #0x50]        /* mon_sp */
    mrs  x10, ttbr0_el1
    str  x10, [x9, #0x58]        /* mon_ttbr0 */
    mrs  x10, ttbr1_el1
    str  x10, [x9, #0x60]        /* mon_ttbr1 */
    str  x18, [x9, #0x68]        /* mon_x18 */
    mrs  x10, fpcr
    str  x10, [x9, #0x70]
    mrs  x10, fpsr
    str  x10, [x9, #0x78]
    mrs  x10, tpidr_el1
    str  x10, [x9, #0x80]
    mrs  x10, mdscr_el1
    str  x10, [x9, #0xC0]        /* mon_mdscr */
    mov  x10, #1
    str  x10, [x9, #0x88]        /* initialized = 1 */
    str  x0,  [x9, #0x90]        /* exit_code */

    /* Switch TTBR0 to host_ttbr0 first (keeps PRIV_VA + BM_TRAMP_OFF mapped while restoring TTBR1!) */
    ldr  x10, [x11, #0x30]       /* host_ttbr0 */
    msr  ttbr0_el1, x10
    isb

    ldr  x12, [x9, #0x10]        /* linux_ttbr1 (carries ASID 0xFFFF in zero_tlbi mode) */
    ldr  x13, [x9, #0x18]        /* linux_vbar */
    ldr  x16, [x9, #0x30]        /* linux_sctlr */
    ldr  x17, [x9, #0x38]        /* linux_tpidr */
    ldr  x10, [x11, #0x88]       /* zero_tlbi */
    cbz  x10, Lexit_legacy_tlbi

    /* Zero-TLBI fast exit: TTBR0 is already host_ttbr0; switch TTBR1 to Linux ASID 0xFFFF,
     * restore VBAR and SCTLR without touching MAIR/TCR or flushing the TLB! */
    msr  ttbr1_el1, x12
    msr  vbar_el1, x13
    msr  sctlr_el1, x16
    isb
    b    Lexit_after_mmu

Lexit_legacy_tlbi:
    ldr  x14, [x9, #0x20]        /* linux_tcr */
    ldr  x15, [x9, #0x28]        /* linux_mair */
    msr  ttbr1_el1, x12
    msr  mair_el1, x15
    msr  tcr_el1, x14
    msr  vbar_el1, x13
    /* Restore Linux TCR2_EL1 (FEAT_S1PIE/POE) before TLB invalidate & returning to TTBR1_EL1. */
    mrs  x10, s3_0_c0_c7_3       /* id_aa64mmfr3_el1 */
    ubfx x10, x10, #0, #4        /* TCRX [3:0] */
    cbz  x10, 4f
    ldr  x10, [x9, #0xD8]        /* linux_tcr2 */
    msr  s3_0_c2_c0_3, x10       /* tcr2_el1 */
4:
    isb
    tlbi vmalle1
    dsb  sy
    isb
    msr  sctlr_el1, x16
    isb

Lexit_after_mmu:
    msr  tpidr_el1, x17
    ldr  x10, [x9, #0x40]        /* linux_cpacr */
    msr  cpacr_el1, x10
    ldr  x10, [x9, #0x48]        /* linux_cntkctl */
    msr  cntkctl_el1, x10
    ldr  x10, [x9, #0xB8]        /* linux_mdscr (clears MDSCR_EL1.SS before returning to Linux EL0!) */
    msr  mdscr_el1, x10
    ldr  x10, [x9, #0xD0]        /* linux_cntv_cval */
    msr  cntv_cval_el0, x10
    ldr  x10, [x9, #0xC8]        /* linux_cntv_ctl */
    msr  cntv_ctl_el0, x10
    mrs  x10, id_aa64mmfr1_el1
    ubfx x10, x10, #20, #4
    cbz  x10, 2f
    ldr  x10, [x9, #0xB0]        /* linux_pan */
    .inst 0xd518426a             /* msr pan, x10 (S3_0_C4_C2_3) */
2:
    isb

    ldr  x10, [x9, #0x00]        /* linux_sp */
    mov  sp, x10
    ldp  x19, x20, [sp, #0]
    ldp  x21, x22, [sp, #16]
    ldp  x23, x24, [sp, #32]
    ldp  x25, x26, [sp, #48]
    ldp  x27, x28, [sp, #64]
    ldp  x29, x30, [sp, #80]
    add  sp, sp, #112
    /* x0 already holds exit_code! */
    ret

chimera_tramp_end:

/*
 * Helper called in Linux TTBR1 kernel context before kernel_neon_end() when
 * CHIMERA_IOC_RUN exits to EL0 after a lazy-FP HC_IRQ exit (mon_fp_saved == 0).
 * x0 = kernel linear-map pointer to [mon_sp, #0..511].
 */
.align 4
chimera_tramp_save_fp:
    stp  q0,  q1,  [x0, #0]
    stp  q2,  q3,  [x0, #32]
    stp  q4,  q5,  [x0, #64]
    stp  q6,  q7,  [x0, #96]
    stp  q8,  q9,  [x0, #128]
    stp  q10, q11, [x0, #160]
    stp  q12, q13, [x0, #192]
    stp  q14, q15, [x0, #224]
    stp  q16, q17, [x0, #256]
    stp  q18, q19, [x0, #288]
    stp  q20, q21, [x0, #320]
    stp  q22, q23, [x0, #352]
    stp  q24, q25, [x0, #384]
    stp  q26, q27, [x0, #416]
    stp  q28, q29, [x0, #448]
    stp  q30, q31, [x0, #480]
    ret
