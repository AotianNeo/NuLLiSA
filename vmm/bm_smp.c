#include "../kmod/bm_ram_map.h"
/*
 * bm_smp.c — Bare-metal ARM64 GICv3 SGI + PSCI CPU_ON + minimal x86
 * 16->32->64-bit INIT-SIPI-SIPI AP startup trampoline stepper.
 */
#include "bm_smp.h"
#include "bm_host_input.h"
#include "fb_console.h"
#include <string.h>

void bm_gicv3_init_cpu(int cpu, uint64_t gicr_base) {
    uint64_t mpidr = 0;
    __asm__ volatile("mrs %0, mpidr_el1" : "=r"(mpidr));
    uint32_t aff_packed = (uint32_t)((mpidr & 0xFFFFFFULL) | ((mpidr >> 8) & 0xFF000000ULL));

    /* Enable system-register GICv3 CPU interface (EOImode=0 so EOIR1 deactivates too) */
    uint64_t sre = 0;
    __asm__ volatile("mrs %0, S3_0_C12_C12_5" : "=r"(sre));
    __asm__ volatile("msr S3_0_C12_C12_5, %0; isb" : : "r"(sre | 1ULL));
    __asm__ volatile("msr S3_0_C12_C12_4, %0; isb" : : "r"(0ULL)); /* ICC_CTLR_EL1: EOImode=0 */
    __asm__ volatile("msr S3_0_C4_C6_0, %0" : : "r"(0xFFULL));     /* ICC_PMR_EL1 */
    __asm__ volatile("msr S3_0_C12_C12_3, %0" : : "r"(0ULL));      /* ICC_BPR1_EL1 */
    __asm__ volatile("msr S3_0_C12_C12_7, %0; isb" : : "r"(1ULL)); /* ICC_IGRPEN1_EL1 */

    if (gicr_base) {
        /* Walk GICR frames to match this CPU's actual MPIDR affinity */
        uint64_t rd = gicr_base + (uint64_t)cpu * 0x20000ULL;
        for (int i = 0; i < 32; i++) {
            uint64_t cand = gicr_base + (uint64_t)i * 0x20000ULL;
            uint64_t typer = *(volatile uint64_t *)(uintptr_t)(cand + 0x08ULL);
            if ((uint32_t)(typer >> 32) == aff_packed) {
                rd = cand;
                break;
            }
            if (typer & (1ULL << 4)) break; /* Last */
        }
        volatile uint32_t *waker = (volatile uint32_t *)(uintptr_t)(rd + 0x14ULL);
        uint32_t w = *waker;
        if (w & 2U) {
            *waker = w & ~2U; /* Clear ProcessorSleep */
            for (int t = 0; t < 100000 && (*waker & 4U); t++) {}
        }
        uint64_t sgi = rd + 0x10000ULL;
        *(volatile uint32_t *)(uintptr_t)(sgi + 0x80ULL)  = 0xFFFFFFFFU; /* IGROUPR0: Group 1 NS */
        *(volatile uint32_t *)(uintptr_t)(sgi + 0xD00ULL) = 0x00000000U; /* IGRPMODR0: Group 1 NS */
        *(volatile uint32_t *)(uintptr_t)(sgi + 0x380ULL) = 0xFFFFFFFFU; /* ICACTIVER0: clear stale active */
        *(volatile uint32_t *)(uintptr_t)(sgi + 0x280ULL) = 0x0000FFFFU; /* ICPENDR0: clear stale SGIs */
        *(volatile uint32_t *)(uintptr_t)(sgi + 0x100ULL) = 0x0800FFFFU; /* ISENABLER0: SGIs 0..15 + PPI 27 (vtimer) */
        for (int p = 0; p < 8; p++) {
            *(volatile uint32_t *)(uintptr_t)(sgi + 0x400ULL + (uint64_t)p * 4ULL) = 0x00000000U;
        }
        __asm__ volatile("dsb sy; isb" : : : "memory");
    }
}

void bm_gicv3_send_sgi(uint64_t mpidr, uint32_t intid) {
    uint64_t aff0 = mpidr & 0xFFULL;
    uint64_t aff1 = (mpidr >> 8) & 0xFFULL;
    uint64_t aff2 = (mpidr >> 16) & 0xFFULL;
    uint64_t aff3 = (mpidr >> 32) & 0xFFULL;
    uint64_t val = ((aff3 << 48) | (aff2 << 32) | ((uint64_t)(intid & 0xF) << 24) |
                    (aff1 << 16) | (1ULL << (aff0 & 0xF)));
    __asm__ volatile("dsb ish; msr S3_0_C12_C11_5, %0; isb" : : "r"(val) : "memory");
}

bool bm_psci_cpu_on(uint64_t mpidr, uint64_t entry_pa, uint64_t context_id) {
    register uint64_t x0 __asm__("x0") = 0xC4000003ULL; /* PSCI64 CPU_ON */
    register uint64_t x1 __asm__("x1") = mpidr;
    register uint64_t x2 __asm__("x2") = entry_pa;
    register uint64_t x3 __asm__("x3") = context_id;
    if (bm_host_input_psci_hvc()) {
        __asm__ volatile("hvc #0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x3) : "memory");
    } else {
        __asm__ volatile("smc #0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x3) : "memory");
    }
    if ((int64_t)x0 != 0) {
        fb_console_puts("[SMP] PSCI CPU_ON mpidr="); fb_console_put_hex(mpidr);
        fb_console_puts(" err="); fb_console_put_hex(x0); fb_console_putc('\n');
        return false;
    }
    return true;
}

/* ---- Minimal x86 16->32->64-bit SIPI trampoline stepper ---- */
static inline uint64_t r_mem(const uint8_t *ram, uint64_t sz, uint64_t a, int n) {
    if (!bm_span(a,n,sz)) return 0;
    uint64_t v = 0;
    for (int i = 0; i < n; i++) v |= (uint64_t)ram[a + (uint64_t)i] << (i * 8);
    return v;
}
static inline void w_mem(uint8_t *ram, uint64_t sz, uint64_t a, uint64_t v, int n) {
    if (!bm_span(a,n,sz)) return;
    for (int i = 0; i < n; i++) ram[a + (uint64_t)i] = (uint8_t)(v >> (i * 8));
}
static uint64_t seg_base_val(uint16_t sel, uint64_t gdt, int pe) {
    if (!pe) return (uint64_t)sel << 4;
    if ((sel & 0xFFF8U) == 0) return 0;
    return 0; /* Flat descriptors in OS trampoline */
    (void)gdt;
}
static bool desc_is_64(const uint8_t *ram, uint64_t sz, uint64_t gdt, uint16_t sel) {
    uint64_t desc = r_mem(ram, sz, gdt + (sel & 0xFFF8U), 8);
    return ((desc >> 53) & 1ULL) != 0; /* L bit */
}

static uint64_t calc_ea(const uint8_t *ram, uint64_t sz, uint64_t *ip,
                        int addr32, uint64_t seg_b, uint64_t *gpr, uint8_t modrm,
                        uint64_t *reg_out, int *is_mem) {
    uint8_t mod = (modrm >> 6) & 3;
    uint8_t rm = modrm & 7;
    if (reg_out) *reg_out = (modrm >> 3) & 7;
    if (mod == 3) { if (is_mem) *is_mem = 0; return rm; }
    if (is_mem) *is_mem = 1;
    uint64_t ea = 0;
    if (!addr32) {
        if (mod == 0 && rm == 6) {
            ea = r_mem(ram, sz, *ip, 2); *ip += 2;
        } else {
            switch (rm) {
            case 0: ea = (gpr[3] + gpr[6]) & 0xFFFF; break;
            case 1: ea = (gpr[3] + gpr[7]) & 0xFFFF; break;
            case 2: ea = (gpr[5] + gpr[6]) & 0xFFFF; break;
            case 3: ea = (gpr[5] + gpr[7]) & 0xFFFF; break;
            case 4: ea = gpr[6] & 0xFFFF; break;
            case 5: ea = gpr[7] & 0xFFFF; break;
            case 6: ea = gpr[5] & 0xFFFF; break;
            case 7: ea = gpr[3] & 0xFFFF; break;
            }
            if (mod == 1) { int8_t d = (int8_t)r_mem(ram, sz, *ip, 1); *ip += 1; ea = (ea + (uint64_t)(int64_t)d) & 0xFFFF; }
            else if (mod == 2) { uint16_t d = (uint16_t)r_mem(ram, sz, *ip, 2); *ip += 2; ea = (ea + d) & 0xFFFF; }
        }
    } else {
        if (rm == 4) {
            uint8_t sib = (uint8_t)r_mem(ram, sz, *ip, 1); *ip += 1;
            uint8_t scale = sib >> 6, idx = (sib >> 3) & 7, base = sib & 7;
            if (base == 5 && mod == 0) { ea = r_mem(ram, sz, *ip, 4); *ip += 4; }
            else ea = (uint32_t)gpr[base];
            if (idx != 4) ea += (uint32_t)gpr[idx] << scale;
        } else if (mod == 0 && rm == 5) {
            ea = r_mem(ram, sz, *ip, 4); *ip += 4;
        } else {
            ea = (uint32_t)gpr[rm];
        }
        if (mod == 1) { int8_t d = (int8_t)r_mem(ram, sz, *ip, 1); *ip += 1; ea = (uint32_t)(ea + (int32_t)d); }
        else if (mod == 2) { uint32_t d = (uint32_t)r_mem(ram, sz, *ip, 4); *ip += 4; ea = (uint32_t)(ea + d); }
    }
    return seg_b + ea;
}

bool bm_sipi_emulate_trampoline(uint8_t *ram, uint64_t ram_size, uint64_t start_gpa, BmSipiState *out) {
    memset(out, 0, sizeof(*out));
    uint64_t gpr[16]; memset(gpr, 0, sizeof(gpr));
    uint16_t sreg[6] = {0, (uint16_t)(start_gpa >> 4), 0, 0, 0, 0}; /* ES,CS,SS,DS,FS,GS */
    uint64_t cr0 = 0x60000010ULL, cr3 = 0, cr4 = 0, efer = 0;
    uint64_t gdtr_base = 0, idtr_base = 0;
    uint16_t gdtr_limit = 0, idtr_limit = 0;
    uint64_t ip = 0;
    uint64_t cs_base = start_gpa; /* hidden CS descriptor cache keeps real-mode base until far jump! */
    int cs_d = 0; /* 0 = 16-bit, 1 = 32-bit */
    int zf = 0;

    for (int step = 0; step < 256; step++) {
        int pe = (int)(cr0 & 1ULL);
        uint64_t cs_b = cs_base;
        uint64_t pc = cs_b + ip;
        if (pc + 16 > ram_size) break;
        if (pe && (cr0 & (1ULL << 31)) && (efer & (1ULL << 8)) && desc_is_64(ram, ram_size, gdtr_base, sreg[1])) {
            out->cr0 = cr0; out->cr3 = cr3; out->cr4 = cr4;
            out->efer = efer | (1ULL << 10); /* LMA=1 */
            out->gdtr_base = gdtr_base; out->gdtr_limit = gdtr_limit;
            out->idtr_base = idtr_base; out->idtr_limit = idtr_limit;
            out->cs = sreg[1]; out->ds = sreg[3];
            out->rsp = gpr[4]; out->rip = ip;
            memcpy(out->gpr, gpr, sizeof(gpr));
            return true;
        }
        int op32 = cs_d, addr32 = cs_d, seg_ovr = -1;
        uint64_t cur = pc;
        uint8_t b;
        for (;;) {
            b = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            if (b == 0x66) op32 = !cs_d;
            else if (b == 0x67) addr32 = !cs_d;
            else if (b == 0x26) seg_ovr = 0;
            else if (b == 0x2E) seg_ovr = 1;
            else if (b == 0x36) seg_ovr = 2;
            else if (b == 0x3E) seg_ovr = 3;
            else if (b == 0x64) seg_ovr = 4;
            else if (b == 0x65) seg_ovr = 5;
            else if (b == 0xF0 || b == 0xF2 || b == 0xF3) continue;
            else break;
        }
        int ds_idx = (seg_ovr >= 0) ? seg_ovr : 3;
        uint64_t sb = ds_idx == 1 ? cs_base : seg_base_val(sreg[ds_idx], gdtr_base, pe);
        int opsz = op32 ? 4 : 2;
        uint64_t mask = op32 ? 0xFFFFFFFFULL : 0xFFFFULL;

        if (b == 0x90 || b == 0xFA || b == 0xFB || b == 0xFC || b == 0xFD) { /* nop, cli, sti, cld, std */
        } else if (b == 0x0F) {
            uint8_t b2 = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            if (b2 == 0x09) { /* wbinvd */
            } else if (b2 == 0x01) { /* lgdt / lidt */
                uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
                uint64_t reg = 0; int im = 0;
                uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
                uint16_t lim = (uint16_t)r_mem(ram, ram_size, ea, 2);
                uint64_t bas = op32 ? r_mem(ram, ram_size, ea + 2, 4) : (r_mem(ram, ram_size, ea + 2, 4) & 0xFFFFFFULL);
                if (reg == 2) { gdtr_limit = lim; gdtr_base = bas; }
                else if (reg == 3) { idtr_limit = lim; idtr_base = bas; }
                else goto fail;
            } else if (b2 == 0x20) { /* mov r, cr */
                uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
                int cr = (m >> 3) & 7, rm = m & 7;
                uint64_t v = (cr == 0) ? cr0 : (cr == 3 ? cr3 : (cr == 4 ? cr4 : 0));
                gpr[rm] = (uint32_t)v;
            } else if (b2 == 0x22) { /* mov cr, r */
                uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
                int cr = (m >> 3) & 7, rm = m & 7;
                uint64_t v = (uint32_t)gpr[rm];
                if (cr == 0) cr0 = v;
                else if (cr == 3) cr3 = v;
                else if (cr == 4) cr4 = v;
            } else if (b2 == 0x30) { /* wrmsr */
                uint32_t msr = (uint32_t)gpr[1];
                uint64_t val = ((uint64_t)(uint32_t)gpr[2] << 32) | (uint32_t)gpr[0];
                if (msr == 0xC0000080U) efer = val;
            } else if (b2 == 0x32) { /* rdmsr */
                uint32_t msr = (uint32_t)gpr[1];
                uint64_t val = (msr == 0xC0000080U) ? efer : 0;
                gpr[0] = (uint32_t)val; gpr[2] = (uint32_t)(val >> 32);
            } else if (b2 == 0xA2) { /* cpuid (stubbed) */
                gpr[0] = gpr[1] = gpr[2] = gpr[3] = 0;
            } else if (b2 == 0x84 || b2 == 0x85) {
                int32_t rel = (int32_t)r_mem(ram, ram_size, cur, opsz);
                if (opsz == 2) rel = (int16_t)rel;
                cur += opsz;
                /* ignore conditional jumps in simple boot stubs */
                (void)rel;
            } else goto fail;
        } else if (b >= 0xB8 && b <= 0xBF) { /* mov r, imm */
            int r = b - 0xB8;
            uint64_t imm = r_mem(ram, ram_size, cur, opsz); cur += opsz;
            gpr[r] = op32 ? imm : ((gpr[r] & ~0xFFFFULL) | imm);
        } else if (b >= 0xB0 && b <= 0xB7) {
            int r = b - 0xB0;
            uint64_t imm = r_mem(ram, ram_size, cur++, 1);
            gpr[r & 3] = (r & 4) ? ((gpr[r & 3] & ~0xFF00ULL) | (imm << 8)) : ((gpr[r & 3] & ~0xFFULL) | imm);
        } else if (b == 0x31 || b == 0x33) { /* xor */
            uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t reg = 0; int im = 0;
            uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
            if (!im) {
                uint64_t res = (gpr[ea] ^ gpr[reg]) & mask;
                if (b == 0x31) gpr[ea] = (gpr[ea] & ~mask) | res;
                else gpr[reg] = (gpr[reg] & ~mask) | res;
                zf = (res == 0);
            } else if (b == 0x33) {
                uint64_t res = (gpr[reg] ^ r_mem(ram, ram_size, ea, opsz)) & mask;
                gpr[reg] = (gpr[reg] & ~mask) | res;
                zf = (res == 0);
            }
        } else if (b == 0x29 || b == 0x2B) { /* sub */
            uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t reg = 0; int im = 0;
            uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
            if (!im) {
                uint64_t res = (b == 0x29 ? (gpr[ea] - gpr[reg]) : (gpr[reg] - gpr[ea])) & mask;
                if (b == 0x29) gpr[ea] = (gpr[ea] & ~mask) | res;
                else gpr[reg] = (gpr[reg] & ~mask) | res;
                zf = (res == 0);
            } else if (b == 0x2B) {
                uint64_t res = (gpr[reg] - r_mem(ram, ram_size, ea, opsz)) & mask;
                gpr[reg] = (gpr[reg] & ~mask) | res;
                zf = (res == 0);
            }
        } else if (b == 0xC1) { /* shift r/m, imm8 */
            uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t reg = 0; int im = 0;
            uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
            uint8_t cnt = (uint8_t)(r_mem(ram, ram_size, cur++, 1) & 31U);
            uint64_t val = im ? r_mem(ram, ram_size, ea, opsz) : (gpr[ea] & mask);
            if (reg == 4) val = (val << cnt) & mask;      /* shl */
            else if (reg == 5) val = (val >> cnt) & mask; /* shr */
            else goto fail;
            zf = (val == 0);
            if (im) w_mem(ram, ram_size, ea, val, opsz);
            else gpr[ea] = (gpr[ea] & ~mask) | val;
        } else if (b == 0xF7) { /* grp3: test r/m, imm */
            uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t reg = 0; int im = 0;
            uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
            if (reg == 0 || reg == 1) {
                uint64_t imm = r_mem(ram, ram_size, cur, opsz); cur += opsz;
                uint64_t val = im ? r_mem(ram, ram_size, ea, opsz) : (gpr[ea] & mask);
                zf = ((val & imm & mask) == 0);
            } else goto fail;
        } else if (b == 0x74 || b == 0x75) { /* je / jne rel8 */
            int8_t rel = (int8_t)r_mem(ram, ram_size, cur++, 1);
            if ((b == 0x74 && zf) || (b == 0x75 && !zf))
                cur = (uint64_t)((int64_t)cur + rel);
        } else if (b == 0x09 || b == 0x0B) { /* or */
            uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t reg = 0; int im = 0;
            uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
            if (!im) gpr[b == 0x09 ? ea : reg] = (gpr[b == 0x09 ? ea : reg] & ~mask) | ((gpr[ea] | gpr[reg]) & mask);
            else if (b == 0x0B) gpr[reg] = (gpr[reg] & ~mask) | ((gpr[reg] | r_mem(ram, ram_size, ea, opsz)) & mask);
        } else if (b == 0x83) { /* grp1 r/m, imm8 */
            uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t reg = 0; int im = 0;
            uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
            int64_t imm = (int8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t val = im ? r_mem(ram, ram_size, ea, opsz) : (gpr[ea] & mask);
            if (reg == 0) val += (uint64_t)imm;
            else if (reg == 1) val |= (uint64_t)imm;
            else if (reg == 4) val &= (uint64_t)imm;
            else if (reg == 5) val -= (uint64_t)imm;
            else if (reg == 6) val ^= (uint64_t)imm;
            else if (reg == 7) { /* cmp - noop */ }
            if (reg != 7) {
                if (im) w_mem(ram, ram_size, ea, val, opsz);
                else gpr[ea] = (gpr[ea] & ~mask) | (val & mask);
            }
        } else if (b == 0x81) { /* grp1 r/m, imm */
            uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t reg = 0; int im = 0;
            uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
            uint64_t imm = r_mem(ram, ram_size, cur, opsz); cur += opsz;
            uint64_t val = im ? r_mem(ram, ram_size, ea, opsz) : (gpr[ea] & mask);
            if (reg == 0) val += imm;
            else if (reg == 1) val |= imm;
            else if (reg == 4) val &= imm;
            else if (reg == 5) val -= imm;
            else if (reg == 6) val ^= imm;
            if (reg != 7) {
                if (im) w_mem(ram, ram_size, ea, val, opsz);
                else gpr[ea] = (gpr[ea] & ~mask) | (val & mask);
            }
        } else if (b == 0x0D) { /* or eax, imm */
            uint64_t imm = r_mem(ram, ram_size, cur, opsz); cur += opsz;
            gpr[0] = (gpr[0] & ~mask) | ((gpr[0] | imm) & mask);
        } else if (b == 0x25) { /* and eax, imm */
            uint64_t imm = r_mem(ram, ram_size, cur, opsz); cur += opsz;
            gpr[0] = (gpr[0] & ~mask) | ((gpr[0] & imm) & mask);
        } else if (b == 0x89 || b == 0x8B) { /* mov r/m, r / mov r, r/m */
            uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t reg = 0; int im = 0;
            uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
            if (b == 0x89) {
                if (im) w_mem(ram, ram_size, ea, gpr[reg], opsz);
                else gpr[ea] = (gpr[ea] & ~mask) | (gpr[reg] & mask);
            } else {
                uint64_t mv = im ? r_mem(ram, ram_size, ea, opsz) : gpr[ea];
                gpr[reg] = (gpr[reg] & ~mask) | (mv & mask);
            }
        } else if (b == 0xC7) { /* mov r/m, imm */
            uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t reg = 0; int im = 0;
            uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
            uint64_t imm = r_mem(ram, ram_size, cur, opsz); cur += opsz;
            if (im) w_mem(ram, ram_size, ea, imm, opsz);
            else gpr[ea] = (gpr[ea] & ~mask) | (imm & mask);
        } else if (b == 0x8E) { /* mov sreg, r/m16 */
            uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t reg = 0; int im = 0;
            uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
            uint16_t v = (uint16_t)(im ? r_mem(ram, ram_size, ea, 2) : gpr[ea]);
            if (reg < 6) sreg[reg] = v;
        } else if (b == 0x8C) { /* mov r/m16, sreg */
            uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t reg = 0; int im = 0;
            uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
            if (reg < 6) {
                if (im) w_mem(ram, ram_size, ea, sreg[reg], 2);
                else gpr[ea] = (gpr[ea] & ~0xFFFFULL) | sreg[reg];
            }
        } else if (b == 0xEB) { /* jmp rel8 */
            int8_t rel = (int8_t)r_mem(ram, ram_size, cur++, 1);
            cur = (uint64_t)((int64_t)cur + rel);
        } else if (b == 0xE9) { /* jmp rel16/32 */
            int64_t rel = opsz == 2 ? (int16_t)r_mem(ram, ram_size, cur, 2) : (int32_t)r_mem(ram, ram_size, cur, 4);
            cur = (uint64_t)((int64_t)(cur + opsz) + rel);
        } else if (b == 0xEA) { /* ljmp ptr16:16/32 */
            uint64_t noff = r_mem(ram, ram_size, cur, opsz); cur += opsz;
            uint16_t ncs = (uint16_t)r_mem(ram, ram_size, cur, 2);
            sreg[1] = ncs;
            ip = noff;
            if (cr0 & 1ULL) {
                cs_base = 0;
                if (gdtr_base) {
                    uint64_t desc = r_mem(ram, ram_size, gdtr_base + (ncs & 0xFFF8U), 8);
                    cs_d = (int)((desc >> 54) & 1ULL);
                }
            } else {
                cs_base = (uint64_t)ncs << 4;
            }
            continue;
        } else if (b == 0xFF) { /* jmp/call far/near indirect */
            uint8_t m = (uint8_t)r_mem(ram, ram_size, cur++, 1);
            uint64_t reg = 0; int im = 0;
            uint64_t ea = calc_ea(ram, ram_size, &cur, addr32, sb, gpr, m, &reg, &im);
            if (reg == 5 && im) { /* jmp m16:16/32 */
                uint64_t noff = r_mem(ram, ram_size, ea, opsz);
                uint16_t ncs = (uint16_t)r_mem(ram, ram_size, ea + opsz, 2);
                sreg[1] = ncs; ip = noff;
                if (cr0 & 1ULL) {
                    cs_base = 0;
                    if (gdtr_base) {
                        uint64_t desc = r_mem(ram, ram_size, gdtr_base + (ncs & 0xFFF8U), 8);
                        cs_d = (int)((desc >> 54) & 1ULL);
                    }
                } else {
                    cs_base = (uint64_t)ncs << 4;
                }
                continue;
            } else if (reg == 4) {
                uint64_t noff = im ? r_mem(ram, ram_size, ea, opsz) : (gpr[ea] & mask);
                ip = noff;
                continue;
            } else goto fail;
        } else if (b >= 0x50 && b <= 0x57) { /* push r */
            gpr[4] = (gpr[4] - opsz) & (addr32 ? 0xFFFFFFFFULL : 0xFFFFULL);
            w_mem(ram, ram_size, seg_base_val(sreg[2], gdtr_base, pe) + gpr[4], gpr[b - 0x50], opsz);
        } else if (b >= 0x58 && b <= 0x5F) { /* pop r */
            gpr[b - 0x58] = r_mem(ram, ram_size, seg_base_val(sreg[2], gdtr_base, pe) + gpr[4], opsz);
            gpr[4] = (gpr[4] + opsz) & (addr32 ? 0xFFFFFFFFULL : 0xFFFFULL);
        } else if (b == 0xCB) { /* retf */
            uint64_t ssp = seg_base_val(sreg[2], gdtr_base, pe) + gpr[4];
            uint64_t noff = r_mem(ram, ram_size, ssp, opsz);
            uint16_t ncs = (uint16_t)r_mem(ram, ram_size, ssp + opsz, 2);
            gpr[4] += opsz * 2;
            sreg[1] = ncs; ip = noff;
            if (cr0 & 1ULL) {
                cs_base = 0;
                if (gdtr_base) {
                    uint64_t desc = r_mem(ram, ram_size, gdtr_base + (ncs & 0xFFF8U), 8);
                    cs_d = (int)((desc >> 54) & 1ULL);
                }
            } else {
                cs_base = (uint64_t)ncs << 4;
            }
            continue;
        } else {
            goto fail;
        }
        ip = cur - cs_b;
        continue;
    fail:
        fb_console_puts("[SMP] SIPI unsupported op="); fb_console_put_hex(b);
        fb_console_puts(" bytes=");
        for (int j = 0; j < 8; ++j) {
            fb_console_put_hex(r_mem(ram, ram_size, pc + j, 1));
            fb_console_putc(' ');
        }
        fb_console_puts(" pc="); fb_console_put_hex(pc);
        fb_console_puts(" step="); fb_console_put_dec((uint64_t)step);
        fb_console_puts(" cr0="); fb_console_put_hex(cr0);
        fb_console_puts(" efer="); fb_console_put_hex(efer);
        fb_console_puts(" cs="); fb_console_put_hex(sreg[1]);
        fb_console_putc('\n');
        return false;
    }
    return false;
}
