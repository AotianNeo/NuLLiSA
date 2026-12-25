#include "bm_ide.h"
#include "bm_bios_csm.h"
/*
 * bm_pc.c — Minimal PC platform devices for booting Windows 10 x64 PE on
 * ChimeraVM Bare-Metal ARM64 EL1 (24 MHz cntvct_el0 -> PMTMR/PIT/RTC).
 */
#include "bm_pc.h"
#include "bm_power.h"
#include "bm_ahci.h"
#include "bm_e1000.h"
#include "bm_hda.h"
#include "bm_pci_pt.h"
#include "bm_svga3_pt.h"
#include "bm_uhci.h"
#include "bm_host_ahci.h"
#include "bm_host_input.h"
#include "fb_console.h"
#include "bm_lock.h"
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static uint64_t g_freq = 24000000ULL;
static int g_ncpus = 1;
void bm_pc_set_cpu_count(int ncpus) { g_ncpus = (ncpus >= 1 && ncpus <= 16) ? ncpus : 1; }
static uint64_t g_tsc_base = 0;

/* MSR backing state */
static uint64_t g_apic_base = 0xFEE00900ULL; /* BSP | Enable | 0xFEE00000 */
static uint64_t g_pat = 0x0007040600070406ULL;
static uint64_t g_mtrr_def = 0x00000C06ULL;
static uint64_t g_misc_enable = 0x0000000000850089ULL;
static uint64_t g_tsc_deadline = 0;
static uint64_t g_feature_ctrl = 0x5ULL; /* locked */
static uint64_t g_debugctl = 0;
static uint64_t g_mcg_ctl = 0;
static uint64_t g_spec_ctrl = 0;
static bool g_arch_caps_enabled = true;
/* Synthetic guest profile. IBRS_ALL describes enhanced IBRS semantics,
 * not Spectre-v2 immunity. Leave RSBA and the unsupported TSX_CTRL clear. */
static const uint64_t arch_caps =
    (1ULL << 0)  | /* RDCL_NO */
    (1ULL << 1)  | /* IBRS_ALL */
    (1ULL << 3)  | /* SKIP_L1DFL_VMENTRY */
    (1ULL << 4)  | /* SSB_NO */
    (1ULL << 5)  | /* MDS_NO */
    (1ULL << 6)  | /* IF_PSCHANGE_MC_NO */
    (1ULL << 8)  | /* TAA_NO */
    (1ULL << 20) | /* BHI_NO: synthetic ARM64 DBT CPU has no x86 BHI -> skip SW BHB clear loop on syscall */
    (1ULL << 24) | /* PBRSB_NO */
    (1ULL << 27) | /* RFDS_NO */
    (1ULL << 62);  /* ITS_NO: skip Indirect Target Selection return thunks */
static uint64_t g_sysenter_cs = 0, g_sysenter_esp = 0, g_sysenter_eip = 0;
static uint64_t g_mtrr_var[16];
static uint64_t g_mtrr_fix[11];

/* PCI CF8/CFC */
static uint32_t g_pci_addr = 0;

uint32_t bm_pc_pci_addr(void) {
    return __atomic_load_n(&g_pci_addr, __ATOMIC_ACQUIRE);
}

void bm_pc_set_pci_addr(uint32_t val) {
    __atomic_store_n(&g_pci_addr, val, __ATOMIC_RELEASE);
}

/* 8259A PIC */
static uint8_t master_base = 8, master_init, slave_base = 0x70, slave_init;
static bool firmware_pic, reset_phase;
static uint8_t g_pic_imr[2] = {0xFF, 0xFF};
static uint8_t g_elcr[2] = {0, 0};

/* 8254 PIT */
static uint32_t g_pit_reload[3];
static uint16_t g_pit_latch[3] = {0, 0, 0};
static uint8_t  g_pit_latched[3] = {0, 0, 0};
static uint8_t  g_pit_rw_hi[3] = {0, 0, 0};
static uint8_t  g_pit_mode[3] = {0, 0, 0};
static uint64_t g_pit_start_tick[3] = {0, 0, 0};
static uint8_t  g_port61 = 0;

/* i8042 PS/2 controller + Keyboard (IRQ1) + Mouse/IntelliMouse (IRQ12) */
typedef struct { uint8_t b; uint8_t aux; } Ps2Entry;
static Ps2Entry g_ps2_cmd_q[32];
static uint32_t g_ps2_cmd_h = 0, g_ps2_cmd_t = 0;
static uint8_t  g_kbd_q[64];
static uint32_t g_kbd_h = 0, g_kbd_t = 0;
static uint8_t  g_aux_q[256];
static uint32_t g_aux_h = 0, g_aux_t = 0;

static uint8_t  g_kbd_data = 0;
static uint8_t  g_kbd_stat = 0x14; /* SYS=1 INH=1 unlocked */
static uint8_t  g_ps2_ctrl = 0x45; /* XLAT | SYS | IRQ1_EN */
static uint8_t  g_kbd_cmd_pending = 0;
static uint8_t  g_kbd_dev_pending = 0;
static uint8_t  g_aux_dev_pending = 0;
static uint8_t  g_kbd_scancode_set = 2;
static uint8_t  g_mouse_id = 0;
static uint8_t  g_mouse_rate = 100;
static uint8_t  g_mouse_stream = 0;
static uint8_t  g_mouse_magic[3] = {0, 0, 0};
static uint8_t  g_obf_irq_pending = 0; /* 0=none, 1=IRQ1, 12=IRQ12 */
static uint64_t g_ps2_r = 0, g_ps2_w = 0;
static uint8_t  g_ps2_last64 = 0, g_ps2_last60 = 0;
volatile uint32_t g_ps2_trace[64];
volatile uint32_t g_ps2_trace_n = 0;
static inline void ps2_tr(uint8_t wr, uint8_t port, uint8_t val) {
    uint32_t n = g_ps2_trace_n;
    if (n < 64) {
        g_ps2_trace[n] = ((uint32_t)wr << 16) | ((uint32_t)port << 8) | val;
        g_ps2_trace_n = n + 1;
    }
}
static uint64_t g_ps2_last_irq_tick = 0;
static uint64_t g_mouse_pkts_pushed = 0;

static void ps2_push_cmd(uint8_t b, uint8_t aux) {
    uint32_t next = (g_ps2_cmd_t + 1) & 31;
    if (next != g_ps2_cmd_h) {
        g_ps2_cmd_q[g_ps2_cmd_t].b = b;
        g_ps2_cmd_q[g_ps2_cmd_t].aux = aux;
        g_ps2_cmd_t = next;
    }
}

static void ps2_pump(bool allow_irq) {
    if (g_kbd_stat & 1) return;
    if (g_ps2_cmd_h != g_ps2_cmd_t) {
        Ps2Entry e = g_ps2_cmd_q[g_ps2_cmd_h];
        g_ps2_cmd_h = (g_ps2_cmd_h + 1) & 31;
        g_kbd_data = e.b;
        g_kbd_stat = (uint8_t)(0x15U | (e.aux ? 0x20U : 0x00U)); /* OBF | SYS | INH | (AUXB) */
        if (allow_irq) g_obf_irq_pending = e.aux ? 12 : 1;
        return;
    }
    if (g_kbd_h != g_kbd_t && !(g_ps2_ctrl & 0x10U)) {
        g_kbd_data = g_kbd_q[g_kbd_h];
        g_kbd_h = (g_kbd_h + 1) & 63;
        g_kbd_stat = 0x15U;
        if (allow_irq && (g_ps2_ctrl & 0x01U)) g_obf_irq_pending = 1;
        return;
    }
    if (g_aux_h != g_aux_t && !(g_ps2_ctrl & 0x20U)) {
        g_kbd_data = g_aux_q[g_aux_h];
        g_aux_h = (g_aux_h + 1) & 255;
        g_kbd_stat = 0x35U; /* OBF | SYS | INH | AUXB */
        if (allow_irq && (g_ps2_ctrl & 0x02U)) g_obf_irq_pending = 12;
        return;
    }
}

void bm_pc_kbd_push_byte(uint8_t b) {
    uint32_t next = (g_kbd_t + 1) & 63;
    if (next != g_kbd_h) {
        g_kbd_q[g_kbd_t] = b;
        g_kbd_t = next;
    }
}

void bm_pc_mouse_push_rel(uint8_t buttons, int dx, int dy, int wheel) {
    if (!g_mouse_stream) return;
    /* PS/2 Y axis is positive UP (opposite of HID/screen Y) */
    dy = -dy;
    bool sent = false;
    while (dx != 0 || dy != 0 || wheel != 0) {
        int sdx = dx > 127 ? 127 : (dx < -127 ? -127 : dx);
        int sdy = dy > 127 ? 127 : (dy < -127 ? -127 : dy);
        int sw  = wheel > 7 ? 7 : (wheel < -7 ? -7 : wheel);
        dx -= sdx; dy -= sdy; wheel -= sw;
        uint32_t need = (g_mouse_id == 3) ? 4U : 3U;
        uint32_t used = (g_aux_t - g_aux_h) & 255U;
        if (255U - used < need) break;
        uint8_t b0 = (uint8_t)((buttons & 0x07U) | 0x08U | (sdx < 0 ? 0x10U : 0U) | (sdy < 0 ? 0x20U : 0U));
        g_aux_q[g_aux_t] = b0; g_aux_t = (g_aux_t + 1) & 255;
        g_aux_q[g_aux_t] = (uint8_t)(sdx & 0xFF); g_aux_t = (g_aux_t + 1) & 255;
        g_aux_q[g_aux_t] = (uint8_t)(sdy & 0xFF); g_aux_t = (g_aux_t + 1) & 255;
        if (g_mouse_id == 3) {
            g_aux_q[g_aux_t] = (uint8_t)((-sw) & 0xFF);
            g_aux_t = (g_aux_t + 1) & 255;
        }
        g_mouse_pkts_pushed++;
        sent = true;
    }
    if (!sent) {
        uint32_t need = (g_mouse_id == 3) ? 4U : 3U;
        uint32_t used = (g_aux_t - g_aux_h) & 255U;
        if (255U - used >= need) {
            g_aux_q[g_aux_t] = (uint8_t)((buttons & 0x07U) | 0x08U); g_aux_t = (g_aux_t + 1) & 255;
            g_aux_q[g_aux_t] = 0; g_aux_t = (g_aux_t + 1) & 255;
            g_aux_q[g_aux_t] = 0; g_aux_t = (g_aux_t + 1) & 255;
            if (g_mouse_id == 3) { g_aux_q[g_aux_t] = 0; g_aux_t = (g_aux_t + 1) & 255; }
            g_mouse_pkts_pushed++;
        }
    }
}

/* CMOS / RTC + EL1 fast-path shared block (OFF_MON_DATA + 0x83100, sizeof == 0xF0) */
#define BM_FAST_IO_MAGIC     0x434D4F5346415354ULL /* "CMOSFAST" */
#define BM_FAST_IO_EXT_MAGIC 0x5254434558543031ULL /* "RTCEXT01" */

typedef struct {
    /* Existing prefix (unchanged, 0x00..0xAF = 176 B) */
    uint64_t magic;            /* +0x00 */
    uint64_t tsc_base;         /* +0x08 */
    uint64_t freq;             /* +0x10 */
    uint32_t enabled;          /* +0x18 */
    uint8_t  cmos_idx;         /* +0x1C */
    uint8_t  pad[3];           /* +0x1D */
    uint8_t  cmos_regs[128];   /* +0x20 */
    uint64_t hit_r;            /* +0xA0 */
    uint64_t hit_w;            /* +0xA8 */
    /* Trailing RTC extension (0xB0..0xEF = 64 B; sizeof == 0xF0) */
    uint64_t ext_magic;        /* +0xB0: BM_FAST_IO_EXT_MAGIC (store RELEASE after init) */
    uint32_t ext_lock;         /* +0xB8: 0=free, 1=held (bounded try-lock) */
    uint32_t rtc_irq_pending;  /* +0xBC: 0 or 1 */
    uint64_t rtc_last_pf_tick; /* +0xC0: cntvct_el0 tick of last PF advance / 0x0A,0x0B write */
    uint64_t rtc_last_sec;     /* +0xC8: last whole second observed for UF */
    uint64_t rtc_c_reads;      /* +0xD0: EL1 fast-path IN 0x71 idx==0x0C count */
    uint64_t rtc_w_hits;       /* +0xD8: EL1 fast-path OUT 0x71 count */
    uint8_t  rtc_irq_flags;    /* +0xE0: pending IRQ flags (0x10=UF, 0x40=PF) */
    uint8_t  rtc_last_c;       /* +0xE1: last RegC returned on clear-on-read */
    uint16_t pm_tmr_port;      /* +0xE2: active ACPI PM_TMR I/O port (0x608 native, 0xB008 OVMF, 0=disabled) */
    uint32_t rtc_period_hz;    /* +0xE4: from cmos_regs[0x0A] & 0x0F (0,256,128,32768>>(rs-1)) */
    uint64_t rtc_lock_fail;    /* +0xE8: EL1 try-lock contention fallbacks to HC_PORT */
} BmFastIo;
_Static_assert(offsetof(BmFastIo, ext_magic) == 0xB0, "BmFastIo.ext_magic offset mismatch");
_Static_assert(offsetof(BmFastIo, rtc_lock_fail) == 0xE8, "BmFastIo.rtc_lock_fail offset mismatch");
_Static_assert(sizeof(BmFastIo) == 0xF0, "BmFastIo size must be 0xF0");

static volatile BmFastIo *g_fast_io = NULL;
static uint8_t  g_cmos_idx = 0;
static uint8_t  g_cmos[128];
static uint64_t g_rtc_last_pf_tick = 0;
static uint64_t g_rtc_last_sec = 0;
static uint64_t g_rtc_last_inj_tick = 0;
static uint64_t g_pit_last_irq_tick = 0;
static uint8_t  g_rtc_irq_pending = 0;
static uint8_t  g_rtc_irq_flags = 0;
static uint8_t  g_last_cmos_c = 0;
static uint64_t g_irq_inj_cnt = 0;
static int64_t  g_rtc_offset_sec = 0;
#define RTC_FALLBACK_EPOCH 1797757200LL /* 2026-12-20 09:00:00 UTC */

static uint32_t rtc_period_hz_from_a(uint8_t reg_a) {
    uint8_t rs = reg_a & 0x0FU;
    if (rs == 0) return 0;
    if (rs == 1) return 256U;
    if (rs == 2) return 128U;
    return 32768U >> (rs - 1);
}

static inline bool fast_io_ext_active(void) {
    return g_fast_io != NULL &&
           __atomic_load_n(&g_fast_io->ext_magic, __ATOMIC_ACQUIRE) == BM_FAST_IO_EXT_MAGIC;
}

static inline bool fast_io_trylock(volatile BmFastIo *fio, uint32_t max_tries) {
    for (uint32_t i = 0; i < max_tries; i++) {
        if (__atomic_exchange_n(&fio->ext_lock, 1U, __ATOMIC_ACQUIRE) == 0U)
            return true;
        __asm__ volatile("yield");
    }
    return false;
}

static inline void fast_io_unlock(volatile BmFastIo *fio) {
    __atomic_store_n(&fio->ext_lock, 0U, __ATOMIC_RELEASE);
}

void bm_pc_set_fast_io(void *ptr) {
    g_fast_io = (volatile BmFastIo *)ptr;
    if (!g_fast_io) return;
    __atomic_store_n(&g_fast_io->enabled, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&g_fast_io->ext_magic, 0ULL, __ATOMIC_RELEASE);
    g_fast_io->magic = BM_FAST_IO_MAGIC;
    g_fast_io->tsc_base = g_tsc_base;
    g_fast_io->freq = g_freq;
    g_fast_io->cmos_idx = g_cmos_idx & 0x7FU;
    g_fast_io->pad[0] = g_fast_io->pad[1] = g_fast_io->pad[2] = 0;
    for (int i = 0; i < 128; i++) g_fast_io->cmos_regs[i] = g_cmos[i];
    g_fast_io->hit_r = 0;
    g_fast_io->hit_w = 0;
    g_fast_io->ext_lock = 0U;
    g_fast_io->rtc_irq_pending = g_rtc_irq_pending ? 1U : 0U;
    g_fast_io->rtc_last_pf_tick = g_rtc_last_pf_tick;
    g_fast_io->rtc_last_sec = g_rtc_last_sec;
    g_fast_io->rtc_c_reads = 0;
    g_fast_io->rtc_w_hits = 0;
    g_fast_io->rtc_irq_flags = g_rtc_irq_flags;
    g_fast_io->rtc_last_c = g_last_cmos_c;
    g_fast_io->pm_tmr_port = 0x608U;
    g_fast_io->rtc_period_hz = rtc_period_hz_from_a(g_cmos[0x0A]);
    g_fast_io->rtc_lock_fail = 0;
    __atomic_store_n(&g_fast_io->ext_magic, BM_FAST_IO_EXT_MAGIC, __ATOMIC_RELEASE);
    __atomic_store_n(&g_fast_io->enabled, 1U, __ATOMIC_RELEASE);
}

void bm_pc_set_pm_tmr_port(uint16_t port) {
    if (g_fast_io)
        __atomic_store_n(&g_fast_io->pm_tmr_port, port, __ATOMIC_RELEASE);
}

uint64_t bm_pc_tsc_base(void) {
    return g_tsc_base;
}

void bm_pc_dump_fast_io(void) {
    if (!g_fast_io) return;
    fb_console_puts("[FAST-IO] r="); fb_console_put_dec(__atomic_load_n(&g_fast_io->hit_r, __ATOMIC_RELAXED));
    fb_console_puts(" w="); fb_console_put_dec(__atomic_load_n(&g_fast_io->hit_w, __ATOMIC_RELAXED));
    if (fast_io_ext_active()) {
        fb_console_puts(" rtc_c="); fb_console_put_dec(__atomic_load_n(&g_fast_io->rtc_c_reads, __ATOMIC_RELAXED));
        fb_console_puts(" rtc_w="); fb_console_put_dec(__atomic_load_n(&g_fast_io->rtc_w_hits, __ATOMIC_RELAXED));
        fb_console_puts(" lf="); fb_console_put_dec(__atomic_load_n(&g_fast_io->rtc_lock_fail, __ATOMIC_RELAXED));
    }
    fb_console_putc('\n');
}

/* ACPI PM1a */
static uint16_t g_pm1_sts = 0;
static uint16_t g_pm1_en = 0;
static uint16_t g_pm1_cnt = 1; /* SCI_EN */

/* COM1 16550 UART */
static uint8_t g_com1_lcr = 0, g_com1_ier = 0, g_com1_mcr = 0, g_com1_scr = 0, g_com1_dll = 1, g_com1_dlm = 0;

/* IOAPIC @ 0xFEC00000 */
static PowerEvents power;
void bm_pc_supply(PowerSupply s) { power_update(&power, s); }
void bm_pc_button(bool sleep_button) {
    if (sleep_button) power.status |= 2;
    else {
        g_pm1_sts |= 0x100;
        if (!(g_pm1_en & 0x100)) power.status |= 4;
    }
}

static uint32_t g_ioapic_sel = 0;
static uint32_t g_ioapic_id = 0;
static uint64_t g_ioapic_redir[24];

/* Diagnostics */
static uint64_t g_port_reads = 0, g_port_writes = 0;
static uint64_t g_mmio_reads = 0, g_mmio_writes = 0;
static uint64_t g_rdmsr_cnt = 0, g_wrmsr_cnt = 0, g_cpuid_cnt = 0;
static uint32_t g_last_unhandled_msr = 0;
static uint16_t g_last_port = 0;
static uint64_t g_last_mmio = 0;

uint64_t bm_pc_cntvct(void) {
    uint64_t v;
    __asm__ volatile("isb; mrs %0, cntvct_el0" : "=r"(v));
    return v;
}

uint64_t bm_pc_cntfrq(void) {
    uint64_t f;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
    return f ? f : 24000000ULL;
}

void bm_pc_stall_us(uint64_t us) {
    uint64_t start = bm_pc_cntvct();
    uint64_t wait = (us * g_freq) / 1000000ULL;
    if (wait == 0) wait = 1;
    while (bm_pc_cntvct() - start < wait) __asm__ volatile("yield");
}

static uint64_t pit_ticks_now(void) {
    uint64_t t = bm_pc_cntvct() - g_tsc_base;
    uint64_t sec = t / g_freq;
    uint64_t rem = t % g_freq;
    return sec * 1193182ULL + (rem * 1193182ULL) / g_freq;
}

static uint32_t pmtmr_now(void) {
    uint64_t t = bm_pc_cntvct() - g_tsc_base;
    uint64_t sec = t / g_freq;
    uint64_t rem = t % g_freq;
    return (uint32_t)((sec * 3579545ULL + (rem * 3579545ULL) / g_freq) & 0xFFFFFFULL);
}

static uint8_t to_bcd(uint8_t v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }

static int64_t rtc_host_epoch_now(void) {
    time_t t = time(NULL);
    if ((int64_t)t < 1700000000LL) {
        uint64_t up = g_freq ? ((bm_pc_cntvct() - g_tsc_base) / g_freq) : 0ULL;
        return RTC_FALLBACK_EPOCH + (int64_t)up;
    }
    return (int64_t)t;
}

static bool rtc_is_cal_reg(uint8_t idx) {
    return idx == 0x00U || idx == 0x02U || idx == 0x04U ||
           idx == 0x06U || idx == 0x07U || idx == 0x08U ||
           idx == 0x09U || idx == 0x32U;
}

static uint8_t rtc_encode_val(uint8_t v, bool binary) {
    return binary ? v : to_bcd((uint8_t)(v % 100U));
}

static bool rtc_decode_val(uint8_t raw, bool binary, uint8_t *out) {
    if (binary) { *out = raw; return true; }
    uint8_t hi = (uint8_t)(raw >> 4);
    uint8_t lo = (uint8_t)(raw & 0x0FU);
    if (hi > 9U || lo > 9U) return false;
    *out = (uint8_t)(hi * 10U + lo);
    return true;
}

static uint8_t rtc_read_cal_reg(uint8_t idx, uint8_t reg_b) {
    int64_t cur = rtc_host_epoch_now() + g_rtc_offset_sec;
    if (cur < 0) cur = 0;
    time_t t = (time_t)cur;
    struct tm tm;
    if (!gmtime_r(&t, &tm)) return 0;
    bool binary = (reg_b & 0x04U) != 0; /* RegB DM: 1=binary, 0=BCD */
    bool h24    = (reg_b & 0x02U) != 0; /* RegB 24/12: 1=24h, 0=12h */
    int year = tm.tm_year + 1900;
    if (year < 0) year = 0;
    switch (idx) {
    case 0x00U: return rtc_encode_val((uint8_t)tm.tm_sec, binary);
    case 0x02U: return rtc_encode_val((uint8_t)tm.tm_min, binary);
    case 0x04U: {
        uint8_t h = (uint8_t)tm.tm_hour;
        if (!h24) {
            uint8_t pm = (h >= 12U) ? 0x80U : 0x00U;
            h = (uint8_t)(h % 12U);
            if (h == 0U) h = 12U;
            return (uint8_t)(rtc_encode_val(h, binary) | pm);
        }
        return rtc_encode_val(h, binary);
    }
    case 0x06U: return rtc_encode_val((uint8_t)(tm.tm_wday + 1), binary); /* 1=Sun..7=Sat */
    case 0x07U: return rtc_encode_val((uint8_t)tm.tm_mday, binary);
    case 0x08U: return rtc_encode_val((uint8_t)(tm.tm_mon + 1), binary);
    case 0x09U: return rtc_encode_val((uint8_t)(year % 100), binary);
    case 0x32U: return rtc_encode_val((uint8_t)((year / 100) % 100), binary);
    default:    return 0;
    }
}

static void rtc_sync_cmos_shadow(uint8_t reg_b, volatile BmFastIo *fio) {
    static const uint8_t regs[] = {0x00U, 0x02U, 0x04U, 0x06U, 0x07U, 0x08U, 0x09U, 0x32U};
    for (size_t i = 0; i < sizeof(regs); i++) {
        uint8_t r = regs[i];
        uint8_t v = rtc_read_cal_reg(r, reg_b);
        g_cmos[r] = v;
        if (fio) fio->cmos_regs[r] = v;
    }
}

static void rtc_write_cal_reg(uint8_t idx, uint8_t raw, uint8_t reg_b, volatile BmFastIo *fio) {
    bool binary = (reg_b & 0x04U) != 0;
    bool h24    = (reg_b & 0x02U) != 0;
    int64_t host_now = rtc_host_epoch_now();
    int64_t cur = host_now + g_rtc_offset_sec;
    if (cur < 0) cur = 0;
    time_t t = (time_t)cur;
    struct tm tm;
    if (!gmtime_r(&t, &tm)) return;
    uint8_t v = 0;
    if (idx == 0x04U && !h24) {
        bool pm = (raw & 0x80U) != 0;
        if (!rtc_decode_val((uint8_t)(raw & 0x7FU), binary, &v)) return;
        if (v < 1U || v > 12U) return;
        tm.tm_hour = (v % 12) + (pm ? 12 : 0);
    } else {
        if (!rtc_decode_val(raw, binary, &v)) return;
        switch (idx) {
        case 0x00U: if (v > 59U) return; tm.tm_sec = v; break;
        case 0x02U: if (v > 59U) return; tm.tm_min = v; break;
        case 0x04U: if (v > 23U) return; tm.tm_hour = v; break;
        case 0x06U:
            if (v >= 1U && v <= 7U) { g_cmos[0x06U] = raw; if (fio) fio->cmos_regs[0x06U] = raw; }
            return; /* weekday derived from date; don't skew epoch */
        case 0x07U: if (v < 1U || v > 31U) return; tm.tm_mday = v; break;
        case 0x08U: if (v < 1U || v > 12U) return; tm.tm_mon = (int)v - 1; break;
        case 0x09U: {
            int century = (tm.tm_year + 1900) / 100;
            int yr = century * 100 + (int)(v % 100U);
            if (yr < 1970 || yr > 2199) return;
            tm.tm_year = yr - 1900;
            break;
        }
        case 0x32U: {
            if (v < 19U || v > 21U) return;
            int y2 = (tm.tm_year + 1900) % 100;
            int yr = (int)v * 100 + y2;
            if (yr < 1970 || yr > 2199) return;
            tm.tm_year = yr - 1900;
            break;
        }
        default: return;
        }
    }
    static const uint8_t mdays[12] = {31,28,31,30,31,30,31,31,30,31,30,31};
    int yr = tm.tm_year + 1900;
    int maxd = mdays[tm.tm_mon];
    if (tm.tm_mon == 1 && ((yr % 4 == 0 && yr % 100 != 0) || (yr % 400 == 0))) maxd = 29;
    if (tm.tm_mday > maxd) tm.tm_mday = maxd;
    time_t new_t = timegm(&tm);
    if (new_t >= 0) {
        g_rtc_offset_sec = (int64_t)new_t - host_now;
        rtc_sync_cmos_shadow(reg_b, fio);
    }
}

static uint32_t rtc_period_hz(void) {
    return rtc_period_hz_from_a(g_cmos[0x0A]);
}

static void rtc_update_regc_fio_locked(volatile BmFastIo *fio, uint64_t now) {
    uint64_t freq = fio->freq;
    if (freq == 0) return;
    uint64_t elapsed = now - fio->tsc_base;
    uint64_t secs = elapsed / freq;
    if (secs != fio->rtc_last_sec) {
        fio->rtc_last_sec = secs;
        fio->cmos_regs[0x0C] |= 0x10U; /* UF */
        if (fio->cmos_regs[0x0B] & 0x10U) {
            fio->rtc_irq_pending = 1U;
            fio->rtc_irq_flags |= 0x10U;
        }
    }
    uint32_t hz = fio->rtc_period_hz;
    if (hz > 0 && ((fio->cmos_regs[0x0A] & 0x70U) == 0x20U)) {
        uint64_t interval = freq / hz;
        if (interval == 0) interval = 1;
        if (now - fio->rtc_last_pf_tick >= interval) {
            fio->rtc_last_pf_tick = now - (now - fio->rtc_last_pf_tick) % interval;
            fio->cmos_regs[0x0C] |= 0x40U; /* PF */
            if (fio->cmos_regs[0x0B] & 0x40U) {
                fio->rtc_irq_pending = 1U;
                fio->rtc_irq_flags |= 0x40U;
            }
        }
    }
    if ((fio->cmos_regs[0x0C] & fio->cmos_regs[0x0B] & 0x70U) != 0)
        fio->cmos_regs[0x0C] |= 0x80U; /* IRQF */
    /* Mirror shadow copy for legacy diagnostics only */
    g_rtc_last_sec = fio->rtc_last_sec;
    g_rtc_last_pf_tick = fio->rtc_last_pf_tick;
    g_cmos[0x0A] = fio->cmos_regs[0x0A];
    g_cmos[0x0B] = fio->cmos_regs[0x0B];
    g_cmos[0x0C] = fio->cmos_regs[0x0C];
    g_rtc_irq_pending = (uint8_t)(fio->rtc_irq_pending != 0U);
    g_rtc_irq_flags = fio->rtc_irq_flags;
}

static void rtc_update_regc(void) {
    uint64_t now = bm_pc_cntvct();
    uint64_t elapsed = now - g_tsc_base;
    uint64_t secs = elapsed / g_freq;
    if (secs != g_rtc_last_sec) {
        g_rtc_last_sec = secs;
        g_cmos[0x0C] |= 0x10U; /* UF */
        if (g_cmos[0x0B] & 0x10U) {
            g_rtc_irq_pending = 1;
            g_rtc_irq_flags |= 0x10U;
        }
    }
    uint32_t hz = rtc_period_hz();
    if (hz > 0 && ((g_cmos[0x0A] & 0x70U) == 0x20U)) {
        uint64_t interval = g_freq / hz;
        if (interval == 0) interval = 1;
        if (now - g_rtc_last_pf_tick >= interval) {
            g_rtc_last_pf_tick = now - (now - g_rtc_last_pf_tick) % interval;
            g_cmos[0x0C] |= 0x40U; /* PF */
            if (g_cmos[0x0B] & 0x40U) {
                g_rtc_irq_pending = 1;
                g_rtc_irq_flags |= 0x40U;
            }
        }
    }
    if ((g_cmos[0x0C] & g_cmos[0x0B] & 0x70U) != 0)
        g_cmos[0x0C] |= 0x80U; /* IRQF */
}

void bm_pc_init(void) {
    /* Sample once per reset before the CPUID and MSR tables are built. */
    const char *caps = getenv("CHIMERA_ARCH_CAPS");
    g_arch_caps_enabled = !caps || strcmp(caps, "0") != 0;
    power = (PowerEvents){.supply.online = 1};
    g_pm1_sts = g_pm1_en = 0;
    g_pm1_cnt = 1;
    master_base = 8;
    master_init = 0;
    firmware_pic = false;
    reset_phase = false;
    slave_base = 0x70;
    slave_init = 0;
    g_pic_imr[0] = g_pic_imr[1] = 0xff;
    g_pci_addr = g_ioapic_sel = g_ioapic_id = 0;
    g_ps2_cmd_h = g_ps2_cmd_t = 0;
    g_kbd_h = g_kbd_t = 0;
    g_aux_h = g_aux_t = 0;
    g_kbd_data = 0;
    g_kbd_stat = 0x14;
    g_ps2_ctrl = 0x45;
    g_kbd_cmd_pending = g_kbd_dev_pending = g_aux_dev_pending = 0;
    g_kbd_scancode_set = 2;
    g_mouse_id = 0;
    g_mouse_rate = 100;
    g_mouse_stream = 0;
    g_mouse_magic[0] = g_mouse_magic[1] = g_mouse_magic[2] = 0;
    g_obf_irq_pending = 0;
    g_ps2_last_irq_tick = 0;
    memset(g_pit_reload, 0, sizeof g_pit_reload);
    memset(g_pit_latched, 0, sizeof g_pit_latched);
    memset(g_pit_rw_hi, 0, sizeof g_pit_rw_hi);
    memset(g_pit_mode, 0, sizeof g_pit_mode);
    memset(g_pit_start_tick, 0, sizeof g_pit_start_tick);
    g_freq = bm_pc_cntfrq();
    g_tsc_base = bm_pc_cntvct();
    g_rtc_last_pf_tick = g_tsc_base;
    g_rtc_last_inj_tick = g_tsc_base;
    g_pit_last_irq_tick = pit_ticks_now();
    g_rtc_last_sec = 0;
    g_rtc_irq_pending = 0;
    g_rtc_irq_flags = 0;
    g_irq_inj_cnt = 0;
    memset(g_cmos, 0, sizeof(g_cmos));
    g_cmos[0x0A] = 0x26; /* 32.768 kHz */
    g_cmos[0x0B] = 0x02; /* 24h BCD */
    g_cmos[0x0C] = 0x00;
    g_cmos[0x0D] = 0x80; /* VRT battery good */
    g_rtc_offset_sec = 0;
    rtc_sync_cmos_shadow(g_cmos[0x0B], NULL);
    for (int i = 0; i < 24; i++) g_ioapic_redir[i] = 0x10000ULL; /* masked */
    g_pat = 0x0007040600070406ULL;
    memset(g_mtrr_fix, 0, sizeof g_mtrr_fix);
    memset(g_mtrr_var, 0, sizeof g_mtrr_var);
    g_mtrr_def = 0x00000C06ULL;
}

void bm_pc_reset_phase(bool enabled) {
    reset_phase = enabled;
    if (enabled) firmware_pic = true;
}

void bm_pc_set_firmware_pic(bool enabled) {
    firmware_pic = enabled;
    if (!enabled) reset_phase = false;
}

static void fw_cmos_byte(unsigned reg, uint8_t value) {
    g_cmos[reg] = value;
    if (g_fast_io) g_fast_io->cmos_regs[reg] = value;
}

static void fw_cmos_word(unsigned reg, uint16_t value) {
    fw_cmos_byte(reg, (uint8_t)value);
    fw_cmos_byte(reg + 1, (uint8_t)(value >> 8));
}

// Match bm_piix4_fill_cmos while keeping the standalone PC model independent.
void bm_pc_fw_cmos(uint64_t low, uint64_t high, uint32_t ncpu) {
    uint64_t kb = low >> 10;
    uint64_t ext_kb = kb > 1024 ? kb - 1024 : 0;
    uint64_t above_16m = kb > 16384 ? (kb - 16384) >> 6 : 0;
    uint16_t ext = ext_kb > UINT16_MAX ? UINT16_MAX : (uint16_t)ext_kb;
    fw_cmos_word(0x15, kb < 640 ? (uint16_t)kb : 640);
    fw_cmos_word(0x17, ext);
    fw_cmos_word(0x30, ext);
    fw_cmos_word(0x34, above_16m > UINT16_MAX ? UINT16_MAX : (uint16_t)above_16m);
    fw_cmos_word(0x5b, (uint16_t)(high >> 16));
    fw_cmos_byte(0x5d, (uint8_t)(high >> 32));
    fw_cmos_byte(0x5f, ncpu > 256 ? 255 : (uint8_t)(ncpu ? ncpu - 1 : 0));
}

#include "../vendor_hh/CEngine/include/xstate.h"
/* OSXSAVE and the active save size are filled in per vCPU. */
static bool isa_extensions;
void bm_pc_set_avx2(bool requested) {
    isa_extensions = requested;
}
void bm_pc_cpuid(uint32_t leaf, uint32_t subleaf, uint32_t out[4]) {
    __atomic_fetch_add(&g_cpuid_cnt, 1ULL, __ATOMIC_RELAXED);
    out[0] = out[1] = out[2] = out[3] = 0;
    switch (leaf) {
    case 0x0:
        out[0] = 0x16;
        out[1] = 0x756E6547; /* Genu */
        out[3] = 0x49656E69; /* ineI */
        out[2] = 0x6C65746E; /* ntel */
        return;
    case 0x1:
        out[0] = 0x000906EA; /* Intel Coffee Lake-like */
        out[1] = ((uint32_t)g_ncpus << 16) | 0x0800U; /* N logical CPUs, CLFLUSH=8 (EBX[31:24]=APIC ID set per-core) */
        /* SSE3(0), PCLMUL(1), SSSE3(9), CX16(13), PCID(17), SSE4.1(19), SSE4.2(20), POPCNT(23), AES(25), HV(31).
         * Intentionally omit MONITOR/MWAIT (bit 3) so Linux guests use clean HLT instead of 100us MWAIT polling. */
        out[2] = 0x829A2203U;
        if (isa_extensions) out[2] |= 1u << 22; /* MOVBE */
        if (isa_extensions)
            out[2] |= (1u<<12)|(1u<<26)|(1u<<28)|(1u<<29);
        /* FPU,VME,DE,PSE,TSC,MSR,PAE,MCE,CX8,APIC,SEP,MTRR,PGE,MCA,CMOV,PAT,PSE36,CLFSH,MMX,FXSR,SSE,SSE2,HTT(28) */
        out[3] = 0x078BFBFFU | (1U << 24) | (1U << 25) | (1U << 26) | ((g_ncpus > 1) ? (1U << 28) : 0U);
        return;
    case 0x2:
        out[0] = 0x76036301U;
        out[1] = 0x00F0B6FFU;
        out[3] = 0x00C30000U;
        return;
    case 0x4: {
        uint32_t c_m1 = (uint32_t)(g_ncpus - 1);
        if (subleaf == 0) {
            /* L1 Data: 64 KiB per core (8-way, 64B line, 128 sets) */
            out[0] = 0x00000121U | (c_m1 << 26); out[1] = 0x01C0003FU; out[2] = 127; out[3] = 0;
        } else if (subleaf == 1) {
            /* L1 Instruction: 64 KiB per core (8-way, 64B line, 128 sets) */
            out[0] = 0x00000122U | (c_m1 << 26); out[1] = 0x01C0003FU; out[2] = 127; out[3] = 0;
        } else if (subleaf == 2) {
            /* L2 Unified: 1 MiB per core (8-way, 64B line, 2048 sets) */
            out[0] = 0x00000143U | (c_m1 << 26); out[1] = 0x01C0003FU; out[2] = 2047; out[3] = 0;
        } else if (subleaf == 3) {
            /* L3 Unified: 16 MiB shared across all cores (16-way, 64B line, 16384 sets) */
            out[0] = 0x00000163U | (c_m1 << 14) | (c_m1 << 26); out[1] = 0x03C0003FU; out[2] = 16383; out[3] = 2;
        }
        return;
    }
    case 0x5:
        /* MONITOR/MWAIT not advertised (CPUID.01H:ECX[3]=0) */
        return;
    case 0x6:
        out[0] = 0x00000004U; /* ARAT (always-running APIC timer) */
        return;
    case 0x7:
        if (subleaf == 0) {
            out[0] = g_arch_caps_enabled ? 2U : (isa_extensions ? 1U : 0U); /* max subleaf (1: AVX-VNNI, 2: BHI_NO) */
            out[1] = (1U << 0) | (1U << 9);    /* FSGSBASE, ERMS */
            if (isa_extensions)
                out[1] |= (1u << 3) | (1u << 5) | (1u << 8) | (1u << 19) | (1u << 29); /* BMI1, AVX2, BMI2, ADX, SHA */
            out[2] = isa_extensions ? ((1u << 9) | (1u << 10)) : 0U; /* VAES, VPCLMULQDQ */
            /* Do not advertise IBRS/IBPB, STIBP or SSBD control writes. */
            if (g_arch_caps_enabled) out[3] = 1u << 29; /* ARCH_CAPABILITIES */
        } else if (subleaf == 1 && isa_extensions) {
            out[0] = 1U << 4; /* AVX-VNNI */
        } else if (subleaf == 2 && g_arch_caps_enabled) {
            out[3] = 1U << 4; /* BHI_NO: synthetic ARM64 DBT CPU has no x86 BHI */
        }
        return;
    case 0xA:
        out[0] = 0; /* no PMU */
        return;
    case 0xB: {
        uint32_t shift = 0;
        while ((1U << shift) < (uint32_t)g_ncpus) shift++;
        out[0] = (subleaf == 1) ? shift : 0U;
        out[1] = (subleaf == 0) ? 1U : (subleaf == 1 ? (uint32_t)g_ncpus : 0U);
        out[2] = (subleaf == 0) ? 0x100U : (subleaf == 1 ? 0x201U : 0U);
        out[3] = 0; /* x2APIC ID filled per-core in bm_engine.c */
        return;
    }
    case 0xD:
        if (isa_extensions) xstate_cpuid(subleaf, 1, out);
        return;
    case 0x15:
        out[0] = 3;
        out[1] = 125;
        out[2] = (uint32_t)g_freq; /* exact 1 GHz matching monitor.elf tsc_now() */
        return;
    case 0x16:
        out[0] = 1000; out[1] = 1000; out[2] = 100;
        return;
    case 0x40000000:
        out[0] = 0x40000005U;
        out[1] = 0x7263694DU; /* "Micr" */
        out[2] = 0x666F736FU; /* "osof" */
        out[3] = 0x76482074U; /* "t Hv" */
        return;
    case 0x40000001:
        out[0] = 0x31237648U; /* "Hv#1" */
        return;
    case 0x40000002:
        out[0] = 19045U;
        out[1] = 0x000A0000U;
        return;
    case 0x40000003:
        out[3] = 1U << 19;
        /* VP_RUNTIME|TIME_REF_COUNT|SYNIC|SYNTIMERS|APIC_ACCESS|HYPERCALL|VP_INDEX|REFERENCE_TSC|ACCESS_FREQ_MSRS */
        out[0] = 0xa7f;
        return;
    case 0x40000004:
        /* Local/remote flush, APIC MSRs, relaxed timing, cluster IPI, VP sets */
        out[0] = 0xc2e;
        out[1] = 0x00000FFFU;
        return;
    case 0x40000005:
        out[0] = (uint32_t)g_ncpus; /* max virtual processors */
        out[1] = 64U;               /* max logical processors */
        return;
    case 0x80000000:
        out[0] = 0x80000008;
        return;
    case 0x80000001:
        out[2] = (1U << 0) | (isa_extensions ? 1U << 5 : 0) | (1U << 8); /* LAHF, ABM, PREFETCHW */
        out[3] = (1U << 11) | (1U << 20) | (1U << 27) | (1U << 29); /* SYSCALL, XD, RDTSCP, LM */
        return;
    case 0x80000002:
    case 0x80000003:
    case 0x80000004: {
        static const char brand[48] = "ChimeraVM Bare-Metal ARM64 EL1 (x86_64)        ";
        memcpy(out, brand + (leaf - 0x80000002) * 16, 16);
        return;
    }
    case 0x80000007:
        out[3] = (1U << 8); /* Invariant TSC */
        return;
    case 0x80000008:
        out[0] = 0x00003024; /* 36-bit PA, 48-bit VA */
        return;
    default:
        return;
    }
}

static bool read_msr(uint32_t msr, uint64_t *val, bool probe) {
    if (!probe) g_rdmsr_cnt++;
    if (msr >= 0x40000000U && msr <= 0x4000FFFFU) return false; /* no Hyper-V MSRs */
    switch (msr) {
    case 0x10:  *val = (bm_pc_cntvct() * 125ULL) / 3ULL - g_tsc_base; return true;
    case 0x17:  *val = 0; return true; /* IA32_PLATFORM_ID */
    case 0x1B:  *val = g_apic_base; return true;
    case 0x3A:  *val = g_feature_ctrl; return true;
    case 0x3B:  *val = 0; return true; /* IA32_TSC_ADJUST */
    case 0x48:  *val = g_spec_ctrl; return true;
    case 0x8B:  *val = 0x000000EA00000000ULL; return true; /* ucode rev */
    case 0xCE:  *val = 0x0000080018000000ULL; return true; /* MSR_PLATFORM_INFO */
    case 0xFE:  *val = 0x0000000000000508ULL; return true; /* MTRRCAP: 8 var, fix, wc */
    case 0x10A: *val = g_arch_caps_enabled ? arch_caps : 0; return true;
    case 0x174: *val = g_sysenter_cs; return true;
    case 0x175: *val = g_sysenter_esp; return true;
    case 0x176: *val = g_sysenter_eip; return true;
    case 0x179: *val = 0x0000000000000104ULL; return true; /* MCG_CAP */
    case 0x17A: *val = 0; return true; /* MCG_STATUS */
    case 0x17B: *val = g_mcg_ctl; return true; /* MCG_CTL */
    case 0x198: *val = 0x0000000000001800ULL; return true; /* PERF_STATUS */
    case 0x199: *val = 0x0000000000001800ULL; return true; /* PERF_CTL */
    case 0x19C: *val = 0; return true;
    case 0x1A0: *val = g_misc_enable; return true;
    case 0x1D9: *val = g_debugctl; return true;
    case 0x277: *val = g_pat; return true;
    case 0x2FF: *val = g_mtrr_def; return true;
    case 0x606: *val = 0x00000000000A0E03ULL; return true; /* MSR_RAPL_POWER_UNIT */
    case 0x611: *val = 0; return true; /* MSR_PKG_ENERGY_STATUS (RAPL) */
    case 0x619: *val = 0; return true; /* MSR_DRAM_ENERGY_STATUS (legacy) */
    case 0x639: *val = 0; return true; /* MSR_PP0_ENERGY_STATUS */
    case 0x641: *val = 0; return true; /* MSR_PP1_ENERGY_STATUS */
    case 0x6E0: *val = g_tsc_deadline; return true;
    default:
        if (msr >= 0x200 && msr < 0x210) { *val = g_mtrr_var[msr - 0x200]; return true; }
        if (msr == 0x250) { *val = g_mtrr_fix[0]; return true; }
        if (msr == 0x258) { *val = g_mtrr_fix[1]; return true; }
        if (msr == 0x259) { *val = g_mtrr_fix[2]; return true; }
        if (msr >= 0x268 && msr <= 0x26F) { *val = g_mtrr_fix[3 + (msr - 0x268)]; return true; }
        if (msr >= 0x400 && msr < 0x410) { *val = 0; return true; } /* MCA banks */
        if (msr >= 0x180 && msr < 0x1A0) { *val = 0; return true; }
        if (!probe) g_last_unhandled_msr = msr;
        *val = 0;
        return false;
    }
}

bool bm_pc_rdmsr(uint32_t m, uint64_t *v) { return read_msr(m, v, false); }
static bool bm_pc_mirror(uint32_t m, uint64_t *v) {
    if (m == 16) { *v = g_tsc_base; return true; }
    return read_msr(m, v, true);
}

static uint64_t *msr_table;
static uint32_t msr_count;
void bm_pc_bind_msr_table(uint64_t *values, uint8_t *valid, uint32_t count) {
    msr_table=values;
    msr_count=count;
    for (uint32_t i=0; i<count; ++i)
        valid[i]=bm_pc_mirror(i,&values[i]);
}

static bool write_msr(uint32_t msr, uint64_t val) {
    g_wrmsr_cnt++;
    if (msr >= 0x40000000U && msr <= 0x4000FFFFU) return false;
    switch (msr) {
    case 0x10:  g_tsc_base = (bm_pc_cntvct() * 125ULL) / 3ULL - val; return true;
    case 0x1B:  g_apic_base = (val & ~0xFFFULL) | 0x900ULL; return true;
    case 0x3A:  return true;
    case 0x3B:  return true; /* IA32_TSC_ADJUST */
    case 0x48:  g_spec_ctrl = val; return true;
    case 0x49:  return true; /* PRED_CMD */
    case 0x8B:  return true;
    case 0x10A: return true; /* ARCH_CAPABILITIES is read-only; ignore writes */
    case 0x174: g_sysenter_cs = val; return true;
    case 0x175: g_sysenter_esp = val; return true;
    case 0x176: g_sysenter_eip = val; return true;
    case 0x17A: return true;
    case 0x17B: g_mcg_ctl = val; return true; /* MCG_CTL */
    case 0x199: return true;
    case 0x1A0: g_misc_enable = val; return true;
    case 0x1D9: g_debugctl = val; return true;
    case 0x277: g_pat = val; return true;
    case 0x2FF: g_mtrr_def = val; return true;
    case 0x6E0: g_tsc_deadline = val; return true;
    default:
        if (msr >= 0x200 && msr < 0x210) { g_mtrr_var[msr - 0x200] = val; return true; }
        if (msr == 0x250) { g_mtrr_fix[0] = val; return true; }
        if (msr == 0x258) { g_mtrr_fix[1] = val; return true; }
        if (msr == 0x259) { g_mtrr_fix[2] = val; return true; }
        if (msr >= 0x268 && msr <= 0x26F) { g_mtrr_fix[3 + (msr - 0x268)] = val; return true; }
        if (msr >= 0x400 && msr < 0x410) return true;
        g_last_unhandled_msr = msr;
        return false;
    }
}

/* Also covers BIOS and S3 trampoline writes made outside handle_hostcall. */
bool bm_pc_wrmsr(uint32_t m, uint64_t value) {
    uint64_t shadow;
    bool ok=write_msr(m,value);
    if (ok && m<msr_count && bm_pc_mirror(m,&shadow))
        __atomic_store_n(&msr_table[m],shadow,__ATOMIC_RELEASE);
    return ok;
}

static uint32_t pci_cfg_read(uint32_t addr, int offset, int size) {
    if ((addr & 0x80000000U) == 0) return 0xFFFFFFFFU;
    uint32_t bus  = (addr >> 16) & 0xFF;
    uint32_t dev  = (addr >> 11) & 0x1F;
    uint32_t func = (addr >> 8) & 0x07;
    uint32_t reg  = (addr & 0xFC) + (uint32_t)(offset & 3);
    uint32_t val = 0xFFFFFFFFU;
    if (bus == 0 && dev == 0 && func == 0) {
        /* Intel 440FX host bridge */
        if ((reg & ~3U) == 0x00) val = 0x12378086U;
        else if ((reg & ~3U) == 0x04) val = 0x00000006U;
        else if ((reg & ~3U) == 0x08) val = 0x06000002U;
        else if ((reg & ~3U) == 0x0C) val = 0x00000000U;
        else val = 0;
    } else if (bus == 0 && dev == 1 && func == 0) {
        /* Intel PIIX3 ISA bridge */
        if ((reg & ~3U) == 0x00) val = 0x70008086U;
        else if ((reg & ~3U) == 0x04) val = 0x00000007U;
        else if ((reg & ~3U) == 0x08) val = 0x06010000U;
        else if ((reg & ~3U) == 0x0C) val = 0x00800000U;
        else val = 0;
    } else if (bm_pci_pt_pci_hit((uint8_t)bus, (uint8_t)dev, (uint8_t)func)) {
        return bm_pci_pt_pci_read((uint8_t)bus, (uint8_t)dev, (uint8_t)func, reg, size);
    }
    if (val == 0xFFFFFFFFU) return (size == 1) ? 0xFFU : (size == 2 ? 0xFFFFU : 0xFFFFFFFFU);
    val >>= ((reg & 3) * 8);
    if (size == 1) return val & 0xFFU;
    if (size == 2) return val & 0xFFFFU;
    return val;
}

/* Chipset and generic passthrough only. HC_PORT owns all device-specific locking. */
uint32_t bm_pc_pci_cfg_io_at(uint32_t cf8, uint16_t port, int size, bool is_write, uint32_t val) {
    if ((cf8 & 0x80ffff00U) == 0x80000900) {
        if (!bm_ide_enabled()) return UINT32_MAX;
        return bm_ide_config((cf8 & 252) + port - 0xcfc, size, is_write, val);
    }
    if (!is_write)
        return pci_cfg_read(cf8, port - 0xCFC, size);
    uint8_t bus = cf8 >> 16, dev = (cf8 >> 11) & 31, func = (cf8 >> 8) & 7;
    if ((cf8 & 0x80000000U) && bm_pci_pt_pci_hit(bus, dev, func))
        bm_pci_pt_pci_write(bus, dev, func, (cf8 & 0xFCU) + (port - 0xCFC), size, val);
    return 0;
}

uint32_t bm_pc_port_read(uint16_t port, int size) {
    uint32_t value = 0;
    if (bm_ide_enabled() && bm_ide_io(port,size,false,&value)) return value;
    if (bm_bios_vga_enabled() && bm_bios_vga_io(port,size,false,&value)) return value;
    g_port_reads++;
    g_last_port = port;
    if (port == 0x21) return g_pic_imr[0];
    if (port == 0xA1) return g_pic_imr[1];
    if (port == 0x20 || port == 0xA0) return 0;
    if (port == 0x4D0) return g_elcr[0];
    if (port == 0x4D1) return g_elcr[1];
    if (port >= 0x40 && port <= 0x42) {
        int ch = port - 0x40;
        uint16_t cur = g_pit_latched[ch] ? g_pit_latch[ch] : (uint16_t)(g_pit_reload[ch] ? (g_pit_reload[ch] - ((pit_ticks_now() - g_pit_start_tick[ch]) % g_pit_reload[ch])) : 0);
        uint8_t b = g_pit_rw_hi[ch] ? (uint8_t)(cur >> 8) : (uint8_t)(cur & 0xFF);
        g_pit_rw_hi[ch] ^= 1;
        if (!g_pit_rw_hi[ch]) g_pit_latched[ch] = 0;
        return b;
    }
    if (port == 0x61) {
        uint64_t rel = g_pit_reload[2] ? g_pit_reload[2] : 65536;
        uint64_t el = pit_ticks_now() - g_pit_start_tick[2];
        uint8_t out2 = (el >= rel) ? 0x20 : 0;
        return (g_port61 & 0x0FU) | out2 | ((el & 16) ? 0x10 : 0);
    }
    if (port == 0x60) {
        g_ps2_r++;
        uint8_t v = g_kbd_data;
        ps2_tr(0, 0x60, v);
        g_kbd_stat &= (uint8_t)~0x21U;
        g_obf_irq_pending = 0;
        ps2_pump(true);
        return v;
    }
    if (port == 0x64) {
        g_ps2_r++;
        if (!(g_kbd_stat & 1)) ps2_pump(true);
        return g_kbd_stat;
    }
    if (port == 0x71) {
        if (fast_io_ext_active()) {
            volatile BmFastIo *fio = g_fast_io;
            uint8_t idx = __atomic_load_n(&fio->cmos_idx, __ATOMIC_ACQUIRE) & 0x7FU;
            g_cmos_idx = idx;
            uint64_t freq = fio->freq ? fio->freq : g_freq;
            uint64_t elapsed = bm_pc_cntvct() - fio->tsc_base;
            uint64_t secs = elapsed / freq;
            uint64_t sub  = elapsed - secs * freq;
            if (idx == 0x0A) {
                uint8_t uip = (sub < (freq / 250ULL)) ? 0x80U : 0x00U;
                return (uint8_t)((__atomic_load_n(&fio->cmos_regs[0x0A], __ATOMIC_RELAXED) & 0x7FU) | uip);
            }
            if (idx == 0x0C) {
                if (!fast_io_trylock(fio, 1024))
                    return __atomic_load_n(&fio->cmos_regs[0x0C], __ATOMIC_RELAXED);
                rtc_update_regc_fio_locked(fio, bm_pc_cntvct());
                uint8_t v = fio->cmos_regs[0x0C];
                fio->rtc_last_c = v;
                fio->cmos_regs[0x0C] = 0; /* clear-on-read per MC146818 */
                fio->rtc_irq_pending = 0U;
                fio->rtc_irq_flags = 0;
                g_last_cmos_c = v;
                g_cmos[0x0C] = 0;
                g_rtc_irq_pending = 0;
                g_rtc_irq_flags = 0;
                fast_io_unlock(fio);
                return v;
            }
            if (rtc_is_cal_reg(idx)) {
                uint8_t reg_b = __atomic_load_n(&fio->cmos_regs[0x0B], __ATOMIC_RELAXED);
                uint8_t v = rtc_read_cal_reg(idx, reg_b);
                g_cmos[idx] = v;
                return v;
            }
            return __atomic_load_n(&fio->cmos_regs[idx], __ATOMIC_RELAXED);
        }
        if (g_fast_io) g_cmos_idx = __atomic_load_n(&g_fast_io->cmos_idx, __ATOMIC_ACQUIRE);
        uint8_t idx = g_cmos_idx & 0x7F;
        uint64_t elapsed = bm_pc_cntvct() - g_tsc_base;
        uint64_t sub  = elapsed % g_freq;
        if (idx == 0x0A) {
            /* Real 1 Hz RTC UIP pulse: high for ~4 ms at the start of each second */
            uint8_t uip = (sub < (g_freq / 250ULL)) ? 0x80U : 0x00U;
            return (uint8_t)((g_cmos[0x0A] & 0x7F) | uip);
        }
        if (idx == 0x0C) {
            rtc_update_regc();
            uint8_t v = g_cmos[0x0C];
            g_last_cmos_c = v;
            g_cmos[0x0C] = 0; /* clear-on-read per MC146818 */
            return v;
        }
        if (rtc_is_cal_reg(idx)) {
            uint8_t v = rtc_read_cal_reg(idx, g_cmos[0x0B]);
            g_cmos[idx] = v;
            return v;
        }
        return g_cmos[idx];
    }
    if (port == 0x92) return 0x02; /* A20 enabled */
    if (port >= 0x3F8 && port <= 0x3FF) {
        uint16_t r = port - 0x3F8;
        if (r == 0) return (g_com1_lcr & 0x80) ? g_com1_dll : 0;
        if (r == 1) return (g_com1_lcr & 0x80) ? g_com1_dlm : g_com1_ier;
        if (r == 2) return 0x01; /* no pending IRQ */
        if (r == 3) return g_com1_lcr;
        if (r == 4) return g_com1_mcr;
        if (r == 5) return 0x60; /* THR & TEMT empty */
        if (r == 6) {
            /* 8250 probe loops RTS/DTR/OUT1/OUT2 back to CTS/DSR/RI/DCD. */
            if (g_com1_mcr & 0x10)
                return ((g_com1_mcr & 2) << 3) | ((g_com1_mcr & 1) << 5) | ((g_com1_mcr & 12) << 4);
            return 0xB0;
        }
        return g_com1_scr;
    }
    if (port >= 0x620 && port < 0x650) return power_read(&power, port, size);
    if (port >= 0x600 && port <= 0x62F) {
        if (port == 0x600 && size == 4) return g_pm1_sts | ((uint32_t)g_pm1_en << 16);
        if (port <= 0x605) {
            uint16_t reg = port < 0x602 ? g_pm1_sts : port < 0x604 ? g_pm1_en : g_pm1_cnt;
            return size == 1 ? (reg >> (8 * (port & 1))) & 255 : reg;
        }
        if (port == 0x608) return pmtmr_now();
        return 0;
    }
    if (port == 0x80 || port == 0xED) return 0;
    return (size == 1) ? 0xFFU : (size == 2 ? 0xFFFFU : 0xFFFFFFFFU);
}

void bm_pc_port_write(uint16_t port, int size, uint32_t val) {
    if (size == 1) val &= 0xFFU;
    else if (size == 2) val &= 0xFFFFU;
    if (bm_ide_enabled() && bm_ide_io(port,size,true,&val)) return;
    if (firmware_pic && port == 0x20 && (val & 16)) { master_init = 3; return; }
    if (firmware_pic && port == 0x21 && master_init) {
        if (master_init == 3) master_base = val & 0xf8;
        --master_init;
        return;
    }
    bool bios_vga = bm_bios_vga_enabled();
    if (bios_vga && bm_bios_vga_io(port,size,true,&val)) return;
    if (firmware_pic || bios_vga) {
        if (port == 0xa0 && (val & 16)) slave_init = 3;
        if (port == 0xa1 && slave_init) {
            if (slave_init == 3) slave_base = val & 0xf8;
            slave_init--;
            return;
        }
    }
    g_port_writes++;
    g_last_port = port;
    if (port == 0x21) { g_pic_imr[0] = (uint8_t)val; return; }
    if (port == 0xA1) { g_pic_imr[1] = (uint8_t)val; return; }
    if (port == 0x4D0) { g_elcr[0] = (uint8_t)val; return; }
    if (port == 0x4D1) { g_elcr[1] = (uint8_t)val; return; }
    if (port == 0x43) {
        int ch = (int)((val >> 6) & 3);
        if (ch == 3) return;
        uint8_t rw = (uint8_t)((val >> 4) & 3);
        if (rw == 0) {
            uint16_t cur = g_pit_reload[ch] ? (uint16_t)(g_pit_reload[ch] - ((pit_ticks_now() - g_pit_start_tick[ch]) % g_pit_reload[ch])) : 0;
            g_pit_latch[ch] = cur;
            g_pit_latched[ch] = 1;
            g_pit_rw_hi[ch] = 0;
        } else {
            g_pit_mode[ch] = (uint8_t)((val >> 1) & 7);
            g_pit_rw_hi[ch] = (rw == 2) ? 1 : 0;
        }
        return;
    }
    if (port >= 0x40 && port <= 0x42) {
        int ch = port - 0x40;
        if (!g_pit_rw_hi[ch]) g_pit_reload[ch] = (g_pit_reload[ch] & 0xFF00U) | (val & 0xFFU);
        else g_pit_reload[ch] = (g_pit_reload[ch] & 0x00FFU) | ((val & 0xFFU) << 8);
        if (g_pit_rw_hi[ch] && !g_pit_reload[ch]) g_pit_reload[ch] = 65536;
        g_pit_rw_hi[ch] ^= 1;
        g_pit_start_tick[ch] = pit_ticks_now();
        return;
    }
    if (port == 0x61) {
        if ((val & 1) && !(g_port61 & 1)) g_pit_start_tick[2] = pit_ticks_now();
        g_port61 = (uint8_t)val;
        return;
    }
    if (port == 0x64) {
        g_ps2_w++; g_ps2_last64 = (uint8_t)val;
        ps2_tr(1, 0x64, (uint8_t)val);
        g_kbd_cmd_pending = 0;
        if (val == 0xAA) { ps2_push_cmd(0x55, 0); ps2_pump(false); }
        else if (val == 0xAB) { ps2_push_cmd(0x00, 0); ps2_pump(false); }
        else if (val == 0xA9) { ps2_push_cmd(0x00, 0); ps2_pump(false); }
        else if (val == 0x20) { ps2_push_cmd(g_ps2_ctrl, 0); ps2_pump(false); }
        else if (val == 0xA7) { g_ps2_ctrl |= 0x20U; }
        else if (val == 0xA8) { g_ps2_ctrl &= (uint8_t)~0x20U; }
        else if (val == 0xAD) { g_ps2_ctrl |= 0x10U; }
        else if (val == 0xAE) { g_ps2_ctrl &= (uint8_t)~0x10U; }
        else if (val == 0xFE) {
            for (int p = 1; p < 8; p++) bm_host_ahci_flush(p);
            bm_host_system_reset(false);
            return;
        }
        else if (val == 0x60 || val == 0xD1 || val == 0xD2 || val == 0xD3 || val == 0xD4) {
            g_kbd_cmd_pending = (uint8_t)val;
        }
        return;
    }
    if (port == 0x60) {
        g_ps2_w++; g_ps2_last60 = (uint8_t)val;
        ps2_tr(1, 0x60, (uint8_t)val);
        uint8_t cmd = g_kbd_cmd_pending;
        g_kbd_cmd_pending = 0;
        if (cmd == 0x60) { g_ps2_ctrl = (uint8_t)val; return; }
        if (cmd == 0xD1) { return; } /* output port (A20 stays 1) */
        if (cmd == 0xD2) { ps2_push_cmd((uint8_t)val, 0); ps2_pump(true); return; }
        if (cmd == 0xD3) { ps2_push_cmd((uint8_t)val, 1); ps2_pump(true); return; }
        if (cmd == 0xD4) {
            uint8_t b = (uint8_t)val;
            if (g_aux_dev_pending) {
                uint8_t p = g_aux_dev_pending;
                g_aux_dev_pending = 0;
                if (p == 0xF3) {
                    g_mouse_rate = b;
                    g_mouse_magic[0] = g_mouse_magic[1];
                    g_mouse_magic[1] = g_mouse_magic[2];
                    g_mouse_magic[2] = b;
                    if (g_mouse_magic[0] == 200 && g_mouse_magic[1] == 100 && g_mouse_magic[2] == 80)
                        g_mouse_id = 3; /* IntelliMouse scroll wheel */
                }
                ps2_push_cmd(0xFA, 1);
                ps2_pump(true);
                return;
            }
            if (b == 0xFF) { g_mouse_id = 0; g_mouse_rate = 100; g_mouse_stream = 0; ps2_push_cmd(0xFA, 1); ps2_push_cmd(0xAA, 1); ps2_push_cmd(0x00, 1); }
            else if (b == 0xF2) { ps2_push_cmd(0xFA, 1); ps2_push_cmd(g_mouse_id, 1); }
            else if (b == 0xE9) { ps2_push_cmd(0xFA, 1); ps2_push_cmd(0x20, 1); ps2_push_cmd(0x02, 1); ps2_push_cmd(g_mouse_rate, 1); }
            else if (b == 0xF4) { g_mouse_stream = 1; ps2_push_cmd(0xFA, 1); }
            else if (b == 0xF5) { g_mouse_stream = 0; ps2_push_cmd(0xFA, 1); }
            else if (b == 0xF6) { g_mouse_id = 0; g_mouse_rate = 100; g_mouse_stream = 0; ps2_push_cmd(0xFA, 1); }
            else if (b == 0xE8 || b == 0xF3) { g_aux_dev_pending = b; ps2_push_cmd(0xFA, 1); }
            else { ps2_push_cmd(0xFA, 1); }
            ps2_pump(true);
            return;
        }
        /* Keyboard device command */
        uint8_t b = (uint8_t)val;
        if (g_kbd_dev_pending) {
            uint8_t p = g_kbd_dev_pending;
            g_kbd_dev_pending = 0;
            if (p == 0xF0) {
                if (b == 0) { ps2_push_cmd(0xFA, 0); ps2_push_cmd(g_kbd_scancode_set, 0); }
                else { g_kbd_scancode_set = b; ps2_push_cmd(0xFA, 0); }
            } else {
                ps2_push_cmd(0xFA, 0);
            }
            ps2_pump(false);
            return;
        }
        if (b == 0xFF) { ps2_push_cmd(0xFA, 0); ps2_push_cmd(0xAA, 0); }
        else if (b == 0xF2) { ps2_push_cmd(0xFA, 0); ps2_push_cmd(0xAB, 0); ps2_push_cmd(0x83, 0); }
        else if (b == 0xEE) { ps2_push_cmd(0xEE, 0); }
        else if (b == 0xED || b == 0xF0 || b == 0xF3) { g_kbd_dev_pending = b; ps2_push_cmd(0xFA, 0); }
        else { ps2_push_cmd(0xFA, 0); }
        ps2_pump(false);
        return;
    }
    if (port == 0x70) {
        uint8_t idx = (uint8_t)(val & 0x7FU);
        g_cmos_idx = idx;
        if (g_fast_io) __atomic_store_n(&g_fast_io->cmos_idx, idx, __ATOMIC_RELEASE);
        return;
    }
    if (port == 0x71) {
        if (fast_io_ext_active()) {
            volatile BmFastIo *fio = g_fast_io;
            uint8_t idx = __atomic_load_n(&fio->cmos_idx, __ATOMIC_ACQUIRE) & 0x7FU;
            g_cmos_idx = idx;
            if (idx == 0x0C || idx == 0x0D) return; /* read-only */
            if (!fast_io_trylock(fio, 1024)) return;
            uint64_t now = bm_pc_cntvct();
            if (idx == 0x0A) {
                uint8_t v = (uint8_t)(val & 0x7FU);
                fio->cmos_regs[0x0A] = v;
                fio->rtc_period_hz = rtc_period_hz_from_a(v);
                fio->rtc_last_pf_tick = now;
                g_cmos[0x0A] = v;
                g_rtc_last_pf_tick = now;
            } else if (idx == 0x0B) {
                uint8_t v = (uint8_t)val;
                fio->cmos_regs[0x0B] = v;
                fio->rtc_last_pf_tick = now;
                uint8_t m = (uint8_t)(fio->cmos_regs[0x0C] & v & 0x70U);
                fio->cmos_regs[0x0C] = (uint8_t)((fio->cmos_regs[0x0C] & 0x7FU) | (m ? 0x80U : 0U));
                fio->rtc_irq_flags = m;
                fio->rtc_irq_pending = m ? 1U : 0U;
                g_cmos[0x0B] = v;
                g_cmos[0x0C] = fio->cmos_regs[0x0C];
                g_rtc_last_pf_tick = now;
                g_rtc_irq_flags = m;
                g_rtc_irq_pending = m ? 1U : 0U;
                rtc_sync_cmos_shadow(v, fio);
            } else if (rtc_is_cal_reg(idx)) {
                rtc_write_cal_reg(idx, (uint8_t)val, fio->cmos_regs[0x0B], fio);
            } else {
                fio->cmos_regs[idx] = (uint8_t)val;
                g_cmos[idx] = (uint8_t)val;
            }
            fast_io_unlock(fio);
            return;
        }
        if (g_fast_io) g_cmos_idx = __atomic_load_n(&g_fast_io->cmos_idx, __ATOMIC_ACQUIRE);
        uint8_t idx = g_cmos_idx & 0x7F;
        if (idx == 0x0C || idx == 0x0D) return; /* read-only */
        if (rtc_is_cal_reg(idx)) {
            rtc_write_cal_reg(idx, (uint8_t)val, g_cmos[0x0B], g_fast_io);
            return;
        }
        g_cmos[idx] = (uint8_t)val;
        if (g_fast_io) g_fast_io->cmos_regs[idx] = (uint8_t)val;
        if (idx == 0x0A || idx == 0x0B) g_rtc_last_pf_tick = bm_pc_cntvct();
        if (idx == 0x0B) rtc_sync_cmos_shadow((uint8_t)val, g_fast_io);
        return;
    }
    if (port >= 0x3F8 && port <= 0x3FF) {
        uint16_t r = port - 0x3F8;
        if (r == 0) {
            if (g_com1_lcr & 0x80) g_com1_dll = (uint8_t)val;
            else fb_console_putc((char)(val & 0xFF));
        } else if (r == 1) {
            if (g_com1_lcr & 0x80) g_com1_dlm = (uint8_t)val;
            else g_com1_ier = (uint8_t)val;
        } else if (r == 3) g_com1_lcr = (uint8_t)val;
        else if (r == 4) g_com1_mcr = (uint8_t)val;
        else if (r == 7) g_com1_scr = (uint8_t)val;
        return;
    }
    if (port >= 0x620 && port < 0x650) {
        power_write(&power, port, size, val);
        return;
    }
    if (port >= 0x600 && port <= 0x605 && size == 1) {
        unsigned shift = 8 * (port & 1);
        port &= ~1U;
        val = (val & 255U) << shift;
        if (port != 0x600)
            val |= (port == 0x602 ? g_pm1_en : g_pm1_cnt) & ~(255U << shift);
    }
    if (port == 0x600) {
        g_pm1_sts &= (uint16_t)~val;
        if (size == 4) g_pm1_en = val >> 16;
        return;
    }
    if (port == 0x602) { g_pm1_en = (uint16_t)val; return; }
    if (port == 0x604) {
        g_pm1_cnt = (uint16_t)(val & ~0x2000U);
        if (val & 0x2000U) {
            uint32_t slp_typ = (val >> 10) & 7U;
            if (slp_typ == 1) {
                bm_engine_request_s3();
                return;
            }
            if (slp_typ != 5 && slp_typ != 0) return;
            fb_console_puts("[POWEROFF] PM1a_CNT SLP_EN -> PSCI OFF val=");
            fb_console_put_hex(val); fb_console_putc('\n');
            for (int hp = 1; hp < 8; hp++) bm_host_ahci_flush(hp);
            bm_host_system_reset(true);
        }
        return;
    }
    if (port == 0xCF9) {
        if ((val & 0x06U) == 0x06U) { /* RST_CPU | SYS_RST */
            fb_console_puts("[RESET] 0xCF9 -> PSCI RESET val=");
            fb_console_put_hex(val); fb_console_putc('\n');
            for (int hp = 1; hp < 8; hp++) bm_host_ahci_flush(hp);
            bm_host_system_reset(false);
        }
        return;
    }
}

uint64_t bm_pc_mmio_read(uint64_t gpa, int size) {
    g_mmio_reads++;
    g_last_mmio = gpa;
    if (bm_pci_pt_mmio_hit(gpa)) return bm_pci_pt_mmio_read(gpa, size);
    if (gpa >= 0xFEC00000ULL && gpa < 0xFEC01000ULL) {
        uint64_t off = gpa - 0xFEC00000ULL;
        if (off == 0x00) return g_ioapic_sel;
        if (off == 0x10) {
            if (g_ioapic_sel == 0) return g_ioapic_id;
            if (g_ioapic_sel == 1) return 0x00170020U; /* 24 entries, rev 0x20 */
            if (g_ioapic_sel == 2) return g_ioapic_id;
            if (g_ioapic_sel >= 0x10 && g_ioapic_sel < 0x40) {
                int idx = (int)((g_ioapic_sel - 0x10) >> 1);
                return (g_ioapic_sel & 1) ? (uint32_t)(g_ioapic_redir[idx] >> 32) : (uint32_t)g_ioapic_redir[idx];
            }
            return 0;
        }
        return 0;
    }
    (void)size;
    return 0xFFFFFFFFULL;
}

void bm_pc_mmio_write(uint64_t gpa, int size, uint64_t val) {
    (void)size;
    g_mmio_writes++;
    g_last_mmio = gpa;
    if (bm_pci_pt_mmio_hit(gpa)) { bm_pci_pt_mmio_write(gpa, size, val); return; }
    if (gpa >= 0xFEC00000ULL && gpa < 0xFEC01000ULL) {
        uint64_t off = gpa - 0xFEC00000ULL;
        if (off == 0x00) g_ioapic_sel = (uint32_t)val;
        else if (off == 0x10) {
            if (g_ioapic_sel == 0) g_ioapic_id = (uint32_t)val & 0x0F000000U;
            else if (g_ioapic_sel >= 0x10 && g_ioapic_sel < 0x40) {
                int idx = (int)((g_ioapic_sel - 0x10) >> 1);
                if (g_ioapic_sel & 1) g_ioapic_redir[idx] = (g_ioapic_redir[idx] & 0xFFFFFFFFULL) | (val << 32);
                else {
                    g_ioapic_redir[idx] = (g_ioapic_redir[idx] & ~0xFFFFFFFFULL) | (val & 0xFFFFFFFFULL);
                    /* Once the OS unmasks any valid IOAPIC redirection entry, leave legacy firmware PIC mode. */
                    if (firmware_pic && !(val & 0x10000ULL) && (val & 0xFFULL) >= 0x10ULL)
                        firmware_pic = false;
                }
            }
        }
    }
}

uint32_t bm_pc_ioapic_redir_lo(int gsi) {
    if (gsi < 0 || gsi >= 24) return 0x10000U;
    return (uint32_t)g_ioapic_redir[gsi];
}
uint32_t bm_pc_ioapic_redir_hi(int gsi) {
    if (gsi < 0 || gsi >= 24) return 0;
    return (uint32_t)(g_ioapic_redir[gsi] >> 32);
}

static uint32_t sample_legacy_dev_irq_mask(void) {
    uint32_t m = 0;
    m |= bm_ide_irq_mask();
    if (bm_ahci_irq_pending()) m |= BM_PC_IRQ_AHCI;
    if (bm_e1000_irq_pending()) m |= BM_PC_IRQ_E1000;
    if (bm_svga3_pt_irq_pending()) m |= BM_PC_IRQ_SVGA3;
    if (bm_hda_irq_pending()) m |= BM_PC_IRQ_HDA;
    if (bm_uhci_irq_pending()) m |= BM_PC_IRQ_UHCI;
    return m;
}

uint32_t bm_pc_poll_irq(bool if_open) { return bm_pc_poll_irq_ex(if_open, 0); }

uint32_t bm_pc_poll_irq_ex(bool if_open, uint64_t *redir_out) {
    if (!if_open) {
        if (redir_out) *redir_out = 0;
        return 0;
    }
    return bm_pc_poll_irq_devs(true, sample_legacy_dev_irq_mask(), redir_out);
}

static uint32_t ps2_irq_vector(int irq, uint64_t *route_out) {
    uint64_t redir = g_ioapic_redir[irq];
    if (!(redir & 0x10000ULL)) {
        uint32_t vec = (uint32_t)(redir & 0xFFULL);
        if (vec >= 0x10U) {
            if (route_out) *route_out = redir;
            return vec;
        }
        return 0;
    }
    if (!firmware_pic) return 0;
    if (irq == 1) {
        if (g_pic_imr[0] & 0x02U) return 0;
        uint32_t vec = (uint32_t)master_base + 1U;
        if (!reset_phase && vec < 0x10U) return 0;
        if (route_out) *route_out = vec;
        return vec;
    }
    if (irq == 12) {
        if ((g_pic_imr[0] & 0x04U) || (g_pic_imr[1] & 0x10U)) return 0;
        uint32_t vec = (uint32_t)slave_base + 4U;
        if (!reset_phase && vec < 0x10U) return 0;
        if (route_out) *route_out = vec;
        return vec;
    }
    return 0;
}

uint32_t bm_pc_poll_irq_devs(bool if_open, uint32_t dev_irq_mask, uint64_t *redir_out) {
    if (redir_out) *redir_out = 0;
    if (!if_open) return 0;
    uint64_t now = bm_pc_cntvct();
    uint32_t sci = power_irq(&power, g_pm1_sts, g_pm1_en, g_ioapic_redir[9], now, g_freq/100);
    if (sci) {
        if (redir_out) *redir_out = g_ioapic_redir[9];
        g_irq_inj_cnt++;
        return sci;
    }
    /* Prioritize PS/2 keyboard (IRQ1) / mouse (IRQ12) for snappy interactive UI */
    if (!(g_kbd_stat & 1)) ps2_pump(true);
    if ((g_kbd_stat & 1) && g_obf_irq_pending == 0 && (now - g_ps2_last_irq_tick >= (g_freq / 200ULL))) {
        bool is_aux = (g_kbd_stat & 0x20U) != 0;
        if (!is_aux && (g_ps2_ctrl & 0x01U) && ps2_irq_vector(1, NULL) != 0)
            g_obf_irq_pending = 1;
        else if (is_aux && (g_ps2_ctrl & 0x02U) && ps2_irq_vector(12, NULL) != 0)
            g_obf_irq_pending = 12;
    }
    if (g_obf_irq_pending == 1 && (g_ps2_ctrl & 0x01U)) {
        uint64_t route = 0;
        uint32_t vec = ps2_irq_vector(1, &route);
        if (vec != 0 && (now - g_ps2_last_irq_tick >= (g_freq / 2000ULL))) {
            g_ps2_last_irq_tick = now;
            g_obf_irq_pending = 0;
            g_irq_inj_cnt++;
            if (redir_out) *redir_out = route;
            return vec;
        }
    }
    if (g_obf_irq_pending == 12 && (g_ps2_ctrl & 0x02U)) {
        uint64_t route = 0;
        uint32_t vec = ps2_irq_vector(12, &route);
        if (vec != 0 && (now - g_ps2_last_irq_tick >= (g_freq / 2000ULL))) {
            g_ps2_last_irq_tick = now;
            g_obf_irq_pending = 0;
            g_irq_inj_cnt++;
            if (redir_out) *redir_out = route;
            return vec;
        }
    }
    for (int i = 0; i < 2; i++) {
        if (!(dev_irq_mask & bm_ide_irq_mask() & (BM_PC_IRQ_IDE0 << i))) continue;
        uint64_t route = g_ioapic_redir[14+i];
        if (route & 0x10000) {
            if ((g_pic_imr[0] & 4) || (g_pic_imr[1] & (64 << i))) continue;
            route = slave_base + 6 + i;
        }
        if ((route & 255) < 16) continue;
        bm_ide_ack_edge(i);
        if (redir_out) *redir_out = route;
        g_irq_inj_cnt++;
        return route & 255;
    }
    static uint64_t s_ahci_last_irq = 0;
    if ((dev_irq_mask & BM_PC_IRQ_AHCI) && !(g_ioapic_redir[11] & 0x10000ULL)) {
        uint32_t vec = (uint32_t)(g_ioapic_redir[11] & 0xFFULL);
        if (vec >= 0x10 && (now - s_ahci_last_irq >= (g_freq / 2000ULL))) {
            s_ahci_last_irq = now;
            g_irq_inj_cnt++;
            if (redir_out) *redir_out = g_ioapic_redir[11];
            return vec;
        }
    }
    static uint64_t s_e1000_last_irq = 0;
    if ((dev_irq_mask & BM_PC_IRQ_E1000) && !(g_ioapic_redir[10] & 0x10000ULL)) {
        uint32_t vec = (uint32_t)(g_ioapic_redir[10] & 0xFFULL);
        if (vec >= 0x10 && (now - s_e1000_last_irq >= (g_freq / 2000ULL))) {
            s_e1000_last_irq = now;
            g_irq_inj_cnt++;
            if (redir_out) *redir_out = g_ioapic_redir[10];
            return vec;
        }
    }
    static uint64_t s_svga3_last_irq = 0;
    if ((dev_irq_mask & BM_PC_IRQ_SVGA3) && !(g_ioapic_redir[16] & 0x10000ULL)) {
        uint32_t vec = (uint32_t)(g_ioapic_redir[16] & 0xFFULL);
        if (vec >= 0x10 && (now - s_svga3_last_irq >= (g_freq / 2000ULL))) {
            s_svga3_last_irq = now;
            g_irq_inj_cnt++;
            if (redir_out) *redir_out = g_ioapic_redir[16];
            return vec;
        }
    }
    static uint64_t s_hda_last_irq = 0;
    if ((dev_irq_mask & BM_PC_IRQ_HDA) && !(g_ioapic_redir[17] & 0x10000ULL)) {
        uint32_t vec = (uint32_t)(g_ioapic_redir[17] & 0xFFULL);
        if (vec >= 0x10 && (now - s_hda_last_irq >= (g_freq / 2000ULL))) {
            s_hda_last_irq = now;
            g_irq_inj_cnt++;
            if (redir_out) *redir_out = g_ioapic_redir[17];
            return vec;
        }
    }
    static uint64_t s_uhci_last_irq = 0;
    if ((dev_irq_mask & BM_PC_IRQ_UHCI) && !(g_ioapic_redir[5] & 0x10000ULL)) {
        uint32_t vec = (uint32_t)(g_ioapic_redir[5] & 0xFFULL);
        if (vec >= 0x10 && (now - s_uhci_last_irq >= (g_freq / 2000ULL))) {
            s_uhci_last_irq = now;
            g_irq_inj_cnt++;
            if (redir_out) *redir_out = g_ioapic_redir[5];
            return vec;
        }
    }
    if (fast_io_ext_active()) {
        volatile BmFastIo *fio = g_fast_io;
        if (fast_io_trylock(fio, 64)) {
            rtc_update_regc_fio_locked(fio, now);
            if (fio->rtc_irq_pending && !(g_ioapic_redir[8] & 0x10000ULL)) {
                uint32_t vec = (uint32_t)(g_ioapic_redir[8] & 0xFFULL);
                /* Throttle edge injection to <= 1000 Hz (1 ms) for crisp Windows multimedia timer pacing */
                if (vec >= 0x10 && (now - g_rtc_last_inj_tick >= (g_freq / 1000ULL))) {
                    g_rtc_last_inj_tick = now;
                    fio->rtc_irq_pending = 0U;
                    fio->cmos_regs[0x0C] |= (uint8_t)(fio->rtc_irq_flags | 0x80U);
                    fio->rtc_irq_flags = 0;
                    g_cmos[0x0C] = fio->cmos_regs[0x0C];
                    g_rtc_irq_pending = 0;
                    g_rtc_irq_flags = 0;
                    fast_io_unlock(fio);
                    g_irq_inj_cnt++;
                    if (redir_out) *redir_out = g_ioapic_redir[8];
                    return vec;
                }
            }
            fast_io_unlock(fio);
        }
    } else {
        rtc_update_regc();
        if (g_rtc_irq_pending && !(g_ioapic_redir[8] & 0x10000ULL)) {
            uint32_t vec = (uint32_t)(g_ioapic_redir[8] & 0xFFULL);
            /* Throttle edge injection to <= 1000 Hz (1 ms) for crisp Windows multimedia timer pacing */
            if (vec >= 0x10 && (now - g_rtc_last_inj_tick >= (g_freq / 1000ULL))) {
                g_rtc_last_inj_tick = now;
                g_rtc_irq_pending = 0;
                g_cmos[0x0C] |= (uint8_t)(g_rtc_irq_flags | 0x80U);
                g_rtc_irq_flags = 0;
                g_irq_inj_cnt++;
                if (redir_out) *redir_out = g_ioapic_redir[8];
                return vec;
            }
        }
    }
    if (firmware_pic && (g_ioapic_redir[2] & 0x10000ULL) && !(g_pic_imr[0] & 1) &&
        (reset_phase || master_base >= 0x10U)) {
        uint64_t tick = pit_ticks_now();
        uint64_t reload = g_pit_reload[0] ? g_pit_reload[0] : 65536ULL;
        if (tick - g_pit_last_irq_tick >= reload) {
            g_pit_last_irq_tick = tick;
            g_irq_inj_cnt++;
            if (redir_out) *redir_out = master_base;
            return master_base;
        }
    }
    if (g_pit_reload[0] != 0 && !(g_ioapic_redir[2] & 0x10000ULL)) {
        uint64_t pnow = pit_ticks_now();
        if (pnow - g_pit_last_irq_tick >= g_pit_reload[0]) {
            uint32_t vec = (uint32_t)(g_ioapic_redir[2] & 0xFFULL);
            if (vec >= 0x10) {
                g_pit_last_irq_tick = pnow;
                g_irq_inj_cnt++;
                if (redir_out) *redir_out = g_ioapic_redir[2];
                return vec;
            }
        }
    }
    return 0;
}

uint32_t bm_pc_next_timer_us(void) {
    return bm_pc_next_timer_us_devs(sample_legacy_dev_irq_mask());
}

uint32_t bm_pc_next_timer_us_devs(uint32_t dev_irq_mask) {
    if (g_freq == 0) return UINT32_MAX;
    uint64_t now = bm_pc_cntvct();
    uint64_t best_us = UINT32_MAX;

    /* Pending/throttled PS/2 IRQ1/IRQ12 */
    if ((g_obf_irq_pending == 1 && (g_ps2_ctrl & 0x01U) && ps2_irq_vector(1, NULL) != 0) ||
        (g_obf_irq_pending == 12 && (g_ps2_ctrl & 0x02U) && ps2_irq_vector(12, NULL) != 0)) {
        uint64_t due = g_ps2_last_irq_tick + (g_freq / 2000ULL);
        uint64_t d = (now >= due) ? 0ULL : (((due - now) * 1000000ULL) / g_freq);
        if (d == 0 && now < due) d = 1ULL;
        if (d < best_us) best_us = d;
    } else if (g_kbd_stat & 1U) {
        bool is_aux = (g_kbd_stat & 0x20U) != 0;
        if ((!is_aux && (g_ps2_ctrl & 0x01U) && ps2_irq_vector(1, NULL) != 0) ||
            (is_aux && (g_ps2_ctrl & 0x02U) && ps2_irq_vector(12, NULL) != 0)) {
            uint64_t due = g_ps2_last_irq_tick + (g_freq / 200ULL);
            uint64_t d = (now >= due) ? 0ULL : (((due - now) * 1000000ULL) / g_freq);
            if (d == 0 && now < due) d = 1ULL;
            if (d < best_us) best_us = d;
        }
    }

    /* Already-asserted device IRQs inside poll_irq_devs() 500 us throttle window */
    if (((dev_irq_mask & BM_PC_IRQ_AHCI) && !(g_ioapic_redir[11] & 0x10000ULL) && (g_ioapic_redir[11] & 0xFFULL) >= 0x10) ||
        ((dev_irq_mask & BM_PC_IRQ_SVGA3) && !(g_ioapic_redir[16] & 0x10000ULL) && (g_ioapic_redir[16] & 255) >= 16) ||
        (((dev_irq_mask & (BM_PC_IRQ_E1000)) != 0) && !(g_ioapic_redir[10] & 0x10000ULL) && (g_ioapic_redir[10] & 0xFFULL) >= 0x10) ||
        ((dev_irq_mask & BM_PC_IRQ_HDA) && !(g_ioapic_redir[17] & 0x10000ULL) && (g_ioapic_redir[17] & 255) >= 16) ||
        (((dev_irq_mask & (BM_PC_IRQ_UHCI)) != 0) && !(g_ioapic_redir[5] & 0x10000ULL) && (g_ioapic_redir[5] & 0xFFULL) >= 0x10)) {
        if (500ULL < best_us) best_us = 500ULL;
    }

    /* RTC (IRQ8): lockless snapshot from BmFastIo when extension active */
    if (!(g_ioapic_redir[8] & 0x10000ULL) && (g_ioapic_redir[8] & 0xFFULL) >= 0x10) {
        uint8_t reg_a, reg_b;
        uint32_t hz, pending;
        uint64_t last_pf, last_sec, tsc_base, freq;
        if (fast_io_ext_active()) {
            volatile BmFastIo *fio = g_fast_io;
            reg_a = __atomic_load_n(&fio->cmos_regs[0x0A], __ATOMIC_RELAXED);
            reg_b = __atomic_load_n(&fio->cmos_regs[0x0B], __ATOMIC_RELAXED);
            hz = __atomic_load_n(&fio->rtc_period_hz, __ATOMIC_RELAXED);
            pending = __atomic_load_n(&fio->rtc_irq_pending, __ATOMIC_RELAXED);
            last_pf = __atomic_load_n(&fio->rtc_last_pf_tick, __ATOMIC_RELAXED);
            last_sec = __atomic_load_n(&fio->rtc_last_sec, __ATOMIC_RELAXED);
            tsc_base = fio->tsc_base;
            freq = fio->freq;
        } else {
            reg_a = g_cmos[0x0A];
            reg_b = g_cmos[0x0B];
            hz = rtc_period_hz();
            pending = g_rtc_irq_pending;
            last_pf = g_rtc_last_pf_tick;
            last_sec = g_rtc_last_sec;
            tsc_base = g_tsc_base;
            freq = g_freq;
        }
        if (freq != 0) {
            uint64_t inj_due = g_rtc_last_inj_tick + (g_freq / 1000ULL);
            if (pending) {
                uint64_t d = (now >= inj_due) ? 0ULL : (((inj_due - now) * 1000000ULL) / g_freq);
                if (d == 0 && now < inj_due) d = 1ULL;
                if (d < best_us) best_us = d;
            } else {
                if ((reg_b & 0x40U) && hz > 0 && ((reg_a & 0x70U) == 0x20U)) {
                    uint64_t iv = freq / hz;
                    if (iv == 0) iv = 1;
                    uint64_t pf_due = last_pf + iv;
                    uint64_t due = (pf_due > inj_due) ? pf_due : inj_due;
                    uint64_t d = (now >= due) ? 0ULL : (((due - now) * 1000000ULL) / freq);
                    if (d == 0 && now < due) d = 1ULL;
                    if (d < best_us) best_us = d;
                }
                if (reg_b & 0x10U) {
                    uint64_t elapsed = now - tsc_base;
                    uint64_t sec_target = (last_sec + 1ULL) * freq;
                    uint64_t uie_due = (elapsed >= sec_target) ? now : (tsc_base + sec_target);
                    uint64_t due = (uie_due > inj_due) ? uie_due : inj_due;
                    uint64_t d = (now >= due) ? 0ULL : (((due - now) * 1000000ULL) / freq);
                    if (d == 0 && now < due) d = 1ULL;
                    if (d < best_us) best_us = d;
                }
            }
        }
    }

    /* PIT ch0 (IRQ2 / legacy PIC IRQ0) */
    if (firmware_pic && (g_ioapic_redir[2] & 0x10000ULL) && !(g_pic_imr[0] & 1) &&
        (reset_phase || master_base >= 0x10U)) {
        uint64_t pnow = pit_ticks_now();
        uint64_t reload = g_pit_reload[0] ? g_pit_reload[0] : 65536ULL;
        uint64_t pel = pnow - g_pit_last_irq_tick;
        if (pel >= reload) {
            best_us = 0;
        } else {
            uint64_t d = ((uint64_t)(reload - pel) * 1000000ULL) / 1193182ULL;
            if (d == 0) d = 1ULL;
            if (d < best_us) best_us = d;
        }
    } else if (g_pit_reload[0] != 0 && !(g_ioapic_redir[2] & 0x10000ULL) && (g_ioapic_redir[2] & 0xFFULL) >= 0x10) {
        uint64_t pnow = pit_ticks_now();
        uint64_t pel = pnow - g_pit_last_irq_tick;
        if (pel >= g_pit_reload[0]) {
            best_us = 0;
        } else {
            uint64_t d = ((uint64_t)(g_pit_reload[0] - pel) * 1000000ULL) / 1193182ULL;
            if (d == 0) d = 1ULL;
            if (d < best_us) best_us = d;
        }
    }

    return (best_us > UINT32_MAX) ? UINT32_MAX : (uint32_t)best_us;
}

void bm_pc_dump_ps2(void) {
    fb_console_puts("[PS2] rw="); fb_console_put_dec(g_ps2_r);
    fb_console_putc('/'); fb_console_put_dec(g_ps2_w);
    fb_console_puts(" ctrl="); fb_console_put_hex(g_ps2_ctrl);
    fb_console_puts(" st="); fb_console_put_hex(g_kbd_stat);
    fb_console_puts(" l64="); fb_console_put_hex(g_ps2_last64);
    fb_console_puts(" l60="); fb_console_put_hex(g_ps2_last60);
    fb_console_puts(" ms="); fb_console_put_dec(g_mouse_stream);
    fb_console_puts(" id="); fb_console_put_dec(g_mouse_id);
    fb_console_puts(" pk="); fb_console_put_dec(g_mouse_pkts_pushed);
    fb_console_puts(" pic="); fb_console_put_hex(g_pic_imr[0]);
    fb_console_putc('/'); fb_console_put_hex(g_pic_imr[1]);
    fb_console_puts("   \n");
}

void bm_pc_dump_stats(void) {
    fb_console_puts("[PC] cpuid="); fb_console_put_dec(__atomic_load_n(&g_cpuid_cnt, __ATOMIC_RELAXED));
    fb_console_puts(" rdmsr="); fb_console_put_dec(g_rdmsr_cnt);
    fb_console_puts(" wrmsr="); fb_console_put_dec(g_wrmsr_cnt);
    fb_console_puts(" last_bad_msr="); fb_console_put_hex(g_last_unhandled_msr);
    fb_console_puts(" port="); fb_console_put_dec(g_port_reads); fb_console_putc('/'); fb_console_put_dec(g_port_writes);
    fb_console_puts(" last_p="); fb_console_put_hex(g_last_port);
    fb_console_puts(" mmio="); fb_console_put_dec(g_mmio_reads); fb_console_putc('/'); fb_console_put_dec(g_mmio_writes);
    fb_console_puts(" last_m="); fb_console_put_hex(g_last_mmio);
    fb_console_puts(" irq="); fb_console_put_dec(g_irq_inj_cnt);
    static const char hx[] = "0123456789abcdef";
    fb_console_puts(" rtc=");
    uint8_t rb[4];
    if (fast_io_ext_active()) {
        rb[0] = __atomic_load_n(&g_fast_io->cmos_idx, __ATOMIC_RELAXED);
        rb[1] = __atomic_load_n(&g_fast_io->cmos_regs[0x0A], __ATOMIC_RELAXED);
        rb[2] = __atomic_load_n(&g_fast_io->cmos_regs[0x0B], __ATOMIC_RELAXED);
        rb[3] = __atomic_load_n(&g_fast_io->rtc_last_c, __ATOMIC_RELAXED);
    } else {
        rb[0] = g_cmos_idx;
        rb[1] = g_cmos[0x0A];
        rb[2] = g_cmos[0x0B];
        rb[3] = g_last_cmos_c;
    }
    for (int i = 0; i < 4; i++) {
        if (i) fb_console_putc('/');
        fb_console_putc(hx[rb[i] >> 4]);
        fb_console_putc(hx[rb[i] & 15]);
    }
    fb_console_putc('\n');
}

void bm_pc_signal_s3_wake(void) {
    g_pm1_sts |= 0x8100U;
    g_pm1_cnt &= ~0x2000U;
    g_pic_imr[0] = g_pic_imr[1] = 0xff;
    g_ioapic_sel = g_ioapic_id = 0;
    for (int i = 0; i < 24; ++i) g_ioapic_redir[i] = 0x10000;
    g_obf_irq_pending = g_rtc_irq_pending = g_rtc_irq_flags = 0;
    if (g_fast_io) {
        g_fast_io->rtc_irq_pending = 0;
        g_fast_io->rtc_irq_flags = 0;
    }
    g_pit_last_irq_tick = pit_ticks_now();
}
