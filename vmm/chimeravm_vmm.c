#include <stdatomic.h>
#include "../kmod/bm_ram_map.h"
#include "bm_ide.h"
/*
 * chimeravm_vmm.c — Userspace ARM64 Linux Unikernel VMM for ChimeraVM-Linux.
 *
 * Uses /dev/chimeravm (EL1 monitor host, zero EL2/KVM required) together with
 * real Linux pthreads, mutexes, Tier-2 optimizing JIT (tier2.c), optional AOT
 * disk cache (aot_cache.c), futex/condvar sleeping on HC_HLT, and standard
 * Linux block / AF_PACKET / DRM dumb-buffer / evdev / reboot() backends.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <errno.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include "bm_pci_msi.h"
#include <stddef.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <termios.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <ucontext.h>
#include <sys/wait.h>
#include <unistd.h>

#include "../kmod/chimeravm_el1.h"
#include "../vendor_hh/CEngine/include/engine_abi.h"
#include "../vendor_hh/include/translator.h"
#include "hv_shared.h"
#include "bm_ahci.h"
#include "bm_ahci_pt.h"
#include "bm_e1000_pt.h"
#include "bm_vmxnet3_pt.h"
#include "bm_nvme_pt.h"
#include "bm_xhci_pt.h"
#include "bm_e1000.h"
#include "bm_hda.h"
#include "bm_hda_pt.h"
#include "bm_host_ahci.h"
#include "bm_host_input.h"
#include "bm_host_net.h"
#include "bm_pc.h"
#include "linux_power.h"
#include "bm_pci_pt.h"
#include "bm_smp.h"
#include "bm_svga3_pt.h"
#include "bm_uefi_x64.h"
#include "bm_bios_csm.h"
#include "bm_uhci.h"
#include "bm_vmware_bd.h"
#include "fb_console.h"
#include "linux_backends.h"
#include "bm_pflash.h"
#include "bm_bochs_vga.h"
#include "bm_piix4.h"
#include "bm_fwcfg.h"
#include "bm_acpi_loader.h"
#include "bm_fw_exec.h"

extern const uint8_t *bm_monitor_elf_ptr(void);
extern long bm_monitor_elf_size(void);
extern const uint64_t engine_sym_mon_init;
extern const uint64_t engine_sym_mon_vectors;
extern const uint64_t engine_sym_stub_base;
extern uint64_t g_bm_fb_pa;
extern void bm_vmware_bd_set_host_fd(int dev_fd);
extern void bm_vmware_bd_shutdown(void);
void irq_fast_notify(void);
static void disk_irq(void){if (!bm_msi_signal(2)) irq_fast_notify();}
static void net_irq(void){if (!bm_msi_signal(3)) irq_fast_notify();}
static void audio_irq(void){if (!bm_msi_signal(4)) irq_fast_notify();}
static void display_irq(void){if (!bm_msi_signal(5)) irq_fast_notify();}

#define FB_GPA 0xFD000000ULL
#define FB_W   1024U
#define FB_H   768U

/* Minimal ELF64 PT_LOAD loader placing monitor.elf segments inside g_priv */
typedef struct __attribute__((packed)) {
    uint8_t  e_ident[16];
    uint16_t e_type, e_machine;
    uint32_t e_version;
    uint64_t e_entry, e_phoff, e_shoff;
    uint32_t e_flags;
    uint16_t e_ehsize, e_phentsize, e_phnum, e_shentsize, e_shnum, e_shstrndx;
} Elf64Ehdr;
typedef struct __attribute__((packed)) {
    uint32_t p_type, p_flags;
    uint64_t p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_align;
} Elf64Phdr;

_Static_assert(HC_PORT == CH_HC_PORT && HC_HLT == CH_HC_HLT && HC_IRQ == CH_HC_IRQ, "hostcall ABI");
#define CHECK_CTX(field, off) _Static_assert(offsetof(EngineCtx, field) == CH_CTX_OFF_##off, #field)
CHECK_CTX(req_a[0], REQ_A0);
CHECK_CTX(req_a[1], REQ_A1);
CHECK_CTX(req_r[0], REQ_R0);
CHECK_CTX(req_r[1], REQ_R1);
CHECK_CTX(stop_requested, STOP_REQ);
CHECK_CTX(irq_line, IRQ_LINE);
CHECK_CTX(apic_irr, APIC_IRR);
CHECK_CTX(apic_host_irr, HOST_IRR);

_Static_assert(offsetof(EngineCtx,rsvd_el0)==312 && offsetof(EngineCtx,apic_deadline_cnt)==0x1408,"timer ABI");
static EngineCtx initial_cpu[MAX_VCPUS];
static unsigned char monitor_initial[0x80000];
static struct chimera_setup setup;
static struct chimera_hlt_fast *hlt;
static bool kernel_hlt = true;
static _Atomic bool g_s3_sleeping, s3_requested;
static int wake_pipe[2], autowake_ms;

static int      g_ncpus;
static LinuxCpuTopology g_topology;
static FirmwareMode fw = FW_NATIVE;
static bool g_explicit_fw = false;
static bool g_picker_optical = false;
static bool g_picker_efi_shell = false;
static bool g_fw_debug = false;
static FirmwareMode parse_firmware(const char *s) {
    if (s && !strcmp(s, "native")) return FW_NATIVE;
    if (s && !strcmp(s, "ovmf")) return FW_OVMF;
    if (s && !strcmp(s, "ovmf-shell")) { g_picker_efi_shell = true; return FW_OVMF; }
    if (s && !strcmp(s, "seabios")) return FW_SEABIOS;
    fprintf(stderr, "invalid --fw value %s\n", s ? s : "(missing)");
    exit(2);
}
static int      g_dev_fd = -1;
static struct chimera_info g_info;
static uint8_t *g_ram = NULL;
static uint8_t *packed_ram = NULL;
static uint64_t g_ram_size = 0; /* exclusive GPA top */
static bool avx2 = true;
static bool hugepage = true;

static bool map_guest_ram_into(uint8_t *base, int fd, uint64_t top) {
    uint64_t low = bm_low(top), high = bm_high(top);
    if (mmap(base, low, PROT_READ | PROT_WRITE, MAP_FIXED | MAP_SHARED,
             fd, CHIMERA_MMAP_RAM_OFF) == MAP_FAILED)
        return false;
    if (high && mmap(base + BM_HIGH_RAM_BASE, high, PROT_READ | PROT_WRITE,
                     MAP_FIXED | MAP_SHARED, fd, CHIMERA_MMAP_HIGH_OFF) == MAP_FAILED)
        return false;
    return true;
}

static bool map_packed_guest_ram(int fd, uint64_t top) {
    uint64_t low = bm_low(top), high = bm_high(top);
    if (!high) { packed_ram = g_ram; return true; }
    uint8_t *base = mmap(NULL, low + high, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (base == MAP_FAILED) return false;
    if (mmap(base, low, PROT_READ | PROT_WRITE, MAP_FIXED | MAP_SHARED,
             fd, CHIMERA_MMAP_RAM_OFF) == MAP_FAILED ||
        mmap(base + low, high, PROT_READ | PROT_WRITE, MAP_FIXED | MAP_SHARED,
             fd, CHIMERA_MMAP_HIGH_OFF) == MAP_FAILED) {
        munmap(base, low + high);
        return false;
    }
    packed_ram = base;
    return true;
}

typedef struct {
    uint8_t *base;
    size_t len;
    int host_cpu;
    _Atomic bool *abort_flag;
} ZeroTask;

static void zero_chunked(uint8_t *p, size_t len, _Atomic bool *abort_flag) {
    const size_t step = 4ULL << 20;
    size_t off = 0;
    while (off < len) {
        if (abort_flag && atomic_load_explicit(abort_flag, memory_order_relaxed))
            return;
        size_t n = len - off;
        if (n > step) n = step;
        memset(p + off, 0, n);
        off += n;
    }
}

static void *zero_worker_fn(void *arg) {
    ZeroTask *t = (ZeroTask *)arg;
    if (t->host_cpu >= 0)
        (void)linux_pin_host_cpu((unsigned)t->host_cpu);
    zero_chunked(t->base, t->len, t->abort_flag);
    return NULL;
}

static void parallel_zero_range(uint8_t *ptr, size_t len, _Atomic bool *abort_flag) {
    if (!ptr || !len) return;
    int nw = g_topology.host_cpus;
    if (nw < 1) nw = 1;
    if (nw > 16) nw = 16;
    if (nw == 1 || len < (16ULL << 20)) {
        zero_chunked(ptr, len, abort_flag);
        return;
    }
    pthread_t th[16];
    ZeroTask tasks[16];
    bool started[16] = {0};
    size_t chunk = ((len / (size_t)nw) + 4095ULL) & ~4095ULL;
    size_t pos = 0;
    int launched = 0;
    for (int i = 0; i < nw && pos < len; i++) {
        size_t n = (i == nw - 1 || pos + chunk > len) ? (len - pos) : chunk;
        tasks[i] = (ZeroTask){ .base = ptr + pos, .len = n, .host_cpu = i, .abort_flag = abort_flag };
        pos += n;
        if (i == 0) continue; /* run slice 0 inline */
        if (pthread_create(&th[i], NULL, zero_worker_fn, &tasks[i]) == 0) {
            started[i] = true;
            launched++;
        } else {
            zero_chunked(tasks[i].base, tasks[i].len, abort_flag);
        }
    }
    zero_chunked(tasks[0].base, tasks[0].len, abort_flag);
    if (launched) {
        for (int i = 1; i < nw; i++)
            if (started[i]) pthread_join(th[i], NULL);
    }
}

static void parallel_zero_guest_ram(_Atomic bool *abort_flag) {
    if (!g_ram || !g_ram_size) return;
    parallel_zero_range(g_ram, (size_t)bm_low(g_ram_size), abort_flag);
    if (bm_high(g_ram_size) && (!abort_flag || !atomic_load_explicit(abort_flag, memory_order_relaxed)))
        parallel_zero_range(g_ram + BM_HIGH_RAM_BASE, (size_t)bm_high(g_ram_size), abort_flag);
}
static uint8_t *g_priv = NULL;
static uint8_t *g_vfb = NULL;
static bool     g_enable_t2 = true;
static bool     g_enable_svga3_pt = true;
static pthread_t g_svga3_fb_th;
static volatile bool g_svga3_fb_run = false;
static volatile uint32_t g_input_dirty = 0;
static volatile uint32_t g_irq_dirty = 0;
static bool g_return_to_picker;
static uint64_t exit_status;
static _Atomic int g_done = 0;
static volatile int g_fatal_err = 0;
static int g_ebs_seen;
static bool g_enable_vmxnet3_pt=true,g_enable_nvme_pt=true,g_enable_xhci_pt=false;
static ShadowArgs shadow_args;
static bool nvme_boot;
static bool g_enable_hda_pt = true, g_enable_e1000_pt = true, g_enable_ahci_pt = true;
static char g_disk_arg_saved[128];
static volatile uint32_t g_ap_started[CHIMERA_MAX_VCPUS];
static volatile uint32_t g_vcpu_th_ready[CHIMERA_MAX_VCPUS];
static volatile uint32_t g_ap_sipi_pending[CHIMERA_MAX_VCPUS];
static volatile uint32_t g_ap_reset_req[CHIMERA_MAX_VCPUS];
static pthread_mutex_t g_ap_ctl_lock = PTHREAD_MUTEX_INITIALIZER;
static volatile uint32_t g_ap_sipi_vec[CHIMERA_MAX_VCPUS];
static pthread_t g_vcpu_th[CHIMERA_MAX_VCPUS];
static pthread_rwlock_t g_tr_lock = PTHREAD_RWLOCK_INITIALIZER;
static unsigned tr_waiters;
static uint64_t tr_wait_ns, tr_contended, tr_reads;
static uint64_t storage_ns(void);
static void tr_take(bool read_only) {
    if (!(read_only ? pthread_rwlock_tryrdlock(&g_tr_lock) : pthread_rwlock_trywrlock(&g_tr_lock))) return;
    uint64_t start = storage_ns();
    __atomic_fetch_add(&tr_waiters, 1, __ATOMIC_RELAXED);
    if (read_only) pthread_rwlock_rdlock(&g_tr_lock);
    else pthread_rwlock_wrlock(&g_tr_lock);
    __atomic_fetch_sub(&tr_waiters, 1, __ATOMIC_RELAXED);
    uint64_t ns = storage_ns()-start;
    __atomic_fetch_add(&tr_wait_ns, ns, __ATOMIC_RELAXED);
    __atomic_fetch_add(&tr_contended, 1, __ATOMIC_RELAXED);
}
static pthread_mutex_t g_dev_lock  = PTHREAD_MUTEX_INITIALIZER; /* legacy ISA/PS2/RTC/PIT/PM/IOAPIC/MSR only */
static pthread_mutex_t g_ahci_lock = PTHREAD_MUTEX_INITIALIZER; /* AHCI (0:2.0); disjoint from g_dev_lock, never nested */
static pthread_mutex_t g_park_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_park_ack_cv = PTHREAD_COND_INITIALIZER;
static pthread_cond_t  g_park_cv = PTHREAD_COND_INITIALIZER;
static volatile uint32_t g_park_req = 0;
static volatile uint32_t g_deferred_flush_req = 0;
static uint32_t g_deferred_full_flush_req;
static uint64_t g_park_epoch = 0;
static volatile int g_park_owner = -1;
static uint64_t g_park_ack[CHIMERA_MAX_VCPUS];
static uint64_t g_hc_counts[32];
static uint64_t g_hc_prev[32];
static uint64_t g_last_hb = 0;
static uint64_t g_hb_tick = 0;
static volatile struct chimera_irq_fast *g_irq_fast = NULL;
static uint64_t g_irqf_prev_s0 = 0, g_irqf_prev_e0 = 0;
static uint64_t g_irqf_prev_sap = 0, g_irqf_prev_eap = 0;
static uint64_t g_dbg_cnt[CHIMERA_MAX_VCPUS];

static const char *const g_hc_names[32] = {
    [HC_NONE]               = "NONE",
    [HC_TRANSLATE]          = "TR",
    [HC_SMC]                = "SMC",
    [HC_VIEW_INVALIDATE_VA] = "VINV",
    [HC_STOP]               = "STOP",
    [HC_SYSCALL]            = "SYS",
    [HC_MMIO]               = "MMIO",
    [HC_PORT]               = "PORT",
    [HC_RDMSR]              = "RDMSR",
    [HC_WRMSR]              = "WRMSR",
    [HC_CPUID]              = "CPUID",
    [HC_HLT]                = "HLT",
    [HC_IRQ]                = "IRQ",
    [HC_APIC_EOI]           = "EOI",
    [HC_APIC_ICR]           = "ICR",
    [HC_BOUNDARY]           = "BND",
    [HC_VIEW_DROP]          = "VDRP",
    [HC_DEBUG]              = "DBG",
    [HC_NOTE]               = "NOTE",
    [HC_FALLBACK]           = "FB",
    [HC_YIELD]              = "YLD",
    [HC_PARK]               = "PARK",
    [HC_VIEW_FORGET]        = "VFGT",
    [HC_CALL_TAIL]          = "TAIL",
    [HC_CODE_FETCH_RETRY]   = "CFR",
    [HC_APIC_TPR]           = "TPR",
    [HC_VMPORT]             = "VMP",
    [HC_IPI_KICK]           = "IPI",
};

static bool kernel_kick(uint32_t mask) {
    return g_dev_fd >= 0 && ioctl(g_dev_fd, CHIMERA_IOC_KICK_VCPU, &mask) == 0;
}

static void wake_everyone(void) {
    if (g_done && hlt)
        __atomic_store_n(&hlt->force_el0_mask, UINT32_MAX, __ATOMIC_RELEASE);
    linux_wake_all();
    kernel_kick(UINT32_MAX);
}

void bm_engine_s3_input(void) {
    if (g_s3_sleeping) {
        ssize_t n = write(wake_pipe[1], "w", 1);
        (void)n;
    }
}

void bm_engine_request_s3(void) {
    if (!g_s3_sleeping) {
        s3_requested = true;
        irq_fast_notify();
    }
}

static atomic_ulong tail_hits,tail_invalid,tail_patch,tail_last;
static void hlt_stats(void) {
    unsigned long long k = 0, e = 0, us = 0;
    for (int i = 0; i < g_ncpus; ++i) {
        k += __atomic_load_n(&hlt->kern_hlt_cnt[i], __ATOMIC_RELAXED);
        e += __atomic_load_n(&hlt->el0_hlt_cnt[i], __ATOMIC_RELAXED);
        us += __atomic_load_n(&hlt->total_sleep_us[i], __ATOMIC_RELAXED);
    }
    unsigned long long k0 = hlt->kern_hlt_cnt[0], e0 = hlt->el0_hlt_cnt[0];
    fprintf(stderr, "[HLT-KERN] kern=%llu el0=%llu c0=%llu/%llu ap=%llu/%llu irq_wake=%llu kick_wake=%llu avg_us=%llu\n",
            k,e,k0,e0,k-k0,e-e0,(unsigned long long)hlt->direct_irq_wake_cnt,
            (unsigned long long)hlt->direct_kick_wake_cnt,k ? us/k : 0);
}

static inline EngineCtx *ctx_for_cpu(int cpu) {
    return (EngineCtx *)(g_priv + OFF_CTX + (uint64_t)cpu * CTX_SLOT);
}

extern void tr_aot_report(void);
extern void tr_aot_flush(void);
static int power_result;
extern uint64_t tr_committed_aot(void);
// One writer per cache line. Only reporting reads another CPU's counters.
static struct tr_exits {
    _Atomic uint64_t requests, single, site, kernel, unprotected, faults;
} __attribute__((aligned(64))) tr_exits[CHIMERA_MAX_VCPUS];

static void report_translate_exits(void) {
    static TrStats ts;
    if (pthread_rwlock_tryrdlock(&g_tr_lock)) return; // skip a busy heartbeat
    ts = tr_stats();
    uint64_t rotations = tr_ring_evictions(), aot = tr_committed_aot();
    uint64_t reads = __atomic_load_n(&tr_reads, __ATOMIC_RELAXED);
    pthread_rwlock_unlock(&g_tr_lock);
    uint64_t requests = 0, single = 0, site = 0, kernel = 0, unprotected = 0, faults = 0;
    for (int i = 0; i < CHIMERA_MAX_VCPUS; i++) {
        requests += atomic_load_explicit(&tr_exits[i].requests, memory_order_relaxed);
        single += atomic_load_explicit(&tr_exits[i].single, memory_order_relaxed);
        site += atomic_load_explicit(&tr_exits[i].site, memory_order_relaxed);
        kernel += atomic_load_explicit(&tr_exits[i].kernel, memory_order_relaxed);
        unprotected += atomic_load_explicit(&tr_exits[i].unprotected, memory_order_relaxed);
        faults += atomic_load_explicit(&tr_exits[i].faults, memory_order_relaxed);
    }
    // Completed requests = cached + translated + unprotected + faults.
    // AOT is a subset of published blocks. Fallback/retry count attempts.
    fprintf(stderr, "[TR] requests=%lu cached=%lu translated=%lu aot_hit=%lu fallback=%lu cc_rotations=%lu "
            "read=%lu map=%lu duplicate=%lu reused=%lu unprotected=%lu faults=%lu "
            "single=%lu site=%lu kernel=%lu retries=%lu\n",
            requests, reads + ts.par_fast_hits + ts.par_dups + ts.reused, ts.blocks, aot,
            ts.par_fallbacks, rotations, reads, ts.par_fast_hits, ts.par_dups, ts.reused,
            unprotected, faults, single, site, kernel, ts.par_retries);
}
void bm_finish_power(bool off) {
    power_result = off ? 80 : 81;
    g_done = 1;
    wake_everyone();
}
static void cache_stats(void) {
    uint64_t *s = (void *)(g_priv+OFF_SMC_STATS);
    fprintf(stderr,"[SMC] noop=%lu partial=%lu full=%lu\n",
        __atomic_load_n(s,0),__atomic_load_n(s+1,0),__atomic_load_n(s+2,0));
    fprintf(stderr,"[SMC-K] scalar=%lu wide=%lu misaligned=%lu/%lu wb=%lu/%lu/%lu/%lu\n",
            s[3],s[4],s[5],s[6],s[7],s[8],s[9],s[10]);
    fprintf(stderr,"[SMC-exact] disjoint=%lu rejected=%lu remote_clear=%lu\n",s[11],s[12],s[13]);
    report_translate_exits();
    tr_aot_report();
}

static void sigusr1_noop(int sig) { (void)sig; }

static void crash_handler(int sig, siginfo_t *si, void *uctx) {
    ucontext_t *uc = (ucontext_t *)uctx;
    unsigned long pc = (unsigned long)uc->uc_mcontext.pc;
    unsigned long lr = (unsigned long)uc->uc_mcontext.regs[30];
    unsigned long sp = (unsigned long)uc->uc_mcontext.sp;
    unsigned long x0 = (unsigned long)uc->uc_mcontext.regs[0];
    unsigned long x1 = (unsigned long)uc->uc_mcontext.regs[1];
    unsigned long x2 = (unsigned long)uc->uc_mcontext.regs[2];
    char buf[256];
    int n = snprintf(buf, sizeof(buf),
                     "\n[CRASH] sig=%d si_code=%d si_addr=%p pc=0x%lx lr=0x%lx sp=0x%lx x0=0x%lx x1=0x%lx x2=0x%lx\n",
                     sig, si->si_code, si->si_addr, pc, lr, sp, x0, x1, x2);
    if (n > 0) {
        (void)write(STDERR_FILENO, buf, (size_t)n);
        int tfd = open("/dev/tty0", O_WRONLY | O_NOCTTY);
        if (tfd >= 0) { (void)write(tfd, buf, (size_t)n); close(tfd); }
    }
    _exit(128 + sig);
}

static bool load_monitor_elf(void) {
    const uint8_t *buf = bm_monitor_elf_ptr();
    long sz = bm_monitor_elf_size();
    if (!buf || sz < (long)sizeof(Elf64Ehdr)) return false;
    const Elf64Ehdr *eh = (const Elf64Ehdr *)buf;
    for (uint16_t i = 0; i < eh->e_phnum; i++) {
        const Elf64Phdr *ph = (const Elf64Phdr *)(buf + eh->e_phoff + (size_t)i * eh->e_phentsize);
        if (ph->p_type != 1) continue;
        if (ph->p_vaddr < PRIV_VA || ph->p_vaddr - PRIV_VA + ph->p_memsz > g_info.priv_size) return false;
        uint64_t off = ph->p_vaddr - PRIV_VA;
        if (ph->p_filesz) memcpy(g_priv + off, buf + ph->p_offset, (size_t)ph->p_filesz);
        if (ph->p_memsz > ph->p_filesz) memset(g_priv + off + ph->p_filesz, 0, (size_t)(ph->p_memsz - ph->p_filesz));
    }
    memcpy(g_priv + OFF_STUBS_HI, g_priv + OFF_STUBS, 4096);
    memcpy(g_priv + OFF_STUBS2, g_priv + OFF_STUBS, 4096);
    memcpy(g_priv + OFF_STUBS2_HI, g_priv + OFF_STUBS, 4096);
    return true;
}

uint64_t bm_engine_gva_to_gpa(uint64_t cr3, uint64_t va) {
    uint64_t pml4 = cr3 & ~0xFFFULL;
    if (!bm_span(pml4, 4096, g_ram_size)) return ~0ULL;
    uint64_t e = *(uint64_t *)(g_ram + pml4 + ((va >> 39) & 0x1FF) * 8);
    if (!(e & 1)) return ~0ULL;
    uint64_t pdpt = e & 0x000FFFFFFFFFF000ULL;
    if (!bm_span(pdpt, 4096, g_ram_size)) return ~0ULL;
    e = *(uint64_t *)(g_ram + pdpt + ((va >> 30) & 0x1FF) * 8);
    if (!(e & 1)) return ~0ULL;
    if (e & 0x80) return (e & 0x000FFFFFC0000000ULL) | (va & 0x3FFFFFFFULL);
    uint64_t pd = e & 0x000FFFFFFFFFF000ULL;
    if (!bm_span(pd, 4096, g_ram_size)) return ~0ULL;
    e = *(uint64_t *)(g_ram + pd + ((va >> 21) & 0x1FF) * 8);
    if (!(e & 1)) return ~0ULL;
    if (e & 0x80) return (e & 0x000FFFFFFFE00000ULL) | (va & 0x1FFFFFULL);
    uint64_t pt = e & 0x000FFFFFFFFFF000ULL;
    if (!bm_span(pt, 4096, g_ram_size)) return ~0ULL;
    e = *(uint64_t *)(g_ram + pt + ((va >> 12) & 0x1FF) * 8);
    if (!(e & 1)) return ~0ULL;
    return (e & 0x000FFFFFFFFFF000ULL) | (va & 0xFFFULL);
}

enum StorageMode { STORAGE_PROBE, STORAGE_AHCI, STORAGE_IDE };
static _Atomic enum StorageMode g_storage_mode;
static enum StorageMode g_forced_mode, g_auto_retry_mode;
static bool g_bios_boot, g_os_handoff, g_bar_claimed, g_probe_pci_ahci_seen, g_retry_in_ide;
static uint64_t g_probe_pci_ahci_ns;
// A measured TCG boot needed 15.7 s from the first scan to BAR5.
#define AUTO_FALLBACK_SEC 30

bool bm_bios_vga_enabled(void) { return g_bios_boot; }

static uint64_t storage_ns(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000ULL + t.tv_nsec;
}

static void storage_option(const char *value) {
    size_t n = strcspn(value, " \t\n");
    if (n == 3 && !strncmp(value, "ide", n)) g_forced_mode = STORAGE_IDE;
    if (n == 4 && !strncmp(value, "ahci", n)) g_forced_mode = STORAGE_AHCI;
    if (n == 4 && !strncmp(value, "auto", n)) g_forced_mode = STORAGE_PROBE;
}

_Static_assert(offsetof(EngineCtx, halted) == CH_HALTED && HC_YIELD == CH_HC_YIELD &&
               HC_IPI_KICK == CH_HC_IPI && HC_RDMSR == CH_HC_RDMSR && HC_CPUID == CH_HC_CPUID, "ABI");
static struct chimera_fast_tables *tables;
static void fast_init(void) {
    tables = (void *)(g_priv + OFF_MON_DATA + CH_TABLE_OFF);
    memset(tables, 0, sizeof(*tables));
    static const uint32_t leaves[] = {
        0,1,2,4,5,6,7,0xa,0xb,0xd,0x15,0x16,
        0x40000000,0x40000001,0x40000002,0x40000003,0x40000004,0x40000005,0x40000006,
        0x80000000,0x80000001,0x80000002,0x80000003,0x80000004,0x80000005,
        0x80000006,0x80000007,0x80000008
    };
    _Static_assert(sizeof(leaves)/sizeof(*leaves)+6 <= sizeof(tables->cpuid)/sizeof(*tables->cpuid),"CPUID table");
    for (unsigned i=0; i<sizeof(leaves)/sizeof(*leaves); i++) {
        uint32_t leaf=leaves[i];
        unsigned n=leaf==4 ? 4 : leaf==11 ? 2 : leaf==13 ? 3 : 1;
        for (unsigned j=0; j<n; j++) {
            typeof(tables->cpuid[0]) *e=&tables->cpuid[tables->count++];
            e->leaf=leaf;
            e->sub=j;
            bm_pc_cpuid(leaf,j,e->out);
        }
    }
    bm_pc_bind_msr_table(tables->msr,tables->valid,sizeof tables->valid);
    __atomic_store_n(&tables->magic, CH_TABLE_MAGIC, __ATOMIC_RELEASE);
}

static HvSharedBlock *hv_shared(void) {
    return (void *)(g_priv+OFF_MON_DATA+0x81000);
}

static void hv_reset(void) {
    HvSharedBlock *hv=hv_shared();
    uint32_t regs[4];
    bm_pc_cpuid(0x40000003,0,regs);
    hv->feat_eax=regs[0];
    hv->feat_edx=regs[3];
    bm_pc_cpuid(0x40000004,0,regs);
    hv->enlighten_eax=regs[0];
    hv->spinlock_attempts=regs[1];
    for (int i=0;i<g_ncpus;i++) {
        uint64_t assist=hv->cpu[i].apic_assist_msr;
        uint64_t page=assist & ~4095ULL;
        if ((assist & 1) && bm_span(page,4096,g_ram_size))
            __atomic_fetch_and((uint32_t *)(g_ram+page),~1U,__ATOMIC_RELEASE);
        hv->cpu[i].apic_assist_msr=0;
    }
    hv->fast_stimer_ctl=(hv->fast_stimer_ctl+2)|1;
}

static BmPiix4State south;
static bool south_poweroff_req;
static uint64_t south_pm_ticks(void *p) {
    (void)p;
    return bm_pc_cntvct() - bm_pc_tsc_base();
}
static void sync_south_pm_fast_io(void) {
    uint16_t port = (fw != FW_NATIVE && bm_piix4_pm_io_enabled(&south))
                        ? (uint16_t)(bm_piix4_pm_base(&south) + 8U)
                        : (fw == FW_NATIVE ? 0x608U : 0U);
    bm_pc_set_pm_tmr_port(port);
}
static void pam_changed(void *p, unsigned index, uint8_t old, uint8_t now) {
    (void)p; (void)old;
    bm_pflash_pam_write((uint8_t)(0x59U + index), now);
}
static void firmware_poweroff(void *p, uint8_t type) {
    (void)p; (void)type;
    south_poweroff_req = true;
}
static bool publish_firmware_tables(uint8_t *packed) {
    BmAcpiConfig map = {
        .low_ram_bytes = bm_low(g_ram_size),
        .high_ram_bytes = bm_high(g_ram_size),
        .ncpus = (uint32_t)g_ncpus,
        .pm_base = 0xb000,
        .pci_hole32_end = 0xfbffffffU,
    };
    BmAcpiBlobs b;
    if (!bm_fwcfg_init(packed, g_ram_size,
                       fw == FW_SEABIOS ? 1U : (uint16_t)g_ncpus, (uint16_t)g_ncpus) ||
        !bm_acpi_blobs_build(&map, &b))
        return false;
#define ADD(name, member) (b.member##_len <= UINT32_MAX && \
    bm_fwcfg_add_file(name, b.member, (uint32_t)b.member##_len) != 0)
    bool ok = ADD("etc/e820", e820) && ADD("etc/acpi/tables", acpi_tables) &&
              ADD("etc/acpi/rsdp", acpi_rsdp) && ADD("etc/table-loader", table_loader) &&
              ADD("etc/smbios/smbios-anchor", smbios_anchor) &&
              ADD("etc/smbios/smbios-tables", smbios_tables);
#undef ADD
    bm_acpi_blobs_free(&b);
    if (!ok) return false;
    uint16_t menu_wait = 0;
    if (!bm_fwcfg_add_file("etc/boot-menu-wait", &menu_wait, sizeof(menu_wait))) return false;
    if (fw == FW_OVMF) {
        const char *bo = g_picker_efi_shell
            ? "HALT\n"
            : g_picker_optical
            ? "/pci@i0cf8/pci8086,2922@2/drive@2/disk@0\n/pci@i0cf8/pci8086,2922@2/drive@1/disk@0\n"
            : "/pci@i0cf8/pci8086,2922@2/drive@1/disk@0\n/pci@i0cf8/pci8086,2922@2/drive@2/disk@0\n";
        if (!bm_fwcfg_add_file("bootorder", bo, (uint32_t)strlen(bo))) return false;
    } else if (fw == FW_SEABIOS) {
        bm_fwcfg_set_boot_device(g_picker_optical ? 'd' : 'c');
        const char *bo = g_picker_optical
            ? "/pci@i0cf8/*@1,1/drive@1/disk@0\n/pci@i0cf8/*@1,1/drive@0/disk@0\n"
            : "/pci@i0cf8/*@1,1/drive@0/disk@0\n/pci@i0cf8/*@1,1/drive@1/disk@0\n";
        if (!bm_fwcfg_add_file("bootorder", bo, (uint32_t)strlen(bo))) return false;
    }
    return true;
}

static void reset_platform(void) {
    bm_pc_init();
    bm_pc_set_cpu_count(g_ncpus);
    if (fw != FW_NATIVE) {
        bm_pc_wrmsr(0x2FF, 0); /* Cold-reset IA32_MTRR_DEF_TYPE (OVMF asserts FE==0 in PEI) */
        bm_pc_fw_cmos(bm_low(g_ram_size), bm_high(g_ram_size),
                      fw == FW_SEABIOS ? 1U : (uint32_t)g_ncpus);
        bm_piix4_init(&south, 0xb000);
        south.clock_ticks = south_pm_ticks;
        south.clock_freq_hz = bm_pc_cntfrq();
        south.on_pam_change = pam_changed;
        south.on_poweroff = firmware_poweroff;
        south_poweroff_req = false;
    }
    fast_init();
    hv_reset();
    _Static_assert(CHIMERA_HLT_FAST_OFF + sizeof(struct chimera_hlt_fast) <= BM_SELECTOR_OFF &&
                   BM_SELECTOR_OFF + sizeof(BmSvgaSelector) <= CH_TABLE_OFF &&
                   CHIMERA_MAX_VCPUS <= BM_SELECTOR_CPUS, "selector mailbox layout");
    bm_pc_set_fast_io(g_priv + OFF_MON_DATA + 0x83100ULL);
    sync_south_pm_fast_io();
    bm_svga3_bind_selector((void *)(g_priv + OFF_MON_DATA + BM_SELECTOR_OFF));
    hlt = (void *)(g_priv + OFF_MON_DATA + CHIMERA_HLT_FAST_OFF);
    *hlt = (struct chimera_hlt_fast){.enabled = kernel_hlt, .ap_max_hlt_us = 200000,
                                     .bsp_max_hlt_us = 100000, .bsp_allow_kern_hlt = 1};
    __atomic_store_n(&hlt->magic, CHIMERA_HLT_FAST_MAGIC, __ATOMIC_RELEASE);
    g_irq_fast = (volatile struct chimera_irq_fast *)(g_priv + OFF_MON_DATA + CHIMERA_IRQ_FAST_OFF);
    memset((void *)g_irq_fast, 0, sizeof(*g_irq_fast));
    g_irq_fast->poll_interval_ticks = bm_pc_cntfrq() / 10ULL; /* 10Hz quiescent default; dynamically 500Hz only during active UHCI enum or SW NIC */
    g_irq_fast->max_retries = 64U;
    __atomic_store_n(&g_irq_fast->magic, CHIMERA_IRQ_FAST_MAGIC, __ATOMIC_RELEASE);
    __atomic_store_n(&g_irq_fast->enabled, 1U, __ATOMIC_RELEASE);
}

static void storage_reset(void) {
    g_storage_mode = g_forced_mode;
    g_os_handoff = g_bios_boot = g_bar_claimed = g_probe_pci_ahci_seen = false;
    g_ebs_seen = 0;
    g_probe_pci_ahci_ns = 0;
    bm_ide_init(NULL, 0);
    bm_ahci_init(g_ram, g_ram_size);
    fprintf(stderr, "[STORAGE-PROBE] picker reset pt=%d mode=%d\n", bm_ahci_pt_active(), g_storage_mode);
}

static void claim_boot_nvme(void) {
    if(nvme_boot && !bm_nvme.active){
        linux_disk_close_for_pt();
        if(bm_host_ahci_port_type(1)!=BM_HOST_AHCI_HDD && !bm_nvme_pt_init(shadow_args) && !linux_disk_open(g_disk_arg_saved))
            g_fatal_err=g_done=1;
    }
}
static void claim_xhci_pt(void) {
    if (g_enable_xhci_pt && !bm_xhci.active) {
        if (bm_xhci_pt_init(shadow_args))
            fprintf(stderr, "[xHCI-PT] activated on OS handoff (0:7.0), hiding virtual UHCI\n");
        else
            fprintf(stderr, "[xHCI-PT] unavailable/failed on OS handoff -> keeping UHCI\n");
    }
}
void bm_engine_notify_ebs(void) {
    if (__atomic_exchange_n(&g_ebs_seen, 1, __ATOMIC_ACQ_REL)) return;
    fprintf(stderr, "[UEFI-X64] *** ExitBootServices() CALLED! ***\n");
    pthread_mutex_lock(&g_ahci_lock);
    claim_boot_nvme();
    claim_xhci_pt();
    g_os_handoff = true;
    pthread_mutex_unlock(&g_ahci_lock);
}

// Called under g_ahci_lock, before dispatching even the first CAP read.
static void storage_claim(uint64_t off, bool write, int size, uint64_t val) {
    bool ghc = write && ((off == 4 && (val & 1)) ||
                         (off >= 4 && off <= 7 && off + size >= 8 &&
                          (val & (1ULL << (31 - 8 * (off - 4))))));
    if (g_bar_claimed || (!g_os_handoff && !ghc)) return;
    /* Defer claiming AHCI-PT if firmware has not yet enabled PCI MEM+BME (e.g. early OVMF BAR5 probe). */
    if (g_enable_ahci_pt && (bm_ahci_pci_read(4, 2) & 6) != 6) return;
    g_bar_claimed = true;
    g_storage_mode = STORAGE_AHCI;
    fprintf(stderr, "[STORAGE-PROBE] AHCI BAR5 accessed (off=0x%llx %s) -> locking STORAGE_AHCI\n",
            (unsigned long long)off, write ? "write" : "read");
    fprintf(stderr, "[STORAGE-PROBE] scan_to_bar_us=%lld bios_vga=%d\n",
            g_probe_pci_ahci_seen ? (long long)((storage_ns()-g_probe_pci_ahci_ns)/1000) : -1LL,
            bm_bios_vga_enabled());
    if (!g_enable_ahci_pt || bm_ahci_pt_active() || g_info.priv_size < (1990ULL << 20) ||
        !bm_ahci_pt_probe_host(g_dev_fd)) {
        fprintf(stderr, "[AHCI-PT] keeping software AHCI and open media\n");
        return;
    }
    uint32_t mask = linux_disk_ahci_expose_mask();
    if (mask) {
        linux_disk_close_for_pt();
        if (bm_host_ahci_port_type(1) == BM_HOST_AHCI_HDD)
            return; // Flush failed, original descriptors still open.
        bm_ahci_pt_set_irq_notify(disk_irq);
        if (bm_ahci_pt_init(g_dev_fd, g_ram, g_ram_size, g_info.ram_pa,
                            g_priv + (1988ULL << 20), g_info.priv_upper_pa - (1ULL << 30) + (1988ULL << 20),
                            2ULL << 20, mask)) {
            fprintf(stderr, "[AHCI-PT] Handed off dynamically on first AHCI BAR5 MMIO (expose_mask=0x%x, Port 0 hidden)\n", mask);
        } else {
            fprintf(stderr, "[AHCI-PT] BAR5 handoff failed -> reopening software disk backend\n");
            if (!linux_disk_open(g_disk_arg_saved)) {
                fprintf(stderr, "[AHCI-PT] cannot recover guest disk, stopping\n");
                g_fatal_err = g_done = 1;
            }
        }
    } else {
        fprintf(stderr, "[AHCI-PT] unsafe or unknown topology, keeping software AHCI\n");
    }
}

static bool storage_ide_port(uint16_t p) {
    switch (p) {
    case 0x1f2: case 0x1f3: case 0x1f6: case 0x1f7: case 0x3f6:
    case 0x172: case 0x173: case 0x176: case 0x177: case 0x376:
        return true;
    default: return false;
    }
}

static void storage_ide_probe(uint16_t port) {
    pthread_mutex_lock(&g_ahci_lock);
    if (g_storage_mode == STORAGE_PROBE && g_os_handoff && !g_done) {
        fprintf(stderr, "[STORAGE-PROBE] Guest probed legacy IDE port 0x%x (AHCI unused) -> live switch to STORAGE_IDE\n", port);
        g_storage_mode = STORAGE_IDE;
        bm_ide_init(g_ram, bm_low(g_ram_size));
        bm_storage_save_ide();
    }
    pthread_mutex_unlock(&g_ahci_lock);
}

// Commit the retry before stopping CPUs. No later BAR access may detach media.
static bool storage_retry(bool stop) {
    pthread_mutex_lock(&g_ahci_lock);
    if (!g_done && g_storage_mode == STORAGE_PROBE && g_os_handoff && g_probe_pci_ahci_seen &&
        (stop || storage_ns() - g_probe_pci_ahci_ns >= AUTO_FALLBACK_SEC * 1000000000ULL)) {
        g_auto_retry_mode = g_storage_mode = STORAGE_IDE;
        /* A timeout can also mean stalled translation. Only cache actual IDE probes. */
        g_retry_in_ide = true;
        g_done = 1;
        wake_everyone();
    }
    bool retry = g_retry_in_ide;
    pthread_mutex_unlock(&g_ahci_lock);
    return retry;
}

static inline bool irr_any(const EngineCtx *c) {
    for (int w = 0; w < 8; w++)
        if (__atomic_load_n(&c->apic_host_irr[w], __ATOMIC_ACQUIRE))
            return true;
    return __atomic_load_n(&c->irq_line, __ATOMIC_ACQUIRE) != 0;
}

static void kick_cpu(int j, int self_cpu) {
    if (j != self_cpu && j >= 0 && j < g_ncpus && __atomic_load_n(&g_ap_started[j], __ATOMIC_ACQUIRE)) {
        uint32_t mask = 1U << (uint32_t)j;
        if (kernel_hlt && !g_done && !g_park_req && kernel_kick(mask)) return;
        if (g_irq_fast)
            __atomic_fetch_or(&g_irq_fast->need_el0_mask, mask, __ATOMIC_SEQ_CST);
        linux_wake_cpu(j);
        // Close a transition into RUN between the failed lookup and publication.
        kernel_kick(mask);
        if (__atomic_load_n(&g_vcpu_th_ready[j], __ATOMIC_ACQUIRE))
            pthread_kill(g_vcpu_th[j], SIGUSR1);
    }
}

bool bm_hda_guest_parked(void) {
    return __atomic_load_n(&g_park_req, __ATOMIC_ACQUIRE);
}

static void park_self(int cpu) {
    pthread_mutex_lock(&g_park_lock);
    if (g_park_req && cpu != g_park_owner) {
        while (g_park_req && !g_done && (!cpu || !__atomic_load_n(&g_ap_reset_req[cpu], __ATOMIC_ACQUIRE))) {
            uint64_t ep = __atomic_load_n(&g_park_epoch, __ATOMIC_ACQUIRE);
            if (g_park_ack[cpu] != ep) {
                g_park_ack[cpu] = ep;
                pthread_cond_signal(&g_park_ack_cv);
            }
            pthread_cond_wait(&g_park_cv, &g_park_lock);
        }
        __atomic_store_n(&ctx_for_cpu(cpu)->stop_requested, 0U, __ATOMIC_RELEASE);
    }
    pthread_mutex_unlock(&g_park_lock);
}

static struct { uint64_t ack, body, park, ring, tick_ms; } park_log[128];
static unsigned park_count;

static void flush_cc_smp(int owner) {
    /* A second rotation can arrive early (e.g. kernel slot exhaustion).
     * Finish any outstanding unlink in bounded writer sections while the
     * peers are still running. A competing owner needs our park ack before
     * it can retire another range. Never wait for it with tr_lock held. */
    while (!__atomic_load_n(&g_park_req, __ATOMIC_ACQUIRE)) {
        tr_take(false);
        bool more = tr_reclaim_slice();
        pthread_rwlock_unlock(&g_tr_lock);
        if (!more) break;
    }
    pthread_mutex_lock(&g_park_lock);
    if (g_park_req) {
        pthread_mutex_unlock(&g_park_lock);
        park_self(owner);
        return;
    }
    uint64_t begin = storage_ns();
    g_park_owner = owner;
    uint64_t ep = __atomic_add_fetch(&g_park_epoch, 1U, __ATOMIC_ACQ_REL);
    __atomic_store_n(&g_park_req, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&hlt->park_req, 1U, __ATOMIC_RELEASE);
    wake_everyone();
    for (int j = 0; j < g_ncpus; j++) {
        if (j == owner || !__atomic_load_n(&g_ap_started[j], __ATOMIC_ACQUIRE)) continue;
        __atomic_store_n(&ctx_for_cpu(j)->stop_requested, 1U, __ATOMIC_RELEASE);
        kick_cpu(j, owner);
    }
    for (int j = 0; j < g_ncpus; j++) {
        if (j == owner || !__atomic_load_n(&g_ap_started[j], __ATOMIC_ACQUIRE)) continue;
        /* park_self publishes the epoch under this mutex. A retiring
         * vCPU (including S3) signals the same predicate on exit. */
        while (g_park_ack[j] != ep && !g_done &&
               __atomic_load_n(&g_ap_started[j], __ATOMIC_ACQUIRE))
            pthread_cond_wait(&g_park_ack_cv, &g_park_lock);
    }
    uint64_t ack = storage_ns();
    tr_take(false);
    uint64_t previous = tr_ring_evictions();
    /* Consume only after all peers park, including requests from a racing owner. */
    bool full = __atomic_exchange_n(&g_deferred_full_flush_req, 0U, __ATOMIC_ACQ_REL);
    bool deferred = __atomic_exchange_n(&g_deferred_flush_req, 0U, __ATOMIC_ACQ_REL);
    if (!g_done && (full || deferred || tr_needs_flush())) {
        tr_flush_parked(full);
        for (int j = 0; j < g_ncpus; j++)
            __atomic_store_n(&ctx_for_cpu(j)->tr_flushed, 1U, __ATOMIC_RELEASE);
    }
    uint64_t current = tr_ring_evictions();
    pthread_rwlock_unlock(&g_tr_lock);
    uint64_t end = storage_ns();
    g_park_owner = -1;
    __atomic_store_n(&g_park_req, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&hlt->park_req, 0U, __ATOMIC_RELEASE);
    pthread_cond_broadcast(&g_park_cv);
    if (park_count < 128) {
        unsigned i = park_count++;
        park_log[i].ring = current == previous ? 0 : current;
        park_log[i].ack = ack - begin;
        park_log[i].tick_ms = bm_pc_cntvct()*1000/bm_pc_cntfrq();
        park_log[i].body = end - ack;
        park_log[i].park = storage_ns() - begin;
    }
    pthread_mutex_unlock(&g_park_lock);
}

// Only lowest-priority delivery may use an awake CPU to break a tie.
// Preserve the complete guest destination mask and TPR ranking. An
// idle target still wins when it has lower priority than all others.
static int pick_irq_target(uint32_t mask, unsigned *tpr, unsigned n,
                           unsigned start, uint32_t lo, unsigned halted) {
    int target = bm_irq_pick(mask,tpr,n,start);
    if (target < 0 || ((lo >> 8) & 7) != 1 || !(halted & (1U << target)))
        return target;
    int active = bm_irq_pick(mask & ~halted,tpr,n,start);
    return active >= 0 && tpr[active] == tpr[target] ? active : target;
}

static int inject_irq_vector(int self_cpu, uint32_t vec, uint64_t redir) {
    uint32_t lo = (uint32_t)redir;
    uint32_t hi = (uint32_t)(redir >> 32);
    uint32_t dest = hi >> 24;
    uint32_t dest_mode = (lo >> 11) & 1U;
    int target = 0;
    if (g_ncpus > 1) {
        uint32_t mask = 0;
        if (dest_mode == 0U) {
            if (dest == 0xFFU) mask = (1U << g_ncpus) - 1U;
            else if (dest < (uint32_t)g_ncpus) mask = 1U << dest;
        } else {
            for (int j = 0; j < g_ncpus; j++) {
                EngineCtx *cj = ctx_for_cpu(j);
                uint32_t dfr_hi = cj->apic_dfr >> 28;
                uint32_t ldr = cj->apic_ldr >> 24;
                if (dfr_hi == 0xFU) { if (dest & ldr) mask |= 1U << j; }
                else if (dfr_hi == 0x0U) {
                    if (((dest & 0xF0U) == 0xF0U || (dest & 0xF0U) == (ldr & 0xF0U)) && (dest & ldr & 0x0FU))
                        mask |= 1U << j;
                }
            }
        }
        unsigned tpr[CHIMERA_MAX_VCPUS]={0};
        static atomic_uint cursor;
        for(int j=0;j<g_ncpus;j++) {
            if(!__atomic_load_n(&g_ap_started[j],__ATOMIC_ACQUIRE)) mask &= ~(1u<<j);
            else tpr[j]=__atomic_load_n(&ctx_for_cpu(j)->apic_tpr,__ATOMIC_RELAXED);
        }
        if (!mask) return -1;
        unsigned start=(mask&(mask-1)) ? atomic_fetch_add(&cursor,1) : 0;
        unsigned halted = 0;
        if ((mask & (mask-1)) && ((lo >> 8) & 7) == 1)
            for (int j=0; j<g_ncpus; ++j)
                if ((mask & (1U<<j)) && __atomic_load_n(&ctx_for_cpu(j)->halted,__ATOMIC_ACQUIRE))
                    halted |= 1U << j;
        target=pick_irq_target(mask,tpr,g_ncpus,start,lo,halted);
    }
    EngineCtx *tc = ctx_for_cpu(target);
    /* Even a self-post during HC_HLT must be visible to the recheck. */
    __atomic_fetch_or(&tc->apic_host_irr[vec >> 5], 1U << (vec & 31), __ATOMIC_SEQ_CST);
    kick_cpu(target, self_cpu);
    return target;
}
static int post_message(uint32_t vec,uint64_t route) {
    return inject_irq_vector(-1,vec,route);
}

static inline void update_poll_interval(void) {
    if (!g_irq_fast) return;
    bool need_fast = (!bm_xhci.active && bm_uhci_enumerating()) ||
                     (!bm_vmxnet3.active && !bm_e1000_pt_active() && bm_host_net_ready());
    uint64_t want = need_fast ? (bm_pc_cntfrq() / 500ULL) : (bm_pc_cntfrq() / 10ULL);
    if (__atomic_load_n(&g_irq_fast->poll_interval_ticks, __ATOMIC_RELAXED) != want)
        __atomic_store_n(&g_irq_fast->poll_interval_ticks, want, __ATOMIC_RELEASE);
}

static uint32_t poll_and_sample_dev_irqs(void) {
    /* Every high-rate PCI device is self-synchronized (E1000, UHCI, HDA, SVGA3) or
     * exposes lockless acquire irq_pending() (AHCI); zero locks nested with g_dev_lock. */
    uint32_t mask = 0;
    mask |= bm_ide_irq_mask();
    /* The IRQ worker publishes both MSI and INTx completions. Fall back
     * to BAR reads only after a permanent WAIT failure. */
    if (bm_ahci_pt_needs_poll()) bm_ahci_pt_poll();
    if (!bm_msi_enabled(2) && (bm_ahci_pt_active() ? bm_ahci_pt_irq_pending() : bm_ahci_irq_pending())) mask |= BM_PC_IRQ_AHCI;

    if (!bm_vmxnet3.active && !bm_e1000_pt_active()) bm_e1000_poll();
    if (bm_nvme.active && bm_nvme.pending && !bm_msi_enabled(6)) mask |= BM_PC_IRQ_AHCI;
    if (!bm_msi_enabled(3) && (bm_vmxnet3.active ? bm_vmxnet3.pending : bm_e1000_pt_active() ? bm_e1000_pt_irq_pending() : bm_e1000_irq_pending())) mask |= BM_PC_IRQ_E1000;

    if (bm_xhci.active) {
        if (bm_xhci.pending && !bm_msi_enabled(7)) mask |= BM_PC_IRQ_UHCI;
    } else {
        bm_uhci_poll();
        if (bm_uhci_irq_pending()) mask |= BM_PC_IRQ_UHCI;
    }
    update_poll_interval();

    if (!bm_hda_pt_active() || !bm_msi_enabled(4)) bm_hda_poll();
    if (!bm_msi_enabled(4) && (bm_hda_irq_pending())) mask |= BM_PC_IRQ_HDA;

    bm_svga3_pt_poll();
    if (!bm_msi_enabled(5) && (bm_svga3_pt_irq_pending())) mask |= BM_PC_IRQ_SVGA3;

    return mask;
}

static uint32_t sample_dev_irqs_only(void) {
    uint32_t mask = 0;
    mask |= bm_ide_irq_mask();
    /* An inline SVGA/UHCI ack needs only the published interrupt levels.
     * Leave physical storage reads to the worker and full poll path. */
    if (!bm_msi_enabled(2) && (bm_ahci_pt_active() ? bm_ahci_pt_irq_pending() : bm_ahci_irq_pending())) mask |= BM_PC_IRQ_AHCI;
    if (bm_nvme.active && bm_nvme.pending && !bm_msi_enabled(6)) mask |= BM_PC_IRQ_AHCI;
    if (!bm_msi_enabled(3) && (bm_vmxnet3.active ? bm_vmxnet3.pending : bm_e1000_pt_active() ? bm_e1000_pt_irq_pending() : bm_e1000_irq_pending())) mask |= BM_PC_IRQ_E1000;
    if (bm_xhci.active ? (bm_xhci.pending && !bm_msi_enabled(7)) : bm_uhci_irq_pending()) mask |= BM_PC_IRQ_UHCI;
    if (!bm_msi_enabled(4) && (bm_hda_irq_pending())) mask |= BM_PC_IRQ_HDA;
    if (!bm_msi_enabled(5) && (bm_svga3_pt_irq_pending())) mask |= BM_PC_IRQ_SVGA3;
    return mask;
}

typedef struct {
    uint32_t vec;
    uint64_t redir;
} PendingIrqVec;

static void deliver_irqs(int self_cpu, uint32_t dev_mask) {
    PendingIrqVec batch[8];
    int n_inj = 0;

    pthread_mutex_lock(&g_dev_lock);
    while (n_inj < 8) {
        uint64_t redir = 0;
        uint32_t vec = bm_pc_poll_irq_devs(true, dev_mask, &redir);
        if (vec < 0x10U) break;
        bool dup = false;
        for (int i = 0; i < n_inj; i++) {
            if (batch[i].vec == vec && batch[i].redir == redir) { dup = true; break; }
        }
        if (!dup) {
            batch[n_inj].vec = vec;
            batch[n_inj].redir = redir;
            n_inj++;
        }
    }
    pthread_mutex_unlock(&g_dev_lock);

    for (int i = 0; i < n_inj; i++)
        inject_irq_vector(self_cpu, batch[i].vec, batch[i].redir);
}

static void drain_and_poll_irqs(int self_cpu) {
    if (g_irq_fast)
        __atomic_store_n(&g_irq_fast->force_el0, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&g_input_dirty, 0U, __ATOMIC_RELAXED);
    __atomic_store_n(&g_irq_dirty, 0U, __ATOMIC_SEQ_CST);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    deliver_irqs(self_cpu, poll_and_sample_dev_irqs());
}

static void *vcpu_thread(void *arg);

static int vcpu_pthread_create(pthread_t *th, int cpu) {
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    (void)pthread_attr_setstacksize(&attr, 1U << 20); /* 1 MiB stack (musl default is 128 KiB) */
    int err = pthread_create(th, &attr, vcpu_thread, (void *)(uintptr_t)cpu);
    pthread_attr_destroy(&attr);
    return err;
}

static bool ap_cancelled(unsigned k) {
    return g_done || g_s3_sleeping || __atomic_load_n(&g_ap_reset_req[k], __ATOMIC_ACQUIRE);
}

static void reset_ap(int k) {
    if (k <= 0 || k >= g_ncpus) return;
    pthread_mutex_lock(&g_ap_ctl_lock);
    if (g_done || g_s3_sleeping) {
        pthread_mutex_unlock(&g_ap_ctl_lock);
        return;
    }
    bool had_th = __atomic_load_n(&g_vcpu_th_ready[k], __ATOMIC_ACQUIRE) != 0;
    bool had_sipi = __atomic_load_n(&g_ap_sipi_pending[k], __ATOMIC_ACQUIRE) != 0;
    if (!had_th && !had_sipi) {
        pthread_mutex_unlock(&g_ap_ctl_lock);
        return; /* initial cold INIT before first SIPI */
    }
    uint32_t bit = 1U << (uint32_t)k;
    __atomic_store_n(&g_ap_reset_req[k], 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&ctx_for_cpu(k)->stop_requested, 1U, __ATOMIC_RELEASE);
    if (hlt)
        __atomic_fetch_or(&hlt->force_el0_mask, bit, __ATOMIC_RELEASE);
    kernel_kick(bit);
    linux_wake_cpu(k);
    pthread_mutex_lock(&g_park_lock);
    pthread_cond_broadcast(&g_park_cv);
    pthread_mutex_unlock(&g_park_lock);
    if (had_th) {
        pthread_kill(g_vcpu_th[k], SIGUSR1);
        pthread_join(g_vcpu_th[k], NULL);
        __atomic_store_n(&g_vcpu_th_ready[k], 0U, __ATOMIC_RELEASE);
    }
    if (hlt)
        __atomic_fetch_and(&hlt->force_el0_mask, ~bit, __ATOMIC_RELEASE);
    if (g_irq_fast)
        __atomic_fetch_and(&g_irq_fast->need_el0_mask, ~bit, __ATOMIC_RELEASE);
    memset(g_priv + OFF_MON_CPU + (size_t)k * CTX_SLOT, 0, CTX_SLOT);
    memset(g_priv + OFF_FEX_L1 + (size_t)k * FEX_L1_BYTES, 0, FEX_L1_BYTES);
    *ctx_for_cpu(k) = initial_cpu[k];
    uint32_t cid = (uint32_t)k;
    if (ioctl(g_dev_fd, CHIMERA_IOC_RESET_CPU, &cid) != 0) {
        fprintf(stderr, "[SMP] INIT reset AP%d ioctl failed: %s\n", k, strerror(errno));
        g_fatal_err = g_done = 1;
        pthread_mutex_unlock(&g_ap_ctl_lock);
        wake_everyone();
        return;
    }
    __atomic_store_n(&g_ap_reset_req[k], 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&g_ap_sipi_pending[k], 0U, __ATOMIC_RELEASE);
    fprintf(stderr, "[SMP] INIT reset AP%d -> WAIT_FOR_SIPI\n", k);
    pthread_mutex_unlock(&g_ap_ctl_lock);
}

static void wake_ap(int k, uint32_t vec) {
    if (k <= 0 || k >= g_ncpus) return;
    pthread_mutex_lock(&g_ap_ctl_lock);
    if (g_done || g_s3_sleeping) {
        pthread_mutex_unlock(&g_ap_ctl_lock);
        return;
    }
    if (__atomic_load_n(&g_ap_sipi_pending[k], __ATOMIC_ACQUIRE)) {
        pthread_mutex_unlock(&g_ap_ctl_lock);
        linux_wake_cpu(k);
        return; /* ignore duplicate SIPI in INIT-SIPI-SIPI */
    }
    /* Reap a previous failed trampoline outside g_park_lock before retrying SIPI. */
    if (__atomic_exchange_n(&g_vcpu_th_ready[k], 0U, __ATOMIC_ACQ_REL))
        pthread_join(g_vcpu_th[k], NULL);
    fprintf(stderr, "[SMP] SIPI k=%d vec=0x%x\n", k, vec);
    g_ap_sipi_vec[k] = vec;
    __atomic_store_n(&g_ap_reset_req[k], 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&g_ap_sipi_pending[k], 1U, __ATOMIC_RELEASE);
    linux_wake_cpu(k);
    int err = vcpu_pthread_create(&g_vcpu_th[k], k);
    if (!err) {
        __atomic_store_n(&g_vcpu_th_ready[k], 1U, __ATOMIC_RELEASE);
    } else {
        __atomic_store_n(&g_ap_sipi_pending[k], 0U, __ATOMIC_RELEASE);
        fprintf(stderr, "[SMP] AP%d pthread_create failed: %s\n", k, strerror(err));
    }
    pthread_mutex_unlock(&g_ap_ctl_lock);
}

static void handle_apic_icr(EngineCtx *c, int self_cpu, uint64_t icr) {
    uint32_t hi = (uint32_t)(icr >> 32), lo = (uint32_t)icr;
    uint32_t dest = hi >> 24, mode = (lo >> 8) & 7U, sh = (lo >> 18) & 3U, vec = lo & 0xFFU;
    if (mode == 5U) {
        /* INIT IPI: ignore Level De-assert (trigger=1, level=0); assert/edge resets target AP(s) for CPU hotplug re-online */
        uint32_t level = (lo >> 14) & 1U, trigger = (lo >> 15) & 1U;
        if (trigger && !level) return;
        if (sh == 3U || (!sh && !(lo & (1U << 11)) && dest == 0xffU)) {
            for (int j = 1; j < g_ncpus; j++) if (j != self_cpu) reset_ap(j);
        } else if (sh == 0U && dest > 0 && dest < (uint32_t)g_ncpus && (int)dest != self_cpu) {
            reset_ap((int)dest);
        }
        return;
    }
    if (mode == 6U) {
        if (sh == 3U || (!sh && !(lo & (1U << 11)) && dest == 0xffU)) {
            for (int j = 1; j < g_ncpus; j++) if (j != self_cpu) wake_ap(j, vec);
        } else if (sh == 0U && dest < (uint32_t)g_ncpus && (int)dest != self_cpu) wake_ap((int)dest, vec);
        return;
    }
    uint32_t dest_mode = (lo >> 11) & 1U, mask = 0;
    if (sh == 1U) mask = 1U << self_cpu;
    else if (sh == 2U) mask = (1U << g_ncpus) - 1U;
    else if (sh == 3U) mask = ((1U << g_ncpus) - 1U) & ~(1U << self_cpu);
    else if (dest_mode == 0U) mask = (dest == 0xFFU) ? ((1U << g_ncpus) - 1U) : (dest < (uint32_t)g_ncpus ? (1U << dest) : 0U);
    else {
        for (int j = 0; j < g_ncpus; j++) {
            EngineCtx *cj = ctx_for_cpu(j);
            uint32_t dfr_hi = cj->apic_dfr >> 28, ldr = cj->apic_ldr >> 24;
            if (dfr_hi == 0xFU) { if (dest & ldr) mask |= 1U << j; }
            else if (dfr_hi == 0x0U) {
                if (((dest & 0xF0U) == 0xF0U || (dest & 0xF0U) == (ldr & 0xF0U)) && (dest & ldr & 0x0FU))
                    mask |= 1U << j;
            }
        }
    }
    for (int j = 0; j < g_ncpus; j++) {
        if (!(mask & (1U << j))) continue;
        EngineCtx *cj = ctx_for_cpu(j);
        if (mode == 4U) {
            if (j == self_cpu) cj->apic_irr[0] |= 1U << 2;
            else __atomic_fetch_or(&cj->apic_host_irr[0], 1U << 2, __ATOMIC_SEQ_CST);
        } else if (vec >= 0x10U) {
            if (j == self_cpu) cj->apic_irr[vec >> 5] |= 1U << (vec & 31);
            else __atomic_fetch_or(&cj->apic_host_irr[vec >> 5], 1U << (vec & 31), __ATOMIC_SEQ_CST);
        }
        kick_cpu(j, self_cpu);
    }
    (void)c;
}

/* Input thread pushes PS/2 (guarded by g_dev_lock) or UHCI tablet reports (self-locked by g_uhci_mu). */
static void dev_lock_cb(void) { pthread_mutex_lock(&g_dev_lock); }
static void dev_unlock_cb(void) { pthread_mutex_unlock(&g_dev_lock); }

/* Serialize input IRQ delivery against retirement of the BSP pthread. */
static pthread_mutex_t bsp_signal_lock = PTHREAD_MUTEX_INITIALIZER;
void irq_fast_notify(void) {
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    uint32_t prev = __atomic_exchange_n(&g_irq_dirty, 1U, __ATOMIC_SEQ_CST);
    if (g_irq_fast)
        __atomic_store_n(&g_irq_fast->force_el0, 1U, __ATOMIC_SEQ_CST);
    // A pending device level still needs BSP polling. Only the BSP must
    // service force_el0. A running BSP can be interrupted without a signal.
    if (kernel_hlt && !g_done && !g_park_req && kernel_kick(1)) return;
    linux_wake_cpu(0);
    kernel_kick(1);
    /* Edge-triggered 0->1 SIGUSR1 prevents signal-storming cpu0 under bursty CB/IOC/input IRQs,
     * and skips self-signaling when cpu0 itself raised the IRQ inline during a hostcall. */
    if (prev != 0U) return;
    pthread_mutex_lock(&bsp_signal_lock);
    if (__atomic_load_n(&g_vcpu_th_ready[0], __ATOMIC_ACQUIRE) &&
        !pthread_equal(pthread_self(), g_vcpu_th[0])) {
        pthread_kill(g_vcpu_th[0], SIGUSR1);
    }
    pthread_mutex_unlock(&bsp_signal_lock);
}

static void input_notify_cb(void) {
    __atomic_store_n(&g_input_dirty, 1U, __ATOMIC_RELEASE);
    irq_fast_notify();
}

static int power_event = -1;

static void request_shutdown(int sig) {
    (void)sig;
    int saved = errno;
    uint64_t one = 1;
    (void)write(power_event, &one, sizeof one);
    errno = saved;
}

static void *power_worker(void *unused) {
    (void)unused;
    PowerSupply previous = {0};
    for (unsigned tick = 0; !g_done; ++tick) {
        if (!(tick % 4)) {
            PowerSupply s = linux_supply("/sys/class/power_supply");
            if (!tick || memcmp(&previous, &s, sizeof s)) {
                pthread_mutex_lock(&g_dev_lock);
                bm_pc_supply(s);
                pthread_mutex_unlock(&g_dev_lock);
                irq_fast_notify();
                previous = s;
                if (!tick) fprintf(stderr, "[POWER] mock=%d present=%u online=%u state=%u remaining=%u full=%u\n",
                    getenv("CHIMERA_BATT_MOCK") != NULL, s.present, s.online, s.state, s.remaining, s.full);
            }
        }
        struct pollfd p = { .fd = power_event, .events = POLLIN };
        uint64_t count;
        if (poll(&p, 1, 500) > 0 && read(power_event, &count, sizeof count) == sizeof count) {
            bm_engine_s3_input();
            pthread_mutex_lock(&g_dev_lock);
            bm_pc_button(false);
            pthread_mutex_unlock(&g_dev_lock);
            irq_fast_notify();
        }

    }
    return NULL;
}

static void dump_x86_bytes(const char *tag, uint64_t cr3, uint64_t rip) {
    if (!g_ram || g_ram_size == 0) return;
    fprintf(stderr, "%s bytes@0x%llx:", tag, (unsigned long long)rip);
    for (int i = 0; i < 16; i++) {
        uint64_t gpa = bm_engine_gva_to_gpa(cr3, rip + (uint64_t)i);
        if (gpa == ~0ULL || !bm_span(gpa, 1, g_ram_size)) {
            if (i == 0) fprintf(stderr, " <unmapped>");
            else fprintf(stderr, " <unmapped@+%d>", i);
            break;
        }
        fprintf(stderr, " %02x", g_ram[gpa]);
    }
    fprintf(stderr, "\n");
}

static void heartbeat(void) {
    static TrStats ts; /* Worker retains the last snapshot during translation. */
    if (pthread_rwlock_trywrlock(&g_tr_lock) == 0) {
        ts = tr_stats();
        pthread_rwlock_unlock(&g_tr_lock);
    }
    fprintf(stderr, "[HB] n=%llu blk=%llu cr3=0x%llx ebs=%d t2=%d ap=",
            (unsigned long long)__atomic_load_n(&g_hb_tick, 0), (unsigned long long)ts.blocks,
            (unsigned long long)ctx_for_cpu(0)->cr3, __atomic_load_n(&g_ebs_seen, __ATOMIC_ACQUIRE), g_enable_t2 ? 1 : 0);
    for (int j = 0; j < g_ncpus; j++) fprintf(stderr, "%u", __atomic_load_n(&g_ap_started[j], __ATOMIC_ACQUIRE));
    fprintf(stderr, "\n");
    unsigned long long polled = 0;
    char timers[12*MAX_VCPUS+1] = {0};
    for (int j=0, n=0; j<g_ncpus; j++) {
        polled += __atomic_load_n(&ctx_for_cpu(j)->stat_hlt_polled, __ATOMIC_RELAXED);
        n += snprintf(timers+n, sizeof timers-n, "%s%x", j?",":"",
                      __atomic_load_n(&hv_shared()->stimer0_config[j], __ATOMIC_RELAXED));
    }
    fprintf(stderr, "[TIMER] stimer0=%s hlt_polled=%llu\n", timers, polled);
    unsigned long long a[4]={0}, v[24]={0};
    for (int j=0;j<g_ncpus;j++) {
        HvCpuShared *h=&hv_shared()->cpu[j];
    #define ADD_HV(i,field) v[i]+=__atomic_load_n(&h->field,__ATOMIC_RELAXED)
        ADD_HV(14,stat_hc_flush_space);
        ADD_HV(16,stat_hc_flush_space_ex);
        ADD_HV(15,stat_hc_flush_list);
        ADD_HV(17,stat_hc_flush_list_ex);
        ADD_HV(21,stat_hc_send_ipi);
        ADD_HV(22,stat_hc_send_ipi_ex);
        ADD_HV(23,stat_stimer_fire);
        ADD_HV(20,stat_timer_message);
        ADD_HV(4,stat_lazy_eoi_retired);
        ADD_HV(3,stat_msr_eoi);
        ADD_HV(8,stat_msr_icr_w);
    #undef ADD_HV
        a[0]+=__atomic_load_n(&tables->stat[j].yld,__ATOMIC_RELAXED);
        a[1]+=__atomic_load_n(&tables->stat[j].ipi,__ATOMIC_RELAXED);
        a[2]+=__atomic_load_n(&tables->stat[j].id,__ATOMIC_RELAXED);
        a[3]+=__atomic_load_n(&tables->stat[j].rd,__ATOMIC_RELAXED);
    }
    fprintf(stderr,"[FAST-HC] kYLD=%llu kIPI=%llu fCPUID=%llu fRDMSR=%llu read=%lu wait=%lu us=%lu par=%lu\n",
        a[0],a[1],a[2],a[3],__atomic_load_n(&tr_reads,0),__atomic_load_n(&tr_contended,0),__atomic_load_n(&tr_wait_ns,0)/1000,ts.par_translates);
    fprintf(stderr,"[HV] flush_sp=%llu/%llu flush_ls=%llu/%llu send_ipi=%llu send_ipi_ex=%llu stimer_fire=%llu timer_msg=%llu lazy_eoi=%llu msr_eoi=%llu msr_icr=%llu\n",
        v[14],v[16],v[15],v[17],v[21],v[22],v[23],v[20],v[4],v[3],v[8]);
    /* Aggregate away per-AP serial traffic while retaining BSP attribution. */
    uint64_t icr[1024] = {0}, bsp_icr[1024] = {0};
    for (int cpu = 0; cpu < g_ncpus; cpu++) {
        for (int k = 0; k < 7; k++) {
            uint64_t n = __atomic_load_n(&hv_shared()->icr[cpu][k], __ATOMIC_RELAXED);
            if (!n) break;
            icr[n & 1023] += n >> 10;
            if (!cpu) bsp_icr[n & 1023] = n >> 10;
        }
    }
    for (unsigned k = 0; k < 1024; k++)
        if (icr[k]) fprintf(stderr, "[ICR] vec=%#x sh=%u bsp=%lu n=%lu\n",
                            k & 255, k >> 8, bsp_icr[k], icr[k]);
    uint64_t counts[32], hc_sum = 0;
    for (int i = 0; i < 32; i++) counts[i] = __atomic_load_n(&g_hc_counts[i], 0);
    for (int i = 0; i < 32; i++) hc_sum += counts[i] - g_hc_prev[i];
    fprintf(stderr, "[HC] sum=%llu", (unsigned long long)hc_sum);
    for (int i = 0; i < 32; i++) {
        uint64_t d = counts[i] - g_hc_prev[i];
        g_hc_prev[i] = counts[i];
        if (!d) continue;
        if (g_hc_names[i]) fprintf(stderr, " %s=%llu", g_hc_names[i], (unsigned long long)d);
        else fprintf(stderr, " HC%d=%llu", i, (unsigned long long)d);
    }
    fprintf(stderr, "\n");
    if (g_irq_fast) {
        uint64_t s0 = __atomic_load_n(&g_irq_fast->skip_cnt[0], __ATOMIC_RELAXED);
        uint64_t e0 = __atomic_load_n(&g_irq_fast->el0_cnt[0], __ATOMIC_RELAXED);
        uint64_t sap = 0, eap = 0;
        for (int j = 1; j < g_ncpus && j < 16; j++) {
            sap += __atomic_load_n(&g_irq_fast->skip_cnt[j], __ATOMIC_RELAXED);
            eap += __atomic_load_n(&g_irq_fast->el0_cnt[j], __ATOMIC_RELAXED);
        }
        fprintf(stderr, "[IRQ-FAST] c0=%llu/%llu (+%llu/+%llu) ap=%llu/%llu (+%llu/+%llu)\n",
                (unsigned long long)s0, (unsigned long long)e0,
                (unsigned long long)(s0 - g_irqf_prev_s0), (unsigned long long)(e0 - g_irqf_prev_e0),
                (unsigned long long)sap, (unsigned long long)eap,
                (unsigned long long)(sap - g_irqf_prev_sap), (unsigned long long)(eap - g_irqf_prev_eap));
        g_irqf_prev_s0 = s0; g_irqf_prev_e0 = e0;
        g_irqf_prev_sap = sap; g_irqf_prev_eap = eap;
    }
    char pc[4096];
    fb_stats_capture(pc, sizeof pc);
    pthread_mutex_lock(&g_dev_lock);
    bm_pc_dump_stats();
    bm_pc_dump_fast_io();
    bm_pc_dump_ps2();
    bm_pci_pt_dump_stats();
    pthread_mutex_unlock(&g_dev_lock);
    fb_stats_capture(NULL, 0);
    fputs(pc, stderr);
    if (bm_ahci_pt_active()) bm_ahci_pt_dump_stats();
    else bm_ahci_dump_stats();
    bm_nvme_pt_dump();
    bm_xhci_pt_dump();
    if(bm_vmxnet3.active)shadow_dump(&bm_vmxnet3);
    else if (bm_e1000_pt_active()) bm_e1000_pt_dump_stats();
    else bm_e1000_dump_stats();
    bm_addr fills = 0, splits = 0;
    for (int cpu = 0; cpu < g_ncpus; ++cpu) {
        fills += ctx_for_cpu(cpu)->stat_hp_2m_fills;
        splits += ctx_for_cpu(cpu)->stat_hp_2m_splits;
    }
    fprintf(stderr, "[HUGEPAGE] block2m=%llu split4k=%llu l3_saved=%llu active2m=%llu\n", fills, splits, fills,
            __atomic_load_n((bm_addr *)(g_priv + OFF_MON_DATA + (1ULL << 19) + 16), __ATOMIC_RELAXED));
    cache_stats();
    hlt_stats();
    fprintf(stderr,"[TAIL] done=%lu invalid=%lu patch=%lu last=%lx\n",
        atomic_load(&tail_hits),atomic_load(&tail_invalid),atomic_load(&tail_patch),atomic_load(&tail_last));
    bm_msi_dump();
    EngineCtx *bsp=ctx_for_cpu(0);
    fprintf(stderr,"[BSP] work=%llu force=%llu host=%llu masked=%llu tpr=%x IF=%u irr/isr",
        (unsigned long long)hlt->bsp_work,(unsigned long long)hlt->bsp_force,
        (unsigned long long)hlt->bsp_host,(unsigned long long)hlt->bsp_local,
        (unsigned)bsp->apic_tpr,(unsigned)(bsp->rflags_sys>>9)&1);
    for(int w=0;w<8;w++) fprintf(stderr," %x/%x",bsp->apic_irr[w],bsp->apic_isr[w]);
    fprintf(stderr,"\n");
    bm_uhci_dump_stats();
    bm_hda_dump_stats();
    bm_svga3_pt_dump_stats();
    bm_vmware_bd_dump_stats();
    bm_uefi_x64_dump_stats();
}

/* Owned by the BSP. Join before S3 resets contexts or teardown frees devices. */
static int stats_stop_fd = -1;
static pthread_t stats_thread;

static void *stats_worker(void *unused) {
    (void)unused;
    linux_idle_worker();
    struct pollfd stop = { .fd = stats_stop_fd, .events = POLLIN };
    while (!g_done) {
        int rc = poll(&stop, 1, 2000);
        if (rc < 0 && errno == EINTR) continue;
        if (rc != 0 || g_done) break;
        heartbeat();
    }
    return NULL;
}

static void stats_start(void) {
    /* The serial console can take tens of ms per heartbeat, including
     * time with kernel interrupts masked. Keep verbose snapshots opt-in. */
    if (!getenv("CHIMERA_HEARTBEAT")) return;
    stats_stop_fd = eventfd(0, EFD_CLOEXEC);
    if (stats_stop_fd < 0) { perror("stats eventfd"); return; }
    int err = pthread_create(&stats_thread, NULL, stats_worker, NULL);
    if (err) {
        close(stats_stop_fd);
        stats_stop_fd = -1;
        fprintf(stderr, "stats worker: %s\n", strerror(err));
    }
}

static void stats_stop(void) {
    pthread_mutex_lock(&g_park_lock);
    unsigned count = park_count;
    pthread_mutex_unlock(&g_park_lock);
    for (unsigned i = 0; i < count; ++i)
        fprintf(stderr, "[cc-park] index=%u ring=%lu ack_us=%lu body_us=%lu park_us=%lu ms=%lu\n",
                i, park_log[i].ring, park_log[i].ack/1000, park_log[i].body/1000, park_log[i].park/1000,park_log[i].tick_ms);
    if (stats_stop_fd < 0) return;
    while (eventfd_write(stats_stop_fd, 1) && errno == EINTR) {}
    pthread_join(stats_thread, NULL);
    close(stats_stop_fd);
    stats_stop_fd = -1;
}

static uint64_t g_bochs_direct_gpa = 0;
static void sync_bochs_direct_lfb(void);
static void sync_ovmf_rom_direct(void);
static void sync_ovmf_vars_direct(void);

static void handle_hostcall(int cpu, EngineCtx *c, uint64_t code) {
    if (g_irq_fast && cpu >= 0 && cpu < CHIMERA_MAX_VCPUS &&
        (__atomic_load_n(&g_irq_fast->need_el0_mask, __ATOMIC_RELAXED) & (1U << (uint32_t)cpu))) {
        __atomic_fetch_and(&g_irq_fast->need_el0_mask, ~(1U << (uint32_t)cpu), __ATOMIC_ACQ_REL);
    }
    bool polled_here = false;
    if (cpu == 0) {
        if (code < 32) __atomic_store_n(&g_hc_counts[code], g_hc_counts[code]+1, 0);
        __atomic_store_n(&g_hb_tick, g_hb_tick+1, 0);
        uint64_t now = bm_pc_cntvct(), f = bm_pc_cntfrq();
        if (now - g_last_hb >= f * 2ULL) {
            g_last_hb = now;
            if (g_storage_mode == STORAGE_PROBE && storage_retry(false)) return;
        }
        bool need_poll = (__atomic_load_n(&g_input_dirty, __ATOMIC_ACQUIRE) != 0U) ||
                         (__atomic_load_n(&g_irq_dirty, __ATOMIC_ACQUIRE) != 0U);
        if (need_poll) {
            drain_and_poll_irqs(cpu);
            polled_here = true;
        }
    }

    switch (code) {
    case HC_TRANSLATE: {
        struct tr_exits *counts = &tr_exits[cpu];
        atomic_fetch_add_explicit(&counts->requests, 1, memory_order_relaxed);
        if (!c->cpl) atomic_fetch_add_explicit(&counts->kernel, 1, memory_order_relaxed);
        if (c->req_a[4]) atomic_fetch_add_explicit(&counts->single, 1, memory_order_relaxed);
        if (c->req_a[2]) atomic_fetch_add_explicit(&counts->site, 1, memory_order_relaxed);
        bool parked = false;
        uint64_t ep0 = __atomic_load_n(&g_park_epoch, __ATOMIC_ACQUIRE);
        uint32_t wm = 0;
        if ((c->efer & (1ULL << 10)) == 0) wm |= TR_WALK_LEGACY32;
        if (c->cr4 & (1ULL << 5)) wm |= TR_WALK_PAE;
        if (c->cr4 & (1ULL << 4)) wm |= TR_WALK_PSE;
        if (c->efer & (1ULL << 11)) wm |= TR_WALK_NXE;
        if (c->cr0 & 0xCULL) wm |= TR_WALK_FP_TRAP;
        if ((c->cr4 & (1ULL << 18)) && (c->xcr0 & 6ULL) == 6ULL) wm |= TR_WALK_AVX;
        TrResult r;
        bool post = false, cached = false;
        int view = (int32_t)c->req_a[0];
        uint64_t cr3 = c->req_a[5], rip = c->req_a[1];
        tr_set_irq_context(c->cpl == 0 && c->apic_tpr >= 32);
        tr_set_walk_mode(wm);
        for (;;) {
            if (__atomic_load_n(&g_park_req, __ATOMIC_ACQUIRE)) {
                parked = true;
                park_self(cpu);
            }
            // First execution in a kernel ISR/DPC or 64-bit user process burst can
            // require hundreds of translations. Prepare misses in TLS before taking
            // the global writer lock. Commit still validates the address space,
            // protection, generations and duplicate publication under lock.
            bool par_elig = !c->req_a[4] && !c->compat && !(wm & TR_WALK_LEGACY32) &&
                ((c->cpl == 0 && (rip >> 47) == 0x1ffff) ||
                 (c->cpl == 3 && (rip >> 47) == 0));
            bool prepared = par_elig &&
                tr_translate_try_prepare_unlocked(view,cr3,c->cpl,c->compat,rip);
            if (!prepared && !c->req_a[4] &&
                (!c->req_a[2] || (int32_t)c->req_a[3] == SVC_LOOKUP_MISS)) {
                tr_take(true);
                if (!__atomic_load_n(&g_park_req,__ATOMIC_ACQUIRE) &&
                    tr_cached(view,cr3,c->cpl,c->compat,rip,&r)) {
                    cached = true;
                    __atomic_fetch_add(&tr_reads,1,__ATOMIC_RELAXED);
                    break;
                }
                pthread_rwlock_unlock(&g_tr_lock);
            }
            tr_take(false);
            if (__atomic_load_n(&g_park_req, __ATOMIC_ACQUIRE)) {
                pthread_rwlock_unlock(&g_tr_lock);
                continue;
            }
            if (tr_needs_flush()) { pthread_rwlock_unlock(&g_tr_lock); flush_cc_smp(cpu); continue; }
            if (!prepared && !tr_translate_fast(view,cr3,c->cpl,c->compat,rip,c->req_a[4]!=0,&r)) {
                pthread_rwlock_unlock(&g_tr_lock);
                tr_translate_prepare();
                tr_take(false);
                if (__atomic_load_n(&g_park_req,__ATOMIC_ACQUIRE)) {
                    pthread_rwlock_unlock(&g_tr_lock);
                    continue;
                }
                prepared = true;
            }
            if (prepared) {
                // Bound optional slices to a 12 us target. Keep optional reclamation out of
                // fast cache hits and ISR/DPC bursts. ID allocation and parked flush retain
                // their mandatory reclamation barriers.
                if (c->cpl || c->apic_tpr < 32) tr_reclaim_cooperative(&tr_waiters);
                int status=tr_translate_commit(&r);
                if (status<=0) {
                    pthread_rwlock_unlock(&g_tr_lock);
                    if (status<0) flush_cc_smp(cpu);
                    continue;
                }
                post=true;
            }
            if (r.needs_flush) {
                pthread_rwlock_unlock(&g_tr_lock);
                flush_cc_smp(cpu);
                continue;
            }
            break;
        }
        uint64_t ep1 = __atomic_load_n(&g_park_epoch, __ATOMIC_ACQUIRE);
        if (r.fetch_fault_va != 0) {
            atomic_fetch_add_explicit(&counts->faults, 1, memory_order_relaxed);
            pthread_rwlock_unlock(&g_tr_lock);
            c->req_r[1] = r.fetch_fault_va + 1ULL;
            return;
        }
        if (r.unprotected != 0) {
            atomic_fetch_add_explicit(&counts->unprotected, 1, memory_order_relaxed);
            pthread_rwlock_unlock(&g_tr_lock);
            c->req_r[0] = 0; c->req_r[1] = 0; c->req_r[2] = (r.unprotected - 1ULL) | 1ULL; c->req_r[3] = 0; return;
        }
        c->req_r[0] = r.arm; c->req_r[1] = 0;
        c->req_r[2] = (r.frames[0] == ~0ULL) ? 0ULL : (r.frames[0] | 1ULL);
        c->req_r[3] = (r.frames[1] == ~0ULL) ? 0ULL : (r.frames[1] | 1ULL);
        if (!cached && !c->req_a[4]) {
            // A park can invalidate the source site. The target was resolved
            // under this lock and still needs a view entry after a retry.
            if (!parked && ep0 == ep1 && !r.flushed && c->req_a[2] &&
                (int32_t)c->req_a[3] != SVC_LOOKUP_MISS)
                tr_link(c->req_a[2], (int32_t)c->req_a[3], r.arm, r.key);
            tr_hash_insert(view, rip, r.arm);
            if (!post && r.frames[0] != ~0ULL)
                tr_hash_seed_frame_page(view, r.key, c->cpl, c->compat, rip, r.frames[0]);
        }
        pthread_rwlock_unlock(&g_tr_lock);
        if (post) tr_translate_post();
        return;
    }
    case HC_SMC:
        tr_take(false);
        if (c->req_a[1] == KILL_STORE && c->req_a[2] && c->req_a[2] <= 16 && c->req_a[3] != ~0U)
            c->req_r[0] = tr_smc_around_writer(c->req_a[0], c->req_a[2], c->req_a[3], c->req_a[4]);
        else
            tr_invalidate_frame_ex(c->req_a[0], (uint32_t)c->req_a[1], (uint32_t)c->req_a[2], (uint32_t)c->req_a[3]);
        if (c->cpl || c->apic_tpr < 32) tr_reclaim_cooperative(&tr_waiters);
        pthread_rwlock_unlock(&g_tr_lock);
        return;
    case HC_VIEW_INVALIDATE_VA:
        tr_take(false);
        tr_invalidate_view_va((int32_t)c->req_a[0], c->req_a[1], (uint32_t)c->req_a[2], c->req_a[3] != 0, c->req_a[4] != 0);
        if (c->cpl || c->apic_tpr < 32) tr_reclaim_cooperative(&tr_waiters);
        pthread_rwlock_unlock(&g_tr_lock);
        return;
    case HC_CALL_TAIL: {
        /* Unconditionally allow tr_lookup_tail() even when tr_needs_flush() is true:
         * p0_slot_full() flags full at 59 MiB specifically to reserve 2 MiB of tail
         * headroom (enforced internally by limit_end in tr_lookup_tail). Gating on
         * !tr_needs_flush() left hot loops trapping on HC_CALL_TAIL forever (44k/s)! */
        uint64_t site = c->req_a[0];
        tr_take(false);
        if (tr_tail_done(site)) {
            tail_hits++;
            pthread_rwlock_unlock(&g_tr_lock);
            return;
        }
        int status = tr_lookup_tail_ex(site, c->req_a[1]);
        if (status==TR_TAIL_INVALID) {tail_invalid++;tail_last=site;}
        if (status==TR_TAIL_PATCHED) {
            if (tr_tail_done(site)) tail_patch++;
            else {
                if (tail_invalid++ < 8)
                    fprintf(stderr,"[TAIL] unresolved site=%lx op=%08x target=%llx\n",site,
                        *(uint32_t *)(g_priv+(site-PRIV_VA)),(unsigned long long)c->req_a[1]);
                tail_last=site;
            }
        }
        pthread_rwlock_unlock(&g_tr_lock);
        if (status == TR_TAIL_EXHAUSTED_P0 || status == TR_TAIL_EXHAUSTED_P1) {
            /* Do NOT call flush_cc_smp() inline here: monitor.c:3002-3003 holds a raw
             * pre-lookup `hit` pointer across link_here()->HC_CALL_TAIL. Arm stop_requested
             * so exit_check() unspills FEX/T2/x87 and traps via HC_BOUNDARY at an exact x86
             * RIP boundary, where flush_cc_smp() + re-lookup is 100% safe. */
            if (status == TR_TAIL_EXHAUSTED_P1)
                __atomic_store_n(&g_deferred_full_flush_req, 1U, __ATOMIC_RELEASE);
            else
                __atomic_store_n(&g_deferred_flush_req, 1U, __ATOMIC_RELEASE);
            __atomic_store_n(&c->stop_requested, 1U, __ATOMIC_RELEASE);
        } else if (__atomic_load_n(&g_park_req, __ATOMIC_ACQUIRE)) {
            __atomic_store_n(&c->stop_requested, 1U, __ATOMIC_RELEASE);
        }
        return;
    }
    case HC_VIEW_FORGET:
        tr_take(false); tr_view_forget((int32_t)c->req_a[0]); pthread_rwlock_unlock(&g_tr_lock); return;
    case HC_VIEW_DROP:
        for (bool first = true; ; first = false) {
            tr_take(false);
            bool more = tr_view_drop_slice((int32_t)c->req_a[0], first);
            pthread_rwlock_unlock(&g_tr_lock);
            if (!more) return;
        }
    case HC_YIELD:
        /* Never park_self() here: c->elr (or translate_here()'s tr_arm) may point inside CC0/CC1,
         * and park_self() clears stop_requested. Propagate stop_requested so exit_check() parks cleanly. */
        if (__atomic_load_n(&g_park_req, __ATOMIC_ACQUIRE))
            __atomic_store_n(&c->stop_requested, 1U, __ATOMIC_RELEASE);
        sched_yield();
        return;
    case HC_APIC_ICR:
        handle_apic_icr(c, cpu, c->req_a[0]);
        return;
    case HC_IPI_KICK: {
        uint64_t km = c->req_a[0];
        for (int j = 0; j < g_ncpus; j++) if ((km & (1ULL << j)) && j != cpu) kick_cpu(j, cpu);
        return;
    }
    case HC_CPUID: {
        uint32_t leaf = (uint32_t)c->req_a[0], out[4] = {0};
        bm_pc_cpuid(leaf, (uint32_t)c->req_a[1], out);
        if (leaf == 0x1U) out[1] = (out[1] & 0x00FFFFFFU) | ((uint32_t)cpu << 24);
        else if (leaf == 0xBU) out[3] = (uint32_t)cpu;
        c->req_r[0] = out[0]; c->req_r[1] = out[1]; c->req_r[2] = out[2]; c->req_r[3] = out[3];
        return;
    }
    case HC_RDMSR: {
        uint64_t val = 0;
        pthread_mutex_lock(&g_dev_lock);
        bool ok = bm_pc_rdmsr((uint32_t)c->req_a[0], &val);
        pthread_mutex_unlock(&g_dev_lock);
        c->req_r[0] = val; c->req_r[1] = ok ? 0 : 1; return;
    }
    case HC_WRMSR: {
        pthread_mutex_lock(&g_dev_lock);
        uint32_t m = c->req_a[0];
        bool ok = bm_pc_wrmsr(m, c->req_a[1]);
        pthread_mutex_unlock(&g_dev_lock);
        c->req_r[1] = ok ? 0 : 1; return;
    }
    case HC_MMIO: {
        uint64_t gpa = c->req_a[0];
        int sz = (int)c->req_a[1];
        bool is_write = c->req_a[2] != 0;
        uint64_t val = c->req_a[3];
        if (c->req_a[2] == 3 || c->req_a[2] == 4) {
            bool wr = c->req_a[2] == 4;
            c->req_a[5] = 0;
            if (sz <= 0 || sz > 32) return;
            uint64_t usz = (uint64_t)sz;
            if (!wr && gpa >= BM_PFLASH_BASE && gpa <= (1ULL << 32) - usz &&
                bm_pflash_mmio_hit(gpa))
                c->req_a[5] = bm_pflash_array_read(gpa, c->req_r, (size_t)sz);
            else if (gpa < BM_PFLASH_BASE && (sz <= 8 || sz == 16 || sz == 32))
                c->req_a[5] = bm_bochs_vga_transfer(gpa, c->req_r, (unsigned)sz, wr);
            return;
        }
        if (c->req_a[2] <= 1 && sz > 0 && sz <= 8) {
            uint64_t usz = (uint64_t)sz;
            if (gpa >= BM_PFLASH_BASE && gpa <= (1ULL << 32) - usz &&
                bm_pflash_mmio_hit(gpa)) {
                if (is_write) {
                    bm_pflash_write(gpa, sz, val);
                    if (gpa >= 0xffc84000ULL) {
                        sync_ovmf_rom_direct();
                    } else if (bm_pflash_is_ovmf() && g_priv) {
                        uint64_t sec_gpa = gpa & ~0xFFFULL;
                        uint64_t sec_off = sec_gpa - BM_PFLASH_BASE;
                        if (sec_off + 4096ULL <= 0x84000ULL)
                            bm_pflash_vars_copy_sector(sec_gpa, g_priv + OFF_FW_ROM + sec_off);
                        sync_ovmf_vars_direct();
                    }
                } else {
                    c->req_r[0] = bm_pflash_read(gpa, sz);
                }
                return;
            }
            if (bm_bochs_vga_mmio_hit(gpa)) {
                if (is_write) bm_bochs_vga_mmio_write(gpa, sz, val);
                else c->req_r[0] = bm_bochs_vga_mmio_read(gpa, sz);
                return;
            }
        }
        if (c->req_a[2] == 2) {
            static unsigned seen;
            c->req_r[0] = bm_svga3_pt_store(gpa, &c->req_a[3], sz);
            if (__atomic_fetch_add(&seen, 1, __ATOMIC_RELAXED) < 4)
                fprintf(stderr, "[VRAM] gpa=%#llx bytes=%d ARM=%08x ack=%u\n",
                        (unsigned long long)gpa, sz, (unsigned)c->req_a[5], (unsigned)c->req_r[0]);
            return;
        }
        if (gpa >= 0xa0000 && gpa < 0xb0000 && bm_bios_vga_enabled()) {
            pthread_mutex_lock(&g_dev_lock);
            c->req_r[0] = bm_bios_vga_mem(gpa - 0xa0000, sz, is_write, val);
            pthread_mutex_unlock(&g_dev_lock);
            return;
        }
        if (bm_ahci_pt_active() ? bm_ahci_pt_mmio_hit(gpa) : bm_ahci_mmio_hit(gpa)) {
            pthread_mutex_lock(&g_ahci_lock);
            if (g_storage_mode == STORAGE_IDE) {
                if (!is_write) c->req_r[0] = UINT32_MAX;
                pthread_mutex_unlock(&g_ahci_lock);
                return;
            }
            bool first = !bm_ahci_pt_active();
            storage_claim(gpa - bm_ahci_bar5_addr(), is_write, sz, val);
            if (bm_ahci_pt_active()) {
                if (is_write) bm_ahci_pt_mmio_write(gpa, sz, val);
                else c->req_r[0] = bm_ahci_pt_mmio_read(gpa, sz);
                if (first)
                    fprintf(stderr, "[AHCI-PT] ACTIVE first %s gpa=%#llx size=%d value=%#llx hit=%d\n",
                            is_write ? "write" : "read", (unsigned long long)gpa, sz,
                            (unsigned long long)(is_write ? val : c->req_r[0]), bm_ahci_pt_mmio_hit(gpa));
                pthread_mutex_unlock(&g_ahci_lock);
                return;
            }
            uint64_t off = gpa - bm_ahci_bar5_addr();
            uint32_t prev_is = is_write ? bm_ahci_is() : 0U;
            bool prev_irq = is_write && bm_ahci_irq_pending();
            if (is_write) bm_ahci_mmio_write(gpa, sz, val);
            else c->req_r[0] = bm_ahci_mmio_read(gpa, sz);
            bool cur_irq = is_write && bm_ahci_irq_pending();
            uint32_t cur_is = cur_irq ? bm_ahci_is() : 0U;
            bool msi_retrig = false;
            if (cur_irq && bm_msi_enabled(2)) {
                /* AHCI 1.3 §10.7.2.1: edge-triggered single MSI must fire on 0->1,
                 * re-trigger when GHC.IS W1C leaves other ports pending, when a new
                 * port bit joins IS, or when PxCI completes while IS is non-zero. */
                if (!prev_irq) msi_retrig = true;
                else if ((off & ~3ULL) == 0x08ULL && (uint32_t)val != 0U) msi_retrig = true;
                else if ((cur_is & ~prev_is) != 0U) msi_retrig = true;
                else if (off >= 0x100ULL && ((off - 0x100ULL) % 0x80ULL) == 0x38ULL && (uint32_t)val != 0U) msi_retrig = true;
            }
            bool new_irq = is_write && ((!prev_irq && cur_irq) || msi_retrig);
            pthread_mutex_unlock(&g_ahci_lock);
            if (new_irq && !bm_msi_signal(2)) {
                if (cpu == 0) drain_and_poll_irqs(0);
                else irq_fast_notify();
            }
            return;
        }
        if (bm_svga3_pt_mmio_hit(gpa)) {
            /* Dispatched without g_dev_lock (SVGA3 manages internal synchronization & calls irq_fast_notify) */
            if (is_write) bm_svga3_pt_mmio_write(gpa, sz, val);
            else c->req_r[0] = bm_svga3_pt_mmio_read(gpa, sz);
            if (cpu == 0 && __atomic_load_n(&g_irq_dirty, __ATOMIC_ACQUIRE) != 0U)
                drain_and_poll_irqs(0);
            return;
        }
        if (bm_hda_mmio_hit(gpa)) {
            /* Dispatched without g_dev_lock (HDA locks internally via g_hda_mu & calls irq_fast_notify) */
            if (is_write) bm_hda_mmio_write(gpa, sz, val);
            else c->req_r[0] = bm_hda_mmio_read(gpa, sz);
            if (cpu == 0 && __atomic_load_n(&g_irq_dirty, __ATOMIC_ACQUIRE) != 0U)
                drain_and_poll_irqs(0);
            return;
        }
        uint64_t data4b=val;
        if (shadow_mmio(&bm_vmxnet3,gpa,sz,is_write,&data4b)||shadow_mmio(&bm_nvme,gpa,sz,is_write,&data4b)||shadow_mmio(&bm_xhci,gpa,sz,is_write,&data4b)){
            if(!is_write)c->req_r[0]=data4b;
            return;
        }
        if (bm_e1000_pt_mmio_hit(gpa)) {
            if (is_write) bm_e1000_pt_mmio_write(gpa, sz, val);
            else c->req_r[0] = bm_e1000_pt_mmio_read(gpa, sz);
            return;
        }
        if (!bm_vmxnet3.active && !bm_e1000_pt_active() && bm_e1000_mmio_hit(gpa)) {
            /* Dispatched without g_dev_lock (E1000 locks internally via g_e1000_mu & calls irq_fast_notify) */
            if (is_write) bm_e1000_mmio_write(gpa, sz, val);
            else c->req_r[0] = bm_e1000_mmio_read(gpa, sz);
            if (cpu == 0 && __atomic_load_n(&g_irq_dirty, __ATOMIC_ACQUIRE) != 0U)
                drain_and_poll_irqs(0);
            return;
        }
        pthread_mutex_lock(&g_dev_lock);
        if (is_write) bm_pc_mmio_write(gpa, sz, val);
        else c->req_r[0] = bm_pc_mmio_read(gpa, sz);
        pthread_mutex_unlock(&g_dev_lock);
        if (is_write && gpa == 0xFEC00010ULL) {
            if (cpu == 0 && __atomic_load_n(&g_irq_dirty, __ATOMIC_ACQUIRE) != 0U)
                drain_and_poll_irqs(0);
            else if (cpu != 0)
                irq_fast_notify();
        }
        return;
    }
    case HC_PORT: {
        uint16_t port = (uint16_t)c->req_a[0];
        int sz = (int)c->req_a[1];
        bool is_write = c->req_a[2] != 0;
        uint32_t val = (uint32_t)c->req_a[3];
        if (fw != FW_NATIVE && bm_fwcfg_io_hit(port)) {
            if (is_write) bm_fwcfg_io_write(port, sz, val);
            else c->req_r[0] = bm_fwcfg_io_read(port, sz);
            return;
        }
        if (fw != FW_NATIVE && bm_bochs_vga_io_hit(port)) {
            if (is_write) bm_bochs_vga_io_write(port, sz, val);
            else c->req_r[0] = bm_bochs_vga_io_read(port, sz);
            return;
        }
        if (fw != FW_NATIVE) {
            pthread_mutex_lock(&g_dev_lock);
            bool handled = is_write ? bm_piix4_io_write(&south, port, sz, val)
                                    : bm_piix4_io_read(&south, port, sz, &val);
            bool do_poff = south_poweroff_req;
            south_poweroff_req = false;
            pthread_mutex_unlock(&g_dev_lock);
            if (do_poff) {
                bm_host_ahci_flush(1);
                bm_host_system_reset(true);
            }
            if (handled) {
                if (!is_write) c->req_r[0] = val;
                return;
            }
        }
        if (is_write && storage_ide_port(port) && !bm_ide_enabled())
            storage_ide_probe(port);
        if (port == VMW_PORT_CMD || port == VMW_PORT_HB) {
            /* Do NOT hold g_dev_lock across bm_vmware_bd_handle(): blocking host
             * Fusion RPCI/TCLO/HB ioctls must not stall AHCI/E1000/UHCI/HDA on other vCPUs. */
            if (bm_vmware_bd_handle(c, port, sz, is_write)) return;
        }
        if (fw != FW_NATIVE && (port == 0x402 || port == 0xe9 || port == 0xf4)) {
            bool debugcon_on = (fw == FW_SEABIOS) || g_fw_debug || g_explicit_fw;
            if (is_write && port != 0xf4 && (port != 0x402 || debugcon_on)) {
                static char dbg_buf[256];
                static size_t dbg_len = 0;
                char ch = (char)(val & 255U);
                dbg_buf[dbg_len++] = ch;
                if (ch == '\n' || dbg_len >= sizeof(dbg_buf)) {
                    fwrite(dbg_buf, 1, dbg_len, stderr);
                    dbg_len = 0;
                }
            }
            if (!is_write) c->req_r[0] = (port == 0x402 && debugcon_on) ? 0xe9 : 0xff;
            return;
        }
        if (is_write) {
            if (port == 0xF4) {
                if (storage_retry(true)) return;
                if (!cpu && !bm_uefi_x64_ebs_done()) {
                    g_return_to_picker = true;
                    exit_status = c->x[0];
                    fprintf(stderr,
                            "[UEFI-X64] EFI image returned (status=0x%llx) -> returning to Boot Picker\n",
                            (unsigned long long)exit_status);
                }
                g_done = 1;
                return;
            }
            if (port == 0xE9) {
                if (sz == 4) {
                    if (bm_uefi_bios_drive()) { fb_console_putc((char)val); return; }
                    bm_uefi_x64_call(c, val);
                    if (!cpu && bm_uefi_x64_image_exited(&exit_status)) {
                        g_return_to_picker = true;
                        g_done = 1;
                    }
                } else
                    fb_console_putc((char)(val & 0xFF));
                return;
            }
            if (port == 0x64 && sz == 1 && (val & 0xFFU) == 0xFEU) {
                if (storage_retry(true)) return;
                bm_host_ahci_flush(1);
                bm_host_system_reset(false);
                return;
            }
        }
        if (port == 0xCF8) {
            if (is_write) bm_pc_set_pci_addr(val);
            else c->req_r[0] = bm_pc_pci_addr();
            return;
        }
        if (port >= 0xCFC && port <= 0xCFF) {
            uint32_t cf8 = bm_pc_pci_addr();
            if (cf8 & 0x80000000U) {
                uint8_t bus  = (uint8_t)((cf8 >> 16) & 0xFFU);
                uint8_t dev  = (uint8_t)((cf8 >> 11) & 0x1FU);
                uint8_t func = (uint8_t)((cf8 >> 8) & 0x07U);
                uint32_t reg = (cf8 & 0xFCU) + (uint32_t)(port - 0xCFCU);
                if (fw != FW_NATIVE && bm_piix4_pci_hit(bus, dev, func)) {
                    pthread_mutex_lock(&g_dev_lock);
                    if (is_write) {
                        bm_piix4_pci_write(&south, bus, dev, func, reg, sz, val);
                        sync_south_pm_fast_io();
                    } else c->req_r[0] = bm_piix4_pci_read(&south, bus, dev, func, reg, sz);
                    pthread_mutex_unlock(&g_dev_lock);
                    return;
                }
                if (bm_bochs_vga_pci_hit(bus, dev, func)) {
                    if (is_write) {
                        bm_bochs_vga_pci_write(reg, sz, val);
                        if (reg >= 0x10 && reg < 0x14) sync_bochs_direct_lfb();
                    } else c->req_r[0] = bm_bochs_vga_pci_read(reg, sz);
                    return;
                }
                if(!bus&&!func&&((dev==3&&bm_vmxnet3.active)||(dev==6&&bm_nvme.active)||(dev==7&&bm_xhci.active))){
                    Shadow *sh=dev==3?&bm_vmxnet3:dev==6?&bm_nvme:&bm_xhci;
                    unsigned data=shadow_cfg(sh,reg,sz,is_write,val);
                    if(!is_write)c->req_r[0]=data;
                    return;
                }
                if (!bus && reg>=0x80 && ((dev==2 && !func && g_storage_mode!=STORAGE_IDE && g_enable_ahci_pt) ||
                    (dev==3 && !func && bm_e1000_pt_active()) ||
                    (dev==4 && func==1 && bm_hda_pt_active()) ||
                    (dev==5 && !func && bm_svga3_pt_guest_visible()))) {
                    uint32_t data=val;
                    bool old=bm_msi_enabled(dev);
                    if (bm_msi_cfg(dev,reg,sz,is_write,&data)) {
                        if (!is_write) c->req_r[0]=data;
                        if (old && !bm_msi_enabled(dev)) irq_fast_notify();
                        else if (!old && bm_msi_enabled(dev) && dev==2 &&
                                 !bm_ahci_pt_active() && bm_ahci_irq_pending())
                            bm_msi_signal(2);
                        return;
                    }
                }
                if (bus == 0 && dev == 2 && func == 0) {
                    pthread_mutex_lock(&g_ahci_lock);
                    if (g_storage_mode == STORAGE_IDE) {
                        if (!is_write) c->req_r[0] = UINT32_MAX;
                    } else if (bm_ahci_pt_active()) {
                        if (is_write) bm_ahci_pt_pci_write(reg, sz, val);
                        else c->req_r[0] = bm_ahci_pt_pci_read(reg, sz);
                    } else {
                        if (!is_write && !reg && g_os_handoff && g_storage_mode == STORAGE_PROBE &&
                            !g_probe_pci_ahci_seen) {
                            g_probe_pci_ahci_seen = true;
                            g_probe_pci_ahci_ns = storage_ns();
                            fprintf(stderr, "[STORAGE-PROBE] PCI 0:2.0 scanned\n");
                        }
                        if (is_write) bm_ahci_pci_write(reg, sz, val);
                        else {
                            uint32_t cfg=bm_ahci_pci_read(reg, sz);
                            /* The PCI scan precedes the first BAR access and dynamic handoff. */
                            if (g_enable_ahci_pt && reg<=6 && reg+sz>6)
                                cfg |= 0x10u << (8*(6-reg));
                            if (g_enable_ahci_pt && reg==0x34) cfg |= 0x80;
                            c->req_r[0]=cfg;
                        }
                    }
                    pthread_mutex_unlock(&g_ahci_lock);
                    return;
                }
                if (bus == 0 && dev == 3 && func == 0) {
                    if (bm_e1000_pt_active()) {
                        if (is_write) bm_e1000_pt_pci_write(reg, sz, val);
                        else c->req_r[0] = bm_e1000_pt_pci_read(reg, sz);
                        return;
                    }
                    if (is_write) bm_e1000_pci_write(reg, sz, val);
                    else c->req_r[0] = bm_e1000_pci_read(reg, sz);
                    return;
                }
                if (bus == 0 && dev == 4 && func == 0) {
                    if (bm_xhci.active || !bm_uhci_ready()) {
                        if (!is_write) c->req_r[0] = UINT32_MAX;
                        return;
                    }
                    if (is_write) bm_uhci_pci_write(reg, sz, val);
                    else c->req_r[0] = bm_uhci_pci_read(reg, sz);
                    return;
                }
                if (bus == 0 && dev == 4 && func == 1) {
                    if (!bm_hda_ready()) {
                        if (!is_write) c->req_r[0] = UINT32_MAX;
                        return;
                    }
                    if (is_write) bm_hda_pci_write(reg, sz, val);
                    else c->req_r[0] = bm_hda_pci_read(reg, sz);
                    return;
                }
                if (bus == 0 && dev == BM_SVGA3_GUEST_DEV && func == 0 && bm_svga3_pt_guest_visible()) {
                    if (is_write) bm_svga3_pt_pci_write(bus, dev, func, reg, sz, val);
                    else c->req_r[0] = bm_svga3_pt_pci_read(bus, dev, func, reg, sz);
                    return;
                }
            }
            pthread_mutex_lock(&g_dev_lock);
            uint32_t result = bm_pc_pci_cfg_io_at(cf8, port, sz, is_write, val);
            pthread_mutex_unlock(&g_dev_lock);
            if (!is_write) c->req_r[0] = result;
            return;
        }
        if (bm_svga3_pt_io_hit(port)) {
            /* Dispatched without g_dev_lock: multi-MB MOB PT walks must never stall other vCPUs */
            if (is_write) bm_svga3_pt_io_write(port, sz, val);
            else c->req_r[0] = bm_svga3_pt_io_read(port, sz);
            if (cpu == 0 && !bm_msi_enabled(5) && __atomic_load_n(&g_irq_dirty, __ATOMIC_ACQUIRE) != 0U)
                deliver_irqs(0, sample_dev_irqs_only());
            return;
        }
        if (bm_uhci_io_hit(port)) {
            /* Dispatched without g_dev_lock (UHCI locks internally via g_uhci_mu) */
            if (is_write) {
                bm_uhci_io_write(port, sz, val);
                update_poll_interval();
            } else {
                c->req_r[0] = bm_uhci_io_read(port, sz);
            }
            if (is_write && bm_uhci_irq_pending()) {
                if (cpu == 0) deliver_irqs(0, sample_dev_irqs_only());
                else irq_fast_notify();
            }
            return;
        }
        if (bm_e1000_pt_io_hit(port)) {
            if (is_write) bm_e1000_pt_io_write(port, sz, val);
            else c->req_r[0] = bm_e1000_pt_io_read(port, sz);
            return;
        }
        if (!bm_vmxnet3.active && !bm_e1000_pt_active() && bm_e1000_io_hit(port)) {
            /* Dispatched without g_dev_lock (E1000 locks internally via g_e1000_mu & calls irq_fast_notify) */
            if (is_write) bm_e1000_io_write(port, sz, val);
            else c->req_r[0] = bm_e1000_io_read(port, sz);
            if (cpu == 0 && __atomic_load_n(&g_irq_dirty, __ATOMIC_ACQUIRE) != 0U)
                drain_and_poll_irqs(0);
            return;
        }
        if (is_write) {
            pthread_mutex_lock(&g_dev_lock);
            bm_pc_port_write(port, sz, val);
            pthread_mutex_unlock(&g_dev_lock);
        } else {
            pthread_mutex_lock(&g_dev_lock);
            c->req_r[0] = bm_pc_port_read(port, sz);
            pthread_mutex_unlock(&g_dev_lock);
        }
        return;
    }
    case HC_HLT: {
        uint64_t deadline = c->req_a[1];
        if (__atomic_load_n(&g_park_req, __ATOMIC_ACQUIRE)) { park_self(cpu); c->req_r[0] = ~0ULL; c->req_r[1] = 0; return; }
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if (cpu && irr_any(c)) { c->req_r[0] = ~0ULL; c->req_r[1] = 0; return; }
        /* Idle ceiling: 10 ms on cpu0 (crisp USB/HDA/SVGA3/net; driven <= 1 ms when RTC PIE/PIT/IRQ pending,
         * instant on g_input_dirty / g_irq_dirty via irq_fast_notify()); 20 ms on APs (woken by SIGUSR1 on IPI/IRQ). */
        uint64_t wait_us = (cpu == 0) ? 10000ULL : 20000ULL;
        if (cpu == 0) {
            if (!polled_here) {
                drain_and_poll_irqs(cpu);
            }
            if (irr_any(c)) { c->req_r[0] = ~0ULL; c->req_r[1] = 0; return; }
            if (__atomic_load_n(&g_input_dirty, __ATOMIC_ACQUIRE) ||
                __atomic_load_n(&g_irq_dirty, __ATOMIC_ACQUIRE)) {
                wait_us = 0;
            } else {
                uint32_t dev_mask = sample_dev_irqs_only();
                pthread_mutex_lock(&g_dev_lock);
                uint32_t tmr_us = bm_pc_next_timer_us_devs(dev_mask);
                pthread_mutex_unlock(&g_dev_lock);
                if (tmr_us < wait_us) wait_us = tmr_us;
            }
        }
        if (deadline) {
            uint64_t now = bm_pc_cntvct(), f = bm_pc_cntfrq();
            if (deadline > now) {
                uint64_t d = ((deadline - now) * 1000000ULL) / f;
                if (d < wait_us) wait_us = d;
            } else wait_us = 0;
        }
        uint64_t seq = linux_wake_seq_cpu(cpu);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if (wait_us && !g_done && !__atomic_load_n(&g_park_req, __ATOMIC_ACQUIRE) &&
            (!cpu || !__atomic_load_n(&g_ap_reset_req[cpu], __ATOMIC_ACQUIRE)) &&
            !irr_any(c) && !__atomic_load_n(&c->stop_requested, __ATOMIC_ACQUIRE) &&
            (cpu != 0 || (!__atomic_load_n(&g_input_dirty, __ATOMIC_ACQUIRE) &&
                          !__atomic_load_n(&g_irq_dirty, __ATOMIC_SEQ_CST))))
            linux_wait_idle_cpu_us_seq(cpu, wait_us, seq);
        c->req_r[0] = ~0ULL; c->req_r[1] = 0;
        return;
    }
    case HC_PARK:
        __atomic_store_n(&c->stop_requested, 0U, __ATOMIC_RELEASE);
        c->req_r[0] = c->req_a[0];
        if (__atomic_load_n(&g_park_req, __ATOMIC_ACQUIRE)) park_self(cpu);
        return;
    case HC_BOUNDARY:
        __atomic_store_n(&c->stop_requested, 0U, __ATOMIC_RELEASE);
        c->req_r[0] = c->req_a[0];
        if (__atomic_load_n(&g_park_req, __ATOMIC_ACQUIRE)) {
            park_self(cpu);
        } else if (__atomic_load_n(&g_deferred_flush_req, __ATOMIC_ACQUIRE) ||
                   __atomic_load_n(&g_deferred_full_flush_req, __ATOMIC_ACQUIRE)) {
            flush_cc_smp(cpu);
        }
        return;
    case HC_IRQ:
        /* Never park_self() here: c->elr may still point inside CC0/CC1.
         * Propagate stop_requested so mon_irq()->exit_check() parks cleanly at an x86 boundary. */
        if (__atomic_load_n(&g_park_req, __ATOMIC_ACQUIRE))
            __atomic_store_n(&c->stop_requested, 1U, __ATOMIC_RELEASE);
        if (cpu == 0 && !polled_here) {
            drain_and_poll_irqs(cpu);
        }
        c->req_r[0] = ~0ULL;
        return;
    case HC_APIC_EOI:
    case HC_CODE_FETCH_RETRY:
        if (__atomic_load_n(&g_park_req, __ATOMIC_ACQUIRE))
            __atomic_store_n(&c->stop_requested, 1U, __ATOMIC_RELEASE);
        return;
    case HC_DEBUG: {
        if (c->req_a[0] == 0x564558) {
            static _Atomic bool logged;
            if (!atomic_exchange(&logged, true)) {
                const unsigned char *bytes = (const unsigned char *)&c->req_a[3];
                fprintf(stderr, "[VEX-UNIMPL] rip=%llx bytes=", (unsigned long long)c->req_a[1]);
                for (unsigned j = 0; j < c->req_a[2] && j < 15; ++j)
                    fprintf(stderr, "%02x", bytes[j]);
                fputc('\n', stderr);
            }
            return;
        }
        uint64_t n = (cpu >= 0 && cpu < CHIMERA_MAX_VCPUS) ? g_dbg_cnt[cpu]++ : 0;
        if (n < 32ULL || (n & 1023ULL) == 0ULL) {
            uint32_t vec = (uint32_t)(c->req_a[2] & 0xFFFFFFFFULL);
            uint32_t err = (uint32_t)(c->req_a[2] >> 32);
            bool is_untr = (c->req_a[0] & 0xFFFFFFFFFFFF0000ULL) == 0xFFFF0000ULL;
            char wbuf[384];
            if (is_untr) {
                const char *why = tr_stop_reason((uint32_t)(c->req_a[0] & 0xFFFFULL));
                snprintf(wbuf, sizeof(wbuf),
                         "[MON WARN] cpu=%d n=%llu a0=0x%llx why=\"%s\" a1=0x%llx vec=%u err=0x%x a3=0x%llx elr=0x%llx cr3=0x%llx\n",
                         cpu, (unsigned long long)(n + 1ULL),
                         (unsigned long long)c->req_a[0], why ? why : "?",
                         (unsigned long long)c->req_a[1],
                         vec, err, (unsigned long long)c->req_a[3],
                         (unsigned long long)c->elr, (unsigned long long)c->cr3);
                fb_console_puts(wbuf);
                dump_x86_bytes("[MON WARN]", c->cr3, c->req_a[1]);
            } else {
                snprintf(wbuf, sizeof(wbuf),
                         "[MON WARN] cpu=%d n=%llu a0=0x%llx a1=0x%llx vec=%u err=0x%x a3=0x%llx elr=0x%llx cr3=0x%llx\n",
                         cpu, (unsigned long long)(n + 1ULL),
                         (unsigned long long)c->req_a[0], (unsigned long long)c->req_a[1],
                         vec, err, (unsigned long long)c->req_a[3],
                         (unsigned long long)c->elr, (unsigned long long)c->cr3);
                fb_console_puts(wbuf);
            }
        }
        return;
    }
    case HC_STOP:
    case HC_FALLBACK: {
        char detail[768];
        int dn = snprintf(detail, sizeof(detail),
                          "cpu=%d code=%llu reason=%llu\na1=0x%llx a2=0x%llx a3=0x%llx a4=0x%llx\nelr=0x%llx cr3=0x%llx idtr=0x%llx/%u",
                          cpu, (unsigned long long)code, (unsigned long long)c->req_a[0],
                          (unsigned long long)c->req_a[1], (unsigned long long)c->req_a[2],
                          (unsigned long long)c->req_a[3], (unsigned long long)c->req_a[4],
                          (unsigned long long)c->elr, (unsigned long long)c->cr3,
                          (unsigned long long)c->idtr_base, (unsigned)c->idtr_limit);
        if (c->req_a[0] == STOP_UNTRANSLATED && dn > 0 && (size_t)dn < sizeof(detail)) {
            const char *why = tr_stop_reason((uint32_t)c->req_a[2]);
            dn += snprintf(detail + dn, sizeof(detail) - (size_t)dn, "\nwhy=\"%s\"", why ? why : "?");
            if (g_ram && g_ram_size > 0 && dn > 0 && (size_t)dn < sizeof(detail)) {
                dn += snprintf(detail + dn, sizeof(detail) - (size_t)dn, "\nbytes:");
                for (int i = 0; i < 16 && dn > 0 && (size_t)dn + 4 < sizeof(detail); i++) {
                    uint64_t gpa = bm_engine_gva_to_gpa(c->cr3, c->req_a[1] + (uint64_t)i);
                    if (gpa == ~0ULL || !bm_span(gpa, 1, g_ram_size)) break;
                    dn += snprintf(detail + dn, sizeof(detail) - (size_t)dn, " %02x", g_ram[gpa]);
                }
            }
        }
        fprintf(stderr, "[STOP] cpu=%d code=%llu reason=%llu a1=0x%llx a2=0x%llx a3=0x%llx a4=0x%llx elr=0x%llx cr3=0x%llx idtr=0x%llx/%u\n",
                cpu, (unsigned long long)code, (unsigned long long)c->req_a[0],
                (unsigned long long)c->req_a[1], (unsigned long long)c->req_a[2],
                (unsigned long long)c->req_a[3], (unsigned long long)c->req_a[4],
                (unsigned long long)c->elr, (unsigned long long)c->cr3,
                (unsigned long long)c->idtr_base, (unsigned)c->idtr_limit);
        if (c->req_a[0] == STOP_UNSUPPORTED && (c->req_a[2] == 3 || c->req_a[2] == 5 || c->req_a[2] == 4)) {
            uint64_t off = c->elr - PRIV_VA;
            if (off - OFF_CC < CC_SIZE || off - OFF_CC2 < CC_SIZE)
                fprintf(stderr, "[STOP] fault ARM=%08x\n", *(uint32_t *)(g_priv + off));
            dump_x86_bytes("[STOP]", c->cr3, c->req_a[1]);
        }
        if (c->req_a[0] == STOP_UNTRANSLATED) {
            const char *why = tr_stop_reason((uint32_t)c->req_a[2]);
            fprintf(stderr, "[STOP] why=\"%s\"\n", why ? why : "?");
            dump_x86_bytes("[STOP]", c->cr3, c->req_a[1]);
        }
        bm_pc_dump_stats();
        bm_ahci_dump_stats();
        bm_uefi_x64_dump_stats();
        if (storage_retry(true)) return;
        fb_console_show_error_screen(code == HC_FALLBACK ? "VMM FALLBACK STOP" : "VMM FATAL STOP", detail);
        g_fatal_err = 1;
        g_done = 1;
        wake_everyone();
        return;
    }
    default:
        fprintf(stderr, "[HC] unhandled code=%llu cpu=%d\n", (unsigned long long)code, cpu);
        return;
    }
}

static bool g_ovmf_rom_direct = false;
static bool g_ovmf_vars_direct = false;

static void sync_ovmf_rom_direct(void) {
    if (!bm_pflash_is_ovmf() || !g_priv) return;
    const uint64_t lo = 0xffc84000ULL;
    const size_t pages = (size_t)(((1ULL << 32) - lo) >> 12);
    bool want = bm_pflash_code_is_array();
    if (want == g_ovmf_rom_direct) return;
    uint8_t flags = want ? (PI_CODE | PI_DIRECT) : PI_CODE;
    memset(g_priv + OFF_PAGEINFO + (lo >> 12), flags, pages);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    g_ovmf_rom_direct = want;
}

static void sync_ovmf_vars_direct(void) {
    if (!bm_pflash_is_ovmf() || !g_priv) return;
    const uint64_t lo = BM_PFLASH_BASE;
    const size_t pages = 0x84000U >> 12;
    bool want = bm_pflash_vars_is_array();
    if (want == g_ovmf_vars_direct) return;
    uint8_t flags = want ? (PI_CODE | PI_DIRECT) : 0;
    memset(g_priv + OFF_PAGEINFO + (lo >> 12), flags, pages);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    g_ovmf_vars_direct = want;
}

static bool bind_reset_rom(void) {
    const uint64_t lo = bm_pflash_is_ovmf() ? 0xffc84000ULL : 0xfffc0000ULL;
    size_t len = 0;
    const uint8_t *p = bm_pflash_code_ptr(lo, &len);
    if (!p || len != (1ULL << 32) - lo) return false;
    volatile uint64_t *bm_env = (volatile uint64_t *)(g_priv + OFF_MON_DATA + 0x82000ULL);
    if (bm_pflash_is_ovmf() && BM_PFLASH_SIZE <= FW_ROM_MAX_BYTES && g_info.priv_pa) {
        size_t vars_len = 0;
        const uint8_t *vp = bm_pflash_vars_data(&vars_len);
        if (vp && vars_len == 0x84000U)
            memcpy(g_priv + OFF_FW_ROM, vp, vars_len);
        else
            memset(g_priv + OFF_FW_ROM, 0xff, 0x84000U);
        memcpy(g_priv + OFF_FW_ROM + 0x84000U, p, len);
        bm_env[12] = BM_PFLASH_BASE;             /* rom_gpa (0xFFC00000, 4 MiB VARS+CODE) */
        bm_env[13] = g_info.priv_pa + OFF_FW_ROM; /* rom_pa */
        bm_env[14] = BM_PFLASH_SIZE;             /* rom_size (4 MiB) */
        bm_env[15] = (!g_fw_debug && !g_explicit_fw) ? 1ULL : 0ULL; /* debugcon_silent */
        __atomic_thread_fence(__ATOMIC_RELEASE);
        g_ovmf_rom_direct = false;
        g_ovmf_vars_direct = false;
        sync_ovmf_rom_direct();
        sync_ovmf_vars_direct();
    } else {
        bm_env[14] = 0;
        bm_env[15] = 0;
        __atomic_thread_fence(__ATOMIC_RELEASE);
        g_ovmf_rom_direct = false;
        g_ovmf_vars_direct = false;
        memset(g_priv + OFF_PAGEINFO + (lo >> 12), PI_CODE, len >> 12);
    }
    tr_bind_xip(p, lo);
    return true;
}

static void install_bios_cpu(EngineCtx *c0, BmBiosCpu state) {
    for (int i = 0; i < 8; i++)
        c0->x[i] = state.r[i];
    for (int i = 8; i < 16; i++) c0->x[i] = 0;
    c0->elr = c0->req_a[0] = state.ip;
    c0->cr0 = state.cr[0];
    c0->cr2 = state.cr[2];
    c0->cr3 = state.cr[3];
    c0->cr4 = state.cr[4];
    c0->efer = state.efer;
    c0->xcr0 = state.xcr0;
    c0->gdtr_base = state.gdt;
    c0->gdtr_limit = state.gl;
    c0->idtr_base = state.idt;
    c0->idtr_limit = state.il;
    for (int i = 0; i < 6; i++)
        c0->seg_sel[i] = state.s[i].sel;
    c0->x[R_FS] = state.s[4].base;
    c0->x[R_GS] = state.s[5].base;
    c0->ldtr = state.s[6].sel;
    c0->ldt_base = state.s[6].base;
    c0->ldt_limit = state.s[6].limit;
    c0->tr = state.s[7].sel;
    c0->tss_base = state.s[7].base;
    c0->tss_limit = state.s[7].limit;
    for (int i = 0; i < 8; i++)
        c0->dr[i] = state.dr[i];
    c0->apic_base = state.apic & ~4095ULL;
    c0->fcw = state.fcw;
    c0->fsw = state.fsw;
    uint32_t flags = state.f;
    c0->df = flags & 1024 ? -1 : 1;
    c0->rflags_sys = flags & ~0xcd5u;
    c0->x[R_PF] = !(flags & 4);
    c0->x[R_AF] = flags & 16;
    c0->spsr = ((flags & 128u) << 24) | ((flags & 64u) << 24) | ((~flags & 1u) << 29) |
               ((flags & 2048u) << 17);
}

// Linux poll uses a monotonic relative timeout. Recompute remaining time
// across SIGUSR1, which may still arrive from a live passthrough device.
static bool wait_s3_input(void) {
    struct termios saved, raw;
    bool tty = tcgetattr(STDIN_FILENO, &saved) == 0;
    if (tty) {
        raw = saved;
        raw.c_lflag &= ~(ICANON | ECHO);
        raw.c_cc[VMIN] = 1;
        raw.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    }
    struct pollfd p[] = {{wake_pipe[0], POLLIN, 0}, {tty ? STDIN_FILENO : -1, POLLIN, 0}};
    uint64_t start = storage_ns();
    bool ok = false;
    while (!g_done) {
        int ms = -1;
        if (autowake_ms > 0) {
            uint64_t elapsed = (storage_ns() - start) / 1000000;
            if (elapsed >= (unsigned)autowake_ms) { ok = true; break; }
            ms = autowake_ms - (int)elapsed;
        }
        int rc = poll(p, 2, ms);
        if (rc < 0 && errno == EINTR) continue;
        if (rc <= 0) { ok = rc == 0; break; }
        char ch;
        if (p[0].revents & POLLIN || ((p[1].revents & POLLIN) && read(0,&ch,1) == 1)) {
            ok = true;
            break;
        }
        p[1].fd = -1;
    }
    if (tty) tcsetattr(STDIN_FILENO, TCSANOW, &saved);
    return ok;
}

// A full translation flush alone leaves EL1 shadow PTEs and PI_PT marks
// on frames which Windows reuses as ordinary data during S3 resume.
// Only reset private monitor memory. Keep guest RAM and device DMA intact.
static bool reset_monitor_views(bool bios) {
    // No monitor users remain. SETUP_MON rewinds pt_cursor and clears
    // the per-CPU resume state so the next RUN starts at mon_init.
    hv_reset();
    tr_flush_parked(true);
    memset(g_priv + OFF_PT, 0, OFF_PAGEINFO - OFF_PT);
    memset(g_priv + OFF_PAGEINFO, PI_RAM, bm_low(g_ram_size) >> 12);
    if (bm_high(g_ram_size))
        memset(g_priv + OFF_PAGEINFO + (BM_HIGH_RAM_BASE >> 12), PI_RAM, bm_high(g_ram_size) >> 12);
    if (bios) memset(g_priv + OFF_PAGEINFO + 0xa0, 0, 16);
    memset(g_priv + OFF_PAGEINFO + (FB_GPA >> 12), fw == FW_NATIVE ? PI_DIRECT : 0,
           (g_info.fb_size + 4095ULL) >> 12);
    if (fw != FW_NATIVE) (void)bind_reset_rom();
    memcpy(g_priv + OFF_MON_DATA, monitor_initial, sizeof monitor_initial);
    memset(g_priv + OFF_HASH, 0, OFF_STUBS2 - OFF_HASH);
    memset(g_priv + OFF_MON_CPU, 0, CTX_SLOT * g_ncpus);
    memset(g_priv + OFF_FEX_L1, 0, FEX_L1_BYTES * g_ncpus);
    for (int i = 0; i < g_ncpus; i++)
        *ctx_for_cpu(i) = initial_cpu[i];
    if (ioctl(g_dev_fd, CHIMERA_IOC_SETUP_MON, &setup) != 0) return false;
    if (fw != FW_NATIVE) {
        g_bochs_direct_gpa = 0;
        sync_bochs_direct_lfb();
    }
    return true;
}

static bool suspend_bsp(EngineCtx *c0) {
    char buf[64];
    while (read(wake_pipe[0], buf, sizeof buf) > 0) {}
    pthread_mutex_lock(&g_park_lock);
    g_s3_sleeping = true;
    pthread_mutex_unlock(&g_park_lock);
    // Retire AP threads at hostcall boundaries. No stale RUN frame may
    // resume after reset. wake_ap creates fresh threads on the next SIPI.
    flush_cc_smp(0);
    for (int i = 1; i < g_ncpus; ++i) {
        if (g_vcpu_th_ready[i]) {
            pthread_join(g_vcpu_th[i], NULL);
            g_vcpu_th_ready[i] = 0;
        }
    }
    for (int i = 1; i < 8; ++i) bm_host_ahci_flush(i);
    uint8_t *facs = g_ram + bm_uefi_facs_address();
    uint32_t w32;
    uint64_t w64;
    memcpy(&w32, facs + 12, 4);
    memcpy(&w64, facs + 24, 8);
    fprintf(stderr, "[ACPI-S3] Suspended wake32=0x%x wake64=0x%llx (waiting for input/power/serial wake)\n",
            w32, (unsigned long long)w64);
    bm_svga3_pt_suspend();
    if (!wait_s3_input()) return false;
    bm_svga3_pt_resume();
    pthread_mutex_lock(&g_dev_lock);
    bm_pc_signal_s3_wake();
    unsigned sts = bm_pc_port_read(0x600, 2);
    pthread_mutex_unlock(&g_dev_lock);
    uint64_t old_cr3 = c0->cr3;
    if (!reset_monitor_views(g_bios_boot)) return false;
    for (uint32_t i = 0; i < (unsigned)g_ncpus; ++i) {
        if (ioctl(g_dev_fd, CHIMERA_IOC_RESET_CPU, &i)) return false;
    }
    if (w64 && bm_span(w64, 1, g_ram_size)) {
        c0->cr3 = old_cr3;
        c0->seg_sel[1] = 8;
        c0->rflags_sys = 2;
        c0->elr = c0->req_a[0] = w64;
    } else {
        BmBiosCpu state;
        if (bm_bios_csm_wake_s3(g_ram, g_ram_size, w32, &state) != BIOS_HANDOFF_LONG64)
            return false;
        c0->avx_active = 0;
        memset(c0->ymm_hi, 0, sizeof(c0->ymm_hi));
        install_bios_cpu(c0, state);
    }
    g_s3_sleeping = false;
    fprintf(stderr, "[ACPI-S3] Resumed -> LM cr3=0x%llx rip=0x%llx pm1_sts=0x%x\n",
            (unsigned long long)c0->cr3, (unsigned long long)c0->elr, sts);
    return true;
}

static bool resume_efi32(EngineCtx *ctx) {
    if (!g_os_handoff || g_bios_boot || !ctx->compat || ctx->cpl ||
        ctx->req_a[0] != STOP_UNSUPPORTED || ctx->req_a[2] != 10 ||
        (ctx->req_a[3] & 0x80000001) != 1 || ctx->req_a[1] > UINT32_MAX ||
        ctx->gdtr_base > UINT32_MAX || ctx->cr3 > UINT32_MAX) return false;
    for (int i = 1; i < g_ncpus; i++)
        if (__atomic_load_n(&g_vcpu_th_ready[i], __ATOMIC_ACQUIRE)) return false;
    BmBiosCpu state = {.ip = ctx->req_a[1], .gdt = ctx->gdtr_base, .gl = ctx->gdtr_limit,
        .idt = ctx->idtr_base, .il = ctx->idtr_limit, .efer = ctx->efer,
        .apic = ctx->apic_base | 0x900, .fcw = ctx->fcw, .fsw = ctx->fsw,
        .xcr0 = ctx->xcr0, .cr = {ctx->cr0, 0, ctx->cr2, ctx->cr3, ctx->cr4}};
    state.f = ctx->rflags_sys | (ctx->df == -1 ? 1024 : 0) |
        ((ctx->spsr >> 24) & 192) | ((~ctx->spsr >> 29) & 1) |
        ((ctx->spsr >> 17) & 2048) | (ctx->x[R_AF] & 16) |
        (__builtin_parity((unsigned char)ctx->x[R_PF]) ? 0 : 4);
    for (int i = 0; i < 8; i++) {
        state.r[i] = ctx->x[i];
        state.dr[i] = ctx->dr[i];
        if (i < 6) state.s[i].sel = ctx->seg_sel[i];
    }
    fprintf(stderr, "[EFI32] paging transition at %x\n", state.ip);
    if (!bm_csm_resume32(g_ram, g_ram_size, &state)) return false;
    if (!reset_monitor_views(false)) return false;
    uint32_t bsp = 0;
    if (ioctl(g_dev_fd, CHIMERA_IOC_RESET_CPU, &bsp)) return false;
    install_bios_cpu(ctx, state);
    fprintf(stderr, "[EFI32] LONG64 rip=%x cr3=%x efer=%llx\n", state.ip, state.cr[3],
            (unsigned long long)state.efer);
    return true;
}

// Linux sched_attr v0. linux/sched/types.h redeclares libc's sched_param.
// A short EEVDF request gives a waking runner an earlier deadline when
// it shares a CPU with a compiler or device thread. Retain CFS weights.
static int runner_priority(int *slice_rc) {
#ifdef SYS_sched_setattr
    struct {
        uint32_t size, policy;
        uint64_t flags;
        int32_t nice;
        uint32_t priority;
        uint64_t runtime, deadline, period;
    } attr = {.size=sizeof attr, .policy=SCHED_OTHER, .nice=-6, .runtime=100000};
    _Static_assert(sizeof attr == 48, "sched_attr v0");
    *slice_rc = syscall(SYS_sched_setattr,0,&attr,0);
    if (!*slice_rc) return 0;
#endif
    return setpriority(PRIO_PROCESS,0,-6);
}

static void *vcpu_thread(void *arg) {
    int cpu = (int)(uintptr_t)arg;
    bm_svga3_selector_cpu((unsigned)cpu);
    int host_cpu = linux_vcpu_host_cpu(g_topology, cpu);
    int rc = linux_pin_host_cpu(host_cpu);
    // Linux applies nice per thread. Leave the IRQ/audio RT classes alone.
    int slice_rc = -1;
    int prio = rc ? -1 : runner_priority(&slice_rc);
    fprintf(stderr, "[AFFINITY] vCPU %d host %d rc=%d priority_rc=%d slice_rc=%d\n",
            cpu, host_cpu, rc, prio, slice_rc);
    if (rc && g_topology.first_guest_host_cpu) {
        /* Never run guest code on the inherited housekeeping mask. */
        g_fatal_err = g_done = 1;
        wake_everyone();
        goto exited;
    }
    EngineCtx *c = ctx_for_cpu(cpu);

    if (cpu > 0) {
        while (!g_done && !g_s3_sleeping && !__atomic_load_n(&g_ap_reset_req[cpu], __ATOMIC_ACQUIRE)) {
            uint64_t seq = linux_wake_seq_cpu(cpu);
            if (__atomic_load_n(&g_ap_sipi_pending[cpu], __ATOMIC_ACQUIRE)) break;
            linux_wait_idle_cpu_us_seq(cpu, 20000, seq);
        }
        if (g_s3_sleeping || __atomic_load_n(&g_ap_reset_req[cpu], __ATOMIC_ACQUIRE)) goto exited;
        if (g_done) goto exited;
        c->xcr0 = 1;
        c->avx_active = 0;
        memset(c->ymm_hi, 0, sizeof(c->ymm_hi));
        uint64_t start_gpa = (uint64_t)g_ap_sipi_vec[cpu] << 12;
        BmBiosCpu state;
        int transition = bm_csm_sipi(g_ram, g_ram_size, start_gpa, &state, (unsigned)cpu, ap_cancelled);
        if (transition == BIOS_AP_CANCELLED || ap_cancelled((unsigned)cpu)) goto exited;
        if (transition == BIOS_AP_PARKED) {
            fprintf(stderr, "[SMP] AP%d parked before LM %04x:%x\n",
                    cpu, state.s[1].sel, state.ip);
            while (!ap_cancelled((unsigned)cpu)) {
                uint64_t seq = linux_wake_seq_cpu(cpu);
                if (!ap_cancelled((unsigned)cpu)) linux_wait_idle_cpu_us_seq(cpu, 20000, seq);
            }
            goto exited;
        }
        if (transition != BIOS_HANDOFF_LONG64) {
            fprintf(stderr, "[SMP] AP%d SIPI trampoline failed gpa=0x%llx\n",
                    cpu, (unsigned long long)start_gpa);
            g_fatal_err = g_done = 1;
            wake_everyone();
            goto exited;
        }
        install_bios_cpu(c, state);
        fprintf(stderr, "[SMP] AP%d SIPI->LM cr3=0x%llx rip=0x%llx\n",
                cpu, (unsigned long long)c->cr3, (unsigned long long)c->elr);
        /* Publish only after successful startup. A concurrent epoch may already
         * have skipped this CPU, so join its park before entering guest code. */
        pthread_mutex_lock(&g_park_lock);
        __atomic_store_n(&g_ap_started[cpu], 1U, __ATOMIC_RELEASE);
        pthread_mutex_unlock(&g_park_lock);
        park_self(cpu);
    }

    struct chimera_run run;
    memset(&run, 0, sizeof(run));
    run.cpu_id = (uint32_t)cpu;
    if (!cpu) stats_start();
    while (!g_done && (!cpu || (!g_s3_sleeping && !__atomic_load_n(&g_ap_reset_req[cpu], __ATOMIC_ACQUIRE)))) {
        if (ioctl(g_dev_fd, CHIMERA_IOC_RUN, &run) != 0) {
            if (errno == EINTR) continue;
            char detail[192];
            snprintf(detail, sizeof(detail), "[vCPU %d] CHIMERA_IOC_RUN failed: %s", cpu, strerror(errno));
            fb_console_show_error_screen("VMM IOCTL RUN FAILED", detail);
            g_fatal_err = 1;
            g_done = 1;
            wake_everyone();
            break;
        }
        if (cpu && __atomic_load_n(&g_ap_reset_req[cpu], __ATOMIC_ACQUIRE)) break;
        if (!cpu && fw == FW_NATIVE && run.exit_code == HC_STOP && resume_efi32(c)) continue;
        handle_hostcall(cpu, c, run.exit_code);
        if (!cpu && s3_requested) {
            s3_requested = false;
            stats_stop();
            if (!suspend_bsp(c)) {
                fprintf(stderr, "[ACPI-S3] resume failed\n");
                g_fatal_err = g_done = 1;
            } else if (!g_done) stats_start();
        }
        if (!cpu && kernel_hlt && (run.exit_code == HC_IRQ || run.exit_code == HC_HLT ||
                                   run.exit_code == HC_PORT || !hlt->bsp_next_timer_tick)) {
            uint64_t now = bm_pc_cntvct();
            pthread_mutex_lock(&g_dev_lock);
            uint32_t us = bm_pc_next_timer_us_devs(0);
            pthread_mutex_unlock(&g_dev_lock);
            hlt->bsp_next_timer_tick = now + us * bm_pc_cntfrq() / 1000000ULL;
            if (run.exit_code == HC_IRQ || run.exit_code == HC_HLT) g_irq_fast->last_el0_tick[0] = now;
        }
        if (g_done) wake_everyone();
    }
exited:
    if (!cpu) {
        stats_stop();
        pthread_mutex_lock(&bsp_signal_lock);
        __atomic_store_n(&g_vcpu_th_ready[0], 0U, __ATOMIC_RELEASE);
        pthread_mutex_unlock(&bsp_signal_lock);
    }
    pthread_mutex_lock(&g_park_lock);
    __atomic_store_n(&g_ap_started[cpu], 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&g_ap_sipi_pending[cpu], 0U, __ATOMIC_RELEASE);
    pthread_cond_signal(&g_park_ack_cv);
    pthread_cond_broadcast(&g_park_cv);
    pthread_mutex_unlock(&g_park_lock);
    return NULL;
}


static void parse_cmdline_flags(int argc, char **argv, const char **disk_out, const char **net_out) {
    long requested = 0;
    *disk_out = NULL; *net_out = NULL;
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "--fw=", 5)) { fw = parse_firmware(argv[i] + 5); g_explicit_fw = true; }
        else if (!strcmp(argv[i], "--fw")) { fw = parse_firmware(++i < argc ? argv[i] : NULL); g_explicit_fw = true; }
        else if (!strcmp(argv[i], "--cpus") && i + 1 < argc) requested = strtol(argv[++i], NULL, 10);
        else if (!strcmp(argv[i], "--t2")) g_enable_t2 = true;
        else if (!strcmp(argv[i], "--no-avx2")) avx2 = false;
        else if (!strcmp(argv[i], "--avx2")) avx2 = true;
        else if (!strcmp(argv[i], "--no-hugepage")) hugepage = false;
        else if (!strcmp(argv[i], "--hugepage")) hugepage = true;
        else if (!strcmp(argv[i], "--no-t2")) g_enable_t2 = false;
        else if (!strcmp(argv[i], "--disk") && i + 1 < argc) *disk_out = argv[++i];
        else if (!strcmp(argv[i], "--net") && i + 1 < argc) *net_out = argv[++i];
        else if (!strcmp(argv[i], "--pt-bdf") && i + 1 < argc) bm_pci_pt_add_optin(argv[++i]);
        else if (!strcmp(argv[i], "--svga3-pt")) g_enable_svga3_pt = true;
        else if (!strcmp(argv[i], "--hda-pt")) g_enable_hda_pt = true;
        else if (!strcmp(argv[i], "--no-hda-pt")) g_enable_hda_pt = false;
        else if (!strcmp(argv[i], "--nvme-pt")) g_enable_nvme_pt = true;
        else if (!strcmp(argv[i], "--vmxnet3-pt")) g_enable_vmxnet3_pt = true;
        else if (!strcmp(argv[i], "--xhci-pt")) g_enable_xhci_pt = true;
        else if (!strcmp(argv[i], "--e1000-pt")) g_enable_e1000_pt = true;
        else if (!strcmp(argv[i], "--no-nvme-pt")) g_enable_nvme_pt = false;
        else if (!strcmp(argv[i], "--no-vmxnet3-pt")) g_enable_vmxnet3_pt = false;
        else if (!strcmp(argv[i], "--no-xhci-pt")) g_enable_xhci_pt = false;
        else if (!strcmp(argv[i], "--no-e1000-pt")) g_enable_e1000_pt = false;
        else if (!strncmp(argv[i], "--storage=", 10)) storage_option(argv[i]+10);
        else if (!strcmp(argv[i], "--ahci-pt")) g_enable_ahci_pt = true;
        else if (!strcmp(argv[i], "--no-ahci-pt")) g_enable_ahci_pt = false;
        else if (!strcmp(argv[i], "--no-svga3-pt")) g_enable_svga3_pt = false;
    }
    FILE *f = fopen("/proc/cmdline", "r");
    if (f) {
        char buf[1024] = {0};
        if (fgets(buf, sizeof(buf) - 1, f)) {
            char *p;
            if (strstr(buf, "chimeravm_kern_hlt=0")) kernel_hlt = false;
            if ((p = strstr(buf, "chimeravm_s3_autowake_ms=")))
                autowake_ms = atoi(p + strlen("chimeravm_s3_autowake_ms="));
            if ((p = strstr(buf, "chimeravm_storage="))) storage_option(p + strlen("chimeravm_storage="));
            if (!g_explicit_fw && (p = strstr(buf, "chimeravm_fw="))) {
                char fwbuf[32];
                size_t fk = strcspn(p + 13, " \t\n\r");
                if (fk >= sizeof(fwbuf)) fk = sizeof(fwbuf) - 1;
                memcpy(fwbuf, p + 13, fk);
                fwbuf[fk] = '\0';
                fw = parse_firmware(fwbuf);
                g_explicit_fw = true;
            }
            if (!requested && (p = strstr(buf, "chimeravm_cpus=")) != NULL)
                requested = strtol(p + strlen("chimeravm_cpus="), NULL, 10);
            if (strstr(buf, "chimeravm_hda_pt=0")) g_enable_hda_pt = false;
            if (strstr(buf, "chimeravm_hda_pt=1")) g_enable_hda_pt = true;
            if (strstr(buf, "chimeravm_nvme_pt=0")) g_enable_nvme_pt = false;
            if (strstr(buf, "chimeravm_vmxnet3_pt=0")) g_enable_vmxnet3_pt = false;
            if (strstr(buf, "chimeravm_xhci_pt=0")) g_enable_xhci_pt = false;
            if (strstr(buf, "chimeravm_e1000_pt=0")) g_enable_e1000_pt = false;
            if (strstr(buf, "chimeravm_nvme_pt=1")) g_enable_nvme_pt = true;
            if (strstr(buf, "chimeravm_vmxnet3_pt=1")) g_enable_vmxnet3_pt = true;
            if (strstr(buf, "chimeravm_xhci_pt=1")) g_enable_xhci_pt = true;
            if (strstr(buf, "chimeravm_e1000_pt=1")) g_enable_e1000_pt = true;
            if (strstr(buf, "chimeravm_ahci_pt=0")) g_enable_ahci_pt = false;
            if (strstr(buf, "chimeravm_ahci_pt=1")) g_enable_ahci_pt = true;
            if (strstr(buf, "chimeravm_t2=1")) g_enable_t2 = true;
            if (strstr(buf, "chimeravm_t2=0")) g_enable_t2 = false;
            if (strstr(buf, "chimeravm_svga3=1")) g_enable_svga3_pt = true;
            if (strstr(buf, "chimeravm_svga3=0")) g_enable_svga3_pt = false;
            if (strstr(buf, "chimeravm_fw_debug=1")) g_fw_debug = true;
            if (strstr(buf, "chimeravm_fw_debug=0")) g_fw_debug = false;
            if ((p = strstr(buf, "chimeravm_pt=")) != NULL) {
                char ptbuf[256];
                size_t k = 0;
                p += 13;
                while (*p && *p != ' ' && *p != '\t' && *p != '\n' && *p != '\r' && k + 1 < sizeof(ptbuf))
                    ptbuf[k++] = *p++;
                ptbuf[k] = '\0';
                char *tok = strtok(ptbuf, ",");
                while (tok) {
                    if (*tok) bm_pci_pt_add_optin(tok);
                    tok = strtok(NULL, ",");
                }
            }
        }
        fclose(f);
    }
    /* Snapshot the full Linux topology before narrowing main's inherited mask. */
    g_topology = linux_cpu_plan((int)sysconf(_SC_NPROCESSORS_ONLN), requested);
    g_ncpus = g_topology.guest_vcpus;
    int available = g_topology.host_cpus - g_topology.first_guest_host_cpu;
    fprintf(stderr, "[AFFINITY] host_cpus=%d reserve_cpu0=%d requested=%ld guest_vcpus=%d%s\n",
            g_topology.host_cpus, g_topology.first_guest_host_cpu, requested, g_ncpus,
            g_ncpus > available ? " oversubscribed (wrapping guest bindings)" : "");
}

static bool vga_text_nonempty(const uint8_t *vram) {
    for (size_t i = 0; i < 80U * 25U * 2U; i += 2U) {
        if (vram[i] > 0x20U && vram[i] < 0x7FU) return true;
    }
    return false;
}

static void *svga3_fb_thread(void *arg) {
    (void)arg;
    while (__atomic_load_n(&g_svga3_fb_run, __ATOMIC_ACQUIRE) && !g_done) {
        if (fw != FW_NATIVE && !bm_svga3_guest_display()) {
            uint32_t *dst = (uint32_t *)g_vfb;
            if (!bm_bochs_vga_blit_fb(dst, FB_W, FB_H, FB_W) &&
                !bm_fwcfg_blit_ramfb(dst, FB_W, FB_H, FB_W) &&
                fw == FW_SEABIOS && vga_text_nonempty(g_ram + 0xb8000))
                bm_text_scanout(g_ram + 0xb8000, dst, FB_W, FB_H);
        } else if (fw == FW_NATIVE && bm_bios_vga_enabled() && !bm_svga3_guest_display()) {
            pthread_mutex_lock(&g_dev_lock);
            bm_bios_render();
            pthread_mutex_unlock(&g_dev_lock);
        }
        if (bm_svga3_pt_active() && !bm_svga3_guest_display())
            bm_svga3_pt_blit_fb((const uint32_t *)g_vfb, FB_W, FB_H, FB_W);
        usleep(bm_svga3_guest_display() ? 250000 : 33000);
    }
    return NULL;
}

static const uint8_t *reset_code;
static uint64_t reset_base;
static uint8_t *read_fd_gz_exact(const char *gz_path, size_t len) {
    int pfd[2];
    if (pipe(pfd) != 0) return NULL;
    pid_t pid = fork();
    if (pid < 0) {
        close(pfd[0]); close(pfd[1]);
        return NULL;
    }
    if (pid == 0) {
        dup2(pfd[1], STDOUT_FILENO);
        close(pfd[0]); close(pfd[1]);
        execl("/bin/busybox", "busybox", "zcat", gz_path, (char *)NULL);
        execlp("gzip", "gzip", "-dc", gz_path, (char *)NULL);
        _exit(127);
    }
    close(pfd[1]);
    uint8_t *buf = malloc(len);
    size_t got = 0;
    bool extra = false;
    if (buf) {
        while (got < len) {
            ssize_t r = read(pfd[0], buf + got, len - got);
            if (r < 0) { if (errno == EINTR) continue; break; }
            if (r == 0) break;
            got += (size_t)r;
        }
        uint8_t tail;
        if (got == len && read(pfd[0], &tail, 1) > 0) extra = true;
    }
    close(pfd[0]);
    int st = 0;
    while (waitpid(pid, &st, 0) < 0 && errno == EINTR) {}
    if (!buf || got != len || extra || !WIFEXITED(st) || WEXITSTATUS(st) != 0) {
        free(buf);
        fprintf(stderr, "[FW] bad gzip image %s (got=%zu expect=%zu)\n", gz_path, got, len);
        return NULL;
    }
    return buf;
}
static uint8_t *read_fd_image(const char *name, size_t len) {
    const char *dir = getenv("CHIMERA_FW_DIR");
    if (!dir || !dir[0]) dir = "/usr/share/nullisa";
    char path[256];
    int pn = snprintf(path, sizeof(path), "%s/%s", dir, name);
    if (pn <= 0 || (size_t)pn >= sizeof(path)) return NULL;
    FILE *in = fopen(path, "rb");
    if (!in) {
        char gz[260];
        int gn = snprintf(gz, sizeof(gz), "%s/%s.gz", dir, name);
        if (gn > 0 && (size_t)gn < sizeof(gz) && access(gz, R_OK) == 0)
            return read_fd_gz_exact(gz, len);
        perror(path);
        return NULL;
    }
    uint8_t *buf = malloc(len);
    bool ok = buf && fread(buf, 1, len, in) == len && fgetc(in) == EOF && !ferror(in);
    fclose(in);
    if (!ok) { free(buf); fprintf(stderr, "[FW] bad length %s\n", path); return NULL; }
    return buf;
}
static void ovmf_vars_append(uint8_t *nv, size_t *pos, const char *name,
                             const uint8_t guid[16], uint32_t attrs,
                             const void *data, size_t data_len) {
    size_t nchars = strlen(name) + 1U;
    size_t name_sz = nchars * 2U;
    size_t hdr_sz = 0x3CU;
    size_t end = (*pos + hdr_sz + name_sz + data_len + 3U) & ~3U;
    if (end > 0x40000U) return;
    uint8_t *p = nv + *pos;
    memset(p, 0, hdr_sz);
    p[0] = 0xAA; p[1] = 0x55; /* VARIABLE_DATA */
    p[2] = 0x3F;              /* VAR_ADDED */
    memcpy(p + 0x04, &attrs, 4);
    uint32_t ns32 = (uint32_t)name_sz, ds32 = (uint32_t)data_len;
    memcpy(p + 0x24, &ns32, 4);
    memcpy(p + 0x28, &ds32, 4);
    memcpy(p + 0x2C, guid, 16);
    uint8_t *np = p + hdr_sz;
    for (size_t i = 0; i < nchars; i++) {
        np[i * 2U] = (uint8_t)name[i];
        np[i * 2U + 1U] = 0;
    }
    if (data_len) memcpy(np + name_sz, data, data_len);
    *pos = end;
}
static uint8_t *build_ovmf_vars_template(size_t vars_len) {
    /* Standard EDK2 OVMF 4M NVRAM layout (528 KiB = 0x84000):
     *   0x00000..0x3ffff: NV_VARIABLE_STORE (FV header 0x48 + VariableStoreHeader 0x1c + vars)
     *   0x40000..0x40fff: EventLog (4 KiB, all 0xff)
     *   0x41000..0x41fff: NV_FTW_WORKING (32B working block header, WriteQueueSize=0x0fe0)
     *   0x42000..0x83fff: NV_FTW_SPARE (all 0xff) */
    uint8_t *nv = malloc(vars_len);
    if (!nv) return NULL;
    memset(nv, 0xff, vars_len);
    if (vars_len == 0x84000U) {
        static const uint8_t fv_and_var_hdr[0x64] = {
            /* ZeroVector (0x00..0x0f) */
            0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
            /* FileSystemGuid = gEfiSystemNvDataFvGuid (0x10..0x1f) */
            0x8d,0x2b,0xf1,0xff,0x96,0x76,0x8b,0x4c,0xa9,0x85,0x27,0x47,0x07,0x5b,0x4f,0x50,
            /* FvLength=0x84000, Signature="_FVH", Attributes=0x00040c36 (0x20..0x2f) */
            0x00,0x40,0x08,0x00,0x00,0x00,0x00,0x00,0x5f,0x46,0x56,0x48,0x36,0x0c,0x04,0x00,
            /* HeaderLength=0x48, Checksum=0xab78, Ext=0, Rev=2, BlockMap={0x84, 0x1000} (0x30..0x3f) */
            0x48,0x00,0x78,0xab,0x00,0x00,0x00,0x02,0x84,0x00,0x00,0x00,0x00,0x10,0x00,0x00,
            /* BlockMap terminator {0, 0} (0x40..0x47) */
            0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
            /* VARIABLE_STORE_HEADER: Signature = gEfiAuthenticatedVariableGuid (0x48..0x57) */
            0x78,0x2c,0xf3,0xaa,0x7b,0x94,0x9a,0x43,0xa1,0x80,0x2e,0x14,0x4e,0xc3,0x77,0x92,
            /* Size = 0x40000 - 0x48 = 0x3ffb8, Format=0x5A, State=0xFE, Reserved=0 (0x58..0x63) */
            0xb8,0xff,0x03,0x00,0x5a,0xfe,0x00,0x00,0x00,0x00,0x00,0x00,
        };
        static const uint8_t ftw_hdr[0x20] = {
            /* Signature = gEdkiiWorkingBlockSignatureGuid */
            0x2b,0x29,0x58,0x9e,0x68,0x7c,0x7d,0x49,0xa0,0xce,0x65,0x00,0xfd,0x9f,0x1b,0x95,
            /* Crc=0x642caf2c (EDK2 CRC32 with Crc=0xffffffff, State=0xff), State=0xfe (Valid), Reserved=0xffffff, WriteQueueSize=0x0fe0 */
            0x2c,0xaf,0x2c,0x64,0xfe,0xff,0xff,0xff,0xe0,0x0f,0x00,0x00,0x00,0x00,0x00,0x00,
        };
        static const uint8_t global_guid[16] = {
            0x61,0xdf,0xe4,0x8b,0xca,0x93,0xd2,0x11,0xaa,0x0d,0x00,0xe0,0x98,0x03,0x2b,0x8c
        };
        memcpy(nv, fv_and_var_hdr, sizeof(fv_and_var_hdr));
        memcpy(nv + 0x41000U, ftw_hdr, sizeof(ftw_hdr));
        size_t pos = sizeof(fv_and_var_hdr);
        uint16_t timeout = 0;
        ovmf_vars_append(nv, &pos, "Timeout", global_guid, 0x00000007U, &timeout, sizeof(timeout));
        if (g_picker_efi_shell) {
            /* Boot0080 -> OVMF built-in EFI Internal Shell inside DXEFV */
            static const char desc[] = "EFI Internal Shell";
            uint8_t opt[6 + sizeof(desc) * 2U + 44U];
            uint32_t opt_attr = 0x00000001U; /* LOAD_OPTION_ACTIVE */
            uint16_t dp_len = 44U;
            memcpy(opt, &opt_attr, 4);
            memcpy(opt + 4, &dp_len, 2);
            size_t off = 6U;
            for (size_t i = 0; i < sizeof(desc); i++) {
                opt[off++] = (uint8_t)desc[i];
                opt[off++] = 0;
            }
            static const uint8_t shell_dp[44] = {
                /* MEDIA_PIWG_FW_VOL_DP: DXEFV 7CB8BDC9-F8EB-4F34-AAEA-3EE4AF6516A1 */
                0x04,0x07,0x14,0x00,
                0xc9,0xbd,0xb8,0x7c,0xeb,0xf8,0x34,0x4f,0xaa,0xea,0x3e,0xe4,0xaf,0x65,0x16,0xa1,
                /* MEDIA_PIWG_FW_FILE_DP: Shell 7C04A583-9E3E-4F1C-AD65-E05268D0B4D1 */
                0x04,0x06,0x14,0x00,
                0x83,0xa5,0x04,0x7c,0x3e,0x9e,0x1c,0x4f,0xad,0x65,0xe0,0x52,0x68,0xd0,0xb4,0xd1,
                /* END_ENTIRE_DEVICE_PATH */
                0x7f,0xff,0x04,0x00,
            };
            memcpy(opt + off, shell_dp, sizeof(shell_dp));
            off += sizeof(shell_dp);
            ovmf_vars_append(nv, &pos, "Boot0080", global_guid, 0x00000007U, opt, off);
            uint16_t boot_next = 0x0080U;
            ovmf_vars_append(nv, &pos, "BootNext", global_guid, 0x00000007U, &boot_next, sizeof(boot_next));
        }
    }
    return nv;
}
static void sync_bochs_direct_lfb(void) {
    if (fw == FW_NATIVE || !bm_bochs_vga_active() || !g_priv || !g_vfb) return;
    if (g_info.fb_size < (8ULL << 20)) return;
    const size_t direct_off = 3ULL << 20;
    const size_t direct_sz  = 5ULL << 20;
    uint64_t base = bm_bochs_vga_lfb_gpa();
    bool valid = (base >= 0x40000000ULL && base < 0xFF000000ULL &&
                  (base & 0xFFFFFU) == 0 && base >= bm_low(g_ram_size));
    uint64_t target = valid ? base : 0ULL;
    if (target == g_bochs_direct_gpa) return;
    if (g_bochs_direct_gpa) {
        memset(g_priv + OFF_PAGEINFO + (g_bochs_direct_gpa >> 12), 0, direct_sz >> 12);
    }
    volatile uint64_t *bm_env = (volatile uint64_t *)(g_priv + OFF_MON_DATA + 0x82000ULL);
    if (target) {
        uint8_t *direct_va = g_vfb + direct_off;
        bm_bochs_vga_set_direct_vram(direct_va, direct_sz);
        bm_env[3] = target;                     /* fb_gpa */
        bm_env[4] = g_info.fb_pa + direct_off;  /* fb_pa */
        bm_env[5] = direct_sz;                  /* fb_size */
        __atomic_thread_fence(__ATOMIC_RELEASE);
        memset(g_priv + OFF_PAGEINFO + (target >> 12), PI_DIRECT, direct_sz >> 12);
    } else {
        bm_env[5] = 0;
        __atomic_thread_fence(__ATOMIC_RELEASE);
        bm_bochs_vga_set_direct_vram(NULL, 0);
    }
    g_bochs_direct_gpa = target;
}

static bool load_firmware(void) {
    bool ovmf = fw == FW_OVMF;
    size_t n = ovmf ? 3653632U : 262144U;
    uint8_t *code = read_fd_image(ovmf ? "ovmf_code.fd" : "seabios.bin", n);
    if (!code) return false;
    uint8_t *vars = NULL;
    size_t vars_len = ovmf ? (BM_PFLASH_SIZE - n) : 0U;
    if (ovmf) vars = build_ovmf_vars_template(vars_len);
    bool ok = ovmf ? (vars && bm_pflash_init_ovmf(code, n, vars, vars_len))
                   : bm_pflash_init_seabios(code, n);
    free(vars);
    free(code);
    if (!ok || !bind_reset_rom()) return false;
    reset_base = (1ULL << 32) - n;
    size_t span = 0;
    reset_code = bm_pflash_code_ptr(reset_base, &span);
    if (!reset_code || span != n) return false;
    if (ovmf && bm_svga3_pt_active()) {
        /* Keep PCI 0:5.0 exclusively for SVGA3-PT (15AD:0405); OVMF uses QemuRamfbDxe (etc/ramfb)
         * for zero-trap GOP display and hands off cleanly to vm3dmp.sys with zero dual-GPU conflict. */
        bm_svga3_pt_set_guest_hidden(false);
        bm_bochs_vga_shutdown();
        g_bochs_direct_gpa = 0;
        ok = true;
    } else {
        if (bm_svga3_pt_active())
            bm_svga3_pt_set_guest_hidden(true);
        uint8_t *vga = ovmf ? NULL : read_fd_image("vgabios-stdvga.bin", 39424U);
        if (!ovmf && !vga) return false;
        ok = bm_bochs_vga_init(BM_BOCHS_VGA_DEFAULT_DEV, vga, vga ? 39424U : 0U);
        free(vga);
        if (ok) {
            g_bochs_direct_gpa = 0;
            sync_bochs_direct_lfb();
        }
    }
    return ok && publish_firmware_tables(packed_ram);
}
static const uint8_t *reset_fetch(void *ctx, uint64_t g, size_t n) {
    (void)ctx;
    if (g >= reset_base && g < (1ULL << 32) && n <= (1ULL << 32) - g)
        return reset_code + (g - reset_base);
    if (g >= 0x100000ULL) return NULL;
    size_t span = 0;
    const uint8_t *p = bm_pflash_code_ptr(g, &span);
    return p && span >= n ? p : NULL;
}
static bool pam_r(void *ctx, uint64_t g) {
    (void)ctx;
    return bm_pflash_low_is_ram_read(g);
}
static bool pam_w(void *ctx, uint64_t g) {
    (void)ctx;
    return bm_pflash_low_is_ram_write(g);
}
/* BSP only, before RUN. Use the production HC_PORT and HC_MMIO switch. */
static uint64_t bus_cycle(void *ctx, unsigned hc, uint64_t addr, int n,
                          bool wr, uint64_t val) {
    EngineCtx *bsp = ctx;
    bsp->req_a[0] = addr;
    bsp->req_a[1] = (uint64_t)n;
    bsp->req_a[2] = wr ? 1ULL : 0ULL;
    bsp->req_a[3] = val;
    bsp->req_a[4] = 0;
    bsp->req_r[0] = UINT64_MAX;
    handle_hostcall(0, bsp, hc);
    return bsp->req_r[0];
}
static uint64_t reset_read(void *ctx, uint64_t g, int n) {
    if (g >= 0xa0000ULL && g < 0xc0000ULL && n > 0 && (uint64_t)n <= 0xc0000ULL - g) {
        uint64_t v = 0;
        memcpy(&v, g_ram + g, (size_t)n);
        return v;
    }
    if (g >= 0xc0000ULL && g < 0x100000ULL) return bm_pflash_low_rom_read(g, n);
    return bus_cycle(ctx, HC_MMIO, g, n, false, 0);
}
static void reset_write(void *ctx, uint64_t g, int n, uint64_t val) {
    if (g >= 0xa0000ULL && g < 0xc0000ULL && n > 0 && (uint64_t)n <= 0xc0000ULL - g) {
        memcpy(g_ram + g, &val, (size_t)n);
        return;
    }
    if (g >= 0xc0000ULL && g < 0x100000ULL) return; /* PAM-disabled RAM writes */
    (void)bus_cycle(ctx, HC_MMIO, g, n, true, val);
}
static uint32_t reset_in(void *ctx, uint16_t p, int n) {
    return (uint32_t)bus_cycle(ctx, HC_PORT, p, n, false, 0);
}
static void reset_out(void *ctx, uint16_t p, int n, uint32_t v) {
    (void)bus_cycle(ctx, HC_PORT, p, n, true, v);
}
static uint64_t reset_msr_read(void *ctx, uint32_t m) {
    (void)ctx;
    uint64_t value = 0;
    if (m != 0xc0000080U && !bm_pc_rdmsr(m, &value))
        fprintf(stderr, "[FW] unknown RDMSR %x\n", m);
    return value;
}
static void reset_msr_write(void *ctx, uint32_t m, uint64_t value) {
    (void)ctx;
    if (m != 0xc0000080U && !bm_pc_wrmsr(m, value))
        fprintf(stderr, "[FW] unknown WRMSR %x\n", m);
}
static void reset_cpuid(void *ctx, uint32_t leaf, uint32_t sub, uint32_t out[4]) {
    (void)ctx;
    bm_pc_cpuid(leaf, sub, out);
}
static int reset_irq(void *ctx, bool halted) {
    (void)ctx;
    (void)halted;
    bm_uhci_poll();
    pthread_mutex_lock(&g_dev_lock);
    uint32_t vec = bm_pc_poll_irq(true);
    pthread_mutex_unlock(&g_dev_lock);
    return vec ? (int)vec : -1;
}
static bool reset_stop(void *ctx) {
    (void)ctx;
    return g_done != 0;
}
static bool start_firmware(EngineCtx *bsp) {
    const BmFwExecOps ops = {
        .mem_read = reset_read, .mem_write = reset_write, .fetch_rom = reset_fetch,
        .is_low_ram_read = pam_r, .is_low_ram_write = pam_w, .io_read = reset_in,
        .io_write = reset_out, .rdmsr = reset_msr_read, .wrmsr = reset_msr_write,
        .cpuid = reset_cpuid, .poll_irq = reset_irq, .should_stop = reset_stop,
    };
    fb_console_draw_boot_splash((uint32_t *)g_vfb, FB_W, FB_H, FB_W,
                                fw == FW_OVMF ? "Starting EDK2 OVMF (UEFI)..." : "Starting SeaBIOS (Legacy BIOS)...",
                                "Initializing x86_64 firmware and display...");
    if (bm_svga3_pt_active()) {
        fprintf(stderr, "[SVGA3-PT] mirroring %s display via BAR2 (%s)\n",
                fw == FW_OVMF ? "OVMF/ramfb" : "SeaBIOS/Bochs",
                bm_svga3_pt_guest_visible() ? "SVGA3-PT visible at 0:5.0" : "Bochs VGA at 0:5.0");
        bm_svga3_pt_blit_fb((const uint32_t *)g_vfb, FB_W, FB_H, FB_W);
    } else {
        linux_display_start(g_vfb, FB_W, FB_H, FB_W);
    }
    linux_set_input_hooks(dev_lock_cb, dev_unlock_cb, input_notify_cb);
    linux_input_start(FB_W, FB_H);
    __atomic_store_n(&g_svga3_fb_run, true, __ATOMIC_RELEASE);
    if (pthread_create(&g_svga3_fb_th, NULL, svga3_fb_thread, NULL)) {
        __atomic_store_n(&g_svga3_fb_run, false, __ATOMIC_RELEASE);
        return false;
    }
    const char *name = fw == FW_OVMF ? "OVMF" : "SeaBIOS";
    fprintf(stderr, "[%s] reset FFFFFFF0\n", name);
    BmBiosCpu state;
    BmFwExecStats st;
    bm_pc_set_firmware_pic(true);
    bm_pc_reset_phase(true);
    int rc = bm_fw_exec_run_stats(packed_ram, g_ram_size, &ops, bsp, &state,
                                  5000000000ULL, &st);
    bm_pc_reset_phase(false);
    if (rc != BM_FW_HANDOFF_LONG64 || g_done) {
        fprintf(stderr, "[%s] stop rc=%d steps=%llu ip=%x cr0=%x pc=%llx op=%x %s\n", name, rc,
                (unsigned long long)st.steps, state.ip, state.cr[0],
                (unsigned long long)st.fault_pc, st.fault_opcode, st.fault_reason);
        if (__atomic_exchange_n(&g_svga3_fb_run, false, __ATOMIC_ACQ_REL))
            pthread_join(g_svga3_fb_th, NULL);
        if (rc == BM_FW_RESET) power_result = 81;
        return false;
    }
    /* Materialize any low ROM-readable PAM slices into RAM before entering EL1 monitor. */
    for (uint64_t a = 0xc0000ULL; a < 0x100000ULL; a += 4096ULL) {
        if (!bm_pflash_low_is_ram_read(a)) {
            size_t span = 0;
            const uint8_t *rp = bm_pflash_code_ptr(a, &span);
            if (rp && span >= 4096U) memcpy(g_ram + a, rp, 4096U);
        }
    }
    install_bios_cpu(bsp, state);
    bsp->apic_enabled = (state.apic >> 11) & 1U;
    g_os_handoff = true;
    fprintf(stderr, "[%s] LM rip=%x cr3=%x steps=%llu\n", name, state.ip, state.cr[3],
            (unsigned long long)st.steps);
    return true;
}

static BmRamFile files[BM_MAX_RAM_FILES];
static uint8_t *stage;
int picker_files(void) {
    int nfiles = 0;
    snprintf(g_disk_arg_saved,sizeof g_disk_arg_saved,"%s",linux_disk_path());
    linux_disk_preload_esp(stage, stage + (64ULL << 20), files, BM_MAX_RAM_FILES, &nfiles);
    if (nfiles < BM_MAX_RAM_FILES) {
        uint8_t *tail = stage;
        if (nfiles)
            tail = files[nfiles - 1].data + files[nfiles - 1].size;
        uint32_t len = bm_bios_cd_efi(tail, stage + (64ULL << 20) - tail);
        if (len)
            files[nfiles++] = (BmRamFile){.path = "cdrom/efi/boot/bootx64.efi", .size = len, .data = tail};
    }
    if (nfiles && nfiles < BM_MAX_RAM_FILES &&
        !strcmp(files[nfiles - 1].path, "cdrom/efi/boot/bootx64.efi")) {
        uint8_t *tail = files[nfiles - 1].data + files[nfiles - 1].size;
        uint32_t len = bm_bios_cd_grub(tail, stage + (64ULL << 20) - tail);
        if (len)
            files[nfiles++] = (BmRamFile){.path = "cdrom/efi/boot/grubx64.efi", .size = len, .data = tail};
    }
    return nfiles;
}

static uint64_t g_boot_t0_ns;
static pthread_t g_bg_prep_th;
static pthread_mutex_t g_bg_prep_lock = PTHREAD_MUTEX_INITIALIZER;
static bool g_bg_prep_started, g_bg_prep_joined, g_bg_prep_ok;
static bool g_priv_hi_mapped, g_svga3_dma_prezeroed, g_nvme_pt_inited;
static _Atomic bool g_bg_prep_abort;
static const char *g_bg_net_arg;
static char g_bg_prep_err[192];

static void wait_aot_stage_file(void) {
    const char *done_path = getenv("CHIMERA_AOT_STAGE_DONE");
    if (!done_path || !done_path[0]) return;
    for (int i = 0; i < 500; i++) {
        if (access(done_path, F_OK) == 0) return;
        if (atomic_load_explicit(&g_bg_prep_abort, memory_order_relaxed)) return;
        usleep(10000);
    }
}

static void *bg_prep_thread(void *arg) {
    (void)arg;
    uint64_t t0 = storage_ns();
    const size_t half = 1ULL << 30;
    const int mflags = MAP_FIXED | MAP_SHARED;
    if (mmap(g_priv, half, PROT_READ | PROT_WRITE, mflags, g_dev_fd, CHIMERA_MMAP_PRIV_OFF) == MAP_FAILED ||
        (!g_priv_hi_mapped &&
         mmap(g_priv + half, half, PROT_READ | PROT_WRITE, mflags, g_dev_fd, CHIMERA_MMAP_PRIV_HI) == MAP_FAILED) ||
        !map_guest_ram_into(g_ram, g_dev_fd, g_ram_size) ||
        (fw != FW_NATIVE && !map_packed_guest_ram(g_dev_fd, g_ram_size))) {
        snprintf(g_bg_prep_err, sizeof(g_bg_prep_err), "mmap /dev/chimeravm failed: %s", strerror(errno));
        return NULL;
    }
    uint64_t t_mmap = storage_ns();

    if (g_svga3_dma_prezeroed && g_info.priv_size >= (1984ULL << 20)) {
        parallel_zero_range(g_priv, 1920ULL << 20, &g_bg_prep_abort);
        /* First 1 MiB of SVGA3 DMA (1920..1921 MiB) was pre-zeroed synchronously for Boot Picker;
         * zero the remaining 63 MiB (1921..1984 MiB) + tail in background while Picker is live. */
        parallel_zero_range(g_priv + (1921ULL << 20), 63ULL << 20, &g_bg_prep_abort);
        if (g_info.priv_size > (1984ULL << 20))
            parallel_zero_range(g_priv + (1984ULL << 20), g_info.priv_size - (1984ULL << 20), &g_bg_prep_abort);
    } else {
        parallel_zero_range(g_priv, g_info.priv_size, &g_bg_prep_abort);
    }
    parallel_zero_guest_ram(&g_bg_prep_abort);
    if (atomic_load_explicit(&g_bg_prep_abort, memory_order_relaxed))
        return NULL;
    uint64_t t_zero = storage_ns();

    if (!load_monitor_elf()) {
        snprintf(g_bg_prep_err, sizeof(g_bg_prep_err), "load_monitor_elf() failed");
        return NULL;
    }

    /* Mark RAM + FB (PI_DIRECT) in PageInfo */
    memset(g_priv + OFF_PAGEINFO, PI_RAM, bm_low(g_ram_size) >> 12);
    if (bm_high(g_ram_size))
        memset(g_priv + OFF_PAGEINFO + (BM_HIGH_RAM_BASE >> 12), PI_RAM, bm_high(g_ram_size) >> 12);
    uint64_t fb_start = FB_GPA >> 12, fb_cnt = (g_info.fb_size + 4095ULL) >> 12;
    if (g_info.fb_gpa != FB_GPA || g_info.fb_size < 4ULL * FB_W * FB_H) {
        snprintf(g_bg_prep_err, sizeof(g_bg_prep_err), "unexpected kernel FB geometry");
        return NULL;
    }
    memset(g_priv + OFF_PAGEINFO + fb_start, fw == FW_NATIVE ? PI_DIRECT : 0, fb_cnt);

    setup = (struct chimera_setup){
        .mon_vectors_va = engine_sym_mon_vectors,
        .mon_init_va    = engine_sym_mon_init,
        .fb_pa          = g_info.fb_pa,
        .fb_size        = g_info.fb_size,
        .num_vcpus      = (uint32_t)g_ncpus,
    };
    if (ioctl(g_dev_fd, CHIMERA_IOC_SETUP_MON, &setup) != 0) {
        snprintf(g_bg_prep_err, sizeof(g_bg_prep_err), "CHIMERA_IOC_SETUP_MON failed: %s", strerror(errno));
        return NULL;
    }

    *hv_shared() = (HvSharedBlock){.magic = 0x4856454E4C494748ULL, .version = 1, .enabled = 1};

    TrConfig tc;
    memset(&tc, 0, sizeof(tc));
    tc.priv = g_priv;
    tc.ram = g_ram;
    tc.ram_size = g_ram_size;
    tc.precise_flags = !g_enable_t2;
    tc.stub_lookup = engine_sym_stub_base;
    tc.stub_ret_miss = engine_sym_stub_base + 0x80;
    tc.stub_pushf = engine_sym_stub_base + 0x100;
    tc.stub_sahf = engine_sym_stub_base + 0x180;
    bm_pc_set_avx2(avx2);
    uint32_t features[4];
    bm_pc_cpuid(7, 0, features);
    tc.has_tzcnt_lzcnt = !!(features[1] & 8);
    fprintf(stderr, "[ISA] avx2 requested=%d advertised=%d\n", avx2, !!(features[1] & 32));
    tc.hybrid = false;

    for (int i = 0; i < g_ncpus; i++) {
        EngineCtx *ci = ctx_for_cpu(i);
        ci->apic_id = (uint32_t)i << 24;
        ci->apic_enabled = 1;
        ci->apic_svr = 0x1FF;
        ci->apic_base = 0xFEE00000ULL;
        ci->apic_lvt_timer = 0x10000;
        for (int j = 0; j < 5; j++) ci->apic_lvt[j] = 0x10000;
        ci->ram_size = g_ram_size;
        ci->hybrid = 0;
        ci->model_kernel = 1;
        ci->share_user = 1;
        ci->hugepages_disabled = hugepage ? 0 : 15;
        ci->tsc_den = 1;
        ci->resume_mxcsr = 0x1F80;
        ci->fcw = 0x37F;
        ci->df = 1;
        ci->rflags_sys = 0x202;
        ci->spsr = 1ULL << 29;
        ci->cr0 = 0x80010033ULL;
        ci->cr4 = 0x620ULL;
        ci->efer = 0xD01ULL;
        ci->avx_disabled = !avx2;
        ci->xcr0 = 1ULL;
        ci->dr[6] = 0xFFFF0FF0ULL;
        ci->dr[7] = 0x400ULL;
        ci->vcpu_count = (uint32_t)g_ncpus;
    }

    reset_platform();
    shadow_args = (ShadowArgs){g_dev_fd, g_ram, g_priv, g_ram_size, g_info.ram_pa,
                               g_info.priv_upper_pa, g_info.priv_size, post_message, irq_fast_notify};
    if (g_enable_vmxnet3_pt) bm_vmxnet3_pt_init(shadow_args);
    for (unsigned i = 2; i <= 5; i++)
        if (i != 3 || !bm_vmxnet3.active)
            bm_msi_init(i, i == 3 ? 0xc8 : i == 4 ? 0x50 : 0, -1, post_message);
    bm_e1000_pt_set_irq_notify(net_irq);
    if (!bm_vmxnet3.active && (!g_enable_e1000_pt || g_info.priv_size < (1988ULL << 20) ||
        !bm_e1000_pt_init(g_dev_fd, g_ram, g_ram_size, g_info.ram_pa,
                          g_priv + (1986ULL << 20), g_info.priv_upper_pa - (1ULL << 30) + (1986ULL << 20), 2ULL << 20))) {
        fprintf(stderr, "[E1000-PT] disabled/unavailable -> software E1000\n");
        linux_net_open(g_bg_net_arg);
        uint8_t mac[6] = {0x02, 0xCA, 0xFE, 0xBA, 0xBE, 0x01};
        bm_host_net_get_mac(mac);
        bm_e1000_set_irq_notify(irq_fast_notify);
        bm_e1000_init(g_ram, g_ram_size, mac);
    }
    if ((bm_e1000_pt_active() || bm_vmxnet3.active) && bm_xhci.active)
        g_irq_fast->poll_interval_ticks = bm_pc_cntfrq() / 10ULL;
    storage_reset();
    bm_uhci_init(g_ram, bm_low(g_ram_size));
    bm_hda_set_irq_notify(irq_fast_notify);

    if (bm_svga3_pt_active()) {
        uint32_t sdom = 0;
        uint8_t sbus = 0, sdev = 0, sfn = 0;
        if (bm_svga3_pt_host_bdf(&sdom, &sbus, &sdev, &sfn))
            bm_pci_pt_exclude_bdf(sdom, sbus, sdev, sfn);
        bm_pci_pt_reserve_gpa(BM_SVGA3_BAR0_GPA, BM_SVGA3_BAR0_GPA + BM_SVGA3_BAR0_MAX);
        bm_pci_pt_reserve_gpa(BM_SVGA3_BAR2_GPA, BM_SVGA3_BAR2_GPA + BM_SVGA3_BAR2_MAX);
    }

    wait_aot_stage_file();
    if (atomic_load_explicit(&g_bg_prep_abort, memory_order_relaxed))
        return NULL;

    tc.enable_vm3dmp_hw_vsync = bm_svga3_pt_active();
    tc.invalidation_membership = sysconf(_SC_PHYS_PAGES) * (long long)sysconf(_SC_PAGESIZE) >= (2LL << 30);
    if (fw != FW_NATIVE && !load_firmware()) {
        snprintf(g_bg_prep_err, sizeof(g_bg_prep_err), "load_firmware() failed");
        return NULL;
    }
    tr_init(&tc);

    const uint64_t hda_off = 1984ULL << 20;
    if (g_enable_hda_pt && g_info.priv_size >= hda_off + (128U << 10))
        bm_hda_pt_init(g_dev_fd, g_ram, g_ram_size, g_info.ram_pa,
                       g_priv + hda_off, g_info.priv_upper_pa - (1ULL << 30) + hda_off, 128U << 10, audio_irq);
    bm_hda_init(g_ram, g_ram_size, g_info.ram_pa);
    if (bm_ahci_pt_probe_host(g_dev_fd))
        bm_pci_pt_exclude_bdf(0, 0, 0x11, 0);
    if (fw == FW_NATIVE) bm_pci_pt_init(g_dev_fd, g_ram, g_ram_size, g_info.ram_pa);
    bm_vmware_bd_init(g_info.ram_size, FB_W, FB_H);
    bm_vmware_bd_set_ram(g_ram, g_ram_size);
    bm_vmware_bd_set_host_fd(g_dev_fd);

    memcpy(monitor_initial, g_priv + OFF_MON_DATA, sizeof monitor_initial);
    for (int i = 0; i < g_ncpus; i++)
        initial_cpu[i] = *ctx_for_cpu(i);

    g_bg_prep_ok = true;
    uint64_t t_end = storage_ns();
    fprintf(stderr, "[BOOT-TIME] bg_prep done=%llu ms (mmap=%llu zero=%llu dev+tr=%llu)\n",
            (unsigned long long)((t_end - t0) / 1000000ULL),
            (unsigned long long)((t_mmap - t0) / 1000000ULL),
            (unsigned long long)((t_zero - t_mmap) / 1000000ULL),
            (unsigned long long)((t_end - t_zero) / 1000000ULL));
    return NULL;
}

static void bg_prep_wait(void) {
    pthread_mutex_lock(&g_bg_prep_lock);
    if (g_bg_prep_started && !g_bg_prep_joined) {
        uint64_t w0 = storage_ns();
        pthread_join(g_bg_prep_th, NULL);
        g_bg_prep_joined = true;
        uint64_t wms = (storage_ns() - w0) / 1000000ULL;
        if (wms > 0)
            fprintf(stderr, "[BOOT-TIME] picker waited %llu ms for bg_prep\n", (unsigned long long)wms);
    }
    pthread_mutex_unlock(&g_bg_prep_lock);
}

static void bg_prep_abort_and_join(void) {
    atomic_store_explicit(&g_bg_prep_abort, true, memory_order_release);
    bg_prep_wait();
}

int main(int argc, char **argv) {
    if (argc == 2 && !strcmp(argv[1], "--print-aot-stamp")) {
#ifdef CHIMERA_AOT_ABI_STAMP
        printf("0x%016llx\n", (unsigned long long)CHIMERA_AOT_ABI_STAMP);
        return 0;
#else
        return 1;
#endif
    }
    g_boot_t0_ns = storage_ns();
    const char *disk_arg = NULL, *net_arg = NULL;
    signal(SIGUSR1, sigusr1_noop);
    {
        static uint8_t alt_stack[65536];
        stack_t ss = { .ss_sp = alt_stack, .ss_flags = 0, .ss_size = sizeof(alt_stack) };
        (void)sigaltstack(&ss, NULL);
        struct sigaction sa;
        memset(&sa, 0, sizeof(sa));
        sa.sa_sigaction = crash_handler;
        sa.sa_flags = SA_SIGINFO | SA_ONSTACK;
        sigaction(SIGTRAP, &sa, NULL);
        sigaction(SIGSEGV, &sa, NULL);
        sigaction(SIGBUS, &sa, NULL);
        sigaction(SIGILL, &sa, NULL);
        sigaction(SIGABRT, &sa, NULL);
    }
    {
        const char *fwdbg = getenv("CHIMERA_FW_DEBUG");
        if (fwdbg && !strcmp(fwdbg, "1")) g_fw_debug = true;
    }
    parse_cmdline_flags(argc, argv, &disk_arg, &net_arg);
    if (fw != FW_NATIVE) {
        if (fw == FW_SEABIOS) {
            g_enable_ahci_pt = false;
            g_enable_vmxnet3_pt = false;
        }
        g_enable_nvme_pt = g_enable_xhci_pt = false;
        if (g_forced_mode == STORAGE_PROBE)
            g_forced_mode = fw == FW_SEABIOS ? STORAGE_IDE : STORAGE_AHCI;
    }
    bm_uefi_x64_set_force_native(g_explicit_fw && fw == FW_NATIVE);
    g_bg_net_arg = net_arg;
    /* Event, display, input and power threads inherit main's service mask. */
    if (linux_background_affinity() && g_topology.first_guest_host_cpu) return 1;
    linux_idle_init(g_ncpus);
    if (pipe2(wake_pipe, O_NONBLOCK | O_CLOEXEC)) { perror("S3 pipe"); return 1; }

    fprintf(stderr, "=== ChimeraVM-Linux Unikernel VMM (cpus=%d tier2=%d) ===\n",
            g_ncpus, g_enable_t2 ? 1 : 0);

    g_dev_fd = open("/dev/chimeravm", O_RDWR);
    if (g_dev_fd < 0) {
        char detail[192];
        snprintf(detail, sizeof(detail), "open /dev/chimeravm failed: %s", strerror(errno));
        fb_console_show_error_screen("CHIMERAVM DEVICE ERROR", detail);
        sleep(3);
        return 1;
    }
    if (ioctl(g_dev_fd, CHIMERA_IOC_GET_INFO, &g_info) != 0) {
        char detail[192];
        snprintf(detail, sizeof(detail), "CHIMERA_IOC_GET_INFO failed: %s", strerror(errno));
        fb_console_show_error_screen("CHIMERAVM GET_INFO FAILED", detail);
        sleep(3);
        return 1;
    }

    g_ram_size = bm_top(g_info.ram_size);
    fprintf(stderr, "[RAM] guest=%llu MiB low=%llu high=%llu top=%llx hugepage=%d\n",
            (bm_addr)g_info.ram_size >> 20, bm_low(g_ram_size) >> 20, bm_high(g_ram_size) >> 20,
            (bm_addr)g_ram_size, hugepage);

    /* Instant Boot Picker fast-path: reserve fixed VA ranges for RAM/PRIV (0 ms),
     * map only 8 MiB VFB (+ upper PRIV if SVGA3-PT needs its 64 MiB DMA arena),
     * and offload the 10 GiB mmap + parallel multi-core zero + monitor/device/AOT
     * init to bg_prep_thread while the Boot Picker is already live on screen. */
    g_ram  = mmap(NULL, g_ram_size,       PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    g_priv = mmap(NULL, g_info.priv_size, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    g_vfb  = mmap(NULL, g_info.fb_size,   PROT_READ | PROT_WRITE, MAP_SHARED, g_dev_fd, CHIMERA_MMAP_FB_OFF);
    if (g_ram == MAP_FAILED || g_priv == MAP_FAILED || g_vfb == MAP_FAILED) {
        char detail[192];
        snprintf(detail, sizeof(detail), "mmap /dev/chimeravm failed: %s", strerror(errno));
        fb_console_show_error_screen("CHIMERAVM MMAP FAILED", detail);
        sleep(3);
        return 1;
    }
    g_bm_fb_pa = (uint64_t)(uintptr_t)g_vfb;
    memset(g_vfb, 0, g_info.fb_size);
    fb_console_init((uint32_t *)g_vfb, FB_W, FB_H, FB_W, 0);

    uint64_t t_disk0 = storage_ns();
    if (!linux_disk_open(disk_arg)) {
        fb_console_show_error_screen("NO BOOT MEDIA FOUND",
                                     "ERROR: no guest disk or optical media found");
        sleep(3);
        return 1;
    }
    uint64_t t_disk1 = storage_ns();
    snprintf(g_disk_arg_saved, sizeof(g_disk_arg_saved), "%s", linux_disk_path());
    bm_uefi_x64_set_cpu_count(g_ncpus);
    bm_uefi_x64_set_ahci_disk(1);

    bm_svga3_pt_set_irq_notify(display_irq);
    if (g_enable_svga3_pt && g_info.priv_size >= (1984ULL << 20)) {
        const size_t half = 1ULL << 30;
        if (mmap(g_priv + half, half, PROT_READ | PROT_WRITE, MAP_FIXED | MAP_SHARED,
                 g_dev_fd, CHIMERA_MMAP_PRIV_HI) != MAP_FAILED) {
            g_priv_hi_mapped = true;
            memset(g_priv + (1920ULL << 20), 0, 1ULL << 20);
            g_svga3_dma_prezeroed = true;
            if (!bm_svga3_pt_init(g_dev_fd, g_ram, g_ram_size, g_info.ram_pa,
                                  g_priv + (1920ULL << 20),
                                  g_info.priv_upper_pa - (1ULL << 30) + (1920ULL << 20),
                                  64ULL << 20, FB_W, FB_H)) {
                fprintf(stderr, "[SVGA3-PT] init failed/unavailable -> falling back to DRM display\n");
            }
        }
    }
    uint64_t t_svga1 = storage_ns();

    if (pthread_create(&g_bg_prep_th, NULL, bg_prep_thread, NULL) == 0) {
        g_bg_prep_started = true;
    } else {
        bg_prep_thread(NULL);
        g_bg_prep_joined = true;
    }

    int nfiles = 0;
    if (fw == FW_NATIVE) {
        stage = malloc(64ULL << 20);
        if (!stage) { bg_prep_abort_and_join(); return 1; }
        uint64_t t_pf0 = storage_ns();
        nfiles = picker_files();
        uint64_t t_pf1 = storage_ns();
        fprintf(stderr, "[BOOT-TIME] entering Boot Picker at +%llu ms from VMM start (disk=%llu svga=%llu esp=%llu)\n",
                (unsigned long long)((t_pf1 - g_boot_t0_ns) / 1000000ULL),
                (unsigned long long)((t_disk1 - t_disk0) / 1000000ULL),
                (unsigned long long)((t_svga1 - t_disk1) / 1000000ULL),
                (unsigned long long)((t_pf1 - t_pf0) / 1000000ULL));
        bm_uefi_x64_set_prep_wait(bg_prep_wait);
    }

    for (;;) {
        uint64_t entry_rip = 0, img_h = 0, sys_t = 0;
        if (fw == FW_NATIVE &&
            !bm_uefi_x64_init(g_ram, g_ram_size, FB_GPA, FB_W, FB_H, FB_W, 1, files, nfiles, NULL, 0,
                              &entry_rip, &img_h, &sys_t)) {
            bg_prep_abort_and_join();
            if (power_result) return power_result;
            fb_console_show_error_screen("UEFI X64 INIT FAILED",
                                         g_bg_prep_err[0] ? g_bg_prep_err : "ERROR: bm_uefi_x64_init failed");
            sleep(3);
            return 1;
        }
        if (fw == FW_NATIVE && bm_picker_firmware() != FW_NATIVE) {
            FirmwareMode target_fw = bm_picker_firmware();
            g_picker_optical = bm_picker_boot_optical();
            g_picker_efi_shell = bm_picker_efi_shell();
            bg_prep_wait();
            if (!g_bg_prep_ok) {
                fb_console_show_error_screen("VMM INIT FAILED",
                                             g_bg_prep_err[0] ? g_bg_prep_err : "background prep failed");
                sleep(3);
                return 1;
            }
            fw = target_fw;
            if (fw == FW_SEABIOS) g_enable_ahci_pt = false;
            g_enable_nvme_pt = g_enable_xhci_pt = false;
            g_forced_mode = g_storage_mode = (fw == FW_SEABIOS) ? STORAGE_IDE : STORAGE_AHCI;
            if (!packed_ram && !map_packed_guest_ram(g_dev_fd, g_ram_size)) {
                fb_console_show_error_screen("FIRMWARE RAM MAP FAILED", "map_packed_guest_ram() failed");
                sleep(3);
                return 1;
            }
            memset(g_priv + OFF_PAGEINFO + (FB_GPA >> 12), 0, (g_info.fb_size + 4095ULL) >> 12);
            reset_platform();
            if (!load_firmware()) {
                fb_console_show_error_screen("FIRMWARE LOAD FAILED",
                                             fw == FW_OVMF ? "load_firmware(OVMF) failed" : "load_firmware(SeaBIOS) failed");
                sleep(3);
                return 1;
            }
            fprintf(stderr, "[FW] single-process handoff -> %s (optical=%d svga3=%d)\n",
                    fw == FW_OVMF ? "EDK2 OVMF" : "SeaBIOS", g_picker_optical ? 1 : 0,
                    bm_svga3_pt_active() ? 1 : 0);
        }
        bg_prep_wait();
        if (!g_bg_prep_ok) {
            fb_console_show_error_screen("VMM INIT FAILED",
                                         g_bg_prep_err[0] ? g_bg_prep_err : "background prep failed");
            sleep(3);
            return 1;
        }
        snprintf(g_disk_arg_saved, sizeof(g_disk_arg_saved), "%s", linux_disk_path());
        nvme_boot = g_enable_nvme_pt && strstr(g_disk_arg_saved, "nvme");
        if (!g_nvme_pt_inited && g_enable_nvme_pt && !nvme_boot) {
            bm_nvme_pt_init(shadow_args);
            g_nvme_pt_inited = true;
        }
        bm_ahci_init(g_ram, g_ram_size);
        EngineCtx *c0 = ctx_for_cpu(0);
        int drive = fw == FW_NATIVE ? bm_uefi_bios_drive() : 0;
        g_bios_boot = drive != 0;
        if (g_storage_mode == STORAGE_PROBE &&
            (g_auto_retry_mode == STORAGE_IDE || bm_storage_cached_ide()))
            g_storage_mode = STORAGE_IDE;
        if (g_storage_mode == STORAGE_IDE) {
            fprintf(stderr, "[STORAGE-PROBE] starting STORAGE_IDE retry=%d\n", g_auto_retry_mode == STORAGE_IDE);
            bm_ide_init(g_ram, bm_low(g_ram_size));
        }
        g_auto_retry_mode = STORAGE_PROBE;
        if (fw != FW_NATIVE) {
            if (!start_firmware(c0)) {
                if (!power_result) g_fatal_err = 1;
                break;
            }
        } else if (drive) {
            BmBiosCpu state;
            bm_uefi_x64_build_acpi_for_bios(g_ram, g_ram_size);
            if (!bm_bios_csm_run(g_ram, g_ram_size, (uint32_t *)g_vfb, FB_W, FB_H, drive, &state)) {
                storage_reset();
                bm_uefi_x64_return_to_picker(0);
                continue;
            }
            claim_boot_nvme();
            g_os_handoff = true;
            memset(g_priv + OFF_PAGEINFO + 0xa0, 0, 16); // planar VGA MMIO
            install_bios_cpu(c0, state);
        } else {
            uint64_t *gdt = (uint64_t *)(g_ram + 0x2f000ULL);
            gdt[0] = 0;
            gdt[1] = 0x00AF9A000000FFFFULL;
            gdt[2] = 0x00CF92000000FFFFULL;
            /* Return-to-exit stub if bootmgfw.efi ever returns; MS x64 ABI requires RSP % 16 == 8 at entry */
            g_ram[0x9FF00] = 0xE6;
            g_ram[0x9FF01] = 0xF4;
            g_ram[0x9FF02] = 0xF4;
            *(uint64_t *)(g_ram + 0x9EFE8) = 0x9FF00ULL;

            c0->gdtr_base = 0x2f000ULL;
            c0->gdtr_limit = 23;
            c0->seg_sel[1] = 0x08;
            c0->seg_sel[0] = c0->seg_sel[2] = c0->seg_sel[3] = 0x10;
            c0->cpl = 0;
            c0->x[1] = img_h;
            c0->x[2] = sys_t;
            c0->x[4] = 0x9EFE8ULL;
            c0->elr = entry_rip;
            c0->req_a[0] = entry_rip;

            /* Identity 4-level page tables covering low and high RAM for initial UEFI x64 boot */
            uint64_t *pml4 = (uint64_t *)(g_ram + 0x10000ULL);
            uint64_t *pdpt = (uint64_t *)(g_ram + 0x11000ULL);
            uint64_t *pd = (uint64_t *)(g_ram + 0x12000ULL);
            memset(pml4, 0, 4096);
            memset(pdpt, 0, 4096);
            memset(pd, 0, 4096 * 4);
            pml4[0] = 0x11003ULL;
            for (uint64_t g = 0; g < 4 || (g << 30) < g_ram_size; g++) {
                pdpt[g] = (0x12000ULL + g * 4096ULL) | 3ULL;
                for (uint64_t m = 0; m < 512; m++)
                    pd[g * 512 + m] = ((g << 30) | (m << 21)) | 0x83ULL;
            }
            c0->cr3 = 0x10000ULL;
        }

        if (fw != FW_NATIVE) {
            /* The reset interpreter already has a running display and input loop. */
        } else if (bm_svga3_pt_active()) {
            fprintf(stderr, "[SVGA3-PT] skipping linux_display_start() (/dev/dri/card0 unbound); mirroring "
                            "g_vfb -> BAR2\n");
            bm_svga3_pt_blit_fb((const uint32_t *)g_vfb, FB_W, FB_H, FB_W);
        } else {
            linux_display_start(g_vfb, FB_W, FB_H, FB_W);
        }
        if (fw == FW_NATIVE && (bm_svga3_pt_active() || drive)) {
            __atomic_store_n(&g_svga3_fb_run, true, __ATOMIC_RELEASE);
            if (pthread_create(&g_svga3_fb_th, NULL, svga3_fb_thread, NULL) != 0)
                __atomic_store_n(&g_svga3_fb_run, false, __ATOMIC_RELEASE);
        }
        if (fw == FW_NATIVE) {
            linux_set_input_hooks(dev_lock_cb, dev_unlock_cb, input_notify_cb);
            linux_input_start(FB_W, FB_H);
        }
        if (power_event < 0) power_event = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
        if (power_event < 0) return 1;
        signal(SIGTERM, request_shutdown);
        pthread_t power_thread;
        if (pthread_create(&power_thread, NULL, power_worker, NULL)) return 1;

    fprintf(stderr, "[BOOT] Launching x64 %s @ 0x%llx (entso=%u t2=%d cpus=%d)\n",
            fw == FW_OVMF ? "OVMF" : fw == FW_SEABIOS ? "SeaBIOS" : drive ? "BIOS" : "EFI",
            (unsigned long long)c0->elr, g_info.has_entso, g_enable_t2 ? 1 : 0, g_ncpus);
        __atomic_store_n(&g_ap_started[0], 1U, __ATOMIC_RELEASE);
        g_last_hb = bm_pc_cntvct();
        pthread_mutex_lock(&bsp_signal_lock);
        if (vcpu_pthread_create(&g_vcpu_th[0], 0) != 0) {
            pthread_mutex_unlock(&bsp_signal_lock);
            __atomic_store_n(&g_ap_started[0], 0U, __ATOMIC_RELEASE);
            fb_console_show_error_screen("VMM THREAD ERROR", "pthread_create(vcpu0) failed");
            sleep(3);
            return 1;
        }
        __atomic_store_n(&g_vcpu_th_ready[0], 1U, __ATOMIC_RELEASE);
        pthread_mutex_unlock(&bsp_signal_lock);
        pthread_join(g_vcpu_th[0], NULL);
        g_done = 1;
        pthread_join(power_thread, NULL);
        wake_everyone();
        if (__atomic_exchange_n(&g_svga3_fb_run, false, __ATOMIC_ACQ_REL)) {
            pthread_join(g_svga3_fb_th, NULL);
            if (g_fatal_err)
                bm_svga3_pt_blit_fb((const uint32_t *)g_vfb, FB_W, FB_H, FB_W);
        }

        if ((!g_return_to_picker && !g_retry_in_ide) || g_fatal_err)
            break;
        linux_console_stop();
        for (int j = 1; j < g_ncpus; ++j) kick_cpu(j, 0);
        for (int j = 1; j < g_ncpus; j++) {
            if (g_vcpu_th_ready[j]) {
                pthread_join(g_vcpu_th[j], NULL);
                g_vcpu_th_ready[j] = 0;
            }
        }
        if (!bm_e1000_pt_reset()) {
            fprintf(stderr, "[E1000-PT] picker reset failed\n");
            g_fatal_err = 1;
            break;
        }
        if (bm_ahci_pt_active()) {
            fprintf(stderr, "[STORAGE-PROBE] unsafe picker return with active PT\n");
            g_fatal_err = 1;
            break;
        }
        tr_aot_flush();
        bm_xhci_pt_shutdown();
        storage_reset();
        reset_platform();
        bm_uhci_init(g_ram, bm_low(g_ram_size));
        g_irq_dirty = 0;
        for (int j = 0; j < g_ncpus; ++j) g_ap_sipi_pending[j] = 0;
        if (!reset_monitor_views(false)) {
            perror("re-enter monitor");
            g_fatal_err = 1;
            break;
        }
        parallel_zero_guest_ram(NULL);
        memset(g_vfb, 0, g_info.fb_size);
        fb_console_init((uint32_t *)g_vfb, FB_W, FB_H, FB_W, 0);
        g_return_to_picker = false;
        g_done = 0;
        if (g_retry_in_ide) {
            g_retry_in_ide = false;
            bm_uefi_retry_selection();
        } else bm_uefi_x64_return_to_picker(exit_status);
    }
    if (g_fatal_err) sleep(3);
    linux_backends_stop();
    for (int j = 1; j < g_ncpus; j++)
        if (__atomic_load_n(&g_vcpu_th_ready[j], __ATOMIC_ACQUIRE)) pthread_join(g_vcpu_th[j], NULL);
    tr_aot_flush();
    {
        uint64_t hc_sum = 0;
        for (int i = 0; i < 32; i++) hc_sum += __atomic_load_n(&g_hc_counts[i], 0);
        fprintf(stderr, "[HC-TOTAL] sum=%llu", (unsigned long long)hc_sum);
        for (int i = 0; i < 32; i++) {
            uint64_t d = __atomic_load_n(&g_hc_counts[i], 0);
            if (!d) continue;
            if (g_hc_names[i]) fprintf(stderr, " %s=%llu", g_hc_names[i], (unsigned long long)d);
            else fprintf(stderr, " HC%d=%llu", i, (unsigned long long)d);
        }
        fprintf(stderr, "\n");
        fprintf(stderr, "[TAIL] hits=%lu patch=%lu invalid=%lu last=%#lx\n",
                atomic_load(&tail_hits), atomic_load(&tail_patch),
                atomic_load(&tail_invalid), atomic_load(&tail_last));
        char pc[4096];
        fb_stats_capture(pc, sizeof pc);
        bm_pc_dump_stats();
        bm_pc_dump_fast_io();
        bm_pc_dump_ps2();
        fb_stats_capture(NULL, 0);
        fputs(pc, stderr);
        bm_addr fills = 0, splits = 0;
        for (int cpu = 0; cpu < g_ncpus; ++cpu) {
            fills += ctx_for_cpu(cpu)->stat_hp_2m_fills;
            splits += ctx_for_cpu(cpu)->stat_hp_2m_splits;
        }
        fprintf(stderr, "[HUGEPAGE] block2m=%llu split4k=%llu active2m=%llu\n", fills, splits,
                __atomic_load_n((bm_addr *)(g_priv + OFF_MON_DATA + (1ULL << 19) + 16), __ATOMIC_RELAXED));
        hlt_stats();
    }
    cache_stats();
    bm_msi_dump();
    bm_svga3_pt_dump_stats();
    bm_hda_dump_stats();
    bm_uhci_dump_stats();
    bm_ahci_pt_dump_stats();
    bm_e1000_pt_dump_stats();
    bm_nvme_pt_dump();
    bm_xhci_pt_dump();
    shadow_dump(&bm_vmxnet3);
    tr_report_residency();
    bm_nvme_pt_shutdown();
    bm_xhci_pt_shutdown();
    bm_vmxnet3_pt_shutdown();
    bm_ahci_pt_shutdown();
    bm_e1000_pt_shutdown();
    bm_vmware_bd_shutdown();
    bm_hda_shutdown();
    bm_svga3_pt_shutdown();
    if (fw != FW_NATIVE) {
        tr_bind_xip(NULL, 0);
        bm_fwcfg_shutdown();
        bm_bochs_vga_shutdown();
        bm_pflash_shutdown();
    }
    return g_fatal_err ? 1 : power_result;
}
