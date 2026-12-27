#ifndef BM_SVGA3_QEMU_EL1
#include "bm_pci_msi.h"
#endif
#include "../kmod/bm_ram_map.h"
/*
 * bm_svga3_pt.c — True VMware Fusion ARM64 SVGA3 (15ad:0406) passthrough with
 * contiguous shadow GPA->HPA translation for CB headers, command buffers,
 * GMR2 page lists, MOB page tables, and OTable page tables.
 *
 * Register offsets, struct layouts, and command IDs match #21 (extracted from
 * chimeravm-ksrc:/src/linux-6.12.123/drivers/gpu/drm/vmwgfx/).
 */
#include "bm_svga3_pt.h"
#ifndef BM_SVGA3_QEMU_EL1
#include "linux_backends.h"
#else
#include <sched.h>
static inline void bm_pin_worker(int high_prio) {
    (void)high_prio;
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(0, &set);
    (void)sched_setaffinity(0, sizeof(set), &set);
}
#endif
#include "../kmod/chimeravm_el1.h"

#include <errno.h>
#include <stdatomic.h>
#include <pthread.h>
#include <sched.h>
#include <sys/prctl.h>
#include <stdio.h>
#define BM_DMA_DEVICE "SVGA3"
#include "bm_dma_trace.h"

#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

/* Linux include/linux/ioport.h flags (matches chimera_pci_bar.flags). */
#define SVGA_IORES_MEM      0x00000200U
#define SVGA_IORES_PREFETCH 0x00002000U
#define SVGA_IORES_MEM_64   0x00100000U

/* PCI IDs */
#define SVGA_VENDOR_ID      0x15ADU
#define SVGA2_DEVICE_ID     0x0405U /* Exposed WHQL-clean guest PCI ID */
#define SVGA3_DEVICE_ID     0x0406U /* Real Fusion ARM64 host PCI ID */

/* SVGA2/3 constants & BAR0 register byte offsets (reg * 4) */
#define SVGA_ID_0           0x90000000U
#define SVGA_ID_2           0x90000002U
#define SVGA_ID_3           0x90000003U
#define SVGA_FIFO_NUM_REGS  291U
#define SVGA_REG_ID         0x000U
#define SVGA_REG_ENABLE     0x004U
#define SVGA_REG_WIDTH      0x008U
#define SVGA_REG_HEIGHT     0x00CU
#define SVGA_REG_MAX_WIDTH  0x010U
#define SVGA_REG_MAX_HEIGHT 0x014U
#define SVGA_REG_DEPTH      0x018U
#define SVGA_REG_BPP        0x01CU
#define SVGA_REG_BPL        0x030U
#define SVGA_REG_FB_START   0x034U
#define SVGA_REG_FB_OFFSET  0x038U
#define SVGA_REG_VRAM_SIZE  0x03CU
#define SVGA_REG_FB_SIZE    0x040U
#define SVGA_REG_CAPS       0x044U
#define SVGA_REG_MEM_START  0x048U
#define SVGA_REG_MEM_SIZE   0x04CU
#define SVGA_REG_CFG_DONE   0x050U
#define SVGA_IRQFLAG_HOST_VSYNC 0x100U
#define SVGA_REG_CHIMERA_VSYNC_HZ_IDX 0x3ffU
#define SVGA_REG_SYNC       0x054U
#define SVGA_REG_BUSY       0x058U
#define SVGA_REG_MEM_REGS   0x078U
#define SVGA_REG_PITCHLOCK  0x080U
#define SVGA_REG_IRQMASK    0x084U
#define SVGA_CAP_PITCHLOCK  0x00020000U
#define SVGA_DC_CMD_START_STOP_CONTEXT 1U
#define SVGA_REG_GMR_ID     0x0A4U
#define SVGA_REG_GMR_DESC   0x0A8U
#define SVGA_REG_GMR_MAX_IDS 0x0ACU
#define SVGA_REG_CMD_LO     0x0C0U
#define SVGA_REG_CMD_HI     0x0C4U
#define SVGA_REG_MAX_PRIMARY_MEM 0x0C8U
#define SVGA_REG_SUG_GB_KB  0x0CCU
#define SVGA_REG_DEV_CAP    0x0D0U
#define SVGA_REG_PREPEND_LO 0x0D4U
#define SVGA_REG_PREPEND_HI 0x0D8U
#define SVGA_REG_MOB_MAX    0x0E4U
#define SVGA_REG_CAPS2      0x0ECU
#define SVGA_REG_CURSOR_MOBID 0x104U
#define SVGA_REG_CURSOR4_SUBMIT 0x128U
#define SVGA_REG_GBOBJECT_MEM_KB 0x130U
#define SVGA_REG_REGS_HI32  0x134U
#define SVGA_REG_REGS_LO32  0x138U
#define SVGA_REG_FB_HI32    0x13CU
#define SVGA_REG_FB_LO32    0x140U
#define SVGA_REG_IRQ_STATUS 0x148U

/* IRQ flags */
#define SVGA_IRQFLAG_ANY_FENCE      (1U << 0)
#define SVGA_IRQFLAG_COMMAND_BUFFER (1U << 3)
#define SVGA_IRQFLAG_ERROR          (1U << 4)

/* CB context & header flags/statuses */
#define SVGA_CB_CONTEXT_MASK   0x3FU
#define SVGA_CB_CONTEXT_DEVICE 0x3FU
#define SVGA_CB_FLAG_NO_IRQ    (1U << 0)
#define SVGA_CB_FLAG_DX_CTX    (1U << 1)
#define SVGA_CB_FLAG_MOB       (1U << 2)
#define SVGA_CB_STATUS_NONE          0U
#define SVGA_CB_STATUS_COMPLETED     1U
#define SVGA_CB_STATUS_QUEUE_FULL    2U
#define SVGA_CB_STATUS_COMMAND_ERROR 3U
#define SVGA_CB_STATUS_CB_HEADER_ERROR 4U
#define SVGA_CB_STATUS_PREEMPTED     5U
#define SVGA_CB_STATUS_SUBMISSION_ERROR 6U
#define SVGA_CB_STATUS_PARTIAL_COMPLETE 7U

/* Base FIFO command IDs */
#define SVGA_CMD_UPDATE                1U
#define SVGA_CMD_DEFINE_CURSOR         19U
#define SVGA_CMD_DEFINE_ALPHA_CURSOR   22U
#define SVGA_CMD_FENCE                 30U
#define SVGA_CMD_DEFINE_GMRFB          36U
#define SVGA_CMD_BLIT_GMRFB_TO_SCREEN  37U
#define SVGA_CMD_DEFINE_GMR2           41U
#define SVGA_CMD_REMAP_GMR2            42U
#define SVGA_REMAP_GMR2_VIA_GMR        (1U << 0)
#define SVGA_REMAP_GMR2_PPN64          (1U << 1)
#define SVGA_REMAP_GMR2_SINGLE_PPN     (1U << 2)

/* 3D command IDs */
#define SVGA_3D_CMD_BASE               1040U
#define SVGA_3D_CMD_MAX                1303U
#define SVGA_3D_CMD_SET_OTABLE_BASE    1091U
#define SVGA_3D_CMD_DEFINE_GB_MOB      1093U
#define SVGA_3D_CMD_DESTROY_GB_MOB     1094U
#define SVGA_3D_CMD_SET_OTABLE_BASE64  1115U
#define SVGA_3D_CMD_NOP                1119U
#define SVGA_3D_CMD_ENABLE_GART        1120U
#define SVGA_3D_CMD_DISABLE_GART       1121U
#define SVGA_3D_CMD_MAP_MOB_INTO_GART  1122U
#define SVGA_3D_CMD_UNMAP_GART_RANGE   1123U
#define SVGA_3D_CMD_DEFINE_GB_MOB64    1135U
#define SVGA_3D_CMD_REDEFINE_GB_MOB64  1136U
#define SVGA_3D_CMD_GROW_OTABLE        1236U

/* SVGAMobFormat (ptDepth) */
#define SVGA_MOBFMT_PT_0    0U
#define SVGA_MOBFMT_PT_1    1U
#define SVGA_MOBFMT_PT_2    2U
#define SVGA_MOBFMT_RANGE   3U
#define SVGA_MOBFMT_PT64_0  4U
#define SVGA_MOBFMT_PT64_1  5U
#define SVGA_MOBFMT_PT64_2  6U
#define SVGA_MOBFMT_EMPTY   7U
#define SVGA_MOBFMT_INVALID 0xFFFFFFFFU
#define SVGA_MOB_EMPTY_BASE 1U

typedef struct __attribute__((packed)) {
    uint32_t ppn;
    uint32_t numPages;
} SvgaGuestMemDesc;
_Static_assert(sizeof(SvgaGuestMemDesc) == 8, "SVGAGuestMemDescriptor must be 8 bytes");

/* Packed SVGA3 ABI structures (#21) */
typedef struct __attribute__((packed)) {
    uint32_t status;
    uint32_t errorOffset;
    uint64_t id;
    uint32_t flags;
    uint32_t length;
    union {
        uint64_t pa;
        struct {
            uint32_t mobid;
            uint32_t mobOffset;
        } mob;
    } ptr;
    uint32_t offset;
    uint32_t dxContext;
    uint32_t mustBeZero[6];
} SvgaCbHdr;
_Static_assert(sizeof(SvgaCbHdr) == 64, "SVGACBHeader must be 64 bytes");
_Static_assert(__builtin_offsetof(SvgaCbHdr, status) == 0, "status must be at offset 0");
_Static_assert(__builtin_offsetof(SvgaCbHdr, errorOffset) == 4, "errorOffset must be at offset 4");

typedef struct __attribute__((packed)) {
    uint32_t id;
    uint32_t size;
} Svga3dCmdHdr;

typedef struct __attribute__((packed)) {
    uint32_t type;
    uint32_t baseAddress;
    uint32_t sizeInBytes;
    uint32_t validSizeInBytes;
    uint32_t ptDepth;
} SvgaCmdSetOtableBase;

typedef struct __attribute__((packed)) {
    uint32_t type;
    uint64_t baseAddress;
    uint32_t sizeInBytes;
    uint32_t validSizeInBytes;
    uint32_t ptDepth;
} SvgaCmdSetOtableBase64;

typedef struct __attribute__((packed)) {
    uint32_t mobid;
    uint32_t ptDepth;
    uint32_t base;
    uint32_t sizeInBytes;
} SvgaCmdDefineGbMob;

typedef struct __attribute__((packed)) {
    uint32_t mobid;
    uint32_t ptDepth;
    uint64_t base;
    uint32_t sizeInBytes;
} SvgaCmdDefineGbMob64;

typedef struct __attribute__((packed)) {
    uint32_t gmrId;
    uint32_t flags;
    uint32_t offsetPages;
    uint32_t numPages;
} SvgaCmdRemapGmr2;

/* Shadow DMA arena partition inside g_dma_va/g_dma_pa (e.g. 64 MiB):
 *   [0x0000000, 0x0001000) : 64 x 64B shadow SVGACBHeaders
 *   [0x0001000, 0x1000000) : ~16 MiB ring of shadow command buffers (64B-aligned)
 *   [0x1000000, dma_size)  : 4 KiB shadow PT pages for MOB/OTable chains
 */
#define CB_SLOTS          64U
_Static_assert(CB_SLOTS == 64U, "g_cb_active_mask requires CB_SLOTS == 64");
#define CB_HDR_AREA_SZ    (CB_SLOTS * 64ULL)
#define CB_BUF_AREA_OFF   0x1000ULL
#define CB_BUF_AREA_SZ_DEF (16ULL << 20)

typedef struct {
    uint64_t *offs;
    uint32_t  count;
    uint32_t  cap;
} PtPageVec;

typedef struct {
    uint64_t generation;
    uint8_t   state; /* 0=empty, 1=active, 2=tombstone */
    uint32_t  mobid;
    uint32_t  pt_depth;
    uint32_t  size_bytes;
    uint64_t  guest_base_ppn;
    PtPageVec pts;
} MobEntry;

typedef struct {
    bool      is_destroy;
    uint32_t  mobid;
    uint32_t  pt_depth;
    uint32_t  size_bytes;
    uint64_t  guest_base_ppn;
    PtPageVec pts;
} MobOp;

typedef struct {
    MobOp   *ops;
    uint32_t count;
    uint32_t cap;
} CbStage;

typedef struct {
    bool      active;
    bool      no_irq;
    uint32_t  ctx_id;
    uint64_t  cb_seq;
    uint64_t  id;
    uint64_t  guest_hdr_gpa;
    uint64_t  shadow_hdr_off;
    uint64_t  sh_hpa;
    uint64_t  scmd_hpa;
    uint64_t  buf_off;
    uint64_t  buf_len;
    PtPageVec reclaim_pts;
} CbTrack;

/* Init precedes dispatch. Shutdown follows vCPU and blitter joins and
 * joins the IRQ worker before unmapping. PCI RMW uses g_cfg_lock alone.
 * g_reg_lock orders register writes and both CB producers (including
 * physical HIGH/LOW pairs). Nest g_cb_lock for tracker/translation state
 * or g_mem_lock for blits. Completion workers never need g_reg_lock.
 * The IRQ latch uses g_irq_lock. Lock order is reg -> cb -> irq.
 * Never call the wake hook with any of these locks held. */
static pthread_mutex_t g_mem_lock = PTHREAD_MUTEX_INITIALIZER;
#include <time.h>
static pthread_mutex_t g_irq_lock = PTHREAD_MUTEX_INITIALIZER;
static _Atomic uint64_t cb_submit_max_us, irq_read_max_us, lock_wait_max_us, hw_cmd_max_us;
static uint64_t clock_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC,&t);
    return (uint64_t)t.tv_sec*1000000 + t.tv_nsec/1000;
}
static void record_max(_Atomic uint64_t *m,uint64_t start) {
    uint64_t delta=clock_us()-start, prev=atomic_load(m);
    while(delta>prev && !atomic_compare_exchange_weak(m,&prev,delta)) {}
}
static pthread_mutex_t g_reg_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_cb_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_cfg_lock = PTHREAD_MUTEX_INITIALIZER;
static _Atomic bool g_active = false;
static _Atomic bool g_guest_hidden = false;
static int      g_dev_fd = -1;
static struct chimera_pci_dev g_host;
static uint8_t *g_ram = NULL;
static uint64_t g_ram_size = 0;
static uint64_t g_ram_pa = 0;
static uint64_t g_ram_bytes_cfg = 0;
static uint64_t g_ram_below_4g = 0;
static uint64_t g_ram_top_cfg = 0;
static bool     g_ram_packed = false;
static bool     g_qemu_pci_mode = false;
static _Atomic bool g_qemu_msi_enabled = false;

void bm_svga3_pt_set_ram_layout(uint64_t ram_bytes, uint64_t below_4g, bool packed_va) {
    g_ram_bytes_cfg = ram_bytes;
    g_ram_below_4g = below_4g;
    g_ram_packed = packed_va;
    g_qemu_pci_mode = packed_va;
    g_ram_top_cfg = (below_4g && ram_bytes > below_4g)
        ? (BM_HIGH_RAM_BASE + (ram_bytes - below_4g))
        : ram_bytes;
}

void bm_svga3_pt_set_msi_enabled(bool enabled) {
    atomic_store_explicit(&g_qemu_msi_enabled, enabled, memory_order_release);
}

static inline uint64_t svga_ram_top(void) {
    return g_ram_packed ? g_ram_top_cfg : g_ram_size;
}
static inline uint64_t svga_max_ppn(void) {
    return svga_ram_top() >> 12;
}
static inline uint64_t svga_low_limit(void) {
    if (!g_ram_packed) return bm_low(g_ram_size);
    return (g_ram_below_4g && g_ram_bytes_cfg > g_ram_below_4g) ? g_ram_below_4g : g_ram_bytes_cfg;
}
static inline uint64_t svga_high_size(void) {
    if (!g_ram_packed) return bm_high(g_ram_size);
    return (g_ram_top_cfg > BM_HIGH_RAM_BASE) ? (g_ram_top_cfg - BM_HIGH_RAM_BASE) : 0ULL;
}
static inline bool svga_span(uint64_t gpa, uint64_t len) {
    if (!g_ram_packed) return bm_span(gpa, len, g_ram_size) != 0;
    return len != 0 && bm_gpa_range_contiguous_len(gpa, len, svga_low_limit(), svga_high_size()) == len;
}
static inline uint64_t svga_gpa_off(uint64_t gpa) {
    if (!g_ram_packed) return gpa;
    uint64_t low = svga_low_limit();
    return (gpa < low) ? gpa : (low + (gpa - BM_HIGH_RAM_BASE));
}
static inline uint8_t *svga_gpa_va(uint64_t gpa) {
    return g_ram + svga_gpa_off(gpa);
}
static bool valid_ppns(uint64_t p, uint64_t pages) {
    return p <= (UINT64_MAX >> 12) && pages <= (UINT64_MAX >> 12) &&
           svga_span(p << 12, pages << 12);
}
static uint64_t host_ppn(uint64_t p) {
    if (!g_ram_packed) return device_dma(p << 12, g_ram_pa, g_ram_size) >> 12;
    uint64_t off = bm_gpa_to_ram_off(p << 12, svga_low_limit(), svga_high_size());
    if (off == ~0ULL || off > ~g_ram_pa) return 0ULL;
    return (g_ram_pa + off) >> 12;
}

typedef void (*svga_irq_notify_fn_t)(void);
static svga_irq_notify_fn_t g_irq_notify_fn = NULL;

/* Shadow DMA arena (contiguous CMA memory invisible to guest) */
static uint8_t *g_dma_va = NULL;
static uint64_t g_dma_pa = 0;
static uint64_t g_dma_size = 0;
static uint64_t g_cb_buf_off = CB_BUF_AREA_OFF;
static uint64_t g_cb_buf_end = 0;
static uint64_t g_pt_off = 0;
static uint64_t g_pt_cursor = 0;
static uint64_t *g_pt_free_offs = NULL;
static uint32_t g_pt_free_count = 0;
static uint32_t g_pt_free_cap = 0;
static MobEntry *g_mobs = NULL;
#include "svga3_hash.h"
static LeafCache leaves;
static uint64_t mob_generation;

static void start_vsync(void);
void bm_svga3_pt_resume(void) {
    if (bm_svga3_pt_active()) start_vsync();
    pthread_mutex_lock(&g_cb_lock);
    leaf_clear(&leaves);
    pthread_mutex_unlock(&g_cb_lock);
}

static uint32_t g_mob_cap = 0;
static uint32_t g_mob_used = 0;
static uint32_t g_mob_tomb = 0;
static uint32_t g_cb_next_slot = 0;
static BmSvgaState standalone;
static BmSvgaState *svga_state = &standalone;
#define g_cb_active_mask (svga_state->active)
static CbTrack  g_cb_track[CB_SLOTS];

/* Mapped host BARs (real SVGA3 BAR0 regs & BAR2 VRAM) */
static void    *g_bar0_mmap = NULL;
static size_t   g_bar0_mmap_len = 0;
static volatile uint8_t *g_bar0 = NULL;
static uint64_t g_bar0_len = 0;

static void    *g_bar2_mmap = NULL;
static size_t   g_bar2_mmap_len = 0;
static volatile uint8_t *g_bar2 = NULL;
static uint64_t g_bar2_len = 0;

/* Virtual SVGA2 (15ad:0405) guest BARs:
 *   PCI BAR0 (0x10): 16 B I/O (INDEX/VALUE/BIOS/IRQSTATUS)
 *   PCI BAR1 (0x14): 128 MiB 32-bit pref MEM -> real SVGA3 BAR2 VRAM
 *   PCI BAR2 (0x18): 2 MiB 32-bit MEM -> virtual heap g_fifo */
static _Atomic uint16_t g_io_base = BM_SVGA2_IO_BASE;
static _Atomic uint16_t g_cmd_reg = 0x0007U; /* IO | MEM | BUS_MASTER */
static bool     g_io_probe = false;
static _Atomic uint32_t g_svga_reg_idx = 0U;
static BmSvgaSelector *selector;
static _Thread_local unsigned selector_cpu = BM_SELECTOR_CPUS;
_Static_assert(BM_SELECTOR_PORT == BM_SVGA2_IO_BASE, "default index port");

static void publish_selector(void) {
    if (!selector) return;
    uint16_t base = atomic_load_explicit(&g_io_base, memory_order_acquire);
    uint16_t cmd = atomic_load_explicit(&g_cmd_reg, memory_order_acquire);
    bool ok = g_active && base != 0U && (cmd & 1U);
    __atomic_store_n(&selector->enabled, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&selector->svga_port, ok ? (uint32_t)base : 0U, __ATOMIC_RELEASE);
    if (ok)
        __atomic_store_n(&selector->enabled, BM_SELECTOR_MAGIC, __ATOMIC_RELEASE);
}

// The standalone device tests can link without the USB controller.
extern void bm_uhci_bind_ports(BmSvgaSelector *) __attribute__((weak));

void bm_svga3_bind_selector(BmSvgaSelector *s) {
    // Platform reset only, before starting the vCPUs.
    if (selector == s) {
        // Picker reset can leave the IRQ and VSYNC producers running.
        memset(s->slot, 0, sizeof(s->slot));
    } else {
        *s = (BmSvgaSelector){.global = atomic_load(&g_svga_reg_idx), .state = *svga_state};
        selector = s;
        svga_state = &s->state;
    }
    if (bm_uhci_bind_ports) bm_uhci_bind_ports(s);
    publish_selector();
}

void bm_svga3_selector_cpu(unsigned cpu) { selector_cpu = cpu; }
static uint32_t g_guest_svga_id = SVGA_ID_2;

static _Atomic uint64_t g_bar1_gpa = BM_SVGA3_BAR2_GPA;
static uint64_t g_bar1_gpa_def = BM_SVGA3_BAR2_GPA;
static uint64_t g_bar1_asize = BM_SVGA3_BAR2_MAX;
static bool     g_bar1_probe = false;
static bool     g_bar1_pref = true;

static uint8_t *g_fifo = NULL;
static _Atomic uint64_t g_fifo_gpa = BM_SVGA3_BAR0_GPA;
static uint64_t g_fifo_gpa_def = BM_SVGA3_BAR0_GPA;
static bool     g_fifo_probe = false;
static _Atomic bool g_warned_fifo_cmd;
static _Atomic bool guest_cb_mode;
/* Protected by g_cb_lock, including the physical idle observation. */
#define g_sync_pending (svga_state->sync_pending)
static unsigned sync_inflight;
static uint64_t g_sync_generation;

static void mark_sync_locked(void) {
    ++g_sync_generation;
    __atomic_store_n(&g_sync_pending, true, __ATOMIC_RELEASE);
}

/* An idle sample that raced a new SYNC cannot acknowledge that SYNC. */
static uint32_t accept_busy_locked(uint64_t generation, uint32_t busy) {
    if (sync_inflight || generation != g_sync_generation) return 1;
    if (!busy) __atomic_store_n(&g_sync_pending, false, __ATOMIC_RELEASE);
    return busy;
}
static _Thread_local uint64_t busy_wait_start_us, busy_last_cb_done;
static _Atomic uint64_t cb_done_epoch;
static uint32_t g_log_fifo_w = 0;

/* PCI0 _CRS covers [0xE0000000, 0xFEBFFFFF]; allow BAR relocations up to GOP FB at 0xFD000000. */
#define BM_SVGA3_GPA_RELOC_LIMIT 0xFD000000ULL

static uint8_t  g_guest_irq = BM_SVGA3_GUEST_GSI;
static uint32_t g_scr_w = 1024U;
static uint32_t g_scr_h = 768U;
static uint32_t g_bpl = 4096U;
static uint32_t g_fb_offset = 0U;
// The monitor and all fallback paths share the guest high register.
#define g_guest_cmd_hi (svga_state->cmd_hi)
#define g_guest_prepend_hi (svga_state->prepend_hi)
static _Atomic uint32_t g_guest_gmr_id = 0U;
#define g_guest_irq_mask (svga_state->mask)
/* Under g_irq_lock, track causes arriving between guest ISR read and W1C. */
#define g_irq_sample (svga_state->sample)
#define g_irq_reassert (svga_state->reassert)
#define g_irq_status_latch (svga_state->latch)

static inline void guest_irq_enter(void) {
    // Never hold this gate over a mutex acquisition, MMIO or notification.
    while (!bm_irq_try(svga_state)) __asm__ volatile("yield");
}
static inline void guest_irq_leave(void) {
    bm_irq_unlock(svga_state);
}
static _Atomic bool g_guest_took_over = false;

/* Immutable power-on SVGA3 capability/capacity registers cached at init */
static uint32_t g_hw_gb_mem_kb = 0U;

/* IRQ forwarder thread */
static pthread_t g_irq_th;
#define g_irq_th_run (svga_state->forwarding)
static bool g_irq_th_started = false;
static bool g_irq_enabled = false;

/* Diagnostics */
static uint64_t g_cfg_reads = 0, g_cfg_writes = 0;
static _Atomic uint64_t g_io_reads = 0;
// Userspace exits by register. Keep INDEX, direct IRQ ack and extended
// registers separate from the legacy io= write total (which includes EL1).
enum { IO_INDEX = 83, IO_ACK, IO_EXT, IO_HZ, IO_OTHER, IO_BUCKETS };
static _Atomic uint64_t io_by_reg[IO_BUCKETS];
static uint32_t g_log_cfg_r = 0, g_log_cfg_w = 0;
static uint32_t g_log_reg_r = 0, g_log_reg_w = 0;
static uint32_t g_log_mmio_b1 = 0, g_log_mmio_b2 = 0;
/* Serial writes from the submitting CPU can exceed one frame. */
#ifndef SVGA_TRACE_COMMANDS
#define SVGA_TRACE_COMMANDS 0
#endif
static uint32_t g_log_gmr = 0, g_log_irq_th = 0;
static uint32_t g_log_devcap = 0, g_log_misc_reg = 0;
static uint32_t g_log_badppn = 0, g_log_pt_tail = 0, g_log_gart_nop = 0, g_log_mob_cb = 0;
static uint32_t g_log_preempt = 0;
static _Atomic uint64_t g_bar0_reads = 0, g_bar0_writes = 0;
static uint64_t g_bar2_reads = 0, g_bar2_writes = 0;
static uint64_t g_cbs_submitted = 0, g_cbs_completed = 0, g_cbs_dropped = 0, g_cbs_preempted = 0;
static uint64_t g_int_cbs = 0, g_int_cb_ok = 0, g_int_cb_fail = 0;
static bool     g_logged_first_upd = false;
static uint8_t *g_prev_fb = NULL;
static size_t   g_prev_fb_sz = 0;
static bool     g_have_prev_fb = false;
static uint64_t g_mobs_xlated = 0, g_otables_xlated = 0, g_gmr_xlated = 0, g_mob_cbs = 0;
static uint64_t g_pt_pages_used = 0, g_bad_ppns = 0, g_hw_irqs = 0;

static uint64_t align_up(uint64_t v, uint64_t a) {
    return (v + a - 1ULL) & ~(a - 1ULL);
}

static uint64_t round_up_pow2(uint64_t v, uint64_t min_v) {
    if (v <= min_v) return min_v;
    v--;
    v |= v >> 1; v |= v >> 2; v |= v >> 4; v |= v >> 8; v |= v >> 16; v |= v >> 32;
    return v + 1ULL;
}

/*
 * g_ram (ram_pa) and g_dma_va (priv_pa + 1920 MiB) are Normal Write-Back
 * Inner-Shareable CMA mappings, and VMware Fusion ARM64's virtual SVGA3 device
 * reads/writes guest memory cache-coherently on Apple Silicon (identical to
 * guest MOB surfaces and OTable pages). Drain prior Normal WB stores into the
 * Inner-Shareable coherent cache hierarchy before triggering Device-nGnRnE
 * BAR0 MMIO doorbells, avoiding expensive EL0 `dc civac` + `dsb sy` stalls.
 */
static inline void dma_wmb(void) {
#if defined(__aarch64__)
    __asm__ volatile("dsb ishst" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_RELEASE);
#endif
}

static inline bool log_under_limit(uint32_t *cnt, uint32_t limit) {
    return __atomic_load_n(cnt, __ATOMIC_RELAXED) < limit &&
           __atomic_fetch_add(cnt, 1U, __ATOMIC_RELAXED) < limit;
}

static inline void svga_notify_irq(void) {
    svga_irq_notify_fn_t fn = __atomic_load_n(&g_irq_notify_fn, __ATOMIC_ACQUIRE);
    if (fn) fn();
#ifndef BM_SVGA3_QEMU_EL1
    else linux_wake_signal();
#endif
}

void bm_svga3_pt_set_irq_notify(void (*fn)(void)) {
    __atomic_store_n(&g_irq_notify_fn, fn, __ATOMIC_RELEASE);
}

static inline uint32_t hw_r32(uint32_t off) {
    return *(volatile uint32_t *)(g_bar0 + off);
}

static inline void hw_w32(uint32_t off, uint32_t val) {
#ifdef SVGA_TEST_WRITE
    SVGA_TEST_WRITE(off);
#endif
    *(volatile uint32_t *)(g_bar0 + off) = val;
}

static inline uint64_t gpa_ppn_to_hpa_ppn_ex(uint64_t gpa_ppn, bool *ok,
                                             const char *tag, uint32_t level, int idx) {
    if (gpa_ppn == 0) { *ok = true; return 0; }
    uint64_t gpa = gpa_ppn << 12;
    if ((gpa >> 12) != gpa_ppn || !valid_ppns(gpa_ppn,1)) {
        g_bad_ppns++;
        if (g_log_badppn < 32U) {
            g_log_badppn++;
            fprintf(stderr,
                    "[SVGA3-PT] BADPPN tag=%s lv=%u idx=%d gpa_ppn=0x%llx max_ppn=0x%llx\n",
                    tag ? tag : "?", level, idx,
                    (unsigned long long)gpa_ppn,
                    (unsigned long long)svga_max_ppn());
        }
        *ok = false;
        return 0;
    }
    *ok = true;
    return host_ppn(gpa_ppn);
}

static inline uint64_t gpa_ppn_to_hpa_ppn(uint64_t gpa_ppn, bool *ok) {
    return gpa_ppn_to_hpa_ppn_ex(gpa_ppn, ok, "GMR2", 0U, -1);
}

static bool pt_vec_push(PtPageVec *v, uint64_t off) {
    if (v->count == v->cap) {
        uint32_t ncap = v->cap ? (v->cap * 2U) : 8U;
        uint64_t *n = (uint64_t *)realloc(v->offs, (size_t)ncap * sizeof(uint64_t));
        if (!n) return false;
        v->offs = n;
        v->cap = ncap;
    }
    v->offs[v->count++] = off;
    return true;
}

static void pt_vec_append_move(PtPageVec *dst, PtPageVec *src) {
    for (uint32_t i = 0; i < src->count; i++) {
        if (!pt_vec_push(dst, src->offs[i])) {
            /* On OOM, drop tracking safely rather than double-freeing or crashing. */
            fprintf(stderr, "[SVGA3-PT] WARN pt_vec_append_move OOM (leak 1 shadow PT off=0x%llx)\n",
                    (unsigned long long)src->offs[i]);
        }
    }
    free(src->offs);
    src->offs = NULL;
    src->count = 0;
    src->cap = 0;
}

static void pt_free_push_locked(uint64_t off) {
    if (g_pt_free_count == g_pt_free_cap) {
        uint32_t ncap = g_pt_free_cap ? (g_pt_free_cap * 2U) : 256U;
        uint64_t *n = (uint64_t *)realloc(g_pt_free_offs, (size_t)ncap * sizeof(uint64_t));
        if (!n) return;
        g_pt_free_offs = n;
        g_pt_free_cap = ncap;
    }
    g_pt_free_offs[g_pt_free_count++] = off;
}

static void pt_vec_reclaim_locked(PtPageVec *v) {
    for (uint32_t i = 0; i < v->count; i++) {
        pt_free_push_locked(v->offs[i]);
    }
    free(v->offs);
    v->offs = NULL;
    v->count = 0;
    v->cap = 0;
}

static uint64_t alloc_shadow_pt_page_vec(uint8_t **va_out, PtPageVec *vec) {
    uint64_t off = 0;
    bool from_free = false;
    if (g_pt_free_count > 0U) {
        off = g_pt_free_offs[--g_pt_free_count];
        from_free = true;
    } else {
        if (g_pt_cursor + 4096ULL > g_dma_size) {
            fprintf(stderr, "[SVGA3-PT] shadow PT arena exhausted (used=%llu free=%u)\n",
                    (unsigned long long)g_pt_pages_used, g_pt_free_count);
            return 0;
        }
        off = g_pt_cursor;
        g_pt_cursor += 4096ULL;
        g_pt_pages_used++;
    }
    if (vec && !pt_vec_push(vec, off)) {
        if (from_free) pt_free_push_locked(off);
        else { g_pt_cursor -= 4096ULL; g_pt_pages_used--; }
        return 0;
    }
    *va_out = g_dma_va + off;
    return (g_dma_pa + off) >> 12;
}

static uint64_t alloc_shadow_pt_page(uint8_t **va_out) {
    return alloc_shadow_pt_page_vec(va_out, NULL);
}

static uint32_t mob_hash(uint32_t id) {
    id ^= id >> 16;
    id *= 0x7feb352dU;
    id ^= id >> 15;
    id *= 0x846ca68bU;
    id ^= id >> 16;
    return id;
}

static void mob_table_free(void) {
    leaf_clear(&leaves);
    if (g_mobs) {
        for (uint32_t i = 0; i < g_mob_cap; i++) {
            free(g_mobs[i].pts.offs);
        }
        free(g_mobs);
    }
    g_mobs = NULL;
    g_mob_cap = 0;
    g_mob_used = 0;
    g_mob_tomb = 0;
}

static bool mob_table_rehash(uint32_t new_cap) {
    if (new_cap > 262144U) return false;
    MobEntry *nt = (MobEntry *)calloc(new_cap, sizeof(MobEntry));
    if (!nt) return false;
    uint32_t mask = new_cap - 1U;
    uint32_t nused = 0;
    for (uint32_t i = 0; i < g_mob_cap; i++) {
        if (g_mobs[i].state != 1U) continue;
        uint32_t slot = mob_hash(g_mobs[i].mobid) & mask;
        while (nt[slot].state == 1U) slot = (slot + 1U) & mask;
        nt[slot] = g_mobs[i];
        nused++;
    }
    free(g_mobs);
    g_mobs = nt;
    g_mob_cap = new_cap;
    g_mob_used = nused;
    g_mob_tomb = 0;
    return true;
}

static MobEntry *mob_find_locked(uint32_t mobid) {
    if (!g_mobs || g_mob_cap == 0U) return NULL;
    uint32_t mask = g_mob_cap - 1U;
    uint32_t slot = mob_hash(mobid) & mask;
    for (uint32_t i = 0; i < g_mob_cap; i++) {
        uint8_t st = g_mobs[slot].state;
        if (st == 0U) return NULL;
        if (st == 1U && g_mobs[slot].mobid == mobid) return &g_mobs[slot];
        slot = (slot + 1U) & mask;
    }
    return NULL;
}

static bool mob_upsert_locked(uint32_t mobid, uint32_t pt_depth, uint64_t guest_base_ppn,
                              uint32_t size_bytes, PtPageVec *new_pts, PtPageVec *reclaim_pts) {
    if (!g_mobs || g_mob_cap == 0U) {
        if (!mob_table_rehash(4096U)) return false;
    } else if ((g_mob_used + g_mob_tomb + 1U) * 2U >= g_mob_cap) {
        uint32_t ncap = (g_mob_used * 4U >= g_mob_cap) ? (g_mob_cap * 2U) : g_mob_cap;
        if (!mob_table_rehash(ncap)) return false;
    }
    uint32_t mask = g_mob_cap - 1U;
    uint32_t slot = mob_hash(mobid) & mask;
    uint32_t first_tomb = g_mob_cap;
    for (uint32_t i = 0; i < g_mob_cap; i++) {
        uint8_t st = g_mobs[slot].state;
        if (st == 1U && g_mobs[slot].mobid == mobid) {
            pt_vec_append_move(reclaim_pts, &g_mobs[slot].pts);
            g_mobs[slot].generation = ++mob_generation;
            g_mobs[slot].pt_depth = pt_depth;
            g_mobs[slot].guest_base_ppn = guest_base_ppn;
            g_mobs[slot].size_bytes = size_bytes;
            g_mobs[slot].pts = *new_pts;
            new_pts->offs = NULL; new_pts->count = 0; new_pts->cap = 0;
            return true;
        }
        if (st == 2U && first_tomb == g_mob_cap) first_tomb = slot;
        if (st == 0U) break;
        slot = (slot + 1U) & mask;
    }
    uint32_t dst = (first_tomb < g_mob_cap) ? first_tomb : slot;
    if (g_mobs[dst].state == 2U) g_mob_tomb--;
    g_mobs[dst].state = 1U;
    g_mobs[dst].mobid = mobid;
    g_mobs[dst].generation = ++mob_generation;
    g_mobs[dst].pt_depth = pt_depth;
    g_mobs[dst].guest_base_ppn = guest_base_ppn;
    g_mobs[dst].size_bytes = size_bytes;
    g_mobs[dst].pts = *new_pts;
    new_pts->offs = NULL; new_pts->count = 0; new_pts->cap = 0;
    g_mob_used++;
    return true;
}

static void mob_remove_locked(uint32_t mobid, PtPageVec *reclaim_pts) {
    MobEntry *m = mob_find_locked(mobid);
    if (!m) return;
    pt_vec_append_move(reclaim_pts, &m->pts);
    // Retiring this generation invalidates all cached pages in O(1).
    m->generation = 0;
    m->state = 2U;
    m->mobid = 0U;
    m->pt_depth = 0U;
    m->size_bytes = 0U;
    m->guest_base_ppn = 0ULL;
    g_mob_used--;
    g_mob_tomb++;
}

static bool cb_stage_push(CbStage *st, const MobOp *op) {
    if (st->count == st->cap) {
        uint32_t ncap = st->cap ? (st->cap * 2U) : 8U;
        MobOp *n = (MobOp *)realloc(st->ops, (size_t)ncap * sizeof(MobOp));
        if (!n) return false;
        st->ops = n;
        st->cap = ncap;
    }
    st->ops[st->count++] = *op;
    return true;
}

static void cb_stage_rollback_locked(CbStage *st) {
    for (uint32_t i = 0; i < st->count; i++) {
        pt_vec_reclaim_locked(&st->ops[i].pts);
    }
    free(st->ops);
    st->ops = NULL;
    st->count = 0;
    st->cap = 0;
}

static void cb_stage_commit_locked(CbStage *st, PtPageVec *reclaim_pts) {
    for (uint32_t i = 0; i < st->count; i++) {
        MobOp *op = &st->ops[i];
        if (op->is_destroy) {
            mob_remove_locked(op->mobid, reclaim_pts);
        } else if (!mob_upsert_locked(op->mobid, op->pt_depth, op->guest_base_ppn,
                                      op->size_bytes, &op->pts, reclaim_pts)) {
            fprintf(stderr, "[SVGA3-PT] WARN MOB table full/OOM for mobid=%u\n", op->mobid);
            pt_vec_reclaim_locked(&op->pts);
        }
    }
    free(st->ops);
    st->ops = NULL;
    st->count = 0;
    st->cap = 0;
}

static bool mob_walk_leaf_ppn(const MobEntry *m, uint64_t page_idx, uint64_t *ppn_out) {
    uint64_t max_ppn = svga_max_ppn();
    uint64_t total_pages = m->size_bytes ? (((uint64_t)m->size_bytes + 4095ULL) >> 12) : 0ULL;
    if (page_idx >= total_pages || m->guest_base_ppn == 0ULL) return false;

    if (m->pt_depth == SVGA_MOBFMT_RANGE) {
        if (!valid_ppns(m->guest_base_ppn,page_idx+1) || m->guest_base_ppn >= max_ppn || !valid_ppns(m->guest_base_ppn,1) || page_idx >= max_ppn - m->guest_base_ppn) return false;
        *ppn_out = m->guest_base_ppn + page_idx;
        return true;
    }
    if (m->pt_depth == SVGA_MOBFMT_PT_0 || m->pt_depth == SVGA_MOBFMT_PT64_0) {
        if (page_idx != 0ULL || m->guest_base_ppn >= max_ppn || !valid_ppns(m->guest_base_ppn,1)) return false;
        *ppn_out = m->guest_base_ppn;
        return true;
    }
    if (m->pt_depth != SVGA_MOBFMT_PT_1 && m->pt_depth != SVGA_MOBFMT_PT_2 &&
        m->pt_depth != SVGA_MOBFMT_PT64_1 && m->pt_depth != SVGA_MOBFMT_PT64_2) {
        return false;
    }
    if (m->guest_base_ppn >= max_ppn || !valid_ppns(m->guest_base_ppn,1)) return false;

    bool is64 = (m->pt_depth == SVGA_MOBFMT_PT64_1 || m->pt_depth == SVGA_MOBFMT_PT64_2);
    bool is_l2 = (m->pt_depth == SVGA_MOBFMT_PT_2 || m->pt_depth == SVGA_MOBFMT_PT64_2);
    uint64_t ents = is64 ? 512ULL : 1024ULL;
    uint64_t tbl_ppn = m->guest_base_ppn;
    uint64_t leaf_idx = page_idx;

    if (is_l2) {
        uint64_t l2_idx = page_idx / ents;
        leaf_idx = page_idx % ents;
        if (l2_idx >= ents) return false;
        const uint8_t *l2 = svga_gpa_va(tbl_ppn << 12);
        tbl_ppn = is64 ? ((const uint64_t *)l2)[l2_idx]
                       : (uint64_t)((const uint32_t *)l2)[l2_idx];
        if (tbl_ppn == 0ULL || tbl_ppn >= max_ppn || !valid_ppns(tbl_ppn,1)) return false;
    } else if (leaf_idx >= ents) {
        return false;
    }

    const uint8_t *l1 = svga_gpa_va(tbl_ppn << 12);
    uint64_t leaf_ppn = is64 ? ((const uint64_t *)l1)[leaf_idx]
                             : (uint64_t)((const uint32_t *)l1)[leaf_idx];
    if (leaf_ppn == 0ULL || leaf_ppn >= max_ppn || !valid_ppns(leaf_ppn,1)) return false;
    *ppn_out = leaf_ppn;
    return true;
}

// The device consumes a snapshot of the page table at DEFINE/REDEFINE.
// Keep the same lifetime for command-buffer translations, never cache a
// pointer into the resizable MOB table or into recycled shadow DMA storage.
static bool mob_lookup_leaf_ppn(const MobEntry *m, uint64_t page, uint64_t *out) {
    if (leaf_get(&leaves, m->generation, page, out)) return true;
    if (!mob_walk_leaf_ppn(m, page, out)) return false;
    leaf_put(&leaves, m->generation, page, *out);
    return true;
}

static bool gather_mob_cb_locked(uint32_t mobid, uint64_t total_off, uint32_t len,
                                 uint8_t *dst, uint32_t *pt_depth_out, const char **reason_out) {
    MobEntry *m = mob_find_locked(mobid);
    if (!m) { *reason_out = "mob-not-found"; return false; }
    if (pt_depth_out) *pt_depth_out = m->pt_depth;
    if (total_off > m->size_bytes || (uint64_t)len > (uint64_t)m->size_bytes - total_off) {
        *reason_out = "mob-oob";
        return false;
    }
    uint64_t cur = total_off;
    uint32_t rem = len;
    uint8_t *out = dst;
    while (rem > 0U) {
        uint64_t leaf_ppn = 0;
        if (!mob_lookup_leaf_ppn(m, cur >> 12, &leaf_ppn)) {
            *reason_out = "mob-gather-badppn";
            return false;
        }
        uint64_t in_pg = cur & 0xFFFULL;
        uint32_t chunk = (uint32_t)(4096ULL - in_pg);
        if (chunk > rem) chunk = rem;
        memcpy(out, svga_gpa_va(leaf_ppn << 12) + in_pg, chunk);
        cur += chunk;
        out += chunk;
        rem -= chunk;
    }
    return true;
}

/* Recursively translate guest MOB/OTable page-table chain into shadow PT pages. */
static uint64_t xlate_pt_chain(uint64_t base_gpa_ppn, uint32_t pt_depth,
                               uint32_t size_bytes, bool *ok,
                               const char *tag, uint32_t level, PtPageVec *pt_vec) {
    *ok = false;
    if (base_gpa_ppn == 0) {
        *ok = true;
        return 0;
    }
    if (pt_depth == SVGA_MOBFMT_EMPTY) {
        *ok = true;
        return (base_gpa_ppn == SVGA_MOB_EMPTY_BASE) ? SVGA_MOB_EMPTY_BASE : 0ULL;
    }
    if (pt_depth == SVGA_MOBFMT_RANGE) {
        uint64_t pages = size_bytes ? (((uint64_t)size_bytes + 4095ULL) >> 12) : 1ULL;
        uint64_t max_pages = svga_max_ppn();
        if (!valid_ppns(base_gpa_ppn,pages) || base_gpa_ppn >= max_pages || pages > max_pages - base_gpa_ppn ||
            base_gpa_ppn > UINT64_MAX - (g_ram_pa >> 12)) {
            g_bad_ppns++;
            if (g_log_badppn < 32U) {
                g_log_badppn++;
                fprintf(stderr,
                        "[SVGA3-PT] BADPPN tag=%s RANGE lv=%u base=0x%llx pages=%llu sz=%u max_ppn=0x%llx\n",
                        tag ? tag : "?", level,
                        (unsigned long long)base_gpa_ppn, (unsigned long long)pages,
                        size_bytes, (unsigned long long)max_pages);
            }
            return 0;
        }
        *ok = true;
        return host_ppn(base_gpa_ppn);
    }
    if (pt_depth == SVGA_MOBFMT_PT_0 || pt_depth == SVGA_MOBFMT_PT64_0) {
        return gpa_ppn_to_hpa_ppn_ex(base_gpa_ppn, ok, tag, level, -1);
    }

    if (pt_depth != SVGA_MOBFMT_PT_1 && pt_depth != SVGA_MOBFMT_PT_2 &&
        pt_depth != SVGA_MOBFMT_PT64_1 && pt_depth != SVGA_MOBFMT_PT64_2) {
        if (g_log_badppn < 32U) {
            g_log_badppn++;
            fprintf(stderr,
                    "[SVGA3-PT] BADPPN tag=%s bad_ptDepth=%u (0x%x) base=0x%llx sz=%u\n",
                    tag ? tag : "?", pt_depth, pt_depth,
                    (unsigned long long)base_gpa_ppn, size_bytes);
        }
        return 0;
    }

    uint64_t tbl_gpa = base_gpa_ppn << 12;
    if ((tbl_gpa >> 12) != base_gpa_ppn || !valid_ppns(base_gpa_ppn,1)) {
        g_bad_ppns++;
        if (g_log_badppn < 32U) {
            g_log_badppn++;
            fprintf(stderr,
                    "[SVGA3-PT] BADPPN tag=%s TBL lv=%u ptDepth=%u base=0x%llx sz=%u max_ppn=0x%llx\n",
                    tag ? tag : "?", level, pt_depth,
                    (unsigned long long)base_gpa_ppn, size_bytes,
                    (unsigned long long)svga_max_ppn());
        }
        return 0;
    }

    bool is64 = (pt_depth == SVGA_MOBFMT_PT64_1 || pt_depth == SVGA_MOBFMT_PT64_2);
    bool is_l2 = (pt_depth == SVGA_MOBFMT_PT_2 || pt_depth == SVGA_MOBFMT_PT64_2);
    uint32_t next_depth = pt_depth - 1U;
    uint32_t max_ents = is64 ? 512U : 1024U;
    uint64_t data_pages = size_bytes ? (((uint64_t)size_bytes + 4095ULL) >> 12) : 0ULL;
    uint64_t need_ents = is_l2
        ? ((data_pages + (uint64_t)max_ents - 1ULL) / (uint64_t)max_ents)
        : data_pages;
    if (need_ents > max_ents) return 0;
    uint32_t n_ents = (uint32_t)need_ents;

    uint8_t *dst_va = NULL;
    uint32_t vec_mark = pt_vec ? pt_vec->count : 0U;
    uint64_t shadow_ppn = alloc_shadow_pt_page_vec(&dst_va, pt_vec);
    if (!shadow_ppn) return 0;
    bool any_nz = false;
    const uint64_t max_ppn = svga_max_ppn();


    const uint8_t *src = svga_gpa_va(tbl_gpa);
    if (is64) {
        const uint64_t *in = (const uint64_t *)src;
        uint64_t *out = (uint64_t *)dst_va;
        if (!is_l2) {
            /* Fast inline leaf translation for PT64_1 (avoids 512 recursive calls/page). */
            for (uint32_t i = 0; i < n_ents; i++) {
                uint64_t gp = in[i];
                if (gp == 0ULL) {
                    out[i] = 0ULL;
                    continue;
                }
                if (__builtin_expect(gp >= max_ppn || !valid_ppns(gp,1), 0)) {
                    g_bad_ppns++;
                    if (log_under_limit(&g_log_badppn, 32U)) {
                        fprintf(stderr,
                                "[SVGA3-PT] BADPPN tag=%s PT64 lv=%u ptDepth=%u base=0x%llx i=%u/%u val=0x%llx sz=%u\n",
                                tag ? tag : "?", level, pt_depth,
                                (unsigned long long)base_gpa_ppn, i, n_ents,
                                (unsigned long long)gp, size_bytes);
                    }
                    if (!pt_vec) pt_free_push_locked((uint64_t)(dst_va - g_dma_va));
                    return 0;
                }
                out[i] = host_ppn(gp);
                any_nz = true;
            }
        } else {
            for (uint32_t i = 0; i < n_ents; i++) {
                uint64_t gp = in[i];
                if (gp == 0ULL) {
                    out[i] = 0ULL;
                    continue;
                }
                uint64_t rem_pgs = data_pages - (uint64_t)i * (uint64_t)max_ents;
                if (rem_pgs > max_ents) rem_pgs = max_ents;
                uint32_t child_bytes = (uint32_t)(rem_pgs * 4096ULL);
                bool eok = false;
                uint64_t ep = xlate_pt_chain(gp, next_depth, child_bytes, &eok, tag, level + 1U, pt_vec);
                if (!eok) {
                    if (log_under_limit(&g_log_badppn, 32U)) {
                        fprintf(stderr,
                                "[SVGA3-PT] BADPPN tag=%s PT64 lv=%u ptDepth=%u base=0x%llx i=%u/%u val=0x%llx sz=%u\n",
                                tag ? tag : "?", level, pt_depth,
                                (unsigned long long)base_gpa_ppn, i, n_ents,
                                (unsigned long long)gp, size_bytes);
                    }
                    return 0;
                }
                out[i] = ep;
                if (ep != 0ULL) any_nz = true;
            }
        }
        if (n_ents < max_ents) {
            memset(out + n_ents, 0, (size_t)(max_ents - n_ents) * sizeof(uint64_t));
        }
        /* Report uninitialized non-zero tail entries skipped past size_bytes. */
        if (SVGA_TRACE_COMMANDS && __atomic_load_n(&g_log_pt_tail, __ATOMIC_RELAXED) < 16U) {
            for (uint32_t i = n_ents; i < max_ents; i++) {
                if (in[i] != 0) {
                    if (log_under_limit(&g_log_pt_tail, 16U)) {
                        fprintf(stderr,
                                "[SVGA3-PT] PT64 tail skipped tag=%s ptDepth=%u base=0x%llx sz=%u n_ents=%u first_nz[%u]=0x%llx\n",
                                tag ? tag : "?", pt_depth, (unsigned long long)base_gpa_ppn,
                                size_bytes, n_ents, i, (unsigned long long)in[i]);
                    }
                    break;
                }
            }
        }
    } else {
        const uint32_t *in = (const uint32_t *)src;
        uint32_t *out = (uint32_t *)dst_va;
        if (!is_l2) {
            /* Fast inline leaf translation for PT_1 (avoids 1024 recursive calls/page). */
            for (uint32_t i = 0; i < n_ents; i++) {
                uint32_t gp = in[i];
                if (gp == 0U) {
                    out[i] = 0U;
                    continue;
                }
                uint64_t ep = host_ppn(gp);
                if (__builtin_expect((uint64_t)gp >= max_ppn || !valid_ppns(gp,1) || ep > 0xFFFFFFFFULL, 0)) {
                    g_bad_ppns++;
                    if (log_under_limit(&g_log_badppn, 32U)) {
                        fprintf(stderr,
                                "[SVGA3-PT] BADPPN tag=%s PT32 lv=%u ptDepth=%u base=0x%llx i=%u/%u val=0x%x ep=0x%llx sz=%u\n",
                                tag ? tag : "?", level, pt_depth,
                                (unsigned long long)base_gpa_ppn, i, n_ents,
                                gp, (unsigned long long)ep, size_bytes);
                    }
                    if (!pt_vec) pt_free_push_locked((uint64_t)(dst_va - g_dma_va));
                    return 0;
                }
                out[i] = (uint32_t)ep;
                any_nz = true;
            }
        } else {
            for (uint32_t i = 0; i < n_ents; i++) {
                uint32_t gp = in[i];
                if (gp == 0U) {
                    out[i] = 0U;
                    continue;
                }
                uint64_t rem_pgs = data_pages - (uint64_t)i * (uint64_t)max_ents;
                if (rem_pgs > max_ents) rem_pgs = max_ents;
                uint32_t child_bytes = (uint32_t)(rem_pgs * 4096ULL);
                bool eok = false;
                uint64_t ep = xlate_pt_chain((uint64_t)gp, next_depth, child_bytes, &eok, tag, level + 1U, pt_vec);
                if (!eok || ep > 0xFFFFFFFFULL) {
                    if (log_under_limit(&g_log_badppn, 32U)) {
                        fprintf(stderr,
                                "[SVGA3-PT] BADPPN tag=%s PT32 lv=%u ptDepth=%u base=0x%llx i=%u/%u val=0x%x ep=0x%llx sz=%u\n",
                                tag ? tag : "?", level, pt_depth,
                                (unsigned long long)base_gpa_ppn, i, n_ents,
                                gp, (unsigned long long)ep, size_bytes);
                    }
                    return 0;
                }
                out[i] = (uint32_t)ep;
                if (ep != 0ULL) any_nz = true;
            }
        }
        if (n_ents < max_ents) {
            memset(out + n_ents, 0, (size_t)(max_ents - n_ents) * sizeof(uint32_t));
        }
        if (SVGA_TRACE_COMMANDS && __atomic_load_n(&g_log_pt_tail, __ATOMIC_RELAXED) < 16U) {
            for (uint32_t i = n_ents; i < max_ents; i++) {
                if (in[i] != 0) {
                    if (log_under_limit(&g_log_pt_tail, 16U)) {
                        fprintf(stderr,
                                "[SVGA3-PT] PT32 tail skipped tag=%s ptDepth=%u base=0x%llx sz=%u n_ents=%u first_nz[%u]=0x%x\n",
                                tag ? tag : "?", pt_depth, (unsigned long long)base_gpa_ppn,
                                size_bytes, n_ents, i, in[i]);
                    }
                    break;
                }
            }
        }
    }
    if (!any_nz) {
        /* Sparse all-zero PT page: reclaim immediately and return 0. */
        if (pt_vec && pt_vec->count > vec_mark) {
            uint64_t off = pt_vec->offs[vec_mark];
            pt_free_push_locked(off);
            pt_vec->count--;
            if (vec_mark < pt_vec->count)
                memmove(&pt_vec->offs[vec_mark], &pt_vec->offs[vec_mark + 1U],
                        (size_t)(pt_vec->count - vec_mark) * sizeof(uint64_t));
        } else if (!pt_vec) {
            pt_free_push_locked((uint64_t)(dst_va - g_dma_va));
        }
        *ok = true;
        return 0ULL;
    }
    *ok = true;
    return shadow_ppn;
}

/* Translate guest SVGAGuestMemDescriptor linked list for SVGA_REG_GMR_DESCRIPTOR.
 * Returns shadow HPA PPN (or 0 to clear/fail closed without leaking raw guest PPN). */
static uint32_t xlate_gmr_desc_chain_locked(uint32_t gmr_id, uint32_t desc_gpa_ppn) {
    if (desc_gpa_ppn == 0U) return 0U;
    uint64_t max_ppn = svga_max_ppn();
    if ((uint64_t)desc_gpa_ppn >= max_ppn || !valid_ppns(desc_gpa_ppn,1)) {
        g_bad_ppns++;
        fprintf(stderr, "[SVGA3-PT] GMR-DESC id=%u BAD base_ppn=0x%x (max=0x%llx)\n",
                gmr_id, desc_gpa_ppn, (unsigned long long)max_ppn);
        return 0U;
    }

    const SvgaGuestMemDesc *peek = (const SvgaGuestMemDesc *)svga_gpa_va((uint64_t)desc_gpa_ppn << 12);
    if (g_log_gmr < 32U) {
        g_log_gmr++;
        fprintf(stderr,
                "[SVGA3-PT] GMR-W id=%u desc_gpa_ppn=0x%x e0={0x%x,%u} e1={0x%x,%u} e2={0x%x,%u}\n",
                gmr_id, desc_gpa_ppn,
                peek[0].ppn, peek[0].numPages,
                peek[1].ppn, peek[1].numPages,
                peek[2].ppn, peek[2].numPages);
    }
    if (peek[0].ppn == 0U && peek[0].numPages == 0U) {
        return 0U;
    }
    if (!g_dma_va || g_dma_size < CB_BUF_AREA_OFF + 4096ULL) {
        return 0U;
    }

    uint64_t first_shadow_ppn = 0;
    uint8_t *prev_va = NULL;
    uint32_t prev_link_idx = 0;
    uint32_t cur_gpa_ppn = desc_gpa_ppn;

    for (uint32_t pg = 0; pg < 16U; pg++) {
        if ((uint64_t)cur_gpa_ppn >= max_ppn || !valid_ppns(cur_gpa_ppn,1)) {
            g_bad_ppns++;
            fprintf(stderr, "[SVGA3-PT] GMR-DESC id=%u BAD chain ppn=0x%x\n", gmr_id, cur_gpa_ppn);
            return 0U;
        }
        uint8_t *dst_va = NULL;
        uint64_t sh_ppn = alloc_shadow_pt_page(&dst_va);
        if (!sh_ppn || sh_ppn > 0xFFFFFFFFULL) return 0U;
        memset(dst_va, 0, 4096);
        if (pg == 0U) {
            first_shadow_ppn = sh_ppn;
        } else {
            SvgaGuestMemDesc *prev_out = (SvgaGuestMemDesc *)prev_va;
            prev_out[prev_link_idx].ppn = (uint32_t)sh_ppn;
            prev_out[prev_link_idx].numPages = 0U;
        }

        const SvgaGuestMemDesc *in = (const SvgaGuestMemDesc *)svga_gpa_va((uint64_t)cur_gpa_ppn << 12);
        SvgaGuestMemDesc *out = (SvgaGuestMemDesc *)dst_va;
        bool done = false;
        bool chained = false;
        for (uint32_t i = 0; i < 512U; i++) {
            uint32_t p = in[i].ppn;
            uint32_t n = in[i].numPages;
            if (p == 0U && n == 0U) {
                out[i].ppn = 0U;
                out[i].numPages = 0U;
                done = true;
                break;
            }
            if (n == 0U) {
                prev_va = dst_va;
                prev_link_idx = i;
                cur_gpa_ppn = p;
                chained = true;
                break;
            }
            if (!valid_ppns(p,n) || (uint64_t)p >= max_ppn || (uint64_t)n > max_ppn - (uint64_t)p ||
                host_ppn((uint64_t)p) > 0xFFFFFFFFULL) {
                g_bad_ppns++;
                fprintf(stderr,
                        "[SVGA3-PT] GMR-DESC id=%u BAD range pg=%u i=%u ppn=0x%x num=%u max=0x%llx\n",
                        gmr_id, pg, i, p, n, (unsigned long long)max_ppn);
                return 0U;
            }
            out[i].ppn = (uint32_t)(host_ppn((uint64_t)p));
            out[i].numPages = n;
        }
        g_gmr_xlated++;
        if (done) return (uint32_t)first_shadow_ppn;
        if (!chained) return 0U;
    }
    fprintf(stderr, "[SVGA3-PT] GMR-DESC id=%u exceeded max chain pages\n", gmr_id);
    return 0U;
}

static void dump_data_words(const char *tag, uint32_t id, uint64_t leaf_gpa_ppn) {
    uint64_t max_ppn = svga_max_ppn();
    if (leaf_gpa_ppn == 0 || leaf_gpa_ppn >= max_ppn || !valid_ppns(leaf_gpa_ppn,1)) return;
    const uint32_t *w = (const uint32_t *)svga_gpa_va(leaf_gpa_ppn << 12);
    fprintf(stderr,
            "[SVGA3-PT]   %s id=%u data0(ppn=0x%llx): 0x%08x 0x%08x 0x%08x 0x%08x\n",
            tag, id, (unsigned long long)leaf_gpa_ppn, w[0], w[1], w[2], w[3]);
}

static void dump_pt_sample(const char *tag, uint32_t id, uint64_t guest_base,
                           uint64_t shadow_base, uint32_t pt_depth, uint32_t sz) {
    if (guest_base == 0 || shadow_base == 0) return;
    uint64_t max_ppn = svga_max_ppn();
    if (pt_depth == SVGA_MOBFMT_PT_0 || pt_depth == SVGA_MOBFMT_PT64_0 ||
        pt_depth == SVGA_MOBFMT_RANGE) {
        dump_data_words(tag, id, guest_base);
        return;
    }
    if (guest_base >= max_ppn || !valid_ppns(guest_base,1)) return;
    uint64_t sh_pa = shadow_base << 12;
    if (sh_pa < g_dma_pa || sh_pa - g_dma_pa + 4096ULL > g_dma_size) return;
    const uint8_t *g_tbl = svga_gpa_va(guest_base << 12);
    const uint8_t *s_tbl = g_dma_va + (sh_pa - g_dma_pa);
    bool is64 = (pt_depth == SVGA_MOBFMT_PT64_1 || pt_depth == SVGA_MOBFMT_PT64_2);
    bool is_l2 = (pt_depth == SVGA_MOBFMT_PT_2 || pt_depth == SVGA_MOBFMT_PT64_2);
    uint64_t pages = sz ? (((uint64_t)sz + 4095ULL) >> 12) : 0ULL;

    if (is64) {
        const uint64_t *gi = (const uint64_t *)g_tbl;
        const uint64_t *so = (const uint64_t *)s_tbl;
        fprintf(stderr,
                "[SVGA3-PT]   %s id=%u %s[0..3]: 0x%llx->0x%llx 0x%llx->0x%llx 0x%llx->0x%llx 0x%llx->0x%llx (pgs=%llu)\n",
                tag, id, is_l2 ? "L2" : "L1",
                (unsigned long long)gi[0], (unsigned long long)so[0],
                (unsigned long long)gi[1], (unsigned long long)so[1],
                (unsigned long long)gi[2], (unsigned long long)so[2],
                (unsigned long long)gi[3], (unsigned long long)so[3],
                (unsigned long long)pages);
        if (!is_l2) {
            dump_data_words(tag, id, gi[0]);
        } else if (gi[0] != 0 && valid_ppns(gi[0],1) && gi[0] < max_ppn && so[0] != 0) {
            uint64_t l1_pa = so[0] << 12;
            if (l1_pa >= g_dma_pa && l1_pa - g_dma_pa + 4096ULL <= g_dma_size) {
                const uint64_t *gl1 = (const uint64_t *)svga_gpa_va(gi[0] << 12);
                const uint64_t *sl1 = (const uint64_t *)(g_dma_va + (l1_pa - g_dma_pa));
                fprintf(stderr,
                        "[SVGA3-PT]   %s id=%u L1[0][0..3]: 0x%llx->0x%llx 0x%llx->0x%llx 0x%llx->0x%llx 0x%llx->0x%llx\n",
                        tag, id,
                        (unsigned long long)gl1[0], (unsigned long long)sl1[0],
                        (unsigned long long)gl1[1], (unsigned long long)sl1[1],
                        (unsigned long long)gl1[2], (unsigned long long)sl1[2],
                        (unsigned long long)gl1[3], (unsigned long long)sl1[3]);
                dump_data_words(tag, id, gl1[0]);
            }
        }
    } else {
        const uint32_t *gi = (const uint32_t *)g_tbl;
        const uint32_t *so = (const uint32_t *)s_tbl;
        fprintf(stderr,
                "[SVGA3-PT]   %s id=%u %s[0..3]: 0x%x->0x%x 0x%x->0x%x 0x%x->0x%x 0x%x->0x%x (pgs=%llu)\n",
                tag, id, is_l2 ? "L2" : "L1",
                gi[0], so[0], gi[1], so[1], gi[2], so[2], gi[3], so[3],
                (unsigned long long)pages);
        if (!is_l2) dump_data_words(tag, id, (uint64_t)gi[0]);
    }
}

static bool xlate_3d_cmd(uint32_t id, uint8_t *hdr_ptr, uint8_t *body, uint32_t size,
                         bool trace, CbStage *stage) {
    bool ok = false;
    switch (id) {
    case SVGA_3D_CMD_SET_OTABLE_BASE:
        if (size < sizeof(SvgaCmdSetOtableBase)) return false;
        {
            SvgaCmdSetOtableBase c;
            memcpy(&c, body, sizeof(c));
            uint64_t orig = c.baseAddress;
            uint64_t hp = xlate_pt_chain(c.baseAddress, c.ptDepth, c.sizeInBytes, &ok, "OTABLE32", 0U, NULL);
            if (trace) {
                fprintf(stderr,
                        "[SVGA3-PT]   OTABLE32 type=%u base=0x%llx->0x%llx sz=%u valid=%u ptDepth=%u ok=%d\n",
                        c.type, (unsigned long long)orig, (unsigned long long)hp,
                        c.sizeInBytes, c.validSizeInBytes, c.ptDepth, ok ? 1 : 0);
                if (ok) dump_pt_sample("OTABLE32", c.type, orig, hp, c.ptDepth, c.sizeInBytes);
            }
            if (!ok || hp > 0xFFFFFFFFULL) return false;
            c.baseAddress = (uint32_t)hp;
            memcpy(body, &c, sizeof(c));
            leaf_clear(&leaves);
            g_otables_xlated++;
        }
        return true;
    case SVGA_3D_CMD_SET_OTABLE_BASE64:
    case SVGA_3D_CMD_GROW_OTABLE:
        if (size < sizeof(SvgaCmdSetOtableBase64)) return false;
        {
            SvgaCmdSetOtableBase64 c;
            memcpy(&c, body, sizeof(c));
            const char *tag = (id == SVGA_3D_CMD_GROW_OTABLE) ? "GROW_OT" : "OTABLE64";
            uint64_t orig = c.baseAddress;
            uint64_t hp = xlate_pt_chain(c.baseAddress, c.ptDepth, c.sizeInBytes, &ok, tag, 0U, NULL);
            if (trace) {
                fprintf(stderr,
                        "[SVGA3-PT]   %s type=%u base=0x%llx->0x%llx sz=%u valid=%u ptDepth=%u ok=%d\n",
                        tag, c.type, (unsigned long long)orig, (unsigned long long)hp,
                        c.sizeInBytes, c.validSizeInBytes, c.ptDepth, ok ? 1 : 0);
                if (ok) dump_pt_sample(tag, c.type, orig, hp, c.ptDepth, c.sizeInBytes);
            }
            if (!ok) return false;
            c.baseAddress = hp;
            memcpy(body, &c, sizeof(c));
            leaf_clear(&leaves);
            g_otables_xlated++;
        }
        return true;
    case SVGA_3D_CMD_DEFINE_GB_MOB:
        if (size < sizeof(SvgaCmdDefineGbMob)) return false;
        {
            SvgaCmdDefineGbMob c;
            memcpy(&c, body, sizeof(c));
            uint64_t orig = c.base;
            PtPageVec op_pts = {0};
            uint64_t hp = xlate_pt_chain(c.base, c.ptDepth, c.sizeInBytes, &ok, "MOB32", 0U, &op_pts);
            if (trace) {
                fprintf(stderr,
                        "[SVGA3-PT]   MOB32 id=%u ptDepth=%u base=0x%llx->0x%llx sz=%u ok=%d\n",
                        c.mobid, c.ptDepth, (unsigned long long)orig, (unsigned long long)hp,
                        c.sizeInBytes, ok ? 1 : 0);
                if (ok) dump_pt_sample("MOB32", c.mobid, orig, hp, c.ptDepth, c.sizeInBytes);
            }
            if (!ok || hp > 0xFFFFFFFFULL) {
                pt_vec_reclaim_locked(&op_pts);
                return false;
            }
            if (stage) {
                MobOp op;
                memset(&op, 0, sizeof(op));
                op.is_destroy = false;
                op.mobid = c.mobid;
                op.pt_depth = c.ptDepth;
                op.size_bytes = c.sizeInBytes;
                op.guest_base_ppn = orig;
                op.pts = op_pts;
                if (!cb_stage_push(stage, &op)) {
                    pt_vec_reclaim_locked(&op_pts);
                    return false;
                }
            } else {
                free(op_pts.offs);
            }
            c.base = (uint32_t)hp;
            memcpy(body, &c, sizeof(c));
            g_mobs_xlated++;
        }
        return true;
    case SVGA_3D_CMD_DEFINE_GB_MOB64:
    case SVGA_3D_CMD_REDEFINE_GB_MOB64:
        if (size < sizeof(SvgaCmdDefineGbMob64)) return false;
        {
            SvgaCmdDefineGbMob64 c;
            memcpy(&c, body, sizeof(c));
            const char *tag = (id == SVGA_3D_CMD_REDEFINE_GB_MOB64) ? "REMOB64" : "MOB64";
            uint64_t orig = c.base;
            PtPageVec op_pts = {0};
            uint64_t hp = xlate_pt_chain(c.base, c.ptDepth, c.sizeInBytes, &ok, tag, 0U, &op_pts);
            if (trace) {
                fprintf(stderr,
                        "[SVGA3-PT]   %s id=%u ptDepth=%u base=0x%llx->0x%llx sz=%u ok=%d\n",
                        tag, c.mobid, c.ptDepth, (unsigned long long)orig,
                        (unsigned long long)hp, c.sizeInBytes, ok ? 1 : 0);
                if (ok) dump_pt_sample(tag, c.mobid, orig, hp, c.ptDepth, c.sizeInBytes);
            }
            if (!ok) {
                pt_vec_reclaim_locked(&op_pts);
                return false;
            }
            if (stage) {
                MobOp op;
                memset(&op, 0, sizeof(op));
                op.is_destroy = false;
                op.mobid = c.mobid;
                op.pt_depth = c.ptDepth;
                op.size_bytes = c.sizeInBytes;
                op.guest_base_ppn = orig;
                op.pts = op_pts;
                if (!cb_stage_push(stage, &op)) {
                    pt_vec_reclaim_locked(&op_pts);
                    return false;
                }
            } else {
                free(op_pts.offs);
            }
            c.base = hp;
            memcpy(body, &c, sizeof(c));
            g_mobs_xlated++;
        }
        return true;
    case SVGA_3D_CMD_ENABLE_GART:
    case SVGA_3D_CMD_DISABLE_GART: {
        /* #130/#131/#132: vm3dmp.sys skips ENABLE/DISABLE_GART under SVGA_ID_3 (is_svga3=1),
         * and Fusion ARM64 15ad:0406 rejects 1120 with COMMAND_ERROR (3) + IRQFLAG_ERROR (0x10),
         * halting CTX_0. Rewrite 1120/1121 in-place to SVGA_3D_CMD_NOP (1119), preserving
         * h.size and zeroing payload so the CB stream stays aligned without leaking data. */
        if (SVGA_TRACE_COMMANDS && g_log_gart_nop < 8U) {
            g_log_gart_nop++;
            uint32_t w[3] = {0, 0, 0};
            if (size >= 4U) memcpy(&w[0], body, 4);
            if (size >= 8U) memcpy(&w[1], body + 4, 4);
            if (size >= 12U) memcpy(&w[2], body + 8, 4);
            fprintf(stderr,
                    "[SVGA3-PT] rewrite %s -> 3D_NOP id=%u sz=%u a0=%u a1=0x%x a2=%u\n",
                    (id == SVGA_3D_CMD_ENABLE_GART) ? "ENABLE_GART" : "DISABLE_GART",
                    id, size, w[0], w[1], w[2]);
        }
        uint32_t nop_id = SVGA_3D_CMD_NOP;
        memcpy(hdr_ptr, &nop_id, 4);
        if (size > 0U) memset(body, 0, size);
        return true;
    }
    case SVGA_3D_CMD_MAP_MOB_INTO_GART: {
        uint32_t w[2] = {0, 0};
        if (size >= 8U) memcpy(w, body, 8);
        if (SVGA_TRACE_COMMANDS && (trace || log_under_limit(&g_log_gart_nop, 32U))) {
            fprintf(stderr,
                    "[SVGA3-PT]   PASSTHRU MAP_MOB_INTO_GART mobid=%u gartOff=0x%x sz=%u\n",
                    w[0], w[1], size);
        }
        return true;
    }
    case SVGA_3D_CMD_UNMAP_GART_RANGE: {
        uint32_t w[2] = {0, 0};
        if (size >= 8U) memcpy(w, body, 8);
        if (SVGA_TRACE_COMMANDS && (trace || log_under_limit(&g_log_gart_nop, 32U))) {
            fprintf(stderr,
                    "[SVGA3-PT]   PASSTHRU UNMAP_GART_RANGE gartOff=0x%x numPages=%u sz=%u\n",
                    w[0], w[1], size);
        }
        return true;
    }
    case SVGA_3D_CMD_NOP:
        if (trace) fprintf(stderr, "[SVGA3-PT]   3D_NOP sz=%u\n", size);
        return true;
    case SVGA_3D_CMD_DESTROY_GB_MOB:
        if (size < 4U) return false;
        {
            uint32_t mobid = 0;
            memcpy(&mobid, body, 4);
            if (trace) {
                fprintf(stderr, "[SVGA3-PT]   DESTROY_MOB id=%u\n", mobid);
            }
            if (stage) {
                MobOp op;
                memset(&op, 0, sizeof(op));
                op.is_destroy = true;
                op.mobid = mobid;
                if (!cb_stage_push(stage, &op)) return false;
            }
        }
        return true;
    default:
        return true;
    }
}

static bool xlate_cmd_stream(uint8_t *buf, uint32_t len, uint32_t ctx_id,
                             uint32_t flags, bool trace, CbStage *stage) {
    if (ctx_id == SVGA_CB_CONTEXT_DEVICE) {
        if (trace && len >= 4U) {
            uint32_t dcmd = 0, a0 = 0, a1 = 0;
            memcpy(&dcmd, buf, 4);
            if (len >= 8U) memcpy(&a0, buf + 4, 4);
            if (len >= 12U) memcpy(&a1, buf + 8, 4);
            fprintf(stderr, "[SVGA3-PT]   DC_CMD id=%u a0=0x%x a1=0x%x len=%u\n",
                    dcmd, a0, a1, len);
        }
        return true;
    }
    bool dx_only = (flags & SVGA_CB_FLAG_DX_CTX) != 0;
    uint32_t pos = 0;
    uint32_t ncmd = 0;

    while (pos + 4U <= len) {
        uint32_t cmd_id = 0;
        memcpy(&cmd_id, buf + pos, 4);

        if (dx_only || (cmd_id >= SVGA_3D_CMD_BASE && cmd_id <= SVGA_3D_CMD_MAX)) {
            if (pos + sizeof(Svga3dCmdHdr) > len) {
                fprintf(stderr, "[SVGA3-PT] reject truncated 3D hdr id=%u pos=%u len=%u\n",
                        cmd_id, pos, len);
                return false;
            }
            Svga3dCmdHdr h;
            memcpy(&h, buf + pos, sizeof(h));
            if (h.size > len - pos - sizeof(h)) {
                fprintf(stderr, "[SVGA3-PT] reject oversized 3D cmd id=%u sz=%u pos=%u len=%u\n",
                        h.id, h.size, pos, len);
                return false;
            }
            if (trace && ncmd < 16U) {
                fprintf(stderr, "[SVGA3-PT]   cmd[%u] off=0x%x id=%u sz=%u\n",
                        ncmd, pos, h.id, h.size);
            }
            if (!xlate_3d_cmd(h.id, buf + pos, buf + pos + sizeof(h), h.size, trace && ncmd < 16U, stage))
                return false;
            pos += (uint32_t)sizeof(h) + h.size;
            ncmd++;
            continue;
        }

        if (trace && ncmd < 16U) {
            fprintf(stderr, "[SVGA3-PT]   base[%u] off=0x%x id=%u\n", ncmd, pos, cmd_id);
        }
        ncmd++;
        switch (cmd_id) {
        case SVGA_CMD_UPDATE:
            if (pos + 20U > len) return false;
            pos += 20U;
            break;
        case SVGA_CMD_FENCE:
            if (pos + 8U > len) return false;
            pos += 8U;
            break;
        case SVGA_CMD_DEFINE_GMRFB:
            if (pos + 20U > len) return false;
            pos += 20U;
            break;
        case SVGA_CMD_BLIT_GMRFB_TO_SCREEN:
            if (pos + 32U > len) return false;
            pos += 32U;
            break;
        case SVGA_CMD_DEFINE_GMR2:
            if (pos + 12U > len) return false;
            pos += 12U;
            break;
        case SVGA_CMD_REMAP_GMR2: {
            if (pos + 4U + sizeof(SvgaCmdRemapGmr2) > len) return false;
            SvgaCmdRemapGmr2 rg;
            memcpy(&rg, buf + pos + 4U, sizeof(rg));
            uint32_t p = pos + 4U + (uint32_t)sizeof(rg);
            if (!(rg.flags & SVGA_REMAP_GMR2_VIA_GMR)) {
                bool is64 = (rg.flags & SVGA_REMAP_GMR2_PPN64) != 0;
                uint32_t cnt = (rg.flags & SVGA_REMAP_GMR2_SINGLE_PPN) ? 1U : rg.numPages;
                uint64_t bytes = (uint64_t)cnt * (is64 ? 8ULL : 4ULL);
                if (bytes > len - p) return false;
                for (uint32_t i = 0; i < cnt; i++) {
                    bool eok = false;
                    if (is64) {
                        uint64_t ppn = 0;
                        memcpy(&ppn, buf + p + i * 8U, 8);
                        uint64_t hp = gpa_ppn_to_hpa_ppn(ppn, &eok);
                        if (!eok) return false;
                        memcpy(buf + p + i * 8U, &hp, 8);
                    } else {
                        uint32_t ppn = 0;
                        memcpy(&ppn, buf + p + i * 4U, 4);
                        uint64_t hp = gpa_ppn_to_hpa_ppn((uint64_t)ppn, &eok);
                        if (!eok || hp > 0xFFFFFFFFULL) return false;
                        uint32_t hp32 = (uint32_t)hp;
                        memcpy(buf + p + i * 4U, &hp32, 4);
                    }
                }
                g_gmr_xlated++;
                pos = p + (uint32_t)bytes;
            } else {
                pos = p;
            }
            break;
        }
        case SVGA_CMD_DEFINE_CURSOR: {
            static bool seen;
            if (!seen) fprintf(stderr, "[CURSOR] DEFINE_CURSOR\n");
            seen = true;
            if (pos + 32U > len) return false;
            uint32_t w = 0, h = 0, ad = 0, xd = 0;
            memcpy(&w, buf + pos + 16U, 4);
            memcpy(&h, buf + pos + 20U, 4);
            memcpy(&ad, buf + pos + 24U, 4);
            memcpy(&xd, buf + pos + 28U, 4);
            uint64_t a_bits = (uint64_t)w * (uint64_t)ad;
            uint64_t x_bits = (uint64_t)w * (uint64_t)xd;
            if (a_bits > UINT64_MAX - 31ULL || x_bits > UINT64_MAX - 31ULL) return false;
            uint64_t a_row = ((a_bits + 31ULL) / 32ULL) * 4ULL;
            uint64_t x_row = ((x_bits + 31ULL) / 32ULL) * 4ULL;
            if (h != 0U && (a_row > UINT64_MAX / (uint64_t)h || x_row > UINT64_MAX / (uint64_t)h))
                return false;
            uint64_t a_bytes = a_row * (uint64_t)h;
            uint64_t x_bytes = x_row * (uint64_t)h;
            uint32_t rem = len - pos - 32U;
            if (a_bytes > rem || x_bytes > rem - a_bytes) return false;
            pos += 32U + (uint32_t)(a_bytes + x_bytes);
            break;
        }
        case SVGA_CMD_DEFINE_ALPHA_CURSOR: {
            static bool seen;
            if (!seen) fprintf(stderr, "[CURSOR] DEFINE_ALPHA_CURSOR\n");
            seen = true;
            if (pos + 24U > len) return false;
            uint32_t w = 0, h = 0;
            memcpy(&w, buf + pos + 16U, 4);
            memcpy(&h, buf + pos + 20U, 4);
            if (w != 0U && h != 0U && (uint64_t)w > (UINT64_MAX / 4ULL) / (uint64_t)h)
                return false;
            uint64_t px = (uint64_t)w * (uint64_t)h * 4ULL;
            if (px > len - pos - 24U) return false;
            pos += 24U + (uint32_t)px;
            break;
        }
        case 45U: /* SVGA_CMD_NOP (zero payload, zero GPAs) */
            pos += 4U;
            break;
        default:
            /* Fail closed on unknown base FIFO commands so trailing commands cannot bypass GPA->HPA translation. */
            fprintf(stderr, "[SVGA3-PT] reject unknown base FIFO cmd_id=%u at pos=%u/%u\n",
                    cmd_id, pos, len);
            return false;
        }
    }
    return true;
}

/* Caller holds g_irq_lock across the mask sample. */
static bool latch_irq_held(uint32_t bits) {
    guest_irq_enter();
    g_irq_reassert |= bits & g_irq_sample;
    uint32_t prev = __atomic_fetch_or(&g_irq_status_latch, bits, __ATOMIC_RELEASE);
    guest_irq_leave();
    return (bits & ~prev & __atomic_load_n(&g_guest_irq_mask, __ATOMIC_RELAXED)) != 0;
}

/* Serialize latch, W1C and mask changes so unmask cannot miss a producer. */
static bool latch_irq_locked(uint32_t bits) {
    if (!bits) return false;
    pthread_mutex_lock(&g_irq_lock);
    bool notify = latch_irq_held(bits);
    pthread_mutex_unlock(&g_irq_lock);
    return notify;
}

/* g_irq_lock serializes the predicate, mask transitions and W1C.
 * Do not touch the CB lock or notify the APIC under this mutex. */
static pthread_cond_t vsync_cv = PTHREAD_COND_INITIALIZER;
static pthread_t vsync_thread;
static bool vsync_running;
#define DEFAULT_VSYNC_HZ 60U
static _Atomic uint32_t g_vsync_hz = DEFAULT_VSYNC_HZ;
// Device policy is installed once at initialization, before vCPUs start.
// Keep the raw virtual register's 30..240 range independent of host policy.
static uint32_t vsync_cap, vsync_override;

static void configure_vsync(void) {
    const char *val = getenv("CHIMERA_VSYNC_HZ");
    vsync_override = 0;
    if (val && *val) {
        char *end;
        unsigned long hz = strtoul(val, &end, 10);
        if (!*end && hz >= 30 && hz <= 240) vsync_override = (uint32_t)hz;
    }
    vsync_cap = vsync_override ? vsync_override : DEFAULT_VSYNC_HZ;
    atomic_store(&g_vsync_hz, vsync_cap);
}

static uint32_t guest_vsync_hz(uint32_t rate) {
    if (vsync_override) return vsync_override;
    if (!rate) return DEFAULT_VSYNC_HZ;
    if (vsync_cap && rate > vsync_cap) return vsync_cap;
    return rate < 30 ? 30 : rate > 240 ? 240 : rate;
}
static _Atomic uint64_t g_vsync_irqs;

static bool vsync_enabled(void) {
    return (__atomic_load_n(&g_guest_irq_mask, __ATOMIC_ACQUIRE) & SVGA_IRQFLAG_HOST_VSYNC) != 0;
}

static bool cb_only_mode(void) {
    return vsync_enabled() && atomic_load_explicit(&guest_cb_mode, memory_order_acquire)
           && !atomic_load(&g_warned_fifo_cmd);
}

static void clear_vsync_locked(void) {
    guest_irq_enter();
    g_irq_sample &= ~SVGA_IRQFLAG_HOST_VSYNC;
    g_irq_reassert &= ~SVGA_IRQFLAG_HOST_VSYNC;
    __atomic_fetch_and(&g_irq_status_latch, ~SVGA_IRQFLAG_HOST_VSYNC, __ATOMIC_RELEASE);
    guest_irq_leave();
}

static uint64_t monotonic_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000000000ULL + ts.tv_nsec;
}

static void *vsync_main(void *arg) {
    /* Stay on the fair scheduler. Let Linux choose an available worker
     * CPU so one runner no longer takes every VSYNC preemption.
     * Reapply the service mask on S3 resume (created by the pinned BSP).
     * Keep the absolute periodic sleep precise without polling. */
    cpu_set_t workers;
    CPU_ZERO(&workers);
    for (unsigned i = 1; i < 5; ++i) CPU_SET(i, &workers);
    (void)pthread_setaffinity_np(pthread_self(), sizeof workers, &workers);
    (void)prctl(PR_SET_TIMERSLACK, 1UL, 0UL, 0UL, 0UL);
    uint64_t v_base = 0, v_next = 0, v_tick = 0;
    uint32_t v_hz = 0;
#ifdef CHIMERA_AVSYNC_PROBE
    uint64_t p_last_ns = 0, p_win_start = 0, p_sum_us = 0, p_min_us = UINT64_MAX, p_max_us = 0, p_cnt = 0;
#endif
    pthread_mutex_lock(&g_irq_lock);
    while (vsync_running) {
        if (!vsync_enabled()) {
            v_base = 0;
            v_next = 0;
            v_tick = 0;
            pthread_cond_wait(&vsync_cv, &g_irq_lock);
            continue;
        }
        pthread_mutex_unlock(&g_irq_lock);
        uint32_t hz = atomic_load(&g_vsync_hz);
        if (!hz) hz = DEFAULT_VSYNC_HZ;
        uint64_t period = 1000000000ULL / hz;
        uint64_t now = monotonic_ns();
        if (hz != v_hz || !v_base || now > v_next + 2 * period) {
            v_hz = hz;
            v_base = now;
            v_tick = 0;
        }
        v_tick++;
        v_next = v_base + (v_tick * 1000000000ULL) / v_hz;
        if (v_tick >= v_hz) {
            v_base = v_next;
            v_tick = 0;
        }
        struct timespec ts = {v_next / 1000000000ULL, v_next % 1000000000ULL};
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) {}
#ifdef CHIMERA_AVSYNC_PROBE
        uint64_t wake_ns = monotonic_ns();
        if (p_last_ns > 0) {
            uint64_t dt_us = (wake_ns - p_last_ns) / 1000ULL;
            if (dt_us < p_min_us) p_min_us = dt_us;
            if (dt_us > p_max_us) p_max_us = dt_us;
            p_sum_us += dt_us;
            p_cnt++;
            if (wake_ns - p_win_start >= 2000000000ULL && p_cnt > 0) {
                uint64_t cv = 0;
#if defined(__aarch64__)
                __asm__ volatile("mrs %0, cntvct_el0" : "=r"(cv));
#endif
                fprintf(stderr, "[AVSYNC-VSYNC] mono_ns=%llu cntvct=%llu hz=%u irqs=%llu min_us=%llu max_us=%llu avg_us=%.1f cb_done=%llu cb_sub_max_us=%llu\n",
                        (unsigned long long)wake_ns, (unsigned long long)cv,
                        atomic_load(&g_vsync_hz), (unsigned long long)atomic_load(&g_vsync_irqs),
                        (unsigned long long)p_min_us, (unsigned long long)p_max_us,
                        (double)p_sum_us / (double)p_cnt,
                        (unsigned long long)g_cbs_completed,
                        (unsigned long long)atomic_load(&cb_submit_max_us));
                p_win_start = wake_ns;
                p_sum_us = 0; p_min_us = UINT64_MAX; p_max_us = 0; p_cnt = 0;
            }
        } else {
            p_win_start = wake_ns;
        }
        p_last_ns = wake_ns;
#endif
        pthread_mutex_lock(&g_irq_lock);
        if (vsync_running && vsync_enabled() &&
            !(__atomic_load_n(&g_irq_status_latch, __ATOMIC_ACQUIRE) & SVGA_IRQFLAG_HOST_VSYNC)) {
            /* Unsampled bit, so no reassert needed. */
            __atomic_fetch_or(&g_irq_status_latch, SVGA_IRQFLAG_HOST_VSYNC, __ATOMIC_RELEASE);
            atomic_fetch_add(&g_vsync_irqs, 1);
            pthread_mutex_unlock(&g_irq_lock);
            svga_notify_irq();
            pthread_mutex_lock(&g_irq_lock);
        }
    }
    pthread_mutex_unlock(&g_irq_lock);
    return NULL;
}

static void start_vsync(void) {
    pthread_mutex_lock(&g_irq_lock);
    if (!vsync_running)
        vsync_running = pthread_create(&vsync_thread, NULL, vsync_main, NULL) == 0;
    bool ok = vsync_running;
    pthread_mutex_unlock(&g_irq_lock);
    if (!ok) fprintf(stderr, "[SVGA3-PT] vsync worker creation failed\n");
}

void bm_svga3_pt_suspend(void) {
    pthread_mutex_lock(&g_irq_lock);
    bool join = vsync_running;
    vsync_running = false;
    clear_vsync_locked();
    pthread_cond_signal(&vsync_cv);
    pthread_mutex_unlock(&g_irq_lock);
    if (join) pthread_join(vsync_thread, NULL);
}

static bool sync_completed_cbs(bool opportunistic) {
    uint64_t mask = __atomic_load_n(&g_cb_active_mask, __ATOMIC_RELAXED);
    if (mask == 0ULL) return false;
    bool notify = false;

    while (mask != 0ULL) {
        uint32_t i = (uint32_t)__builtin_ctzll(mask);
        mask &= (mask - 1ULL);
        CbTrack *t = &g_cb_track[i];
        if (!t->active) {
            __atomic_fetch_and(&g_cb_active_mask, ~(1ULL << i), __ATOMIC_RELEASE);
            continue;
        }
        uint8_t *sh_ptr = g_dma_va + t->shadow_hdr_off;
        uint32_t st = __atomic_load_n((const uint32_t *)sh_ptr, __ATOMIC_ACQUIRE);
        if (st != SVGA_CB_STATUS_NONE) {
            uint32_t err_off = __atomic_load_n((const uint32_t *)(sh_ptr + 4ULL), __ATOMIC_RELAXED);
            if (t->guest_hdr_gpa != ~0ULL) {
                /* A successful CB trylock alone does not make the BSP
                 * poll nonblocking. Reserve the latch before publishing
                 * guest status, or leave the whole CB for the worker or
                 * the next poll. NO_IRQ headers need neither IRQ lock. */
                bool reserve = opportunistic && !t->no_irq;
                if (reserve && pthread_mutex_trylock(&g_irq_lock)) continue;
                /* Publish only device outputs, including for PREEMPTED.
                 * The guest retains its original MOB/PA and resume offset. */
                if (svga_span(t->guest_hdr_gpa, 8)) {
                    uint8_t *gh_va = svga_gpa_va(t->guest_hdr_gpa);
                    memcpy(gh_va + 4ULL, &err_off, 4);
                    __atomic_store_n((uint32_t *)gh_va, st, __ATOMIC_RELEASE);
                }
                if (!t->no_irq) {
                    uint32_t bits = SVGA_IRQFLAG_COMMAND_BUFFER;
                    if (st == SVGA_CB_STATUS_COMMAND_ERROR || st == SVGA_CB_STATUS_CB_HEADER_ERROR ||
                        st == SVGA_CB_STATUS_SUBMISSION_ERROR) bits |= SVGA_IRQFLAG_ERROR;
                    if (reserve) {
                        notify |= latch_irq_held(bits);
                        pthread_mutex_unlock(&g_irq_lock);
                    } else notify |= latch_irq_locked(bits);
                }
                g_cbs_completed++;
                if (st == SVGA_CB_STATUS_PREEMPTED) {
                    g_cbs_preempted++;
                    if (SVGA_TRACE_COMMANDS && log_under_limit(&g_log_preempt, 4U)) {
                        fprintf(stderr,
                                "[SVGA3-PT] CB-DONE #%llu slot=%u ctx=%u id=%llu st=5(PREEMPTED) err=0x%x no_irq=%d latch=0x%x\n",
                                (unsigned long long)t->cb_seq, i, t->ctx_id,
                                (unsigned long long)t->id, err_off,
                                t->no_irq ? 1 : 0,
                                __atomic_load_n(&g_irq_status_latch, __ATOMIC_ACQUIRE));
                    }
                } else if (st != SVGA_CB_STATUS_COMPLETED) {
                    fprintf(stderr,
                            "[SVGA3-PT] CB-DONE #%llu slot=%u ctx=%u id=%llu st=%u err=0x%x no_irq=%d latch=0x%x\n",
                            (unsigned long long)t->cb_seq, i, t->ctx_id,
                            (unsigned long long)t->id, st, err_off,
                            t->no_irq ? 1 : 0,
                            __atomic_load_n(&g_irq_status_latch, __ATOMIC_ACQUIRE));
                }
            } else {
                if (st == SVGA_CB_STATUS_COMPLETED) g_int_cb_ok++;
                else g_int_cb_fail++;
            }
            if (t->reclaim_pts.count > 0U || t->reclaim_pts.offs) {
                pt_vec_reclaim_locked(&t->reclaim_pts);
            }
            atomic_fetch_add_explicit(&cb_done_epoch, 1, memory_order_relaxed);
            t->active = false;
            t->buf_off = 0;
            t->buf_len = 0;
            __atomic_fetch_and(&g_cb_active_mask, ~(1ULL << i), __ATOMIC_RELEASE);
        }
    }
    return notify;
}

static bool sync_completed_cbs_locked(void) {
    return sync_completed_cbs(false);
}

static bool fail_guest_cb_locked(uint64_t hdr_gpa, uint32_t flags, uint64_t id,
                                 uint32_t ctx_id, uint32_t status, uint32_t err_off,
                                 const char *reason) {
    bool notify = false;
    g_cbs_dropped++;
    if (svga_span(hdr_gpa, 8)) {
        uint8_t *gh_va = svga_gpa_va(hdr_gpa);
        memcpy(gh_va + 4ULL, &err_off, 4);
        __atomic_store_n((uint32_t *)gh_va, status, __ATOMIC_RELEASE);
    }
    if (!(flags & SVGA_CB_FLAG_NO_IRQ)) {
        uint32_t bits = SVGA_IRQFLAG_COMMAND_BUFFER;
        if (status == SVGA_CB_STATUS_COMMAND_ERROR) bits |= SVGA_IRQFLAG_ERROR;
        notify = latch_irq_locked(bits);
    }
    fprintf(stderr,
            "[SVGA3-PT] CB-DROP reason=%s ctx=%u id=%llu flags=0x%x hdr_gpa=0x%llx st=%u latch=0x%x\n",
            reason, ctx_id, (unsigned long long)id, flags,
            (unsigned long long)hdr_gpa, status,
            __atomic_load_n(&g_irq_status_latch, __ATOMIC_ACQUIRE));
    return notify;
}

// g_cb_lock serializes slot selection and publication. Each active bit
// covers the lifetime of its header, including deferred PT reclamation.
static uint32_t next_cb_slot_locked(void) {
    uint64_t free_mask = ~__atomic_load_n(&g_cb_active_mask, __ATOMIC_RELAXED);
    if (!free_mask) return CB_SLOTS;
    uint64_t tail = free_mask & (~0ULL << g_cb_next_slot);
    uint32_t slot = __builtin_ctzll(tail ? tail : free_mask);
    g_cb_next_slot = (slot + 1U) % CB_SLOTS;
    return slot;
}

static bool alloc_cb_buf_locked(uint64_t alen, uint64_t *off_out);

/* Submit an internal host-originated CB (never writes back to guest RAM).
 * Returns SVGA_CB_STATUS_* (or 0xFFFFFFFFU if no shadow slot/buffer available). */
static uint32_t submit_internal_cb_locked(uint32_t ctx_id, const void *cmd, uint32_t len,
                                          uint32_t wait_ms, bool *notify_out) {
    if (!g_dma_va || g_dma_size < CB_BUF_AREA_OFF + 4096ULL || len == 0 || len > 4096U)
        return 0xFFFFFFFFU;
    bool notify = sync_completed_cbs_locked();

    uint32_t slot = next_cb_slot_locked();
    if (slot == CB_SLOTS) {
        if (notify && notify_out) *notify_out = true;
        return 0xFFFFFFFFU;
    }

    uint64_t alen = align_up((uint64_t)len, 64ULL);
    uint64_t buf_off = 0;
    if (!alloc_cb_buf_locked(alen, &buf_off)) {
        if (notify && notify_out) *notify_out = true;
        return 0xFFFFFFFFU;
    }

    uint8_t *scmd = g_dma_va + buf_off;
    uint64_t scmd_hpa = g_dma_pa + buf_off;
    memcpy(scmd, cmd, len);

    uint64_t sh_off = (uint64_t)slot * sizeof(SvgaCbHdr);
    SvgaCbHdr *sh = (SvgaCbHdr *)(g_dma_va + sh_off);
    uint64_t sh_hpa = g_dma_pa + sh_off;

    SvgaCbHdr tmp;
    memset(&tmp, 0, sizeof(tmp));
    tmp.status = SVGA_CB_STATUS_NONE;
    tmp.id = 0x4348494D00000000ULL | (g_int_cbs + 1ULL);
    tmp.flags = SVGA_CB_FLAG_NO_IRQ;
    tmp.length = len;
    tmp.ptr.pa = scmd_hpa;
    memcpy(sh, &tmp, sizeof(*sh));
    dma_wmb();

    g_cb_track[slot].active = true;
    g_cb_track[slot].no_irq = true;
    g_cb_track[slot].guest_hdr_gpa = ~0ULL;
    g_cb_track[slot].shadow_hdr_off = sh_off;
    g_cb_track[slot].buf_off = buf_off;
    g_cb_track[slot].buf_len = alen;
    __atomic_fetch_or(&g_cb_active_mask, 1ULL << slot, __ATOMIC_RELEASE);

    // g_reg_lock excludes slot reuse even if a worker reaps the header
    // during the doorbell or the bounded internal completion wait.
    pthread_mutex_unlock(&g_cb_lock);
    hw_w32(SVGA_REG_CMD_HI, (uint32_t)(sh_hpa >> 32));
#if defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    hw_w32(SVGA_REG_CMD_LO, (uint32_t)(sh_hpa & ~0x3FULL) | (ctx_id & SVGA_CB_CONTEXT_MASK));
    uint32_t st = SVGA_CB_STATUS_NONE;
    uint32_t spins = wait_ms * 10U;
    for (uint32_t s = 0; s <= spins; s++) {
        st = __atomic_load_n((const uint32_t *)(g_dma_va + sh_off), __ATOMIC_ACQUIRE);
        if (st != SVGA_CB_STATUS_NONE) break;
        if (s < spins) usleep(100);
    }
    pthread_mutex_lock(&g_cb_lock);
    g_int_cbs++;
    if (sync_completed_cbs_locked()) notify = true;
    if (notify && notify_out) *notify_out = true;
    return st;
}

static bool alloc_cb_buf_locked(uint64_t alen, uint64_t *off_out) {
    uint64_t arena_sz = g_cb_buf_end - CB_BUF_AREA_OFF;
    if (alen == 0 || alen > arena_sz) return false;

    uint64_t active_mask = __atomic_load_n(&g_cb_active_mask, __ATOMIC_RELAXED);
    uint64_t cand = g_cb_buf_off;
    if (!active_mask) {
        if (cand < CB_BUF_AREA_OFF || cand > g_cb_buf_end - alen) cand = CB_BUF_AREA_OFF;
        *off_out = cand;
        g_cb_buf_off = cand + alen == g_cb_buf_end ? CB_BUF_AREA_OFF : cand + alen;
        return true;
    }
    bool wrapped = false;
    for (uint32_t iter = 0; iter < CB_SLOTS + 4U; iter++) {
        if (cand < CB_BUF_AREA_OFF || cand > g_cb_buf_end || alen > g_cb_buf_end - cand) {
            if (wrapped) return false;
            wrapped = true;
            cand = CB_BUF_AREA_OFF;
        }
        bool hit = false;
        uint64_t bump = cand;
        uint64_t m = active_mask;
        while (m != 0ULL) {
            uint32_t i = (uint32_t)__builtin_ctzll(m);
            m &= (m - 1ULL);
            const CbTrack *t = &g_cb_track[i];
            if (!t->active || t->buf_len == 0) continue;
            if (cand < t->buf_off + t->buf_len && cand + alen > t->buf_off) {
                uint64_t next = align_up(t->buf_off + t->buf_len, 64ULL);
                if (!hit || next > bump) bump = next;
                hit = true;
            }
        }
        if (!hit) {
            *off_out = cand;
            g_cb_buf_off = (cand + alen >= g_cb_buf_end) ? CB_BUF_AREA_OFF : (cand + alen);
            return true;
        }
        cand = bump;
    }
    return false;
}

static bool submit_guest_cb_locked(uint32_t reg_low_off, uint32_t val, uint32_t hi_val) {
    if (!g_dma_va || g_dma_size < CB_BUF_AREA_OFF + 4096ULL) {
        g_cbs_dropped++;
        return latch_irq_locked(SVGA_IRQFLAG_ERROR);
    }
    bool notify = sync_completed_cbs_locked();

    uint64_t hdr_gpa = ((uint64_t)hi_val << 32) | (uint64_t)(val & ~0x3FU);
    uint32_t ctx_id = val & SVGA_CB_CONTEXT_MASK;
    if ((hdr_gpa & 0x3FULL) != 0 || !svga_span(hdr_gpa, sizeof(SvgaCbHdr))) {
        g_cbs_dropped++;
        fprintf(stderr, "[SVGA3-PT] drop invalid CB hdr_gpa=0x%llx\n", (unsigned long long)hdr_gpa);
        return latch_irq_locked(SVGA_IRQFLAG_ERROR) || notify;
    }

    SvgaCbHdr gh;
    memcpy(&gh, svga_gpa_va(hdr_gpa), sizeof(gh));

    uint32_t slot = next_cb_slot_locked();
    if (slot == CB_SLOTS) {
        if (fail_guest_cb_locked(hdr_gpa, gh.flags, gh.id, ctx_id,
                                 SVGA_CB_STATUS_QUEUE_FULL, 0U, "slot-full"))
            notify = true;
        return notify;
    }

    bool is_mob_cb = (gh.flags & SVGA_CB_FLAG_MOB) != 0U;
    SvgaCbHdr tmp = gh;
    tmp.flags = gh.flags & ~SVGA_CB_FLAG_MOB; /* preserves DX_CTX (0x2) & NO_IRQ (0x1) */
    memset(tmp.mustBeZero, 0, sizeof(tmp.mustBeZero));
    uint64_t buf_off = 0, buf_len = 0;
    uint64_t cmd_gpa = 0;
    uint64_t scmd_hpa = 0;
    uint64_t cb_seq = g_cbs_submitted + 1ULL;
    bool trace = SVGA_TRACE_COMMANDS && cb_seq <= 32ULL;
    uint32_t first_id = 0U, first_sz = 0U;
    CbStage stage = {0};

    if (gh.length > 0) {
        if (gh.length > (g_cb_buf_end - CB_BUF_AREA_OFF)) {
            if (fail_guest_cb_locked(hdr_gpa, gh.flags, gh.id, ctx_id,
                                     SVGA_CB_STATUS_COMMAND_ERROR, 0U, "out-of-range"))
                notify = true;
            return notify;
        }
        uint64_t rtop = svga_ram_top();
        if (!is_mob_cb && (gh.offset > rtop || gh.ptr.pa > rtop - gh.offset ||
                           !svga_span(gh.ptr.pa + gh.offset, gh.length))) {
            if (fail_guest_cb_locked(hdr_gpa, gh.flags, gh.id, ctx_id,
                                     SVGA_CB_STATUS_COMMAND_ERROR, 0U, "out-of-range"))
                notify = true;
            return notify;
        }
        uint64_t alen = align_up((uint64_t)gh.length, 64ULL);
        if (!alloc_cb_buf_locked(alen, &buf_off)) {
            if (fail_guest_cb_locked(hdr_gpa, gh.flags, gh.id, ctx_id,
                                     SVGA_CB_STATUS_QUEUE_FULL, 0U, "buf-full"))
                notify = true;
            return notify;
        }
        uint8_t *scmd = g_dma_va + buf_off;
        scmd_hpa = g_dma_pa + buf_off;
        buf_len = alen;

        if (is_mob_cb) {
            uint32_t mobid = gh.ptr.mob.mobid;
            uint64_t total_off = (uint64_t)gh.ptr.mob.mobOffset + (uint64_t)gh.offset;
            uint32_t mob_pt_depth = 0U;
            const char *greason = "mob-gather-fail";
            if (!gather_mob_cb_locked(mobid, total_off, gh.length, scmd, &mob_pt_depth, &greason)) {
                if (fail_guest_cb_locked(hdr_gpa, gh.flags, gh.id, ctx_id,
                                         SVGA_CB_STATUS_COMMAND_ERROR, 0U, greason))
                    notify = true;
                return notify;
            }
            cmd_gpa = total_off;
            g_mob_cbs++;
            if (gh.length >= 4U) memcpy(&first_id, scmd, 4);
            if (gh.length >= 8U) memcpy(&first_sz, scmd + 4, 4);
            if (trace && log_under_limit(&g_log_mob_cb, 16U)) {
                fprintf(stderr,
                        "[SVGA3-PT] MOB-CB#%llu mobid=%u ptDepth=%u off=0x%llx len=%u flags=0x%x->0x%x dx=%u first=%u/%u\n",
                        (unsigned long long)cb_seq, mobid, mob_pt_depth,
                        (unsigned long long)total_off, gh.length,
                        gh.flags, tmp.flags, gh.dxContext, first_id, first_sz);
            }
        } else {
            cmd_gpa = gh.ptr.pa + gh.offset;
            memcpy(scmd, svga_gpa_va(cmd_gpa), gh.length);
            if (gh.length >= 4U) memcpy(&first_id, scmd, 4);
            if (gh.length >= 8U) memcpy(&first_sz, scmd + 4, 4);
        }
        if (trace) {
            uint32_t mbz_nz = 0U;
            for (int k = 0; k < 6; k++) mbz_nz |= gh.mustBeZero[k];
            fprintf(stderr,
                    "[SVGA3-PT] CB#%llu reg=%s ctx=%u id=%llu flags=0x%x len=%u hdr_gpa=0x%llx %s=0x%llx dx=%u mbz_nz=0x%x first=%u/%u\n",
                    (unsigned long long)cb_seq,
                    (reg_low_off == SVGA_REG_PREPEND_LO) ? "PREP" : "CMD",
                    ctx_id, (unsigned long long)gh.id, gh.flags, gh.length,
                    (unsigned long long)hdr_gpa,
                    is_mob_cb ? "mob_off" : "cmd_gpa",
                    (unsigned long long)cmd_gpa,
                    gh.dxContext, mbz_nz, first_id, first_sz);
            if (cb_seq <= 32ULL) {
                uint32_t nw = gh.length / 4U;
                if (nw > 8U) nw = 8U;
                uint32_t rw[8] = {0};
                if (nw > 0U) memcpy(rw, scmd, nw * 4U);
                fprintf(stderr,
                        "[SVGA3-PT]   raw32(%u): %08x %08x %08x %08x %08x %08x %08x %08x\n",
                        nw, rw[0], rw[1], rw[2], rw[3], rw[4], rw[5], rw[6], rw[7]);
            }
        }
        if (!xlate_cmd_stream(scmd, gh.length, ctx_id, tmp.flags, trace, &stage)) {
            cb_stage_rollback_locked(&stage);
            if (fail_guest_cb_locked(hdr_gpa, gh.flags, gh.id, ctx_id,
                                     SVGA_CB_STATUS_COMMAND_ERROR, 0U, "xlate-fail"))
                notify = true;
            return notify;
        }
        tmp.ptr.pa = scmd_hpa;
        tmp.offset = 0U;
    } else {
        /* Never forward raw guest ptr.pa on zero-length CBs. */
        tmp.ptr.pa = 0ULL;
        tmp.offset = 0U;
        if (trace) {
            fprintf(stderr,
                    "[SVGA3-PT] CB#%llu reg=%s ctx=%u id=%llu flags=0x%x len=0 hdr_gpa=0x%llx dx=%u\n",
                    (unsigned long long)cb_seq,
                    (reg_low_off == SVGA_REG_PREPEND_LO) ? "PREP" : "CMD",
                    ctx_id, (unsigned long long)gh.id, gh.flags,
                    (unsigned long long)hdr_gpa, gh.dxContext);
        }
    }

    uint64_t sh_off = (uint64_t)slot * sizeof(SvgaCbHdr);
    SvgaCbHdr *sh = (SvgaCbHdr *)(g_dma_va + sh_off);
    uint64_t sh_hpa = g_dma_pa + sh_off;

    tmp.status = SVGA_CB_STATUS_NONE;
    memcpy(sh, &tmp, sizeof(*sh));
    dma_wmb();

    cb_stage_commit_locked(&stage, &g_cb_track[slot].reclaim_pts);
    g_cb_track[slot].active = true;
    g_cb_track[slot].no_irq = (gh.flags & SVGA_CB_FLAG_NO_IRQ) != 0;
    g_cb_track[slot].ctx_id = ctx_id;
    g_cb_track[slot].cb_seq = cb_seq;
    g_cb_track[slot].id = gh.id;
    g_cb_track[slot].guest_hdr_gpa = hdr_gpa;
    g_cb_track[slot].shadow_hdr_off = sh_off;
    g_cb_track[slot].sh_hpa = sh_hpa;
    g_cb_track[slot].scmd_hpa = scmd_hpa;
    g_cb_track[slot].buf_off = buf_off;
    g_cb_track[slot].buf_len = buf_len;
    __atomic_fetch_or(&g_cb_active_mask, 1ULL << slot, __ATOMIC_RELEASE);

    /* Trigger order from #21 (vmwgfx_cmdbuf.c:304-313): HIGH first, LOW triggers. */
    uint32_t reg_hi_off = (reg_low_off == SVGA_REG_PREPEND_LO) ? SVGA_REG_PREPEND_HI : SVGA_REG_CMD_HI;
    pthread_mutex_unlock(&g_cb_lock);
    hw_w32(reg_hi_off, (uint32_t)(sh_hpa >> 32));
#if defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    uint64_t hw_start=clock_us();
    hw_w32(reg_low_off, (uint32_t)(sh_hpa & ~0x3FULL) | ctx_id);
    record_max(&hw_cmd_max_us,hw_start);
    pthread_mutex_lock(&g_cb_lock);
    g_cbs_submitted++;
    atomic_store_explicit(&guest_cb_mode, true, memory_order_release);
    __atomic_store_n(&svga_state->cb_mode, 1U, __ATOMIC_RELEASE);
    g_guest_took_over = true;

    /* Fast synchronous completion check (VMware often completes CBs inline). */
    if (sync_completed_cbs_locked()) notify = true;
    if (trace && g_cb_track[slot].active) {
        fprintf(stderr,
                "[SVGA3-PT] CB#%llu queued slot=%u sh_hpa=0x%llx scmd_hpa=0x%llx\n",
                (unsigned long long)cb_seq, slot,
                (unsigned long long)sh_hpa, (unsigned long long)scmd_hpa);
    }
    return notify;
}

// Without an outstanding DMA header there is no status to copy before
// latching the interrupt. The IRQ latch has its own serialization.
static bool forward_irq(uint32_t causes) {
    if (!__atomic_load_n(&g_cb_active_mask, __ATOMIC_ACQUIRE))
        return latch_irq_locked(causes);
    pthread_mutex_lock(&g_cb_lock);
    bool notify = sync_completed_cbs_locked();
    notify |= latch_irq_locked(causes);
    pthread_mutex_unlock(&g_cb_lock);
    return notify;
}

static void *irq_thread_fn(void *arg) {
    bm_pin_worker(1);
    (void)arg;
    struct chimera_irq_ctl ctl;
    memset(&ctl, 0, sizeof(ctl));
    ctl.domain = g_host.domain;
    ctl.bus    = g_host.bus;
    ctl.dev    = g_host.dev;
    ctl.fn     = g_host.fn;
    ctl.op     = CHIMERA_IRQ_OP_WAIT;
    ctl.timeout_ms = 500U;

    uint32_t last_cnt = 0;
    while (__atomic_load_n(&g_irq_th_run, __ATOMIC_ACQUIRE)) {
        ctl.count = last_cnt;
        ctl.rsvd = 0;
        if (ioctl(g_dev_fd, CHIMERA_IOC_IRQ_CTL, &ctl) == 0) {
            /* ISR sets causes before incrementing count. A timeout can
             * sample the old count but consume the new causes. */
            if (ctl.count != last_cnt || ctl.rsvd) {
                last_cnt = ctl.count;
                __atomic_fetch_add(&g_hw_irqs, 1ULL, __ATOMIC_RELAXED);
                bool notify = forward_irq(ctl.rsvd);
                if (notify) svga_notify_irq();
                if (SVGA_TRACE_COMMANDS && log_under_limit(&g_log_irq_th, 16U)) {
                    fprintf(stderr,
                            "[SVGA3-PT] HW-IRQ cnt=%u rsvd=0x%x latch=0x%x mask=0x%x\n",
                            ctl.count, ctl.rsvd,
                            __atomic_load_n(&g_irq_status_latch, __ATOMIC_ACQUIRE),
                            __atomic_load_n(&g_guest_irq_mask, __ATOMIC_ACQUIRE));
                }
            }
        } else if (errno != ETIMEDOUT && errno != EAGAIN && errno != EINTR) {
            /* Restore polling on a permanent WAIT failure. Shutdown still joins. */
            __atomic_store_n(&g_irq_th_run, false, __ATOMIC_RELEASE);
            break;
        }
    }
    return NULL;
}

static bool map_svga_bar(int bar_idx, uint32_t flags, void **mmap_out, size_t *mlen_out,
                         volatile uint8_t **va_out, uint64_t *len_out) {
    struct chimera_bar_map req;
    memset(&req, 0, sizeof(req));
    req.domain  = g_host.domain;
    req.bus     = g_host.bus;
    req.dev     = g_host.dev;
    req.fn      = g_host.fn;
    req.bar_idx = (uint8_t)bar_idx;
    req.pad     = flags;
    if (ioctl(g_dev_fd, CHIMERA_IOC_MAP_BAR, &req) != 0) {
        fprintf(stderr, "[SVGA3-PT] MAP_BAR %04x:%02x:%02x.%u BAR%d failed: %s\n",
                req.domain, req.bus, req.dev, req.fn, bar_idx, strerror(errno));
        return false;
    }
    if (req.is_io || req.len == 0) return false;
    long ps = sysconf(_SC_PAGESIZE);
    uint64_t page_sz = (ps > 0) ? (uint64_t)ps : 4096ULL;
    uint64_t sub = req.phys_start & (page_sz - 1ULL);
    size_t mlen = (size_t)align_up(sub + req.len, page_sz);
    void *ptr = mmap(NULL, mlen, PROT_READ | PROT_WRITE, MAP_SHARED, g_dev_fd, (off_t)req.mmap_off);
    if (ptr == MAP_FAILED) {
        fprintf(stderr, "[SVGA3-PT] mmap BAR%d failed: %s\n", bar_idx, strerror(errno));
        return false;
    }
    *mmap_out = ptr;
    *mlen_out = mlen;
    *va_out = (volatile uint8_t *)ptr + sub;
    *len_out = req.len;
    return true;
}

bool bm_svga3_pt_probe_host(int dev_fd, uint64_t *bar2_len_out, bool *bar2_pref_out,
                            uint32_t *dom, uint8_t *bus, uint8_t *dev, uint8_t *fn) {
    if (dev_fd < 0) return false;
    struct chimera_pci_list *list = calloc(1, sizeof(*list));
    if (!list) return false;
    bool found = false;
    if (ioctl(dev_fd, CHIMERA_IOC_SCAN_PCI, list) == 0) {
        for (uint32_t i = 0; i < list->count && i < CHIMERA_MAX_PCI_DEVS; i++) {
            if (list->devs[i].vendor == SVGA_VENDOR_ID && list->devs[i].device == SVGA3_DEVICE_ID) {
                const struct chimera_pci_dev *d = &list->devs[i];
                uint64_t b2_len = d->bar[2].len;
                if (b2_len == 0) b2_len = BM_SVGA3_BAR2_MAX;
                if (bar2_len_out) *bar2_len_out = round_up_pow2(b2_len, 4096ULL);
                if (bar2_pref_out) *bar2_pref_out = (d->bar[2].flags & SVGA_IORES_PREFETCH) != 0;
                if (dom) *dom = d->domain;
                if (bus) *bus = d->bus;
                if (dev) *dev = d->dev;
                if (fn)  *fn  = d->fn;
                found = true;
                break;
            }
        }
    }
    free(list);
    return found;
}

void bm_svga3_pt_set_guest_bars(uint16_t cmd_reg, uint16_t io_base,
                                uint64_t bar1_gpa, uint64_t bar2_gpa) {
    pthread_mutex_lock(&g_cfg_lock);
    atomic_store_explicit(&g_cmd_reg, (uint16_t)(cmd_reg & 0x0547U), memory_order_release);
    atomic_store_explicit(&g_io_base, io_base, memory_order_release);
    atomic_store_explicit(&g_bar1_gpa, bar1_gpa, memory_order_release);
    atomic_store_explicit(&g_fifo_gpa, bar2_gpa, memory_order_release);
    publish_selector();
    pthread_mutex_unlock(&g_cfg_lock);
}

bool bm_svga3_pt_init(int dev_fd, uint8_t *ram, uint64_t ram_size, uint64_t ram_pa,
                      uint8_t *dma_va, uint64_t dma_pa, uint64_t dma_size,
                      uint32_t scr_w, uint32_t scr_h) {
    if (dev_fd < 0 || !ram || !ram_size || !ram_pa) {
        fprintf(stderr, "[SVGA3-PT] disabled (invalid RAM/fd arguments)\n");
        return false;
    }

    struct chimera_pci_list *list = calloc(1, sizeof(*list));
    if (!list) return false;
    if (ioctl(dev_fd, CHIMERA_IOC_SCAN_PCI, list) != 0) {
        fprintf(stderr, "[SVGA3-PT] SCAN_PCI failed: %s\n", strerror(errno));
        free(list);
        return false;
    }

    bool found = false;
    for (uint32_t i = 0; i < list->count && i < CHIMERA_MAX_PCI_DEVS; i++) {
        if (list->devs[i].vendor == SVGA_VENDOR_ID && list->devs[i].device == SVGA3_DEVICE_ID) {
            g_host = list->devs[i];
            found = true;
            break;
        }
    }
    free(list);
    if (!found) {
        fprintf(stderr, "[SVGA3-PT] no 15ad:0406 SVGA3 device found\n");
        return false;
    }

    g_dev_fd = dev_fd;
    g_ram = ram;
    g_ram_size = ram_size;
    g_ram_pa = ram_pa;
    g_dma_va = dma_va;
    g_dma_pa = dma_pa;
    g_dma_size = dma_size & ~4095ULL;
    g_cb_buf_off = CB_BUF_AREA_OFF;
    g_cb_buf_end = (g_dma_size > CB_BUF_AREA_OFF + CB_BUF_AREA_SZ_DEF + 4096ULL)
                   ? (CB_BUF_AREA_OFF + CB_BUF_AREA_SZ_DEF) : g_dma_size;
    g_pt_off = align_up(g_cb_buf_end, 4096ULL);
    g_pt_cursor = g_pt_off;
    g_cb_next_slot = 0;
    __atomic_store_n(&g_cb_active_mask, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&g_guest_irq_mask, 0, __ATOMIC_RELEASE);
    g_irq_sample = g_irq_reassert = 0;
    __atomic_store_n(&g_irq_status_latch, 0, __ATOMIC_RELEASE);
    g_guest_took_over = false;
    __atomic_store_n(&g_sync_pending, false, __ATOMIC_RELEASE);
    atomic_store(&guest_cb_mode,false);
    __atomic_store_n(&g_guest_cmd_hi, 0U, __ATOMIC_RELEASE);
    g_guest_prepend_hi = 0;
    g_cmd_reg = 7;
    g_guest_irq = BM_SVGA3_GUEST_GSI;
    g_bar1_probe = g_fifo_probe = false;
    memset(g_cb_track, 0, sizeof(g_cb_track));
    if (g_dma_va && g_dma_size >= CB_HDR_AREA_SZ) memset(g_dma_va, 0, CB_HDR_AREA_SZ);

    g_scr_w = scr_w ? scr_w : 1024U;
    g_scr_h = scr_h ? scr_h : 768U;

    /* Unbind host vmwgfx explicitly and enable bus-mastering for true DMA. */
    uint32_t f0 = CHIMERA_BAR_MAP_F_ALLOW_GPU_UNBIND | CHIMERA_BAR_MAP_F_BUS_MASTER;
    if (!map_svga_bar(0, f0, &g_bar0_mmap, &g_bar0_mmap_len, &g_bar0, &g_bar0_len)) return false;
    if (!map_svga_bar(2, CHIMERA_BAR_MAP_F_BUS_MASTER,
                      &g_bar2_mmap, &g_bar2_mmap_len, &g_bar2, &g_bar2_len)) {
        munmap(g_bar0_mmap, g_bar0_mmap_len);
        g_bar0_mmap = NULL; g_bar0 = NULL;
        return false;
    }

    g_io_base = BM_SVGA2_IO_BASE;
    g_io_probe = false;
    g_svga_reg_idx = 0U;
    g_guest_svga_id = SVGA_ID_2;
    g_bar1_asize = round_up_pow2(g_bar2_len, 4096ULL);
    g_bar1_pref  = (g_host.bar[2].flags & SVGA_IORES_PREFETCH) != 0;
    g_fifo_gpa = g_fifo_gpa_def = BM_SVGA3_BAR0_GPA;
    g_bar1_gpa = g_bar1_gpa_def = align_up(g_fifo_gpa + BM_SVGA2_FIFO_SIZE, g_bar1_asize);
    if (g_bar0_len < 0x200ULL || (!g_qemu_pci_mode && g_bar1_gpa + g_bar1_asize > 0xF0000000ULL)) {
        fprintf(stderr, "[SVGA3-PT] BAR layout out of window (bar0=0x%llx vram=0x%llx gpa1=0x%llx)\n",
                (unsigned long long)g_bar0_len, (unsigned long long)g_bar2_len,
                (unsigned long long)g_bar1_gpa);
        munmap(g_bar2_mmap, g_bar2_mmap_len); g_bar2_mmap = NULL; g_bar2 = NULL;
        munmap(g_bar0_mmap, g_bar0_mmap_len); g_bar0_mmap = NULL; g_bar0 = NULL;
        return false;
    }

    /* Allocate 2 MiB virtual SVGA2 FIFO (BAR2) with empty ring pointers. */
    free(g_fifo);
    g_fifo = (uint8_t *)calloc(1, BM_SVGA2_FIFO_SIZE);
    if (!g_fifo) {
        munmap(g_bar2_mmap, g_bar2_mmap_len); g_bar2_mmap = NULL; g_bar2 = NULL;
        munmap(g_bar0_mmap, g_bar0_mmap_len); g_bar0_mmap = NULL; g_bar0 = NULL;
        return false;
    }
    {
        uint32_t *fw = (uint32_t *)g_fifo;
        fw[0] = 4096U;              /* SVGA_FIFO_MIN */
        fw[1] = BM_SVGA2_FIFO_SIZE; /* SVGA_FIFO_MAX */
        fw[2] = 4096U;              /* SVGA_FIFO_NEXT_CMD */
        fw[3] = 4096U;              /* SVGA_FIFO_STOP */
        fw[4] = 0U;                 /* SVGA_FIFO_CAPABILITIES */
        fw[17] = 0U;                /* SVGA_FIFO_BUSY */
    }
    g_warned_fifo_cmd = false;
    g_log_fifo_w = 0;
    g_guest_gmr_id = 0U;
    g_log_gmr = 0U; g_log_irq_th = 0U;
    g_log_devcap = 0U; g_log_misc_reg = 0U;
    g_log_badppn = 0U; g_log_pt_tail = 0U; g_log_gart_nop = 0U; g_log_mob_cb = 0U;
    g_mob_cbs = 0ULL;
    mob_table_free();
    free(g_pt_free_offs); g_pt_free_offs = NULL; g_pt_free_count = 0U; g_pt_free_cap = 0U;

    /* Negotiate SVGA_ID_3 and bring up initial linear BAR2 scanout. */
    hw_w32(SVGA_REG_ID, SVGA_ID_3);
    uint32_t id = hw_r32(SVGA_REG_ID);
    uint32_t vram_sz = hw_r32(SVGA_REG_VRAM_SIZE);
    uint32_t fb_sz   = hw_r32(SVGA_REG_FB_SIZE);
    uint32_t mem_sz  = hw_r32(SVGA_REG_MEM_SIZE);
    uint32_t max_w   = hw_r32(SVGA_REG_MAX_WIDTH);
    uint32_t max_h   = hw_r32(SVGA_REG_MAX_HEIGHT);
    uint32_t caps    = hw_r32(SVGA_REG_CAPS);
    uint32_t caps2   = hw_r32(SVGA_REG_CAPS2);

    g_hw_gb_mem_kb = hw_r32(SVGA_REG_GBOBJECT_MEM_KB);
    svga_state->guest_id = g_guest_svga_id;
    svga_state->caps = caps;
    svga_state->caps2 = caps2;
    svga_state->gb_kb = g_hw_gb_mem_kb;
    svga_state->fifo_size = BM_SVGA2_FIFO_SIZE;
    svga_state->fifo_regs = SVGA_FIFO_NUM_REGS;
    svga_state->fifo_command = svga_state->cb_mode = 0;
    hw_w32(SVGA_REG_IRQMASK, 0);
    if (caps & SVGA_CAP_PITCHLOCK) {
        hw_w32(SVGA_REG_PITCHLOCK, g_scr_w * 4U);
    }
    hw_w32(SVGA_REG_WIDTH, g_scr_w);
    hw_w32(SVGA_REG_HEIGHT, g_scr_h);
    hw_w32(SVGA_REG_BPP, 32U);
    hw_w32(SVGA_REG_ENABLE, 1U);
    hw_w32(SVGA_REG_CFG_DONE, 1U);
    uint32_t depth = hw_r32(SVGA_REG_DEPTH);
    g_bpl = hw_r32(SVGA_REG_BPL);
    if (g_bpl < g_scr_w * 4U) g_bpl = g_scr_w * 4U;
    g_fb_offset = hw_r32(SVGA_REG_FB_OFFSET);
    if ((uint64_t)g_fb_offset + (uint64_t)g_bpl * g_scr_h > g_bar2_len) g_fb_offset = 0U;

    /* Reset dirty-tracking buffer & start SVGA_CB_CONTEXT_0 for SVGA_CMD_UPDATE repaints. */
    g_have_prev_fb = false;
    g_logged_first_upd = false;
    g_prev_fb_sz = (size_t)g_scr_w * (size_t)g_scr_h * 4U;
    free(g_prev_fb);
    g_prev_fb = (uint8_t *)malloc(g_prev_fb_sz);

    uint32_t ctx_st = 0U;
    if (g_dma_va && g_dma_size >= CB_BUF_AREA_OFF + 4096ULL) {
        uint32_t start_cmd[3] = { SVGA_DC_CMD_START_STOP_CONTEXT, 1U, 0U };
        pthread_mutex_lock(&g_reg_lock);
        pthread_mutex_lock(&g_cb_lock);
        ctx_st = submit_internal_cb_locked(SVGA_CB_CONTEXT_DEVICE, start_cmd, sizeof(start_cmd), 20U, NULL);
        pthread_mutex_unlock(&g_cb_lock);
        pthread_mutex_unlock(&g_reg_lock);
    }

    /* Start kernel IRQ forwarder thread (level-triggered storm-guarded in kmod). */
    struct chimera_irq_ctl ctl;
    memset(&ctl, 0, sizeof(ctl));
    ctl.domain = g_host.domain; ctl.bus = g_host.bus; ctl.dev = g_host.dev; ctl.fn = g_host.fn;
    ctl.op = CHIMERA_IRQ_OP_ENABLE;
    if (ioctl(g_dev_fd, CHIMERA_IOC_IRQ_CTL, &ctl) == 0) {
        g_irq_enabled = true;
        __atomic_store_n(&g_irq_th_run, true, __ATOMIC_RELEASE);
        if (pthread_create(&g_irq_th, NULL, irq_thread_fn, NULL) != 0) {
            __atomic_store_n(&g_irq_th_run, false, __ATOMIC_RELEASE);
        } else {
            g_irq_th_started = true;
        }
    } else {
        fprintf(stderr, "[SVGA3-PT] IRQ_CTL ENABLE failed: %s (polling fallback active)\n",
                strerror(errno));
    }

    fprintf(stderr,
            "[SVGA3-PT] ACTIVE host=%04x:%02x:%02x.%u -> slot 0:%u.0 guest=15ad:0405(sub=0405:15ad,r00) "
            "gsi=%u hw_id=0x%08x guest_id=0x%08x "
            "IO=0x%x/0x%x BAR1_VRAM=0x%llx/0x%llx BAR2_FIFO=0x%llx/0x%x "
            "vram=%uMB fb=%uMB mem=%uMB max=%ux%u mode=%ux%u depth=%u bpl=%u fboff=0x%x "
            "caps=0x%08x caps2=0x%08x dma_pa=0x%llx/%lluMB ctx0_st=%u irq=%d\n",
            g_host.domain, g_host.bus, g_host.dev, g_host.fn,
            BM_SVGA3_GUEST_DEV, g_guest_irq, id, g_guest_svga_id,
            (unsigned)g_io_base, BM_SVGA2_IO_SIZE,
            (unsigned long long)g_bar1_gpa, (unsigned long long)g_bar2_len,
            (unsigned long long)g_fifo_gpa, BM_SVGA2_FIFO_SIZE,
            vram_sz >> 20, fb_sz >> 20, mem_sz >> 20, max_w, max_h,
            g_scr_w, g_scr_h, depth, g_bpl, g_fb_offset, caps, caps2,
            (unsigned long long)g_dma_pa, (unsigned long long)(g_dma_size >> 20),
            ctx_st, g_irq_enabled ? 1 : 0);
    configure_vsync();
    start_vsync();
    atomic_store_explicit(&g_active, true, memory_order_release);
    publish_selector();
    return true;
}

void bm_svga3_pt_reset_guest(void) {
    if (!atomic_load_explicit(&g_active, memory_order_acquire)) return;

    bool had_guest = atomic_exchange(&g_guest_took_over, false);
    bool had_cb = atomic_exchange(&guest_cb_mode, false);

    pthread_mutex_lock(&g_reg_lock);
    pthread_mutex_lock(&g_cb_lock);
    pthread_mutex_lock(&g_irq_lock);
    __atomic_store_n(&g_guest_irq_mask, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&g_irq_status_latch, 0U, __ATOMIC_RELEASE);
    g_irq_sample = 0U;
    g_irq_reassert = 0U;
    clear_vsync_locked();
    pthread_mutex_unlock(&g_irq_lock);

    __atomic_store_n(&g_cb_active_mask, 0ULL, __ATOMIC_RELEASE);
    __atomic_store_n(&g_sync_pending, false, __ATOMIC_RELEASE);
    __atomic_store_n(&g_guest_cmd_hi, 0U, __ATOMIC_RELEASE);
    g_guest_prepend_hi = 0U;
    g_svga_reg_idx = 0U;
    g_guest_svga_id = SVGA_ID_2;
    svga_state->guest_id = SVGA_ID_2;
    svga_state->fifo_command = 0U;
    svga_state->cb_mode = 0U;
    g_guest_gmr_id = 0U;
    g_cb_next_slot = 0U;
    g_pt_cursor = g_pt_off;

    for (uint32_t i = 0; i < CB_SLOTS; i++) {
        free(g_cb_track[i].reclaim_pts.offs);
        memset(&g_cb_track[i], 0, sizeof(g_cb_track[i]));
    }
    mob_table_free();
    free(g_pt_free_offs);
    g_pt_free_offs = NULL;
    g_pt_free_count = 0U;
    g_pt_free_cap = 0U;

    if (g_fifo) {
        memset(g_fifo, 0, BM_SVGA2_FIFO_SIZE);
        uint32_t *fw = (uint32_t *)g_fifo;
        fw[0] = 4096U;
        fw[1] = BM_SVGA2_FIFO_SIZE;
        fw[2] = 4096U;
        fw[3] = 4096U;
    }

    if (had_guest || had_cb) {
        /* Drain host SVGA3 and restore clean linear BAR2 scanout for firmware ramfb blit. */
        hw_w32(SVGA_REG_IRQMASK, 0U);
        hw_w32(SVGA_REG_ENABLE, 0U);
        hw_w32(SVGA_REG_CFG_DONE, 0U);
        (void)hw_r32(SVGA_REG_IRQ_STATUS);
        hw_w32(SVGA_REG_IRQ_STATUS, 0xFFFFFFFFU);
        hw_w32(SVGA_REG_ID, SVGA_ID_3);
        uint32_t caps = hw_r32(SVGA_REG_CAPS);
        if (caps & SVGA_CAP_PITCHLOCK) {
            hw_w32(SVGA_REG_PITCHLOCK, g_scr_w * 4U);
        }
        hw_w32(SVGA_REG_WIDTH, g_scr_w);
        hw_w32(SVGA_REG_HEIGHT, g_scr_h);
        hw_w32(SVGA_REG_BPP, 32U);
        hw_w32(SVGA_REG_ENABLE, 1U);
        hw_w32(SVGA_REG_CFG_DONE, 1U);
        g_bpl = hw_r32(SVGA_REG_BPL);
        if (g_bpl < g_scr_w * 4U) g_bpl = g_scr_w * 4U;
        g_fb_offset = hw_r32(SVGA_REG_FB_OFFSET);
        if ((uint64_t)g_fb_offset + (uint64_t)g_bpl * g_scr_h > g_bar2_len) g_fb_offset = 0U;
        if (g_dma_va && g_dma_size >= CB_BUF_AREA_OFF + 4096ULL) {
            memset(g_dma_va, 0, CB_HDR_AREA_SZ);
            uint32_t start_cmd[3] = { SVGA_DC_CMD_START_STOP_CONTEXT, 1U, 0U };
            (void)submit_internal_cb_locked(SVGA_CB_CONTEXT_DEVICE, start_cmd, sizeof(start_cmd), 20U, NULL);
        }
        fprintf(stderr, "[SVGA3-PT] guest reset -> restored internal %ux%u ramfb scanout\n",
                g_scr_w, g_scr_h);
    }

    g_have_prev_fb = false;
    pthread_mutex_unlock(&g_cb_lock);
    pthread_mutex_unlock(&g_reg_lock);
    publish_selector();
}

void bm_svga3_pt_shutdown(void) {
    if (!atomic_exchange(&g_active, false)) return;
    publish_selector();
    bm_svga3_pt_suspend();
    if (g_irq_th_started) {
        __atomic_store_n(&g_irq_th_run, false, __ATOMIC_RELEASE);
        pthread_join(g_irq_th, NULL);
        g_irq_th_started = false;
    }
    if (g_irq_enabled && g_dev_fd >= 0) {
        struct chimera_irq_ctl ctl;
        memset(&ctl, 0, sizeof(ctl));
        ctl.domain = g_host.domain; ctl.bus = g_host.bus; ctl.dev = g_host.dev; ctl.fn = g_host.fn;
        ctl.op = CHIMERA_IRQ_OP_DISABLE;
        (void)ioctl(g_dev_fd, CHIMERA_IOC_IRQ_CTL, &ctl);
        g_irq_enabled = false;
    }
    for (uint32_t i = 0; i < CB_SLOTS; i++) {
        free(g_cb_track[i].reclaim_pts.offs);
        g_cb_track[i].reclaim_pts.offs = NULL;
        g_cb_track[i].reclaim_pts.count = 0U;
        g_cb_track[i].reclaim_pts.cap = 0U;
    }
    mob_table_free();
    free(g_pt_free_offs); g_pt_free_offs = NULL; g_pt_free_count = 0U; g_pt_free_cap = 0U;
    free(g_fifo); g_fifo = NULL;
    free(g_prev_fb); g_prev_fb = NULL; g_prev_fb_sz = 0; g_have_prev_fb = false;
    if (g_bar2_mmap) { munmap(g_bar2_mmap, g_bar2_mmap_len); g_bar2_mmap = NULL; g_bar2 = NULL; }
    if (g_bar0_mmap) { munmap(g_bar0_mmap, g_bar0_mmap_len); g_bar0_mmap = NULL; g_bar0 = NULL; }
}

bool bm_svga3_pt_active(void) {
    return atomic_load_explicit(&g_active, memory_order_acquire);
}

bool bm_svga3_pt_host_bdf(uint32_t *dom, uint8_t *bus, uint8_t *dev, uint8_t *fn) {
    if (!g_active) return false;
    if (dom) *dom = g_host.domain;
    if (bus) *bus = g_host.bus;
    if (dev) *dev = g_host.dev;
    if (fn)  *fn  = g_host.fn;
    return true;
}

void bm_svga3_pt_set_guest_hidden(bool hidden) {
    atomic_store_explicit(&g_guest_hidden, hidden, memory_order_release);
}

bool bm_svga3_pt_guest_visible(void) {
    return atomic_load_explicit(&g_active, memory_order_acquire) &&
           !atomic_load_explicit(&g_guest_hidden, memory_order_acquire);
}

bool bm_svga3_pt_pci_hit(uint8_t bus, uint8_t dev, uint8_t fn) {
    return bm_svga3_pt_guest_visible() && bus == 0 && dev == BM_SVGA3_GUEST_DEV && fn == 0;
}

static uint32_t svga_cfg_read_dw(uint32_t reg) {
    reg &= ~3U;
    switch (reg) {
    /* WHQL-clean SVGA2 (15ad:0405 SUBSYS_040515AD REV_00) facade over real SVGA3 backend. */
    case 0x00: return ((uint32_t)SVGA2_DEVICE_ID << 16) | (uint32_t)SVGA_VENDOR_ID;
    case 0x04: return (uint32_t)g_cmd_reg | 0x100000;
    case 0x08: return 0x03000000U; /* Display VGA, REV_00 */
    case 0x0C: return 0x00000000U;
    case 0x10: /* BAR0: 16 B I/O ports */
        return g_io_probe ? 0xFFFFFFF1U : ((uint32_t)(g_io_base & ~0xFU) | 1U);
    case 0x14: { /* BAR1: 128 MiB 32-bit pref MEM -> real SVGA3 BAR2 VRAM */
        uint32_t tb = g_bar1_pref ? 0x08U : 0x00U;
        return g_bar1_probe ? ((~(uint32_t)(g_bar1_asize - 1ULL) & ~0xFU) | tb)
                            : (((uint32_t)g_bar1_gpa & ~0xFU) | tb);
    }
    case 0x18: /* BAR2: 2 MiB 32-bit MEM -> virtual FIFO */
        return g_fifo_probe ? (~(uint32_t)(BM_SVGA2_FIFO_SIZE - 1U) & ~0xFU)
                            : ((uint32_t)g_fifo_gpa & ~0xFU);
    case 0x1C: return 0x00000000U;
    case 0x2C: return ((uint32_t)SVGA2_DEVICE_ID << 16) | (uint32_t)SVGA_VENDOR_ID;
    case 0x34: return 0x80;
    case 0x3C: return (1U << 8) | (uint32_t)g_guest_irq;
    default:   return 0U;
    }
}

uint32_t bm_svga3_pt_pci_read(uint8_t bus, uint8_t dev, uint8_t fn, uint32_t reg, int size) {
    if (!bm_svga3_pt_pci_hit(bus, dev, fn))
        return (size == 1) ? 0xFFU : (size == 2 ? 0xFFFFU : 0xFFFFFFFFU);
    pthread_mutex_lock(&g_cfg_lock);
    g_cfg_reads++;
    uint32_t v = svga_cfg_read_dw(reg) >> ((reg & 3U) * 8U);
    if (size == 1) v &= 0xFFU;
    else if (size == 2) v &= 0xFFFFU;
    if (g_log_cfg_r < 8U) {
        g_log_cfg_r++;
        fprintf(stderr, "[SVGA3-PT] cfg-R reg=0x%02x sz=%d -> 0x%x\n", reg, size, v);
    }
    pthread_mutex_unlock(&g_cfg_lock);
    return v;
}

void bm_svga3_pt_pci_write(uint8_t bus, uint8_t dev, uint8_t fn, uint32_t reg, int size, uint32_t val) {
    if (!bm_svga3_pt_pci_hit(bus, dev, fn)) return;
    pthread_mutex_lock(&g_cfg_lock);
    g_cfg_writes++;
    uint32_t aligned = reg & ~3U;
    int shift = (int)((reg & 3U) * 8U);
    uint32_t mask = (size == 1) ? 0xFFU : (size == 2 ? 0xFFFFU : 0xFFFFFFFFU);
    uint32_t next = (svga_cfg_read_dw(aligned) & ~(mask << shift)) | ((val & mask) << shift);
    bool rejected = false;

    if (aligned == 0x04) {
        g_cmd_reg = (uint16_t)(next & 0x0547U);
        publish_selector();
    } else if (aligned == 0x3C) {
        g_guest_irq = (uint8_t)(next & 0xFFU);
    } else if (aligned == 0x10) {
        if ((next & ~0x3U) == 0xFFFFFFFCU) {
            g_io_probe = true;
        } else {
            g_io_probe = false;
            if (selector) __atomic_store_n(&selector->enabled, 0U, __ATOMIC_RELEASE);
            uint32_t p = next & ~0xFU;
            if (p >= 0x1000U && p <= 0xFFF0U) {
                g_io_base = (uint16_t)p;
            } else if (p == 0U) {
                g_io_base = 0U;
            } else {
                rejected = true;
                g_io_base = BM_SVGA2_IO_BASE;
            }
            publish_selector();
        }
    } else if (aligned == 0x14) {
        if ((next & ~0xFU) == 0xFFFFFFF0U) {
            g_bar1_probe = true;
        } else {
            g_bar1_probe = false;
            uint64_t b = next & ~0xFU;
            uint64_t min_gpa = bm_low(g_ram_size);
            if (min_gpa < 0x80000000ULL) min_gpa = 0x80000000ULL;
            bool overlaps_fifo = g_fifo_gpa &&
                (b < g_fifo_gpa + BM_SVGA2_FIFO_SIZE && b + g_bar1_asize > g_fifo_gpa);
            if (b >= min_gpa && b + g_bar1_asize <= BM_SVGA3_GPA_RELOC_LIMIT &&
                (b & (g_bar1_asize - 1ULL)) == 0 && (!overlaps_fifo || !(g_cmd_reg & 2U))) {
                if (overlaps_fifo) g_fifo_gpa = 0;
                g_bar1_gpa = b;
            } else if (b == 0) {
                g_bar1_gpa = 0;
            } else {
                rejected = true;
                g_bar1_gpa = g_bar1_gpa_def;
            }
        }
    } else if (aligned == 0x18) {
        if ((next & ~0xFU) == 0xFFFFFFF0U) {
            g_fifo_probe = true;
        } else {
            g_fifo_probe = false;
            uint64_t b = next & ~0xFU;
            uint64_t min_gpa = bm_low(g_ram_size);
            if (min_gpa < 0x80000000ULL) min_gpa = 0x80000000ULL;
            bool overlaps_bar1 = g_bar1_gpa &&
                (b < g_bar1_gpa + g_bar1_asize && b + BM_SVGA2_FIFO_SIZE > g_bar1_gpa);
            if (b >= min_gpa && b + BM_SVGA2_FIFO_SIZE <= BM_SVGA3_GPA_RELOC_LIMIT &&
                (b & (BM_SVGA2_FIFO_SIZE - 1ULL)) == 0 && (!overlaps_bar1 || !(g_cmd_reg & 2U))) {
                if (overlaps_bar1) g_bar1_gpa = 0;
                g_fifo_gpa = b;
            } else if (b == 0) {
                g_fifo_gpa = 0;
            } else {
                rejected = true;
                g_fifo_gpa = g_fifo_gpa_def;
            }
        }
    }

    if (g_log_cfg_w < 16U || rejected) {
        if (g_log_cfg_w < 16U) g_log_cfg_w++;
        fprintf(stderr,
                "[SVGA3-PT] cfg-W reg=0x%02x sz=%d val=0x%x%s -> cmd=0x%x io=0x%x b1=0x%llx b2=0x%llx irq=%u\n",
                reg, size, val, rejected ? " (RELOC-CLAMPED)" : "",
                (unsigned)g_cmd_reg, (unsigned)g_io_base,
                (unsigned long long)g_bar1_gpa,
                (unsigned long long)g_fifo_gpa,
                (unsigned)g_guest_irq);
    }
    pthread_mutex_unlock(&g_cfg_lock);
}

static uint64_t svga_reg_read_off(uint32_t off, int size) {
    if (!g_bar0 || off >= g_bar0_len) return 0U;
    atomic_fetch_add_explicit(&g_bar0_reads, 1, memory_order_relaxed);
    uint64_t ret = 0;
    switch (off) {
    case SVGA_REG_ID:         ret = __atomic_load_n(&svga_state->guest_id, __ATOMIC_ACQUIRE); break;
    case SVGA_REG_FB_START:   ret = (uint32_t)g_bar1_gpa; break;
    case SVGA_REG_FB_LO32:    ret = (uint32_t)g_bar1_gpa; break;
    case SVGA_REG_FB_HI32:    ret = (uint32_t)(g_bar1_gpa >> 32); break;
    case SVGA_REG_MEM_START:  ret = (uint32_t)g_fifo_gpa; break;
    case SVGA_REG_MEM_SIZE:   ret = BM_SVGA2_FIFO_SIZE; break;
    case SVGA_REG_MEM_REGS:   ret = SVGA_FIFO_NUM_REGS; break;
    case SVGA_REG_REGS_LO32:  ret = 0U; break;
    case SVGA_REG_REGS_HI32:  ret = 0U; break;
    case SVGA_REG_IRQMASK:    ret = __atomic_load_n(&g_guest_irq_mask, __ATOMIC_ACQUIRE); break;
    case SVGA_REG_GMR_ID:     ret = g_guest_gmr_id; break;
    case SVGA_REG_GMR_DESC:   ret = 0U; break;
    case SVGA_REG_CMD_HI:     ret = __atomic_load_n(&g_guest_cmd_hi, __ATOMIC_ACQUIRE); break;
    case SVGA_REG_PREPEND_HI: ret = __atomic_load_n(&g_guest_prepend_hi, __ATOMIC_ACQUIRE); break;
    default:
        if (size == 4 && (off & 3U) == 0 && off + 4U <= g_bar0_len) ret = hw_r32(off);
        else if (size == 1) ret = *(volatile uint8_t *)(g_bar0 + off);
        else if (size == 2 && (off & 1U) == 0 && off + 2U <= g_bar0_len)
            ret = *(volatile uint16_t *)(g_bar0 + off);
        else if (size == 8 && (off & 7U) == 0 && off + 8U <= g_bar0_len)
            ret = *(volatile uint64_t *)(g_bar0 + off);
        else if ((off & ~3U) + 4U <= g_bar0_len)
            ret = hw_r32(off & ~3U) >> ((off & 3U) * 8U);
        break;
    }
    if (off == SVGA_REG_DEV_CAP) {
        if (log_under_limit(&g_log_devcap, 32U)) {
            fprintf(stderr, "[SVGA3-PT] DEVCAP-R -> 0x%llx\n", (unsigned long long)ret);
        }
    } else if (log_under_limit(&g_log_reg_r, 16U)) {
        fprintf(stderr, "[SVGA3-PT] REG-R idx=%u(0x%x) sz=%d -> 0x%llx\n",
                off >> 2, off, size, (unsigned long long)ret);
    }
    return ret;
}

static bool svga_reg_write_off(uint32_t off, int size, uint64_t val) {
    if (!g_bar0 || off >= g_bar0_len) return false;
    uint32_t v32 = (uint32_t)val;
    atomic_fetch_add_explicit(&g_bar0_writes, 1, memory_order_relaxed);
    if (off == SVGA_REG_DEV_CAP) {
        if (log_under_limit(&g_log_devcap, 32U)) {
            fprintf(stderr, "[SVGA3-PT] DEVCAP-W idx=%u\n", v32);
        }
    } else if (off == SVGA_REG_SYNC || off == SVGA_REG_CURSOR_MOBID ||
               off == SVGA_REG_CURSOR4_SUBMIT) {
        static unsigned cursor_seen;
        if (off != SVGA_REG_SYNC && !(cursor_seen & (off == SVGA_REG_CURSOR_MOBID ? 1 : 2))) {
            cursor_seen |= off == SVGA_REG_CURSOR_MOBID ? 1 : 2;
            fprintf(stderr, "[CURSOR] register=%#x value=%#x\n", off, v32);
        }
        if (SVGA_TRACE_COMMANDS && g_log_misc_reg < 16U) {
            g_log_misc_reg++;
            fprintf(stderr, "[SVGA3-PT] REG-W misc idx=%u(0x%x) val=0x%x\n",
                    off >> 2, off, v32);
        }
    } else if (g_log_reg_w < 16U) {
        g_log_reg_w++;
        fprintf(stderr, "[SVGA3-PT] REG-W idx=%u(0x%x) sz=%d val=0x%llx\n",
                off >> 2, off, size, (unsigned long long)val);
    }
    switch (off) {
    case SVGA_REG_ID: {
        /* Keep real Fusion HW locked at SVGA_ID_3; cap guest facade at SVGA_ID_2
         * so vm3dmp.sys stays on BAR0 I/O ports instead of nonexistent MMIO BAR0. */
        uint32_t req = v32;
        if (req >= SVGA_ID_0 && req <= SVGA_ID_2) g_guest_svga_id = req;
        else if (req >= SVGA_ID_3) g_guest_svga_id = SVGA_ID_2;
        __atomic_store_n(&svga_state->guest_id, g_guest_svga_id, __ATOMIC_RELEASE);
        fprintf(stderr, "[SVGA3-PT] ID negotiate write=0x%08x -> guest_id=0x%08x (hw stays 0x%08x)\n",
                req, g_guest_svga_id, SVGA_ID_3);
        return false;
    }
    case SVGA_REG_ENABLE:
        pthread_mutex_lock(&g_cb_lock);
        if (!v32) {
            __atomic_store_n(&svga_state->cb_mode, 0U, __ATOMIC_RELEASE);
            atomic_store(&guest_cb_mode,false);
            leaf_clear(&leaves);
        }
        if (v32) g_guest_took_over = true;
        mark_sync_locked();
        pthread_mutex_unlock(&g_cb_lock);
        hw_w32(off, v32);
        return false;
    case SVGA_REG_BUSY:
    case SVGA_REG_GBOBJECT_MEM_KB:
        return false; /* read-only */
    case SVGA_REG_SYNC: {
        pthread_mutex_lock(&g_cb_lock);
        // The guest FIFO is shadow memory. After entering command-buffer
        // mode LOW is the hardware doorbell. With no tracked work or pending
        // mode change there is nothing to kick, and a physical SYNC would
        // make the guest DPC wait for an unrelated renderer round trip.
        if (!cb_only_mode()) mark_sync_locked();
        else if (!g_sync_pending && !sync_inflight && !g_cb_active_mask) {
            pthread_mutex_unlock(&g_cb_lock);
            return false;
        }
        ++sync_inflight;
        pthread_mutex_unlock(&g_cb_lock);
        pthread_mutex_unlock(&g_reg_lock);
        hw_w32(off, v32);
        pthread_mutex_lock(&g_reg_lock);
        pthread_mutex_lock(&g_cb_lock);
        --sync_inflight;
        if (g_sync_pending) ++g_sync_generation; // reject physical BUSY samples spanning the write
        bool notify = sync_completed_cbs_locked();
        pthread_mutex_unlock(&g_cb_lock);
        return notify;
    }
    case SVGA_REG_IRQMASK: {
        if (__atomic_load_n(&g_guest_irq_mask, __ATOMIC_ACQUIRE) == v32) return false;
        pthread_mutex_lock(&g_irq_lock);
        uint32_t old = __atomic_exchange_n(&g_guest_irq_mask, v32, __ATOMIC_ACQ_REL);
        if ((old ^ v32) & SVGA_IRQFLAG_HOST_VSYNC) {
            if (v32 & SVGA_IRQFLAG_HOST_VSYNC) pthread_cond_signal(&vsync_cv);
            else clear_vsync_locked();
        }
        pthread_mutex_unlock(&g_irq_lock);
        if ((old ^ v32) & ~SVGA_IRQFLAG_HOST_VSYNC)
            hw_w32(off, v32 & ~SVGA_IRQFLAG_HOST_VSYNC);
        return (__atomic_load_n(&g_irq_status_latch, __ATOMIC_ACQUIRE) & v32 & ~old) != 0;
    }
    case SVGA_REG_GMR_ID:
        g_guest_gmr_id = v32;
        hw_w32(off, v32);
        return false;
    case SVGA_REG_GMR_DESC: {
        pthread_mutex_lock(&g_cb_lock);
        uint32_t sh_ppn = xlate_gmr_desc_chain_locked(g_guest_gmr_id, v32);
        pthread_mutex_unlock(&g_cb_lock);
        dma_wmb();
        hw_w32(SVGA_REG_GMR_ID, g_guest_gmr_id);
        hw_w32(SVGA_REG_GMR_DESC, sh_ppn);
        return false;
    }
    case SVGA_REG_CMD_HI:
        __atomic_store_n(&g_guest_cmd_hi, v32, __ATOMIC_RELEASE);
        return false;
    case SVGA_REG_PREPEND_HI:
        __atomic_store_n(&g_guest_prepend_hi, v32, __ATOMIC_RELEASE);
        return false;
    case SVGA_REG_CMD_LO:
    case SVGA_REG_PREPEND_LO: {
        uint32_t *hi = off == SVGA_REG_CMD_LO ? &g_guest_cmd_hi : &g_guest_prepend_hi;
        pthread_mutex_lock(&g_cb_lock);
        bool notify = submit_guest_cb_locked(off, v32, __atomic_load_n(hi, __ATOMIC_ACQUIRE));
        pthread_mutex_unlock(&g_cb_lock);
        return notify;
    }
    default:
        if (off == SVGA_REG_WIDTH || off == SVGA_REG_HEIGHT || off == SVGA_REG_BPP) {
            pthread_mutex_lock(&g_cb_lock);
            mark_sync_locked();
            pthread_mutex_unlock(&g_cb_lock);
        }
        if (size == 4 && (off & 3U) == 0 && off + 4U <= g_bar0_len) hw_w32(off, v32);
        else if (size == 1) *(volatile uint8_t *)(g_bar0 + off) = (uint8_t)val;
        else if (size == 2 && (off & 1U) == 0 && off + 2U <= g_bar0_len)
            *(volatile uint16_t *)(g_bar0 + off) = (uint16_t)val;
        else if (size == 8 && (off & 7U) == 0 && off + 8U <= g_bar0_len)
            *(volatile uint64_t *)(g_bar0 + off) = val;
        return false;
    }
}

/* Each vCPU runs on a dedicated thread. Preserve an INDEX for its next
 * VALUE access across interleaving exits, retaining the shared hardware
 * selector for unpaired accesses. Never hold a mutex across guest exits. */
static _Thread_local uint32_t selected_idx;
static _Thread_local bool selected;

static uint32_t io_offset(uint16_t port) {
    if (!bm_svga3_pt_guest_visible()) return UINT32_MAX;
    uint16_t base = atomic_load_explicit(&g_io_base, memory_order_acquire);
    return base ? (uint32_t)port - base : UINT32_MAX;
}

bool bm_svga3_pt_io_hit(uint16_t port) {
    return io_offset(port) < BM_SVGA2_IO_SIZE;
}

/* Polling must consume physical status itself when no ISR forwards it.
 * Only acknowledge bits actually observed, before publishing the sample. */
static bool poll_irq_locked(void) {
    uint32_t bits = hw_r32(SVGA_REG_IRQ_STATUS);
    if (bits && !__atomic_load_n(&g_irq_th_run, __ATOMIC_ACQUIRE))
        hw_w32(SVGA_REG_IRQ_STATUS, bits);
    return latch_irq_locked(bits);
}

static uint32_t read_irq_status(void) {
    uint64_t start=clock_us();
    /* Publish ready completions if possible. Never wait behind a submit. */
    bool notify = false;
    if (__atomic_load_n(&g_cb_active_mask,__ATOMIC_ACQUIRE) && !pthread_mutex_trylock(&g_cb_lock)) {
        notify = sync_completed_cbs_locked();
        pthread_mutex_unlock(&g_cb_lock);
    }
    /* The kernel ISR already performs physical read + W1C and forwards
     * causes to irq_thread_fn. A second read here can stall in Fusion
     * and re-latch an event that the worker is about to publish. */
    if (!__atomic_load_n(&g_irq_th_run, __ATOMIC_ACQUIRE))
        notify |= poll_irq_locked();
    pthread_mutex_lock(&g_irq_lock);
    guest_irq_enter();
    uint32_t status = __atomic_load_n(&g_irq_status_latch, __ATOMIC_ACQUIRE);
    g_irq_sample = status;
    g_irq_reassert = 0;
    guest_irq_leave();
    pthread_mutex_unlock(&g_irq_lock);
    if (notify) svga_notify_irq();
    record_max(&irq_read_max_us,start);
    return status;
}

uint32_t bm_svga3_pt_io_read_rel(uint32_t off, int size) {
    if (!bm_svga3_pt_guest_visible() || off >= BM_SVGA2_IO_SIZE)
        return size == 1 ? 0xFFU : (size == 2 ? 0xFFFFU : UINT32_MAX);
    atomic_fetch_add_explicit(&g_io_reads, 1, memory_order_relaxed);
    if (off == 8) return read_irq_status();
    uint32_t idx = selector && selector_cpu < BM_SELECTOR_CPUS
        ? bm_selector_get(selector, selector_cpu, off == 1)
        : selected ? selected_idx : atomic_load_explicit(&g_svga_reg_idx, memory_order_acquire);
    if (off == 0) return idx;
    if (off != 1) return 0;
    selected = false;
    if (idx == SVGA_REG_CHIMERA_VSYNC_HZ_IDX || idx >= g_bar0_len / 4) return 0;
    uint32_t reg = idx * 4U;
    if (reg == SVGA_REG_IRQ_STATUS) return read_irq_status();
    if (size == 4 && (reg == SVGA_REG_BUSY || reg == SVGA_REG_GBOBJECT_MEM_KB)) {
        atomic_fetch_add_explicit(&g_bar0_reads, 1, memory_order_relaxed);
        if (reg != SVGA_REG_BUSY) return g_hw_gb_mem_kb;
        if (bm_cb_idle(svga_state)) {
            busy_wait_start_us = 0;
            return 0;
        }
        /* In CB-only mode all guest commands are tracked. Fusion BUSY can
         * synchronously drain the renderer for multiple frames. Poll DMA
         * completions instead. Publish status before advertising idle, and
         * conservatively report busy while a submit owns the tracker. */
        bool notify = false;
        bool fast = cb_only_mode();
        if (fast) {
            uint64_t now = monotonic_ns() / 1000;
            uint64_t done = atomic_load_explicit(&cb_done_epoch, memory_order_relaxed);
            if (!busy_wait_start_us || done != busy_last_cb_done) {
                busy_wait_start_us = now;
                busy_last_cb_done = done;
            }
            if (now - busy_wait_start_us < 50000) {
                if (pthread_mutex_trylock(&g_cb_lock)) return 1;
            } else {
                pthread_mutex_lock(&g_cb_lock);
                // Recheck DMA before treating a delayed poll as a stall.
                notify = sync_completed_cbs_locked();
                fast = !g_cb_active_mask || busy_last_cb_done !=
                    atomic_load_explicit(&cb_done_epoch, memory_order_relaxed);
            }
        } else {
            pthread_mutex_lock(&g_cb_lock);
        }
        if ((sync_inflight && g_sync_pending) ||
            __atomic_load_n(&svga_state->writes_in_flight, __ATOMIC_ACQUIRE)) {
            pthread_mutex_unlock(&g_cb_lock);
            if (notify) svga_notify_irq();
            return 1;
        }
        fast = fast && cb_only_mode() && !g_sync_pending;
        uint32_t busy = 0;
        if (!fast) {
            /* Fusion may drain the renderer synchronously. Let the IRQ
             * worker publish DMA completions while the read is in flight. */
            uint64_t generation = g_sync_generation;
            pthread_mutex_unlock(&g_cb_lock);
            busy = hw_r32(reg);
            pthread_mutex_lock(&g_cb_lock);
            busy = accept_busy_locked(generation, busy);
        }
        notify |= sync_completed_cbs_locked();
        if (fast) busy = __atomic_load_n(&g_cb_active_mask, __ATOMIC_ACQUIRE) != 0;
        if (!fast || !busy) busy_wait_start_us = 0;
        pthread_mutex_unlock(&g_cb_lock);
        if (notify) svga_notify_irq();
        return busy;
    }
    // Virtual registers are immutable or atomic. A physical read can
    // block in the renderer and must not exclude DMA completion.
    return (uint32_t)svga_reg_read_off(reg, size);
}

uint32_t bm_svga3_pt_io_read(uint16_t port, int size) {
    uint32_t off = io_offset(port);
    if (off >= BM_SVGA2_IO_SIZE)
        return size == 1 ? 0xFFU : (size == 2 ? 0xFFFFU : UINT32_MAX);
    return bm_svga3_pt_io_read_rel(off, size);
}

void bm_svga3_pt_io_write_rel(uint32_t off, int size, uint32_t val) {
    if (!bm_svga3_pt_guest_visible() || off >= BM_SVGA2_IO_SIZE ||
        (size != 1 && size != 2 && size != 4)) return;
    if (off == 0) {
        atomic_fetch_add_explicit(&io_by_reg[IO_INDEX], 1, memory_order_relaxed);
        if (selector && selector_cpu < BM_SELECTOR_CPUS) {
            bm_selector_set(selector, selector_cpu, val);
            return;
        }
        selected_idx = val;
        selected = true;
        atomic_store_explicit(&g_svga_reg_idx, val, memory_order_release);
        return;
    }
    uint32_t reg = SVGA_REG_IRQ_STATUS;
    if (off == 1) {
        uint32_t idx = selector && selector_cpu < BM_SELECTOR_CPUS
            ? bm_selector_get(selector, selector_cpu, true)
            : selected ? selected_idx : atomic_load_explicit(&g_svga_reg_idx, memory_order_acquire);
        selected = false;
        unsigned bucket = idx < IO_INDEX ? idx : idx == SVGA_REG_CHIMERA_VSYNC_HZ_IDX ? IO_HZ : IO_EXT;
        atomic_fetch_add_explicit(&io_by_reg[bucket], 1, memory_order_relaxed);
        if (idx == SVGA_REG_CHIMERA_VSYNC_HZ_IDX) {
            static atomic_bool logged;
            unsigned hz = guest_vsync_hz(val);
            unsigned old = atomic_exchange(&g_vsync_hz, hz);
            if (!atomic_exchange(&logged, true) || old != hz)
                fprintf(stderr, "[SVGA3-PT] HW-VSYNC hz=%u\n", hz);
            return;
        }
        if (idx >= g_bar0_len / 4) return;
        reg = idx * 4U;
    } else {
        atomic_fetch_add_explicit(&io_by_reg[off == 8 ? IO_ACK : IO_OTHER], 1, memory_order_relaxed);
        if (off != 8) return;
    }
    if (reg == SVGA_REG_IRQ_STATUS) {
        pthread_mutex_lock(&g_irq_lock);
        guest_irq_enter();
        uint32_t again = g_irq_reassert & val;
        g_irq_sample &= ~val;
        g_irq_reassert &= ~val;
        __atomic_fetch_and(&g_irq_status_latch, ~val | again, __ATOMIC_ACQ_REL);
        guest_irq_leave();
        pthread_mutex_unlock(&g_irq_lock);
        if (again & __atomic_load_n(&g_guest_irq_mask,__ATOMIC_ACQUIRE)) svga_notify_irq();
        return;
    }
    // Relocated BARs and older monitors can miss the EL1 shortcuts.
    if (size == 4) {
        if (reg == SVGA_REG_SYNC && bm_cb_idle(svga_state)) return;
        if (reg == SVGA_REG_IRQMASK &&
            !__atomic_load_n(&svga_state->writes_in_flight, __ATOMIC_ACQUIRE) &&
            __atomic_load_n(&g_guest_irq_mask, __ATOMIC_ACQUIRE) == val) return;
    }
    // Cover header preparation as well as the actual doorbell. During
    // this interval active may still be zero, or SYNC may drop the lock.
    __atomic_fetch_add(&svga_state->writes_in_flight, 1U, __ATOMIC_ACQ_REL);
    uint64_t start=clock_us();
    pthread_mutex_lock(&g_reg_lock);
    record_max(&lock_wait_max_us,start);
    bool notify = svga_reg_write_off(reg, size, val);
    if (reg==SVGA_REG_CMD_LO || reg==SVGA_REG_PREPEND_LO) record_max(&cb_submit_max_us,start);
    pthread_mutex_unlock(&g_reg_lock);
    __atomic_fetch_sub(&svga_state->writes_in_flight, 1U, __ATOMIC_RELEASE);
    if (notify) svga_notify_irq();
}

void bm_svga3_pt_io_write(uint16_t port, int size, uint32_t val) {
    uint32_t off = io_offset(port);
    if (off >= BM_SVGA2_IO_SIZE || (size != 1 && size != 2 && size != 4)) return;
    bm_svga3_pt_io_write_rel(off, size, val);
}

bool bm_svga3_pt_store(uint64_t gpa, const void *src, int size) {
    if (!bm_svga3_pt_active() || size <= 0 || size > 16) return false;
    pthread_mutex_lock(&g_mem_lock);
    uint64_t base = atomic_load_explicit(&g_bar1_gpa, memory_order_acquire);
    uint64_t off = gpa - base;
    bool ok = g_bar2 && base && off < g_bar2_len && (uint64_t)size <= g_bar2_len - off;
    if (ok) {
        for (int i = 0; i < size; ++i)
            ((volatile uint8_t *)g_bar2)[off+i] = ((const uint8_t *)src)[i];
        g_bar2_writes++;
    }
    pthread_mutex_unlock(&g_mem_lock);
    return ok;
}

bool bm_svga3_pt_mmio_hit(uint64_t gpa) {
    if (!bm_svga3_pt_guest_visible()) return false;
    uint64_t vram = atomic_load_explicit(&g_bar1_gpa, memory_order_acquire);
    uint64_t fifo = atomic_load_explicit(&g_fifo_gpa, memory_order_acquire);
    if (g_bar2 && vram && gpa >= vram && gpa < vram + g_bar2_len) return true;
    if (g_fifo && fifo && gpa >= fifo && gpa < fifo + BM_SVGA2_FIFO_SIZE) return true;
    return false;
}

static uint64_t mmio_read_locked(uint64_t gpa, int size) {
    if (!g_active || size <= 0) return 0xFFFFFFFFFFFFFFFFULL;
    uint64_t vram = atomic_load_explicit(&g_bar1_gpa, memory_order_acquire);
    uint64_t fifo = atomic_load_explicit(&g_fifo_gpa, memory_order_acquire);
    if (g_bar2 && vram && gpa >= vram && gpa < vram + g_bar2_len) {
        uint64_t off = gpa - vram;
        if (off + (uint64_t)size > g_bar2_len) return 0;
        g_bar2_reads++;
        volatile uint8_t *p = g_bar2 + off;
        uint64_t v = 0;
        if (size == 1) v = *p;
        else if (size == 2 && ((uintptr_t)p & 1U) == 0) v = *(volatile uint16_t *)p;
        else if (size == 4 && ((uintptr_t)p & 3U) == 0) v = *(volatile uint32_t *)p;
        else if (size == 8 && ((uintptr_t)p & 7U) == 0) v = *(volatile uint64_t *)p;
        else {
            for (int i = 0; i < size && i < 8; i++) v |= ((uint64_t)p[i]) << (i * 8);
        }
        if (g_log_mmio_b1 < 16U) {
            g_log_mmio_b1++;
            fprintf(stderr, "[SVGA3-PT] VRAM-R off=0x%llx sz=%d -> 0x%llx\n",
                    (unsigned long long)off, size, (unsigned long long)v);
        }
        return v;
    }
    if (g_fifo && fifo && gpa >= fifo && gpa < fifo + BM_SVGA2_FIFO_SIZE) {
        uint64_t off = gpa - fifo;
        if (off + (uint64_t)size > BM_SVGA2_FIFO_SIZE) return 0;
        uint64_t v = 0;
        memcpy(&v, g_fifo + off, (size <= 8) ? (size_t)size : 8U);
        if (g_log_mmio_b2 < 16U) {
            g_log_mmio_b2++;
            fprintf(stderr, "[SVGA3-PT] FIFO-R off=0x%llx sz=%d -> 0x%llx\n",
                    (unsigned long long)off, size, (unsigned long long)v);
        }
        return v;
    }
    return 0xFFFFFFFFFFFFFFFFULL;
}

static void mmio_write_locked(uint64_t gpa, int size, uint64_t val) {
    if (!g_active || size <= 0) return;
    uint64_t vram = atomic_load_explicit(&g_bar1_gpa, memory_order_acquire);
    uint64_t fifo = atomic_load_explicit(&g_fifo_gpa, memory_order_acquire);
    if (g_bar2 && vram && gpa >= vram && gpa < vram + g_bar2_len) {
        uint64_t off = gpa - vram;
        if (off + (uint64_t)size > g_bar2_len) return;
        g_bar2_writes++;
        if (g_log_mmio_b1 < 16U) {
            g_log_mmio_b1++;
            fprintf(stderr, "[SVGA3-PT] VRAM-W off=0x%llx sz=%d val=0x%llx\n",
                    (unsigned long long)off, size, (unsigned long long)val);
        }
        volatile uint8_t *p = g_bar2 + off;
        if (size == 1) *p = (uint8_t)val;
        else if (size == 2 && ((uintptr_t)p & 1U) == 0) *(volatile uint16_t *)p = (uint16_t)val;
        else if (size == 4 && ((uintptr_t)p & 3U) == 0) *(volatile uint32_t *)p = (uint32_t)val;
        else if (size == 8 && ((uintptr_t)p & 7U) == 0) *(volatile uint64_t *)p = val;
        else {
            for (int i = 0; i < size && i < 8; i++) p[i] = (uint8_t)(val >> (i * 8));
        }
        return;
    }
    if (g_fifo && fifo && gpa >= fifo && gpa < fifo + BM_SVGA2_FIFO_SIZE) {
        uint64_t off = gpa - fifo;
        if (off + (uint64_t)size > BM_SVGA2_FIFO_SIZE) return;
        memcpy(g_fifo + off, &val, (size <= 8) ? (size_t)size : 8U);
        if (g_log_fifo_w < 8U) {
            g_log_fifo_w++;
            fprintf(stderr, "[SVGA3-PT] FIFO-W off=0x%llx sz=%d val=0x%llx\n",
                    (unsigned long long)off, size, (unsigned long long)val);
        }
        /* During FIFO setup Windows writes NEXT, STOP, MIN, MAX in
         * that order. NEXT below the old MIN is outside the ring. A
         * temporary mismatch there must not permanently disable CB
         * completion polling. Recheck when the ring bounds change. */
        if (off < 12ULL && !g_warned_fifo_cmd) {
            uint32_t min_cmd, max_cmd;
            memcpy(&min_cmd, g_fifo, 4);
            memcpy(&max_cmd, g_fifo + 4, 4);
            uint32_t next_cmd = 0, stop_cmd = 0;
            memcpy(&next_cmd, g_fifo + 8, 4);
            memcpy(&stop_cmd, g_fifo + 12, 4);
            if (next_cmd != stop_cmd && next_cmd >= min_cmd && next_cmd < max_cmd) {
                __atomic_store_n(&svga_state->fifo_command, 1U, __ATOMIC_RELEASE);
                g_warned_fifo_cmd = true;
                fprintf(stderr, "[SVGA3-PT] WARN guest wrote legacy FIFO NEXT_CMD=0x%x != STOP=0x%x\n",
                        next_cmd, stop_cmd);
            }
        }
    }
}

uint64_t bm_svga3_pt_mmio_read(uint64_t gpa, int size) {
    pthread_mutex_lock(&g_mem_lock);
    uint64_t v = mmio_read_locked(gpa, size);
    pthread_mutex_unlock(&g_mem_lock);
    return v;
}

void bm_svga3_pt_mmio_write(uint64_t gpa, int size, uint64_t val) {
    pthread_mutex_lock(&g_mem_lock);
    mmio_write_locked(gpa, size, val);
    pthread_mutex_unlock(&g_mem_lock);
}

uint64_t bm_svga3_pt_vram_read(uint64_t off, int size) {
    if (!g_active || !g_bar2 || size <= 0 || off >= g_bar2_len || (uint64_t)size > g_bar2_len - off)
        return 0;
    pthread_mutex_lock(&g_mem_lock);
    g_bar2_reads++;
    volatile uint8_t *p = g_bar2 + off;
    uint64_t v = 0;
    if (size == 1) v = *p;
    else if (size == 2 && ((uintptr_t)p & 1U) == 0) v = *(volatile uint16_t *)p;
    else if (size == 4 && ((uintptr_t)p & 3U) == 0) v = *(volatile uint32_t *)p;
    else if (size == 8 && ((uintptr_t)p & 7U) == 0) v = *(volatile uint64_t *)p;
    else {
        for (int i = 0; i < size && i < 8; i++) v |= ((uint64_t)p[i]) << (i * 8);
    }
    if (g_log_mmio_b1 < 16U) {
        g_log_mmio_b1++;
        fprintf(stderr, "[SVGA3-PT] VRAM-R off=0x%llx sz=%d -> 0x%llx\n",
                (unsigned long long)off, size, (unsigned long long)v);
    }
    pthread_mutex_unlock(&g_mem_lock);
    return v;
}

void bm_svga3_pt_vram_write(uint64_t off, int size, uint64_t val) {
    if (!g_active || !g_bar2 || size <= 0 || off >= g_bar2_len || (uint64_t)size > g_bar2_len - off)
        return;
    pthread_mutex_lock(&g_mem_lock);
    g_bar2_writes++;
    if (g_log_mmio_b1 < 16U) {
        g_log_mmio_b1++;
        fprintf(stderr, "[SVGA3-PT] VRAM-W off=0x%llx sz=%d val=0x%llx\n",
                (unsigned long long)off, size, (unsigned long long)val);
    }
    volatile uint8_t *p = g_bar2 + off;
    if (size == 1) *p = (uint8_t)val;
    else if (size == 2 && ((uintptr_t)p & 1U) == 0) *(volatile uint16_t *)p = (uint16_t)val;
    else if (size == 4 && ((uintptr_t)p & 3U) == 0) *(volatile uint32_t *)p = (uint32_t)val;
    else if (size == 8 && ((uintptr_t)p & 7U) == 0) *(volatile uint64_t *)p = val;
    else {
        for (int i = 0; i < size && i < 8; i++) p[i] = (uint8_t)(val >> (i * 8));
    }
    pthread_mutex_unlock(&g_mem_lock);
}

uint64_t bm_svga3_pt_fifo_read(uint64_t off, int size) {
    if (!g_active || !g_fifo || size <= 0 || off >= BM_SVGA2_FIFO_SIZE ||
        (uint64_t)size > BM_SVGA2_FIFO_SIZE - off)
        return 0;
    pthread_mutex_lock(&g_mem_lock);
    uint64_t v = 0;
    memcpy(&v, g_fifo + off, (size <= 8) ? (size_t)size : 8U);
    if (g_log_mmio_b2 < 16U) {
        g_log_mmio_b2++;
        fprintf(stderr, "[SVGA3-PT] FIFO-R off=0x%llx sz=%d -> 0x%llx\n",
                (unsigned long long)off, size, (unsigned long long)v);
    }
    pthread_mutex_unlock(&g_mem_lock);
    return v;
}

void bm_svga3_pt_fifo_write(uint64_t off, int size, uint64_t val) {
    if (!g_active || !g_fifo || size <= 0 || off >= BM_SVGA2_FIFO_SIZE ||
        (uint64_t)size > BM_SVGA2_FIFO_SIZE - off)
        return;
    pthread_mutex_lock(&g_mem_lock);
    memcpy(g_fifo + off, &val, (size <= 8) ? (size_t)size : 8U);
    if (g_log_fifo_w < 8U) {
        g_log_fifo_w++;
        fprintf(stderr, "[SVGA3-PT] FIFO-W off=0x%llx sz=%d val=0x%llx\n",
                (unsigned long long)off, size, (unsigned long long)val);
    }
    if (off < 12ULL && !g_warned_fifo_cmd) {
        uint32_t min_cmd, max_cmd, next_cmd = 0, stop_cmd = 0;
        memcpy(&min_cmd, g_fifo, 4);
        memcpy(&max_cmd, g_fifo + 4, 4);
        memcpy(&next_cmd, g_fifo + 8, 4);
        memcpy(&stop_cmd, g_fifo + 12, 4);
        if (next_cmd != stop_cmd && next_cmd >= min_cmd && next_cmd < max_cmd) {
            __atomic_store_n(&svga_state->fifo_command, 1U, __ATOMIC_RELEASE);
            g_warned_fifo_cmd = true;
            fprintf(stderr, "[SVGA3-PT] WARN guest wrote legacy FIFO NEXT_CMD=0x%x != STOP=0x%x\n",
                    next_cmd, stop_cmd);
        }
    }
    pthread_mutex_unlock(&g_mem_lock);
}

uint8_t *bm_svga3_pt_bar2_ptr(void) {
    return g_active ? (uint8_t *)(uintptr_t)(g_bar2 + g_fb_offset) : NULL;
}

uint32_t bm_svga3_pt_bar2_pitch(void) {
    return bm_svga3_pt_active() ? g_bpl : 0;
}

static void blit_locked(const uint32_t *src_fb, uint32_t w, uint32_t h, uint32_t src_pitch_px, bool *notify) {
    if (!g_active || !g_bar2 || !src_fb || g_guest_took_over) return;
    uint32_t cw = (w < g_scr_w) ? w : g_scr_w;
    uint32_t ch = (h < g_scr_h) ? h : g_scr_h;
    if (!cw || !ch || cw > src_pitch_px || cw > g_bpl / 4 ||
        (uint64_t)g_fb_offset + (uint64_t)g_bpl * ch > g_bar2_len) return;
    uint32_t row_bytes = cw * 4U;
    uint8_t *dst = (uint8_t *)(uintptr_t)(g_bar2 + g_fb_offset);

    pthread_mutex_lock(&g_mem_lock);
    uint32_t y0 = ch, y1 = 0;
    bool use_prev = (g_prev_fb != NULL && g_prev_fb_sz >= (size_t)ch * row_bytes);
    for (uint32_t y = 0; y < ch; y++) {
        const uint8_t *srow = (const uint8_t *)(src_fb + (uint64_t)y * src_pitch_px);
        if (!use_prev || !g_have_prev_fb || memcmp(g_prev_fb + (size_t)y * row_bytes, srow, row_bytes) != 0) {
            memcpy(dst + (uint64_t)y * g_bpl, srow, row_bytes);
            if (use_prev) memcpy(g_prev_fb + (size_t)y * row_bytes, srow, row_bytes);
            if (y < y0) y0 = y;
            y1 = y;
        }
    }
    pthread_mutex_unlock(&g_mem_lock);
    if (y0 > y1) return; /* Static frame: skip SVGA_CMD_UPDATE */
#if defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    uint32_t upd[5] = { SVGA_CMD_UPDATE, 0U, y0, cw, (y1 - y0 + 1U) };
    pthread_mutex_lock(&g_cb_lock);
    uint32_t st = submit_internal_cb_locked(0U, upd, sizeof(upd), 1U, notify);
    pthread_mutex_unlock(&g_cb_lock);
    if (st != 0xFFFFFFFFU) {
        if (use_prev) g_have_prev_fb = true;
    }
    if (!g_logged_first_upd) {
        g_logged_first_upd = true;
        fprintf(stderr, "[SVGA3-PT] internal UPDATE(0,%u,%ux%u) st=%u\n", y0, cw, (y1 - y0 + 1U), st);
    }
}

void bm_svga3_pt_blit_fb(const uint32_t *src_fb, uint32_t w, uint32_t h, uint32_t src_pitch_px) {
    bool notify = false;
    pthread_mutex_lock(&g_reg_lock);
    blit_locked(src_fb, w, h, src_pitch_px, &notify);
    pthread_mutex_unlock(&g_reg_lock);
    if (notify) svga_notify_irq();
}

void bm_svga3_pt_poll(void) {
    if (!bm_svga3_pt_active()) return;
    bool fallback = !__atomic_load_n(&g_irq_th_run, __ATOMIC_ACQUIRE);
#ifdef BM_SVGA3_QEMU_EL1
    bool msi_on = atomic_load_explicit(&g_qemu_msi_enabled, memory_order_acquire);
#else
    bool msi_on = bm_msi_enabled(5);
#endif
    if (!fallback && msi_on) return;
    if (!fallback && !__atomic_load_n(&g_cb_active_mask, __ATOMIC_ACQUIRE)) return;
    if (pthread_mutex_trylock(&g_cb_lock) != 0) return;
    bool notify = sync_completed_cbs(!fallback);
    pthread_mutex_unlock(&g_cb_lock);
    if (fallback) notify |= poll_irq_locked();
    if (notify) svga_notify_irq();
}

bool bm_svga3_pt_irq_pending(void) {
    return bm_svga3_pt_active() &&
           (__atomic_load_n(&g_irq_status_latch, __ATOMIC_ACQUIRE) &
            __atomic_load_n(&g_guest_irq_mask, __ATOMIC_ACQUIRE)) != 0;
}

void bm_svga3_pt_dump_stats(void) {
    if (!bm_svga3_pt_active()) return;
    struct {
        uint64_t seq, id;
        uint32_t slot, ctx, status, err;
    } pending[CB_SLOTS];
    unsigned count = 0;
    fprintf(stderr,"[SVGA-US] submit=%llu read=%llu wait=%llu hw=%llu\n",
        (unsigned long long)cb_submit_max_us,(unsigned long long)irq_read_max_us,
        (unsigned long long)lock_wait_max_us,(unsigned long long)hw_cmd_max_us);
    pthread_mutex_lock(&g_cfg_lock);
    uint64_t cfg_reads = g_cfg_reads, cfg_writes = g_cfg_writes;
    pthread_mutex_unlock(&g_cfg_lock);
    pthread_mutex_lock(&g_mem_lock);
    uint64_t bar2_reads = g_bar2_reads, bar2_writes = g_bar2_writes;
    pthread_mutex_unlock(&g_mem_lock);
    uint32_t hw_irq = hw_r32(SVGA_REG_IRQ_STATUS);
    if (pthread_mutex_trylock(&g_cb_lock)) return;
    uint32_t latch = __atomic_load_n(&g_irq_status_latch, __ATOMIC_ACQUIRE);
    uint32_t mask = __atomic_load_n(&g_guest_irq_mask, __ATOMIC_ACQUIRE);
    uint64_t hw_irqs = __atomic_load_n(&g_hw_irqs, __ATOMIC_RELAXED);
    uint32_t pt_free_count = g_pt_free_count;
    uint64_t cbs_submitted = g_cbs_submitted, cbs_completed = g_cbs_completed;
    uint64_t cbs_dropped = g_cbs_dropped, cbs_preempted = g_cbs_preempted;
    uint64_t int_cbs = g_int_cbs, int_cb_ok = g_int_cb_ok, int_cb_fail = g_int_cb_fail;
    unsigned long long hits = leaves.hit, misses = leaves.miss, evictions = leaves.evict;
    uint64_t mobs_xlated = g_mobs_xlated, mob_cbs = g_mob_cbs, otables_xlated = g_otables_xlated;
    uint64_t gmr_xlated = g_gmr_xlated, pt_pages_used = g_pt_pages_used, bad_ppns = g_bad_ppns;
    for (uint32_t i = 0; i < CB_SLOTS; i++) {
        const CbTrack *t = &g_cb_track[i];
        if (!t->active || t->guest_hdr_gpa == ~0ULL) continue;
        const uint32_t *sh = (const uint32_t *)(g_dma_va + t->shadow_hdr_off);
        pending[count].seq = t->cb_seq;
        pending[count].id = t->id;
        pending[count].slot = i;
        pending[count].ctx = t->ctx_id;
        pending[count].status = __atomic_load_n(sh, __ATOMIC_ACQUIRE);
        pending[count].err = __atomic_load_n(sh + 1, __ATOMIC_RELAXED);
        count++;
    }
    pthread_mutex_unlock(&g_cb_lock);
    uint64_t counts[IO_BUCKETS], user_writes = 0;
    for (unsigned i = 0; i < IO_BUCKETS; i++) {
        counts[i] = atomic_load_explicit(&io_by_reg[i], memory_order_relaxed);
        user_writes += counts[i];
    }
    uint64_t writes = user_writes;
    if (selector)
        for (unsigned i=0; i<BM_SELECTOR_CPUS; ++i)
            writes += __atomic_load_n(&selector->slot[i].fast_writes, __ATOMIC_RELAXED);
    if (selector) {
        uint64_t reads=0, acks=0, busy=0, bar=0;
        for (unsigned i=0; i<BM_SELECTOR_CPUS; ++i) {
            reads += selector->slot[i].reads;
            acks += selector->slot[i].acks;
            busy += selector->slot[i].busy;
            bar += selector->slot[i].bar_reads;
        }
        fprintf(stderr,"[SVGA-EL1] reads=%lu acks=%lu busy=%lu bar=%lu\n",
                (unsigned long)reads,(unsigned long)acks,(unsigned long)busy,(unsigned long)bar);
    }
    fprintf(stderr, "[SVGA-OUT] user=%lu el1=%lu mask_skip=%lu index=%lu ack=%lu ext=%lu hz=%lu other=%lu\n",
            (unsigned long)user_writes, (unsigned long)(writes - user_writes),
            selector ? (unsigned long)__atomic_load_n(&selector->mask_skips, __ATOMIC_RELAXED) : 0UL,
            (unsigned long)counts[IO_INDEX], (unsigned long)counts[IO_ACK],
            (unsigned long)counts[IO_EXT], (unsigned long)counts[IO_HZ],
            (unsigned long)counts[IO_OTHER]);
    // Bound serial console overhead to one line for the register histogram.
    char hist[IO_INDEX * 25 + 1] = {0};
    size_t used = 0;
    for (unsigned i = 0; i < IO_INDEX; i++) {
        uint64_t n = counts[i];
        if (n) used += snprintf(hist + used, sizeof hist - used, " %u=%lu", i, (unsigned long)n);
    }
    if (used) fprintf(stderr, "[SVGA-OUT] user VALUE by index%s\n", hist);
    fprintf(stderr, "[SVGA3-PT] vsync_en=%u hz=%u virq=%llu\n", vsync_enabled(),
            atomic_load(&g_vsync_hz), (unsigned long long)atomic_load(&g_vsync_irqs));
    fprintf(stderr,
            "[SVGA3-PT] cfg=%llu/%llu io=%llu/%llu idx=0x%x cmd=0x%x io_b=0x%x g_b1=0x%llx g_b2=0x%llx "
            "b0=%llu/%llu b2=%llu/%llu cb=%llu/%llu/drop=%llu/preempt=%llu icb=%llu/%llu/%llu "
            "mob=%llu mobcb=%llu ot=%llu gmr=%llu pt=%llu pt_free=%u badppn=%llu hit=%llu miss=%llu evict=%llu irq=%llu st=0x%x/hw=0x%x/m=0x%x\n",
            (unsigned long long)cfg_reads, (unsigned long long)cfg_writes,
            (unsigned long long)g_io_reads, (unsigned long long)writes,
            selector ? __atomic_load_n(&selector->global, __ATOMIC_ACQUIRE) : atomic_load(&g_svga_reg_idx),
            (unsigned)g_cmd_reg, (unsigned)g_io_base,
            (unsigned long long)g_bar1_gpa, (unsigned long long)g_fifo_gpa,
            (unsigned long long)g_bar0_reads, (unsigned long long)g_bar0_writes,
            (unsigned long long)bar2_reads, (unsigned long long)bar2_writes,
            (unsigned long long)cbs_submitted, (unsigned long long)cbs_completed,
            (unsigned long long)cbs_dropped, (unsigned long long)cbs_preempted,
            (unsigned long long)int_cbs, (unsigned long long)int_cb_ok,
            (unsigned long long)int_cb_fail,
            (unsigned long long)mobs_xlated, (unsigned long long)mob_cbs,
            (unsigned long long)otables_xlated,
            (unsigned long long)gmr_xlated, (unsigned long long)pt_pages_used,
            pt_free_count, (unsigned long long)bad_ppns, hits, misses, evictions, (unsigned long long)hw_irqs,
            latch, hw_irq, mask);
    for (unsigned i = 0; i < count; i++) {
        fprintf(stderr,
                "[SVGA3-PT] PENDING cb#%llu slot=%u ctx=%u id=%llu sh_st=%u sh_err=0x%x hw_irq=0x%x latch=0x%x mask=0x%x\n",
                (unsigned long long)pending[i].seq, pending[i].slot, pending[i].ctx,
                (unsigned long long)pending[i].id, pending[i].status, pending[i].err, hw_irq, latch, mask);
    }
}

bool bm_svga3_guest_display(void) {
    return g_active && g_guest_took_over;
}
