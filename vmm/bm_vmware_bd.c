#include "../kmod/bm_ram_map.h"
/*
 * bm_vmware_bd.c — VMware Backdoor (0x5658/0x5659), VMMouse absolute pointer,
 * and transparent RPCI/TCLO/HB GuestRPC bridge to outer VMware Fusion ARM64
 * via CHIMERA_IOC_VMW_BD (#9, #70).
 *
 * Register layout verified from vendor_hh/CEngine/include/engine_abi.h:7:
 *   x86 rax,rcx,rdx,rbx,rsp,rbp,rsi,rdi,r8-r15 are EngineCtx.x[0..15].
 *
 * Locking hierarchy (deadlock-free):
 *   - g_bd_lock protects ONLY short in-memory slot/mouse operations; NEVER
 *     held across blocking host ioctl(CHIMERA_IOC_VMW_BD).
 *   - g_ch_lock[slot] serializes one GuestRPC channel across host ioctls so
 *     concurrent RPCI, TCLO, and VMMouse calls never stall each other.
 *   - Never acquire g_bd_lock while holding g_ch_lock[slot].
 *
 * Forwarding policy (#65/#67):
 *   - Forwarded to outer Fusion when g_host_fd >= 0:
 *       MESSAGE (30) [RPCI + TCLO, all sub-ops], 0x5659 HB OUT/IN (<=4 MiB
 *       CR3-walked lazy heap bounce buffer), GETGUIOPTIONS (13), GETSCREENSIZE (15),
 *       GETBIOSUUID (19), GETTIME (23), GETOS2INTCURSOR (28), GETTIMEFULL (46).
 *   - Strictly guest-local:
 *       GETMHZ (1), GETVERSION (10), GETHWVERSION (17), GETMEMSIZE (20),
 *       GETHZ (45), GETVCPU_INFO (68), ABSPOINTER_* (39/40/41/86).
 */
#include "bm_vmware_bd.h"
#include "../kmod/chimeravm_el1.h"

#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>

/* EngineCtx x86 GPR indices (engine_abi.h:7) */
#define VMW_R_RAX 0
#define VMW_R_RCX 1
#define VMW_R_RDX 2
#define VMW_R_RBX 3
#define VMW_R_RSP 4
#define VMW_R_RBP 5
#define VMW_R_RSI 6
#define VMW_R_RDI 7

/* GETVERSION / local platform constants */
#define VMW_VERSION_VMX 6U
#define VMW_TYPE_WS     4U /* Workstation / Fusion */
#define VMW_HW_VERSION  22U
#define VMW_TSC_HZ      1000000000ULL /* Matches bm_pc.c 1 GHz synthetic TSC */
#define VMW_BUS_HZ      100000000U    /* Matches bm_pc.c CPUID 0x16 100 MHz bus */

/* VMMouse constants (linux-6.12.123/drivers/input/mouse/vmmouse.c) */
#define VMMOUSE_CMD_ENABLE           0x45414552U
#define VMMOUSE_CMD_DISABLE          0x000000F5U
#define VMMOUSE_CMD_REQUEST_RELATIVE 0x4C455252U
#define VMMOUSE_CMD_REQUEST_ABSOLUTE 0x53424152U
#define VMMOUSE_ERROR                0xFFFF0000U
#define VMMOUSE_VERSION_ID           0x3442554AU
#define VMMOUSE_LEFT_BUTTON          0x20U
#define VMMOUSE_RIGHT_BUTTON         0x10U
#define VMMOUSE_MIDDLE_BUTTON        0x08U
#define VMMOUSE_QUEUE_WORDS          256U /* Power of 2; holds 64 4-word packets */
#define VMMOUSE_QUEUE_MASK           (VMMOUSE_QUEUE_WORDS - 1U)

/* GuestRPC / RPCI constants (linux-6.12.123/drivers/gpu/drm/vmwgfx/vmwgfx_msg.c) */
#define RPCI_PROTOCOL_NUM       0x49435052U /* "RPCI" */
#define TCLO_PROTOCOL_NUM       0x4F4C4354U /* "TCLO" */
#define GUESTMSG_FLAG_COOKIE    0x80000000U
#define MESSAGE_STATUS_SUCCESS  0x0001U
#define MESSAGE_STATUS_DORECV   0x0002U
#define MESSAGE_STATUS_HB       0x0080U
#define MSG_TYPE_OPEN           0U
#define MSG_TYPE_SENDSIZE       1U
#define MSG_TYPE_SENDPAYLOAD    2U
#define MSG_TYPE_RECVSIZE       3U
#define MSG_TYPE_RECVPAYLOAD    4U
#define MSG_TYPE_RECVSTATUS     5U
#define MSG_TYPE_CLOSE          6U

#define VMW_MAX_CHANNELS 8
#define VMW_MSG_BUF_MAX  CHIMERA_VMW_BD_MAX_BUF
#define VMW_KEEP_BUF_CAP 65536U /* Keep <=64 KiB pooled across CLOSE; free larger DnD/HGFS buffers */

typedef struct {
    bool     open;
    bool     reserved;
    bool     host_backed;
    uint32_t proto;
    uint32_t cookie_hi;
    uint32_t cookie_lo;
    uint16_t host_ch_id;
    uint32_t host_cookie_hi;
    uint32_t host_cookie_lo;
    uint32_t send_expected;
    uint32_t send_pos;
    uint32_t rx_len;
    uint32_t rx_pos;
    bool     rx_ready;
    char    *tx_buf;
    char    *rx_buf;
    uint32_t tx_cap;
    uint32_t rx_cap;
} VmwChannel;

static bool ensure_ch_buf(char **buf, uint32_t *cap, uint32_t need_len) {
    if (need_len > VMW_MSG_BUF_MAX) return false;
    uint32_t want = need_len + 1U;
    if (*buf && *cap >= want) return true;
    uint32_t ncap = (*cap >= 4096U) ? *cap : 4096U;
    while (ncap < want) {
        if (ncap >= (VMW_MSG_BUF_MAX + 1U) / 2U) {
            ncap = VMW_MSG_BUF_MAX + 1U;
            break;
        }
        ncap *= 2U;
    }
    char *p = (char *)realloc(*buf, ncap);
    if (!p) return false;
    *buf = p;
    *cap = ncap;
    return true;
}

static void free_ch_bufs(VmwChannel *ch, bool only_oversized) {
    if (!only_oversized || ch->tx_cap > VMW_KEEP_BUF_CAP) {
        free(ch->tx_buf);
        ch->tx_buf = NULL;
        ch->tx_cap = 0U;
    }
    if (!only_oversized || ch->rx_cap > VMW_KEEP_BUF_CAP) {
        free(ch->rx_buf);
        ch->rx_buf = NULL;
        ch->rx_cap = 0U;
    }
}

static pthread_mutex_t g_bd_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_ch_lock[VMW_MAX_CHANNELS] = {
    PTHREAD_MUTEX_INITIALIZER, PTHREAD_MUTEX_INITIALIZER,
    PTHREAD_MUTEX_INITIALIZER, PTHREAD_MUTEX_INITIALIZER,
    PTHREAD_MUTEX_INITIALIZER, PTHREAD_MUTEX_INITIALIZER,
    PTHREAD_MUTEX_INITIALIZER, PTHREAD_MUTEX_INITIALIZER,
};

static uint64_t g_ram_size = 0;
static uint8_t *g_ram = NULL;
static uint64_t g_ram_map_size = 0;
static uint32_t g_scr_w = 1024U;
static uint32_t g_scr_h = 768U;
static int      g_host_fd = -1;

/* Deterministic synthetic BIOS UUID (16 bytes, fallback when no host bridge) */
static const uint32_t g_bios_uuid[4] = {
    0x4368696DU, 0x65726156U, 0x4D2D4C69U, 0x6E757801U
};

/* VMMouse state (guarded by g_bd_lock) */
static bool     g_mouse_enabled = false;
static bool     g_mouse_abs = false;
static uint32_t g_mouse_q[VMMOUSE_QUEUE_WORDS];
static uint32_t g_mouse_head = 0;
static uint32_t g_mouse_tail = 0;

/* GuestRPC channels (slot alloc under g_bd_lock, I/O under g_ch_lock[slot]) */
static VmwChannel g_ch[VMW_MAX_CHANNELS];

/* Atomic counters */
static uint64_t g_bd_calls = 0;
static uint64_t g_bd_rpci_msgs = 0;
static uint64_t g_bd_hb_calls = 0;
static uint64_t g_bd_mouse_events = 0;
static uint64_t g_host_lb = 0;
static uint64_t g_host_hb = 0;
static uint64_t g_host_err = 0;
static bool rpc_trace;
static uint32_t g_log_msgs = 0;
static uint32_t g_log_errs = 0;

static inline uint32_t mouse_q_len(void) {
    return (g_mouse_tail - g_mouse_head) & VMMOUSE_QUEUE_MASK;
}

static void mouse_q_clear(void) {
    g_mouse_head = 0;
    g_mouse_tail = 0;
}

static bool mouse_q_push(uint32_t w) {
    if (mouse_q_len() >= VMMOUSE_QUEUE_WORDS - 1U) return false;
    g_mouse_q[g_mouse_tail] = w;
    g_mouse_tail = (g_mouse_tail + 1U) & VMMOUSE_QUEUE_MASK;
    return true;
}

static uint32_t mouse_q_pop(void) {
    if (mouse_q_len() == 0) return 0;
    uint32_t w = g_mouse_q[g_mouse_head];
    g_mouse_head = (g_mouse_head + 1U) & VMMOUSE_QUEUE_MASK;
    return w;
}

static const char *proto_name(uint32_t proto) {
    if (proto == RPCI_PROTOCOL_NUM) return "RPCI";
    if (proto == TCLO_PROTOCOL_NUM) return "TCLO";
    return "RPC";
}

static void log_rpc_snippet(const char *dir, int slot, uint32_t proto, const char *buf, uint32_t len) {
    if (!buf || !rpc_trace) return;
    uint32_t n = __atomic_fetch_add(&g_log_msgs, 1U, __ATOMIC_RELAXED);
    /* Tools advertises display support long after initial channel setup.
     * Match bounded, non-NUL-terminated payloads without logging unrelated RPCs. */
    if (n >= 32U) {
        static const char *const prefixes[] = {
            "Display", "Resolution_Set", "guest.displayScale", "tools.capability.display",
            "tools.capability.resolution", "tools.capability.dpi", "DPI", "SetDisplay",
            "SetGuestDisplay", "tools.capability.scal", "SetScale", "Scale", "setDisplayScaling",
            "ghi.guest.setDisplayScaling", "info-get guestinfo.svga.wddm.",
            "tools.capability.ghi", "tools.capability.unity"
        };
        bool display = false;
        for (size_t i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); ++i) {
            size_t k = strlen(prefixes[i]);
            if (len >= k && !memcmp(buf, prefixes[i], k)) {
                display = true;
                break;
            }
        }
        if (!display) {
            /* For other incoming Tools commands record just the verb. */
            if (proto != TCLO_PROTOCOL_NUM || (strcmp(dir, "HB-RX") && strcmp(dir, "LB-RX"))) return;
            uint32_t k = 0;
            while (k < len && k < 64U && buf[k] > ' ' && buf[k] <= '~') k++;
            if (!k) return;
            len = k;
        }
    }
    char s[97];
    uint32_t take = len > 96U ? 96U : len;
    for (uint32_t i = 0; i < take; i++) {
        unsigned char ch = (unsigned char)buf[i];
        s[i] = (ch >= 0x20U && ch < 0x7FU) ? (char)ch : '.';
    }
    s[take] = '\0';
    fprintf(stderr, "[VMW-BD] %s ch=%d %s len=%u '%s'\n", dir, slot, proto_name(proto), len, s);
}

static void log_host_err(const char *what, int err) {
    __atomic_fetch_add(&g_host_err, 1ULL, __ATOMIC_RELAXED);
    uint32_t n = __atomic_fetch_add(&g_log_errs, 1U, __ATOMIC_RELAXED);
    if (n < 8U) {
        fprintf(stderr, "[VMW-BD] host %s failed: %s\n", what, strerror(err));
    }
}

static int host_bd_ioctl(int fd, struct chimera_vmw_bd *bd, bool is_hb) {
    if (fd < 0) return -ENODEV;
    if (ioctl(fd, CHIMERA_IOC_VMW_BD, bd) != 0) {
        int e = errno ? errno : EIO;
        log_host_err(is_hb ? "HB" : "LB", e);
        return -e;
    }
    if (is_hb) __atomic_fetch_add(&g_host_hb, 1ULL, __ATOMIC_RELAXED);
    else       __atomic_fetch_add(&g_host_lb, 1ULL, __ATOMIC_RELAXED);
    return 0;
}

/* Local 4-level x86_64 page-table walker for 0x5659 HB transfers. */
typedef struct {
    uint64_t va;
    uint64_t pte;
    uint64_t gpa;
    uint64_t rsz;
    int      lvl; /* 4=PML4, 3=PDPT, 2=PD, 1=PT, 0=GPA OOB, -1=table base OOB */
} BdWalkDiag;

static uint64_t bd_gva_to_gpa_diag(const uint8_t *ram, uint64_t rsz, uint64_t cr3,
                                   uint64_t va, bool need_write, BdWalkDiag *diag) {
    if (diag) {
        diag->va = va; diag->pte = 0ULL; diag->gpa = ~0ULL; diag->rsz = rsz; diag->lvl = -1;
    }
    if (!ram || rsz == 0) return ~0ULL;
    uint64_t pml4 = cr3 & 0x000FFFFFFFFFF000ULL;
    if (!bm_span(pml4,4096,rsz)) { if (diag) diag->lvl = 4; return ~0ULL; }
    uint64_t e = *(const uint64_t *)(ram + pml4 + ((va >> 39) & 0x1FFU) * 8ULL);
    if (!(e & 1ULL) || (need_write && !(e & 2ULL))) {
        if (diag) { diag->lvl = 4; diag->pte = e; }
        return ~0ULL;
    }
    uint64_t pdpt = e & 0x000FFFFFFFFFF000ULL;
    if (!bm_span(pdpt,4096,rsz)) { if (diag) { diag->lvl = 3; diag->pte = e; } return ~0ULL; }
    e = *(const uint64_t *)(ram + pdpt + ((va >> 30) & 0x1FFU) * 8ULL);
    if (!(e & 1ULL) || (need_write && !(e & 2ULL))) {
        if (diag) { diag->lvl = 3; diag->pte = e; }
        return ~0ULL;
    }
    if (e & 0x80ULL) return (e & 0x000FFFFFC0000000ULL) | (va & 0x3FFFFFFFULL);
    uint64_t pd = e & 0x000FFFFFFFFFF000ULL;
    if (!bm_span(pd,4096,rsz)) { if (diag) { diag->lvl = 2; diag->pte = e; } return ~0ULL; }
    e = *(const uint64_t *)(ram + pd + ((va >> 21) & 0x1FFU) * 8ULL);
    if (!(e & 1ULL) || (need_write && !(e & 2ULL))) {
        if (diag) { diag->lvl = 2; diag->pte = e; }
        return ~0ULL;
    }
    if (e & 0x80ULL) return (e & 0x000FFFFFFFE00000ULL) | (va & 0x1FFFFFULL);
    uint64_t pt = e & 0x000FFFFFFFFFF000ULL;
    if (!bm_span(pt,4096,rsz)) { if (diag) { diag->lvl = 1; diag->pte = e; } return ~0ULL; }
    e = *(const uint64_t *)(ram + pt + ((va >> 12) & 0x1FFU) * 8ULL);
    if (!(e & 1ULL) || (need_write && !(e & 2ULL))) {
        if (diag) { diag->lvl = 1; diag->pte = e; }
        return ~0ULL;
    }
    return (e & 0x000FFFFFFFFFF000ULL) | (va & 0xFFFULL);
}

static bool bd_copy_from_guest(uint64_t cr3, uint64_t gva, void *dst, uint32_t len, BdWalkDiag *diag) {
    const uint8_t *ram = __atomic_load_n(&g_ram, __ATOMIC_ACQUIRE);
    uint64_t rsz = __atomic_load_n(&g_ram_map_size, __ATOMIC_ACQUIRE);
    if (!ram || !dst || len > VMW_MSG_BUF_MAX || (uint64_t)len > UINT64_MAX - gva) {
        if (diag) { diag->va = gva; diag->pte = 0ULL; diag->gpa = ~0ULL; diag->rsz = rsz; diag->lvl = -1; }
        return false;
    }
    uint8_t *out = (uint8_t *)dst;
    uint32_t done = 0;
    while (done < len) {
        uint64_t va = gva + done;
        uint64_t gpa = bd_gva_to_gpa_diag(ram, rsz, cr3, va, false, diag);
        if (gpa == ~0ULL) return false;
        if (!bm_span(gpa,1,rsz)) {
            if (diag) { diag->va = va; diag->gpa = gpa; diag->rsz = rsz; diag->lvl = 0; }
            return false;
        }
        uint32_t chunk = (uint32_t)(4096ULL - (va & 0xFFFULL));
        if (chunk > len - done) chunk = len - done;
        if (chunk > rsz - gpa) {
            if (diag) { diag->va = va; diag->gpa = gpa; diag->rsz = rsz; diag->lvl = 0; }
            return false;
        }
        memcpy(out + done, ram + gpa, chunk);
        done += chunk;
    }
    return true;
}

static bool bd_copy_to_guest(uint64_t cr3, uint64_t gva, const void *src, uint32_t len, BdWalkDiag *diag) {
    uint8_t *ram = __atomic_load_n(&g_ram, __ATOMIC_ACQUIRE);
    uint64_t rsz = __atomic_load_n(&g_ram_map_size, __ATOMIC_ACQUIRE);
    if (!ram || !src || len > VMW_MSG_BUF_MAX || (uint64_t)len > UINT64_MAX - gva) {
        if (diag) { diag->va = gva; diag->pte = 0ULL; diag->gpa = ~0ULL; diag->rsz = rsz; diag->lvl = -1; }
        return false;
    }
    const uint8_t *in = (const uint8_t *)src;
    uint32_t done = 0;
    while (done < len) {
        uint64_t va = gva + done;
        uint64_t gpa = bd_gva_to_gpa_diag(ram, rsz, cr3, va, true, diag);
        if (gpa == ~0ULL) return false;
        if (!bm_span(gpa,1,rsz)) {
            if (diag) { diag->va = va; diag->gpa = gpa; diag->rsz = rsz; diag->lvl = 0; }
            return false;
        }
        uint32_t chunk = (uint32_t)(4096ULL - (va & 0xFFFULL));
        if (chunk > len - done) chunk = len - done;
        if (chunk > rsz - gpa) {
            if (diag) { diag->va = va; diag->gpa = gpa; diag->rsz = rsz; diag->lvl = 0; }
            return false;
        }
        memcpy(ram + gpa, in + done, chunk);
        done += chunk;
    }
    return true;
}

static bool ch_match_locked(int slot, uint32_t cookie_hi, uint32_t cookie_lo) {
    VmwChannel *ch = &g_ch[slot];
    return !__atomic_load_n(&ch->reserved, __ATOMIC_ACQUIRE) &&
           __atomic_load_n(&ch->open, __ATOMIC_ACQUIRE) &&
           ch->cookie_hi == cookie_hi && ch->cookie_lo == cookie_lo;
}

static int acquire_channel(uint16_t id, uint32_t cookie_hi, uint32_t cookie_lo) {
    if (id >= VMW_MAX_CHANNELS) return -1;
    pthread_mutex_lock(&g_ch_lock[id]);
    if (!ch_match_locked((int)id, cookie_hi, cookie_lo)) {
        pthread_mutex_unlock(&g_ch_lock[id]);
        return -1;
    }
    return (int)id;
}

static void rpci_set_reply(VmwChannel *ch, const char *reply) {
    size_t n = strlen(reply);
    if (n > VMW_MSG_BUF_MAX) n = VMW_MSG_BUF_MAX;
    if (!ensure_ch_buf(&ch->rx_buf, &ch->rx_cap, (uint32_t)n)) {
        ch->rx_len = 0;
        ch->rx_pos = 0;
        ch->rx_ready = false;
        return;
    }
    memcpy(ch->rx_buf, reply, n);
    ch->rx_buf[n] = '\0';
    ch->rx_len = (uint32_t)n;
    ch->rx_pos = 0;
    ch->rx_ready = true;
}

static void rpci_dispatch_local(VmwChannel *ch) {
    if (ch->send_expected > VMW_MSG_BUF_MAX) ch->send_expected = VMW_MSG_BUF_MAX;
    if (!ensure_ch_buf(&ch->tx_buf, &ch->tx_cap, ch->send_expected)) {
        rpci_set_reply(ch, "0 Out of memory");
        return;
    }
    ch->tx_buf[ch->send_expected] = '\0';
    __atomic_fetch_add(&g_bd_rpci_msgs, 1ULL, __ATOMIC_RELAXED);

    if (ch->proto == TCLO_PROTOCOL_NUM) {
        ch->rx_ready = false;
        ch->rx_len = 0;
        ch->rx_pos = 0;
        return;
    }

    const char *msg = ch->tx_buf;
    if (strncmp(msg, "info-get guestinfo.", 19) == 0) {
        if (strcmp(msg + 19, "hypervisor") == 0) rpci_set_reply(ch, "1 ChimeraVM-Linux");
        else rpci_set_reply(ch, "0 No value found");
    } else if (strncmp(msg, "info-set guestinfo.", 19) == 0) {
        rpci_set_reply(ch, "1 ");
    } else if (strncmp(msg, "tools.capability.", 17) == 0 ||
               strncmp(msg, "tools.set.version", 17) == 0 ||
               strncmp(msg, "SetGuestInfo ", 13) == 0 ||
               strcmp(msg, "machine.id.get") == 0) {
        rpci_set_reply(ch, "1 ");
    } else if (strncmp(msg, "vmx.capability.", 15) == 0) {
        rpci_set_reply(ch, "1 0");
    } else if (strncmp(msg, "log ", 4) == 0) {
        fprintf(stderr, "[VMW-RPCI] %s\n", msg + 4);
        rpci_set_reply(ch, "1 ");
    } else {
        rpci_set_reply(ch, "0 Unknown command");
    }
}

static void handle_cmd_open(EngineCtx *c, uint32_t ebx, uint32_t edx) {
    uint32_t proto = ebx & ~GUESTMSG_FLAG_COOKIE;
    if (proto != RPCI_PROTOCOL_NUM && proto != TCLO_PROTOCOL_NUM) {
        c->x[VMW_R_RCX] = 0U;
        return;
    }

    int slot = -1;
    pthread_mutex_lock(&g_bd_lock);
    for (int i = 0; i < VMW_MAX_CHANNELS; i++) {
        if (!__atomic_load_n(&g_ch[i].reserved, __ATOMIC_ACQUIRE) &&
            !__atomic_load_n(&g_ch[i].open, __ATOMIC_ACQUIRE)) {
            __atomic_store_n(&g_ch[i].reserved, true, __ATOMIC_RELEASE);
            slot = i;
            break;
        }
    }
    pthread_mutex_unlock(&g_bd_lock);
    if (slot < 0) {
        c->x[VMW_R_RCX] = 0U;
        return;
    }

    pthread_mutex_lock(&g_ch_lock[slot]);
    VmwChannel *ch = &g_ch[slot];
    ch->host_backed = false;
    ch->host_ch_id = 0;
    ch->host_cookie_hi = 0;
    ch->host_cookie_lo = 0;
    ch->send_expected = 0;
    ch->send_pos = 0;
    ch->rx_len = 0;
    ch->rx_pos = 0;
    ch->rx_ready = false;

    int fd = __atomic_load_n(&g_host_fd, __ATOMIC_ACQUIRE);
    if (fd >= 0) {
        struct chimera_vmw_bd bd;
        memset(&bd, 0, sizeof(bd));
        bd.port = VMW_PORT_CMD;
        bd.eax = VMW_BD_MAGIC;
        bd.ebx = proto | GUESTMSG_FLAG_COOKIE;
        bd.ecx = ((uint32_t)MSG_TYPE_OPEN << 16) | VMW_CMD_MESSAGE;
        bd.edx = VMW_PORT_CMD;
        if (host_bd_ioctl(fd, &bd, false) == 0) {
            if (((bd.ecx >> 16) & MESSAGE_STATUS_SUCCESS) == 0U) {
                /* Host explicitly rejected open; release slot cleanly. */
                __atomic_store_n(&ch->open, false, __ATOMIC_RELEASE);
                __atomic_store_n(&ch->reserved, false, __ATOMIC_RELEASE);
                pthread_mutex_unlock(&g_ch_lock[slot]);
                c->x[VMW_R_RCX] = bd.ecx;
                return;
            }
            ch->host_backed = true;
            ch->host_ch_id = (uint16_t)(bd.edx >> 16);
            ch->host_cookie_hi = bd.esi;
            ch->host_cookie_lo = bd.edi;
        }
    }

    ch->proto = proto;
    ch->cookie_hi = 0x4348494DU; /* "CHIM" */
    ch->cookie_lo = 0x564D0001U + (uint32_t)slot;
    __atomic_store_n(&ch->open, true, __ATOMIC_RELEASE);
    __atomic_store_n(&ch->reserved, false, __ATOMIC_RELEASE);

    c->x[VMW_R_RCX] = ((uint32_t)MESSAGE_STATUS_SUCCESS << 16) | VMW_CMD_MESSAGE;
    c->x[VMW_R_RDX] = ((uint32_t)slot << 16) | (edx & 0xFFFFU);
    c->x[VMW_R_RSI] = ch->cookie_hi;
    c->x[VMW_R_RDI] = ch->cookie_lo;

    if (rpc_trace) fprintf(stderr, "[VMW-BD] OPEN ch=%d %s mode=%s\n",
            slot, proto_name(proto), ch->host_backed ? "host-bridge" : "local-mock");
    pthread_mutex_unlock(&g_ch_lock[slot]);
}

static void handle_cmd_message(EngineCtx *c, uint32_t subcmd) {
    uint32_t ebx = (uint32_t)c->x[VMW_R_RBX];
    uint32_t edx = (uint32_t)c->x[VMW_R_RDX];
    uint32_t esi = (uint32_t)c->x[VMW_R_RSI];
    uint32_t edi = (uint32_t)c->x[VMW_R_RDI];
    uint16_t ch_id = (uint16_t)(edx >> 16);

    if (subcmd == MSG_TYPE_OPEN) {
        handle_cmd_open(c, ebx, edx);
        return;
    }

    int slot = acquire_channel(ch_id, esi, edi);
    if (slot < 0) {
        c->x[VMW_R_RCX] = 0U;
        return;
    }
    VmwChannel *ch = &g_ch[slot];
    int fd = __atomic_load_n(&g_host_fd, __ATOMIC_ACQUIRE);

    if (ch->host_backed && fd >= 0) {
        struct chimera_vmw_bd bd;
        memset(&bd, 0, sizeof(bd));
        bd.port = VMW_PORT_CMD;
        bd.eax = VMW_BD_MAGIC;
        bd.ebx = ebx;
        bd.ecx = (subcmd << 16) | VMW_CMD_MESSAGE;
        bd.edx = ((uint32_t)ch->host_ch_id << 16) | VMW_PORT_CMD;
        bd.esi = ch->host_cookie_hi;
        bd.edi = ch->host_cookie_lo;

        switch (subcmd) {
        case MSG_TYPE_SENDSIZE:
            if (ebx > VMW_MSG_BUF_MAX) {
                uint32_t n = __atomic_fetch_add(&g_log_errs, 1U, __ATOMIC_RELAXED);
                if (n < 16U) {
                    fprintf(stderr, "[VMW-BD] SENDSIZE exceeds max ch=%d len=%u max=%u\n",
                            slot, ebx, (unsigned)VMW_MSG_BUF_MAX);
                }
                pthread_mutex_unlock(&g_ch_lock[slot]);
                c->x[VMW_R_RCX] = 0U;
                return;
            }
            ch->send_expected = ebx;
            ch->send_pos = 0;
            ch->rx_len = 0;
            ch->rx_pos = 0;
            ch->rx_ready = false;
            if (host_bd_ioctl(fd, &bd, false) == 0) {
                c->x[VMW_R_RCX] = bd.ecx;
                if (ebx == 0U && ((bd.ecx >> 16) & MESSAGE_STATUS_SUCCESS))
                    __atomic_fetch_add(&g_bd_rpci_msgs, 1ULL, __ATOMIC_RELAXED);
            } else {
                c->x[VMW_R_RCX] = 0U;
            }
            break;
        case MSG_TYPE_SENDPAYLOAD: {
            uint32_t rem = (ch->send_expected > ch->send_pos) ? (ch->send_expected - ch->send_pos) : 0U;
            uint32_t take = rem > 4U ? 4U : rem;
            if (take > 0U && ch->send_pos <= VMW_MSG_BUF_MAX - take &&
                ensure_ch_buf(&ch->tx_buf, &ch->tx_cap, ch->send_pos + take)) {
                for (uint32_t i = 0; i < take; i++)
                    ch->tx_buf[ch->send_pos + i] = (char)((ebx >> (i * 8U)) & 0xFFU);
            }
            ch->send_pos += take;
            if (host_bd_ioctl(fd, &bd, false) == 0) {
                c->x[VMW_R_RCX] = bd.ecx;
                if (ch->send_pos >= ch->send_expected && ch->send_expected > 0U) {
                    __atomic_fetch_add(&g_bd_rpci_msgs, 1ULL, __ATOMIC_RELAXED);
                    if (ch->tx_buf && ch->send_expected <= ch->tx_cap)
                        log_rpc_snippet("LB-TX", slot, ch->proto, ch->tx_buf, ch->send_expected);
                }
            } else {
                c->x[VMW_R_RCX] = 0U;
            }
            break;
        }
        case MSG_TYPE_RECVSIZE:
            if (host_bd_ioctl(fd, &bd, false) == 0) {
                c->x[VMW_R_RBX] = bd.ebx;
                c->x[VMW_R_RCX] = bd.ecx;
                c->x[VMW_R_RDX] = bd.edx;
                ch->rx_len = bd.ebx;
                ch->rx_pos = 0;
                ch->rx_ready = (((bd.ecx >> 16) & MESSAGE_STATUS_DORECV) != 0U);
            } else {
                c->x[VMW_R_RCX] = 0U;
            }
            break;
        case MSG_TYPE_RECVPAYLOAD:
            if (host_bd_ioctl(fd, &bd, false) == 0) {
                c->x[VMW_R_RBX] = bd.ebx;
                c->x[VMW_R_RCX] = bd.ecx;
                c->x[VMW_R_RDX] = bd.edx;
                uint32_t rem = (ch->rx_len > ch->rx_pos) ? (ch->rx_len - ch->rx_pos) : 0U;
                uint32_t take = rem > 4U ? 4U : rem;
                if (take > 0U && ch->rx_pos <= VMW_MSG_BUF_MAX - take &&
                    ensure_ch_buf(&ch->rx_buf, &ch->rx_cap, ch->rx_pos + take)) {
                    for (uint32_t i = 0; i < take; i++)
                        ch->rx_buf[ch->rx_pos + i] = (char)((bd.ebx >> (i * 8U)) & 0xFFU);
                }
                ch->rx_pos += take;
                if (ch->rx_pos >= ch->rx_len && ch->rx_len > 0U && ch->rx_buf && ch->rx_len <= ch->rx_cap)
                    log_rpc_snippet("LB-RX", slot, ch->proto, ch->rx_buf, ch->rx_len);
            } else {
                c->x[VMW_R_RCX] = 0U;
            }
            break;
        case MSG_TYPE_RECVSTATUS:
            ch->rx_ready = false;
            ch->rx_len = 0;
            ch->rx_pos = 0;
            c->x[VMW_R_RCX] = (host_bd_ioctl(fd, &bd, false) == 0) ? bd.ecx : 0U;
            break;
        case MSG_TYPE_CLOSE:
            c->x[VMW_R_RCX] = (host_bd_ioctl(fd, &bd, false) == 0) ? bd.ecx : 0U;
            __atomic_store_n(&ch->open, false, __ATOMIC_RELEASE);
            ch->host_backed = false;
            ch->cookie_hi = 0;
            ch->cookie_lo = 0;
            ch->host_ch_id = 0;
            ch->host_cookie_hi = 0;
            ch->host_cookie_lo = 0;
            ch->send_expected = 0;
            ch->send_pos = 0;
            ch->rx_len = 0;
            ch->rx_pos = 0;
            ch->rx_ready = false;
            free_ch_bufs(ch, true);
            break;
        default:
            c->x[VMW_R_RCX] = 0U;
            break;
        }
        pthread_mutex_unlock(&g_ch_lock[slot]);
        return;
    }

    /* Local mock fallback (when host_fd < 0 or host open fell back) */
    uint32_t hb_flag = (__atomic_load_n(&g_ram, __ATOMIC_ACQUIRE) != NULL) ? MESSAGE_STATUS_HB : 0U;
    switch (subcmd) {
    case MSG_TYPE_SENDSIZE:
        if (ebx > VMW_MSG_BUF_MAX) { c->x[VMW_R_RCX] = 0U; break; }
        ch->send_expected = ebx;
        ch->send_pos = 0;
        ch->rx_ready = false;
        ch->rx_len = 0;
        ch->rx_pos = 0;
        if (ebx == 0U) rpci_dispatch_local(ch);
        c->x[VMW_R_RCX] = ((uint32_t)(MESSAGE_STATUS_SUCCESS | hb_flag) << 16);
        break;
    case MSG_TYPE_SENDPAYLOAD: {
        uint32_t rem = (ch->send_expected > ch->send_pos) ? (ch->send_expected - ch->send_pos) : 0U;
        uint32_t take = rem > 4U ? 4U : rem;
        if (take > 0U) {
            if (!ensure_ch_buf(&ch->tx_buf, &ch->tx_cap, ch->send_pos + take)) {
                c->x[VMW_R_RCX] = 0U;
                break;
            }
            for (uint32_t i = 0; i < take; i++)
                ch->tx_buf[ch->send_pos + i] = (char)((ebx >> (i * 8U)) & 0xFFU);
        }
        ch->send_pos += take;
        if (ch->send_pos >= ch->send_expected) rpci_dispatch_local(ch);
        c->x[VMW_R_RCX] = ((uint32_t)MESSAGE_STATUS_SUCCESS << 16);
        break;
    }
    case MSG_TYPE_RECVSIZE:
        if (ch->rx_ready) {
            c->x[VMW_R_RBX] = ch->rx_len;
            c->x[VMW_R_RDX] = 0x00010000U;
            c->x[VMW_R_RCX] = ((uint32_t)(MESSAGE_STATUS_SUCCESS | MESSAGE_STATUS_DORECV | hb_flag) << 16);
        } else {
            c->x[VMW_R_RBX] = 0U;
            c->x[VMW_R_RCX] = ((uint32_t)MESSAGE_STATUS_SUCCESS << 16);
        }
        break;
    case MSG_TYPE_RECVPAYLOAD: {
        if (!ch->rx_ready || !ch->rx_buf) { c->x[VMW_R_RCX] = 0U; break; }
        uint32_t w = 0;
        uint32_t rem = (ch->rx_len > ch->rx_pos) ? (ch->rx_len - ch->rx_pos) : 0U;
        uint32_t take = rem > 4U ? 4U : rem;
        for (uint32_t i = 0; i < take; i++)
            w |= ((uint32_t)(uint8_t)ch->rx_buf[ch->rx_pos + i]) << (i * 8U);
        ch->rx_pos += take;
        c->x[VMW_R_RBX] = w;
        c->x[VMW_R_RDX] = 0x00010000U;
        c->x[VMW_R_RCX] = ((uint32_t)MESSAGE_STATUS_SUCCESS << 16);
        break;
    }
    case MSG_TYPE_RECVSTATUS:
        ch->rx_ready = false;
        ch->rx_len = 0;
        ch->rx_pos = 0;
        c->x[VMW_R_RCX] = ((uint32_t)MESSAGE_STATUS_SUCCESS << 16);
        break;
    case MSG_TYPE_CLOSE:
        __atomic_store_n(&ch->open, false, __ATOMIC_RELEASE);
        ch->cookie_hi = 0;
        ch->cookie_lo = 0;
        ch->send_expected = 0;
        ch->send_pos = 0;
        ch->rx_len = 0;
        ch->rx_pos = 0;
        ch->rx_ready = false;
        free_ch_bufs(ch, true);
        c->x[VMW_R_RCX] = ((uint32_t)MESSAGE_STATUS_SUCCESS << 16);
        break;
    default:
        c->x[VMW_R_RCX] = 0U;
        break;
    }
    pthread_mutex_unlock(&g_ch_lock[slot]);
}

static void handle_hb_port(EngineCtx *c, bool is_write) {
    __atomic_fetch_add(&g_bd_hb_calls, 1ULL, __ATOMIC_RELAXED);
    uint32_t ebx = (uint32_t)c->x[VMW_R_RBX];
    uint32_t len = (uint32_t)c->x[VMW_R_RCX];
    uint16_t ch_id = (uint16_t)(((uint32_t)c->x[VMW_R_RDX]) >> 16);
    uint32_t subcmd = ebx & 0xFFFFU;
    if (len == 0U) {
        /* x86 REP OUTSB/INSB with RCX=0 performs zero iterations. */
        return;
    }
    if (subcmd != 0U || len > VMW_MSG_BUF_MAX || __atomic_load_n(&g_ram, __ATOMIC_ACQUIRE) == NULL) {
        static uint32_t s_log_hb_param = 0;
        uint32_t pn = __atomic_fetch_add(&s_log_hb_param, 1U, __ATOMIC_RELAXED);
        if (pn < 16U) {
            fprintf(stderr,
                    "[VMW-BD] HB-param FAIL is_write=%d ch=%u subcmd=0x%x ebx=0x%x len=%u max=%u ram=%d\n",
                    is_write ? 1 : 0, (unsigned)ch_id, subcmd, ebx, len,
                    (unsigned)VMW_MSG_BUF_MAX,
                    __atomic_load_n(&g_ram, __ATOMIC_ACQUIRE) != NULL ? 1 : 0);
        }
        log_host_err("HB-param", EINVAL);
        c->x[VMW_R_RBX] = 0U;
        return;
    }

    int slot;
    if (is_write) {
        /* Guest x86 HB OUT (asm/vmware.h): RSI=src_gva, EDI=cookie_lo, EBP=cookie_hi */
        uint32_t cookie_lo = (uint32_t)c->x[VMW_R_RDI];
        uint32_t cookie_hi = (uint32_t)c->x[VMW_R_RBP];
        slot = acquire_channel(ch_id, cookie_hi, cookie_lo);
    } else {
        /* Guest x86 HB IN (asm/vmware.h): ESI=cookie_hi, RDI=dst_gva, EBP=cookie_lo */
        uint32_t cookie_hi = (uint32_t)c->x[VMW_R_RSI];
        uint32_t cookie_lo = (uint32_t)c->x[VMW_R_RBP];
        slot = acquire_channel(ch_id, cookie_hi, cookie_lo);
    }
    if (slot < 0) {
        uint32_t n = __atomic_fetch_add(&g_log_errs, 1U, __ATOMIC_RELAXED);
        if (n < 8U) {
            fprintf(stderr, "[VMW-BD] HB %s bad channel/cookie ch=%u len=%u\n",
                    is_write ? "OUT" : "IN", (unsigned)ch_id, len);
        }
        __atomic_fetch_add(&g_host_err, 1ULL, __ATOMIC_RELAXED);
        c->x[VMW_R_RBX] = 0U;
        return;
    }

    VmwChannel *ch = &g_ch[slot];
    int fd = __atomic_load_n(&g_host_fd, __ATOMIC_ACQUIRE);
    int64_t step = (c->df < 0) ? -(int64_t)len : (int64_t)len;

    if (is_write) {
        if (!ensure_ch_buf(&ch->tx_buf, &ch->tx_cap, len)) {
            log_host_err("HB-OUT alloc", ENOMEM);
            pthread_mutex_unlock(&g_ch_lock[slot]);
            c->x[VMW_R_RBX] = 0U;
            return;
        }
        BdWalkDiag diag;
        if (!bd_copy_from_guest(c->cr3, c->x[VMW_R_RSI], ch->tx_buf, len, &diag)) {
            uint32_t n = __atomic_fetch_add(&g_log_errs, 1U, __ATOMIC_RELAXED);
            if (n < 16U) {
                fprintf(stderr,
                        "[VMW-BD] HB-OUT copy_from_guest failed ch=%d gva=0x%llx cr3=0x%llx len=%u "
                        "fail_va=0x%llx lvl=%d pte=0x%llx gpa=0x%llx rsz=0x%llx\n",
                        slot, (unsigned long long)c->x[VMW_R_RSI], (unsigned long long)c->cr3, len,
                        (unsigned long long)diag.va, diag.lvl, (unsigned long long)diag.pte,
                        (unsigned long long)diag.gpa, (unsigned long long)diag.rsz);
            }
            pthread_mutex_unlock(&g_ch_lock[slot]);
            c->x[VMW_R_RBX] = 0U;
            return;
        }
        ch->send_pos = len;
        if (ch->host_backed && fd >= 0) {
            /* #70 HB OUT polarity: esi=0 (kernel sets x4=kbuf), edi=cookie_lo, ebp=cookie_hi */
            struct chimera_vmw_bd bd;
            memset(&bd, 0, sizeof(bd));
            bd.port = VMW_PORT_HB;
            bd.is_write = 1U;
            bd.eax = VMW_BD_MAGIC;
            bd.ebx = ebx;
            bd.ecx = len;
            bd.edx = ((uint32_t)ch->host_ch_id << 16) | VMW_PORT_HB;
            bd.esi = 0U;
            bd.edi = ch->host_cookie_lo;
            bd.ebp = ch->host_cookie_hi;
            bd.buf_len = len;
            bd.user_buf = (uint64_t)(uintptr_t)ch->tx_buf;
            if (host_bd_ioctl(fd, &bd, true) == 0) {
                c->x[VMW_R_RAX] = bd.eax;
                c->x[VMW_R_RBX] = bd.ebx;
                if (((bd.ebx >> 16) & MESSAGE_STATUS_SUCCESS)) {
                    c->x[VMW_R_RCX] = 0ULL;
                    c->x[VMW_R_RSI] = (uint64_t)((int64_t)c->x[VMW_R_RSI] + step);
                    __atomic_fetch_add(&g_bd_rpci_msgs, 1ULL, __ATOMIC_RELAXED);
                    log_rpc_snippet("HB-TX", slot, ch->proto, ch->tx_buf, len);
                }
            } else {
                c->x[VMW_R_RBX] = 0U;
            }
        } else {
            if (len > ch->send_expected) {
                pthread_mutex_unlock(&g_ch_lock[slot]);
                c->x[VMW_R_RBX] = 0U;
                return;
            }
            if (ch->send_pos >= ch->send_expected) rpci_dispatch_local(ch);
            c->x[VMW_R_RBX] = ((uint32_t)MESSAGE_STATUS_SUCCESS << 16);
            c->x[VMW_R_RCX] = 0ULL;
            c->x[VMW_R_RSI] = (uint64_t)((int64_t)c->x[VMW_R_RSI] + step);
        }
    } else {
        if (ch->host_backed && fd >= 0) {
            if (!ensure_ch_buf(&ch->rx_buf, &ch->rx_cap, len)) {
                log_host_err("HB-IN alloc", ENOMEM);
                pthread_mutex_unlock(&g_ch_lock[slot]);
                c->x[VMW_R_RBX] = 0U;
                return;
            }
            /* #70 HB IN polarity: esi=cookie_hi, edi=0 (kernel sets x5=kbuf), ebp=cookie_lo */
            struct chimera_vmw_bd bd;
            memset(&bd, 0, sizeof(bd));
            bd.port = VMW_PORT_HB;
            bd.is_write = 0U;
            bd.eax = VMW_BD_MAGIC;
            bd.ebx = ebx;
            bd.ecx = len;
            bd.edx = ((uint32_t)ch->host_ch_id << 16) | VMW_PORT_HB;
            bd.esi = ch->host_cookie_hi;
            bd.edi = 0U;
            bd.ebp = ch->host_cookie_lo;
            bd.buf_len = len;
            bd.user_buf = (uint64_t)(uintptr_t)ch->rx_buf;
            if (host_bd_ioctl(fd, &bd, true) == 0) {
                if (((bd.ebx >> 16) & MESSAGE_STATUS_SUCCESS)) {
                    BdWalkDiag diag;
                    if (!bd_copy_to_guest(c->cr3, c->x[VMW_R_RDI], ch->rx_buf, len, &diag)) {
                        uint32_t n = __atomic_fetch_add(&g_log_errs, 1U, __ATOMIC_RELAXED);
                        if (n < 16U) {
                            fprintf(stderr,
                                    "[VMW-BD] HB-IN copy_to_guest failed ch=%d gva=0x%llx cr3=0x%llx len=%u "
                                    "fail_va=0x%llx lvl=%d pte=0x%llx gpa=0x%llx rsz=0x%llx\n",
                                    slot, (unsigned long long)c->x[VMW_R_RDI], (unsigned long long)c->cr3, len,
                                    (unsigned long long)diag.va, diag.lvl, (unsigned long long)diag.pte,
                                    (unsigned long long)diag.gpa, (unsigned long long)diag.rsz);
                        }
                        pthread_mutex_unlock(&g_ch_lock[slot]);
                        c->x[VMW_R_RBX] = 0U;
                        return;
                    }
                    ch->rx_pos = len;
                    c->x[VMW_R_RCX] = 0ULL;
                    c->x[VMW_R_RDI] = (uint64_t)((int64_t)c->x[VMW_R_RDI] + step);
                    log_rpc_snippet("HB-RX", slot, ch->proto, ch->rx_buf, len);
                }
                c->x[VMW_R_RAX] = bd.eax;
                c->x[VMW_R_RBX] = bd.ebx;
            } else {
                c->x[VMW_R_RBX] = 0U;
            }
        } else {
            if (!ch->rx_ready || !ch->rx_buf || len > ch->rx_len ||
                !bd_copy_to_guest(c->cr3, c->x[VMW_R_RDI], ch->rx_buf, len, NULL)) {
                pthread_mutex_unlock(&g_ch_lock[slot]);
                c->x[VMW_R_RBX] = 0U;
                return;
            }
            ch->rx_pos = len;
            c->x[VMW_R_RBX] = ((uint32_t)MESSAGE_STATUS_SUCCESS << 16);
            c->x[VMW_R_RCX] = 0ULL;
            c->x[VMW_R_RDI] = (uint64_t)((int64_t)c->x[VMW_R_RDI] + step);
        }
    }
    pthread_mutex_unlock(&g_ch_lock[slot]);
}

static bool forward_lb_cmd(EngineCtx *c) {
    int fd = __atomic_load_n(&g_host_fd, __ATOMIC_ACQUIRE);
    if (fd < 0) return false;
    struct chimera_vmw_bd bd;
    memset(&bd, 0, sizeof(bd));
    bd.port = VMW_PORT_CMD;
    bd.eax = VMW_BD_MAGIC;
    bd.ebx = (uint32_t)c->x[VMW_R_RBX];
    bd.ecx = (uint32_t)c->x[VMW_R_RCX];
    bd.edx = ((uint32_t)c->x[VMW_R_RDX] & 0xFFFF0000U) | VMW_PORT_CMD;
    bd.esi = (uint32_t)c->x[VMW_R_RSI];
    bd.edi = (uint32_t)c->x[VMW_R_RDI];
    bd.ebp = (uint32_t)c->x[VMW_R_RBP];
    if (host_bd_ioctl(fd, &bd, false) != 0) return false;
    c->x[VMW_R_RAX] = bd.eax;
    c->x[VMW_R_RBX] = bd.ebx;
    c->x[VMW_R_RCX] = bd.ecx;
    c->x[VMW_R_RDX] = bd.edx;
    c->x[VMW_R_RSI] = bd.esi;
    c->x[VMW_R_RDI] = bd.edi;
    return true;
}

void bm_vmware_bd_init(uint64_t ram_size, uint32_t scr_w, uint32_t scr_h) {
    pthread_mutex_lock(&g_bd_lock);
    g_ram_size = ram_size;
    g_scr_w = scr_w ? scr_w : 1024U;
    g_scr_h = scr_h ? scr_h : 768U;
    g_mouse_enabled = false;
    g_mouse_abs = false;
    mouse_q_clear();
    for (int i = 0; i < VMW_MAX_CHANNELS; i++) {
        free_ch_bufs(&g_ch[i], false);
        memset(&g_ch[i], 0, sizeof(g_ch[i]));
    }
    g_bd_calls = 0;
    g_bd_rpci_msgs = 0;
    g_bd_hb_calls = 0;
    g_bd_mouse_events = 0;
    g_host_lb = 0;
    g_host_hb = 0;
    g_host_err = 0;
    rpc_trace = getenv("CHIMERA_RPC_TRACE") != NULL;
    g_log_msgs = 0;
    g_log_errs = 0;
    pthread_mutex_unlock(&g_bd_lock);

    fprintf(stderr, "[VMW-BD] init magic=0x%08x ports=0x%04x/0x%04x max_buf=%u ch=%d ram=%lluMB screen=%ux%u\n",
            VMW_BD_MAGIC, VMW_PORT_CMD, VMW_PORT_HB, VMW_MSG_BUF_MAX, VMW_MAX_CHANNELS,
            (unsigned long long)(ram_size >> 20), g_scr_w, g_scr_h);
}

void bm_vmware_bd_set_ram(uint8_t *ram, uint64_t ram_size) {
    __atomic_store_n(&g_ram_map_size, ram_size, __ATOMIC_RELEASE);
    __atomic_store_n(&g_ram, ram, __ATOMIC_RELEASE);
}

void bm_vmware_bd_set_host_fd(int dev_fd) {
    int fd = (dev_fd >= 0) ? dev_fd : -1;
    __atomic_store_n(&g_host_fd, fd, __ATOMIC_RELEASE);
    fprintf(stderr, "[VMW-BD] host bridge %s (fd=%d ioctl=0x%lx)\n",
            fd >= 0 ? "ENABLED" : "DISABLED (local-mock)",
            fd, (unsigned long)CHIMERA_IOC_VMW_BD);
}

void bm_vmware_bd_shutdown(void) {
    int fd = __atomic_exchange_n(&g_host_fd, -1, __ATOMIC_ACQ_REL);
    int closed = 0;
    for (int i = 0; i < VMW_MAX_CHANNELS; i++) {
        pthread_mutex_lock(&g_ch_lock[i]);
        VmwChannel *ch = &g_ch[i];
        if (__atomic_load_n(&ch->open, __ATOMIC_ACQUIRE) && ch->host_backed && fd >= 0) {
            struct chimera_vmw_bd bd;
            memset(&bd, 0, sizeof(bd));
            bd.port = VMW_PORT_CMD;
            bd.eax = VMW_BD_MAGIC;
            bd.ecx = ((uint32_t)MSG_TYPE_CLOSE << 16) | VMW_CMD_MESSAGE;
            bd.edx = ((uint32_t)ch->host_ch_id << 16) | VMW_PORT_CMD;
            bd.esi = ch->host_cookie_hi;
            bd.edi = ch->host_cookie_lo;
            (void)host_bd_ioctl(fd, &bd, false);
            closed++;
        }
        free_ch_bufs(ch, false);
        memset(ch, 0, sizeof(*ch));
        pthread_mutex_unlock(&g_ch_lock[i]);
    }
    if (closed > 0) {
        fprintf(stderr, "[VMW-BD] shutdown closed %d host channel(s)\n", closed);
    }
}

void bm_vmware_bd_set_abs_mouse(uint16_t x, uint16_t y, uint8_t btns, int8_t wheel) {
    pthread_mutex_lock(&g_bd_lock);
    if (!g_mouse_enabled) {
        pthread_mutex_unlock(&g_bd_lock);
        return;
    }
    if (VMMOUSE_QUEUE_WORDS - 1U - mouse_q_len() >= 4U) {
        uint32_t status = 0;
        if (btns & 0x01U) status |= VMMOUSE_LEFT_BUTTON;
        if (btns & 0x02U) status |= VMMOUSE_RIGHT_BUTTON;
        if (btns & 0x04U) status |= VMMOUSE_MIDDLE_BUTTON;
        mouse_q_push(status);
        mouse_q_push((uint32_t)x);
        mouse_q_push((uint32_t)y);
        mouse_q_push((uint32_t)(uint8_t)(-wheel)); /* vmmouse.c negates z */
        __atomic_fetch_add(&g_bd_mouse_events, 1ULL, __ATOMIC_RELAXED);
    }
    pthread_mutex_unlock(&g_bd_lock);
}

bool bm_vmware_bd_handle(EngineCtx *c, uint16_t port, int size, bool is_write) {
    if (!c || (port != VMW_PORT_CMD && port != VMW_PORT_HB)) return false;

    uint32_t eax = (uint32_t)c->x[VMW_R_RAX];
    if (eax != VMW_BD_MAGIC) {
        if (!is_write)
            c->req_r[0] = (size == 1) ? 0xFFU : (size == 2 ? 0xFFFFU : 0xFFFFFFFFU);
        return false;
    }

    __atomic_fetch_add(&g_bd_calls, 1ULL, __ATOMIC_RELAXED);

    if (port == VMW_PORT_HB) {
        handle_hb_port(c, is_write);
        if (!is_write) c->req_r[0] = c->x[VMW_R_RAX];
        return true;
    }

    uint32_t ecx = (uint32_t)c->x[VMW_R_RCX];
    uint32_t cmd = ecx & 0xFFFFU;
    uint32_t subcmd = ecx >> 16;
    uint32_t ebx = (uint32_t)c->x[VMW_R_RBX];

    switch (cmd) {
    /* ---- Guest-local platform commands ---- */
    case VMW_CMD_GETMHZ:
        c->x[VMW_R_RAX] = (uint32_t)(VMW_TSC_HZ / 1000000ULL);
        break;
    case VMW_CMD_GETVERSION:
        c->x[VMW_R_RAX] = VMW_VERSION_VMX;
        c->x[VMW_R_RBX] = VMW_BD_MAGIC;
        c->x[VMW_R_RCX] = VMW_TYPE_WS;
        break;
    case VMW_CMD_GETHWVERSION:
        c->x[VMW_R_RAX] = VMW_HW_VERSION;
        break;
    case VMW_CMD_GETMEMSIZE:
        c->x[VMW_R_RAX] = (uint32_t)(g_ram_size >> 20);
        break;
    case VMW_CMD_GETHZ:
        /* linux-6.12.123/arch/x86/kernel/cpu/vmware.c:404-427 */
        c->x[VMW_R_RAX] = (uint32_t)(VMW_TSC_HZ & 0xFFFFFFFFULL);
        c->x[VMW_R_RBX] = (uint32_t)(VMW_TSC_HZ >> 32);
        c->x[VMW_R_RCX] = VMW_BUS_HZ;
        break;
    case VMW_CMD_GETVCPU_INFO:
        c->x[VMW_R_RAX] = 0U;
        break;

    /* ---- Host-forwarded commands (local fallback if fd < 0 or ioctl fails) ---- */
    case VMW_CMD_GETGUIOPTIONS:
    case VMW_CMD_GETSCREENSIZE: {
        static uint32_t seen[2];
        bool screen = cmd == VMW_CMD_GETSCREENSIZE;
        bool ok = forward_lb_cmd(c);
        if (!ok) c->x[VMW_R_RAX] = screen ? (g_scr_w << 16) | (g_scr_h & 0xFFFFU) : 0U;
        if (__atomic_fetch_add(&seen[screen], 1U, __ATOMIC_RELAXED) < 8U)
            fprintf(stderr, "[VMW-BD] %s host=%d eax=0x%x\n",
                    screen ? "GETSCREENSIZE" : "GETGUIOPTIONS", ok, (uint32_t)c->x[VMW_R_RAX]);
        break;
    }
    case VMW_CMD_GETBIOSUUID:
        if (!forward_lb_cmd(c)) {
            c->x[VMW_R_RAX] = g_bios_uuid[0];
            c->x[VMW_R_RBX] = g_bios_uuid[1];
            c->x[VMW_R_RCX] = g_bios_uuid[2];
            c->x[VMW_R_RDX] = g_bios_uuid[3];
        }
        break;
    case VMW_CMD_GETTIME:
        if (!forward_lb_cmd(c)) {
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            c->x[VMW_R_RAX] = (uint32_t)ts.tv_sec;
            c->x[VMW_R_RBX] = (uint32_t)(ts.tv_nsec / 1000L);
            c->x[VMW_R_RCX] = 0U;
            c->x[VMW_R_RDX] = 0U;
        }
        break;
    case VMW_CMD_GETTIMEFULL:
        if (!forward_lb_cmd(c)) {
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            c->x[VMW_R_RAX] = MESSAGE_STATUS_SUCCESS;
            c->x[VMW_R_RBX] = (uint32_t)(ts.tv_nsec / 1000L);
            c->x[VMW_R_RCX] = 0U;
            c->x[VMW_R_RSI] = (uint32_t)(uint64_t)ts.tv_sec;
            c->x[VMW_R_RDI] = (uint32_t)((uint64_t)ts.tv_sec >> 32);
        }
        break;
    case VMW_CMD_GETOS2INTCURSOR:
        if (!forward_lb_cmd(c)) c->x[VMW_R_RAX] = 0U;
        break;
    case 75U: { /* VMW_CMD_GETSVGACAP (0x4b): subcmd 0=DeviceCaps, 1=..., 2=3dHWVersion, 3=Cap2 */
        static uint32_t s_log_svgacap = 0;
        bool ok = forward_lb_cmd(c);
        if (!ok) c->x[VMW_R_RAX] = 0U; /* keep ebx unchanged when host bridge inactive */
        uint32_t n = __atomic_fetch_add(&s_log_svgacap, 1U, __ATOMIC_RELAXED);
        if (n < 16U) {
            fprintf(stderr,
                    "[VMW-BD] GETSVGACAP(75) sub=%u in_ebx=0x%x rc=%d "
                    "out_eax=0x%x out_ebx=0x%x out_ecx=0x%x out_edx=0x%x\n",
                    subcmd, ebx, ok ? 1 : 0,
                    (uint32_t)c->x[VMW_R_RAX], (uint32_t)c->x[VMW_R_RBX],
                    (uint32_t)c->x[VMW_R_RCX], (uint32_t)c->x[VMW_R_RDX]);
        }
        break;
    }
    case VMW_CMD_MESSAGE:
        handle_cmd_message(c, subcmd);
        break;

    /* ---- Strictly guest-local VMMouse (Fusion HID drives event5/6) ---- */
    case VMW_CMD_ABSPOINTER_DATA: {
        uint32_t n = ebx;
        pthread_mutex_lock(&g_bd_lock);
        if (!g_mouse_enabled || n == 0U || n > 4U || mouse_q_len() < n) {
            c->x[VMW_R_RAX] = 0U;
        } else {
            c->x[VMW_R_RAX] = mouse_q_pop();
            if (n >= 2U) c->x[VMW_R_RBX] = mouse_q_pop();
            if (n >= 3U) c->x[VMW_R_RCX] = mouse_q_pop();
            if (n >= 4U) c->x[VMW_R_RDX] = mouse_q_pop();
        }
        pthread_mutex_unlock(&g_bd_lock);
        break;
    }
    case VMW_CMD_ABSPOINTER_STATUS:
        pthread_mutex_lock(&g_bd_lock);
        c->x[VMW_R_RAX] = g_mouse_enabled ? mouse_q_len() : VMMOUSE_ERROR;
        pthread_mutex_unlock(&g_bd_lock);
        break;
    case VMW_CMD_ABSPOINTER_COMMAND:
        pthread_mutex_lock(&g_bd_lock);
        if (ebx == VMMOUSE_CMD_ENABLE) {
            mouse_q_clear();
            g_mouse_enabled = true;
            mouse_q_push(VMMOUSE_VERSION_ID);
        } else if (ebx == VMMOUSE_CMD_DISABLE) {
            g_mouse_enabled = false;
            g_mouse_abs = false;
            mouse_q_clear();
        } else if (ebx == VMMOUSE_CMD_REQUEST_ABSOLUTE) {
            g_mouse_abs = true;
        } else if (ebx == VMMOUSE_CMD_REQUEST_RELATIVE) {
            g_mouse_abs = false;
        }
        pthread_mutex_unlock(&g_bd_lock);
        c->x[VMW_R_RAX] = 0U;
        break;
    case VMW_CMD_ABSPOINTER_RESTRICT:
        c->x[VMW_R_RAX] = 0U;
        break;

    default:
        c->x[VMW_R_RAX] = 0U;
        break;
    }

    if (!is_write) c->req_r[0] = c->x[VMW_R_RAX];
    return true;
}

void bm_vmware_bd_dump_stats(void) {
    pthread_mutex_lock(&g_bd_lock);
    int men = g_mouse_enabled ? 1 : 0;
    int mabs = g_mouse_abs ? 1 : 0;
    uint32_t mq = mouse_q_len();
    pthread_mutex_unlock(&g_bd_lock);

    fprintf(stderr,
            "[VMW-BD] calls=%llu hb=%llu rpci=%llu host_lb=%llu host_hb=%llu host_err=%llu "
            "mouse_en=%d abs=%d ev=%llu q=%u\n",
            (unsigned long long)__atomic_load_n(&g_bd_calls, __ATOMIC_RELAXED),
            (unsigned long long)__atomic_load_n(&g_bd_hb_calls, __ATOMIC_RELAXED),
            (unsigned long long)__atomic_load_n(&g_bd_rpci_msgs, __ATOMIC_RELAXED),
            (unsigned long long)__atomic_load_n(&g_host_lb, __ATOMIC_RELAXED),
            (unsigned long long)__atomic_load_n(&g_host_hb, __ATOMIC_RELAXED),
            (unsigned long long)__atomic_load_n(&g_host_err, __ATOMIC_RELAXED),
            men, mabs,
            (unsigned long long)__atomic_load_n(&g_bd_mouse_events, __ATOMIC_RELAXED),
            mq);
}
