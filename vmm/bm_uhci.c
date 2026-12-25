/*
 * bm_uhci.c — Virtual Intel PIIX3 UHCI USB 1.1 controller (PCI 0:4.0, 8086:7020, GSI 5)
 * with an attached Full-Speed USB HID Absolute Tablet (0627:0001, X/Y in [0..32767]).
 *
 * Windows 10 x64 ships inbox usbuhci.sys + usbhub.sys + hidusb.sys + mouhid.sys,
 * giving true 1:1 driverless absolute pointer positioning with zero acceleration drift.
 */
#include "bm_uhci.h"
#include "../kmod/bm_svga_port.h"
#include "bm_pc.h"
#include "fb_console.h"
#include <pthread.h>
#include <stdio.h>
#include <string.h>

static pthread_mutex_t g_uhci_mu = PTHREAD_MUTEX_INITIALIZER;
static bool     g_irq_pend = false;
static bool     g_run_active = false;

static uint8_t *g_ram = NULL;
static uint64_t g_ram_size = 0;
static bool     g_ready = false;

/* PCI config state (0:4.0) */
static uint16_t g_pci_cmd = 0x0005U;
static uint32_t g_bar4 = BM_UHCI_BAR4_DEFAULT;
static uint16_t g_legsup = 0x2000U;
static uint8_t  g_irq_line = BM_UHCI_GSI;

/* UHCI registers */
static uint16_t g_usbcmd = 0;
static uint16_t published_frame;
static uint16_t published_status = 0x0020U;
static uint16_t g_usbsts = 0x0020U; /* HCHalted */
static uint16_t g_usbintr = 0;
static uint32_t g_flbase = 0;
static uint8_t  g_sofmod = 64;
static uint16_t g_portsc[2] = { 0x0083U, 0x0080U }; /* port 1 connected+CSC+RES1, port 2 empty */
static uint64_t g_last_frame_tick = 0;
static uint16_t g_frnum = 0;

/* USB device state (port 1: HID Tablet) */
static uint8_t  g_dev_addr = 0;
static uint8_t  g_pending_addr = 0;
static uint8_t  g_dev_cfg = 0;
static uint8_t  g_hid_idle = 0;
static uint8_t  g_hid_proto = 1;
static uint8_t  g_ep0_buf[256];
static uint32_t g_ep0_len = 0;
static uint32_t g_ep0_pos = 0;
static bool     g_ep0_in = false;
static uint8_t  g_ep1_toggle __attribute__((unused)) = 0;

/* Absolute tablet report ring buffer */
typedef struct {
    uint8_t  btns;
    uint16_t x;
    uint16_t y;
    int8_t   wheel;
} TabletRep;
static bool pure_move[64];
static uint8_t last_buttons;
static TabletRep g_rep_q[64];
// Position is device state, independent of the USB address and configuration.
static TabletRep tablet_state;
static bool have_position;

void bm_uhci_seed_abs(uint16_t x, uint16_t y) {
    pthread_mutex_lock(&g_uhci_mu);
    if (!have_position) {
        tablet_state = (TabletRep){.x=x, .y=y};
        have_position = true;
    }
    pthread_mutex_unlock(&g_uhci_mu);
}
static uint32_t  g_rep_h = 0, g_rep_t = 0;
static uint64_t  g_tds_done = 0, g_reps_sent = 0, g_reps_pushed = 0;
static uint64_t  g_io_r = 0, g_io_w = 0;

/* Standard QEMU-compatible USB HID Absolute Tablet Report Descriptor (0..32767) */
static const uint8_t g_hid_report_desc[] = {
    0x05, 0x01,       /* Usage Page (Generic Desktop) */
    0x09, 0x02,       /* Usage (Mouse) */
    0xA1, 0x01,       /* Collection (Application) */
    0x09, 0x01,       /*   Usage (Pointer) */
    0xA1, 0x00,       /*   Collection (Physical) */
    0x05, 0x09,       /*     Usage Page (Button) */
    0x19, 0x01,       /*     Usage Minimum (1) */
    0x29, 0x03,       /*     Usage Maximum (3) */
    0x15, 0x00,       /*     Logical Minimum (0) */
    0x25, 0x01,       /*     Logical Maximum (1) */
    0x95, 0x03,       /*     Report Count (3) */
    0x75, 0x01,       /*     Report Size (1) */
    0x81, 0x02,       /*     Input (Data, Var, Abs) */
    0x95, 0x01,       /*     Report Count (1) */
    0x75, 0x05,       /*     Report Size (5) */
    0x81, 0x01,       /*     Input (Const, Array, Abs) */
    0x05, 0x01,       /*     Usage Page (Generic Desktop) */
    0x09, 0x30,       /*     Usage (X) */
    0x09, 0x31,       /*     Usage (Y) */
    0x15, 0x00,       /*     Logical Minimum (0) */
    0x26, 0xFF, 0x7F, /*     Logical Maximum (32767) */
    0x35, 0x00,       /*     Physical Minimum (0) */
    0x46, 0xFF, 0x7F, /*     Physical Maximum (32767) */
    0x75, 0x10,       /*     Report Size (16) */
    0x95, 0x02,       /*     Report Count (2) */
    0x81, 0x02,       /*     Input (Data, Var, Abs) */
    0x05, 0x01,       /*     Usage Page (Generic Desktop) */
    0x09, 0x38,       /*     Usage (Wheel) */
    0x15, 0x81,       /*     Logical Minimum (-127) */
    0x25, 0x7F,       /*     Logical Maximum (127) */
    0x35, 0x00,       /*     Physical Minimum (0) */
    0x45, 0x00,       /*     Physical Maximum (0) */
    0x75, 0x08,       /*     Report Size (8) */
    0x95, 0x01,       /*     Report Count (1) */
    0x81, 0x06,       /*     Input (Data, Var, Rel) */
    0xC0,             /*   End Collection */
    0xC0,             /* End Collection */
};

static const uint8_t g_dev_desc[18] = {
    18, 0x01,       /* bLength, DEVICE */
    0x00, 0x01,     /* bcdUSB 1.00 (compatible with UHCI 1.1) */
    0x00, 0x00, 0x00,
    8,              /* bMaxPacketSize0 */
    0x27, 0x06,     /* idVendor 0x0627 */
    0x01, 0x00,     /* idProduct 0x0001 */
    0x00, 0x00,     /* bcdDevice */
    1, 2, 3,        /* iManufacturer, iProduct, iSerialNumber */
    1,              /* bNumConfigurations */
};

static uint32_t build_cfg_desc(uint8_t *out) {
    uint16_t rlen = (uint16_t)sizeof(g_hid_report_desc);
    uint8_t cfg[34] = {
        /* Config Descriptor (9B) */
        9, 0x02, 34, 0, 1, 1, 0, 0xA0, 50,
        /* Interface Descriptor (9B) */
        9, 0x04, 0, 0, 1, 0x03, 0x00, 0x00, 0,
        /* HID Descriptor (9B) */
        9, 0x21, 0x01, 0x01, 0x00, 1, 0x22, (uint8_t)(rlen & 0xFF), (uint8_t)(rlen >> 8),
        /* Endpoint Descriptor (7B): EP1 IN Interrupt, 8B, 1ms */
        7, 0x05, 0x81, 0x03, 8, 0, 0x01,
    };
    memcpy(out, cfg, sizeof(cfg));
    return sizeof(cfg);
}

static uint32_t build_str_desc(uint8_t idx, uint8_t *out) {
    if (idx == 0) {
        out[0] = 4; out[1] = 0x03; out[2] = 0x09; out[3] = 0x04;
        return 4;
    }
    const char *s = (idx == 1) ? "ChimeraVM" : (idx == 2 ? "ChimeraVM USB Tablet" : "1");
    size_t n = strlen(s);
    if (n > 40) n = 40;
    out[0] = (uint8_t)(2 + n * 2);
    out[1] = 0x03;
    for (size_t i = 0; i < n; i++) {
        out[2 + i * 2] = (uint8_t)s[i];
        out[3 + i * 2] = 0;
    }
    return (uint32_t)out[0];
}

_Static_assert(BM_UHCI_FAST_BASE == BM_UHCI_BAR4_DEFAULT, "UHCI fast BAR");
static BmSvgaSelector *io_mailbox;

static void publish_uhci_locked(void) {
    if (!io_mailbox) return;
    uint64_t snap = 0;
    uint32_t base = g_bar4 & ~31U;
    if (g_ready && (g_pci_cmd & 1U) && base != 0U && base <= 0xffe0U)
        snap = bm_uhci_pack_snap((uint16_t)base, g_frnum, g_usbsts);
    __atomic_store_n(&io_mailbox->uhci_snapshot, snap, __ATOMIC_RELEASE);
}

// Bound during platform reset before the vCPUs run, even without SVGA PT.
void bm_uhci_bind_ports(BmSvgaSelector *s) {
    pthread_mutex_lock(&g_uhci_mu);
    io_mailbox = s;
    publish_uhci_locked();
    pthread_mutex_unlock(&g_uhci_mu);
}

static inline void uhci_sync_shadows_locked(void) {
    bool rdy = __atomic_load_n(&g_ready, __ATOMIC_RELAXED);
    bool pend = false;
    if (rdy) {
        if ((g_usbsts & 0x0001U) && (g_usbintr & 0x0004U)) pend = true;      /* IOC */
        else if ((g_usbsts & 0x0002U) && (g_usbintr & 0x0001U)) pend = true; /* TOCRC */
        else if ((g_usbsts & 0x0004U) && (g_usbintr & 0x0002U)) pend = true; /* RESUME */
    }
    bool run = rdy && ((g_usbcmd & 1U) != 0) && (g_flbase != 0);
    if (run && !__atomic_load_n(&g_run_active, __ATOMIC_RELAXED))
        __atomic_store_n(&g_last_frame_tick, bm_pc_cntvct(), __ATOMIC_RELEASE);
    __atomic_store_n(&published_frame, g_frnum, __ATOMIC_RELEASE);
    __atomic_store_n(&published_status, g_usbsts, __ATOMIC_RELEASE);
    publish_uhci_locked();
    __atomic_store_n(&g_irq_pend, pend, __ATOMIC_RELEASE);
    __atomic_store_n(&g_run_active, run, __ATOMIC_RELEASE);
}

static void usb_dev_reset(void) {
    last_buttons = 0;
    g_dev_addr = 0;
    g_pending_addr = 0;
    __atomic_store_n(&g_dev_cfg, 0U, __ATOMIC_RELEASE);
    g_ep0_len = g_ep0_pos = 0;
    g_ep0_in = false;
    g_ep1_toggle = 0;
    __atomic_store_n(&g_rep_h, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&g_rep_t, 0U, __ATOMIC_RELEASE);
}

static void uhci_hw_reset(void) {
    g_usbcmd = 0;
    g_usbsts = 0x0020U;
    g_usbintr = 0;
    g_flbase = 0;
    g_sofmod = 64;
    g_frnum = 0;
    g_portsc[0] = 0x0083U; /* device attached */
    g_portsc[1] = 0x0080U;
    usb_dev_reset();
    uhci_sync_shadows_locked();
}

void bm_uhci_init(uint8_t *ram, uint64_t ram_size) {
    pthread_mutex_lock(&g_uhci_mu);
    g_ram = ram;
    g_ram_size = ram_size;
    __atomic_store_n(&g_last_frame_tick, bm_pc_cntvct(), __ATOMIC_RELEASE);
    __atomic_store_n(&g_pci_cmd, g_pci_cmd, __ATOMIC_RELEASE);
    __atomic_store_n(&g_bar4, g_bar4, __ATOMIC_RELEASE);
    __atomic_store_n(&g_ready, true, __ATOMIC_RELEASE);
    uhci_hw_reset();
    uint32_t bar4 = g_bar4;
    uint8_t irql = g_irq_line;
    pthread_mutex_unlock(&g_uhci_mu);
    fprintf(stderr, "[UHCI] 8086:7020 @ 0:4.0 BAR4=0x%x GSI=%u + HID Tablet (0..32767 abs)\n",
            bar4, irql);
}

bool bm_uhci_ready(void) {
    return __atomic_load_n(&g_ready, __ATOMIC_ACQUIRE);
}
bool bm_uhci_configured(void) {
    return __atomic_load_n(&g_ready, __ATOMIC_ACQUIRE) &&
           __atomic_load_n(&g_dev_cfg, __ATOMIC_ACQUIRE) != 0;
}
bool bm_uhci_enumerating(void) {
    return __atomic_load_n(&g_ready, __ATOMIC_ACQUIRE) &&
           (__atomic_load_n(&g_usbcmd, __ATOMIC_ACQUIRE) & 1U) != 0 &&
           __atomic_load_n(&g_dev_cfg, __ATOMIC_ACQUIRE) == 0;
}

uint32_t bm_uhci_pci_read(uint32_t reg, int size) {
    uint32_t off = reg & ~3U;
    uint32_t val = 0;
    pthread_mutex_lock(&g_uhci_mu);
    switch (off) {
    case 0x00: val = 0x70208086U; break;
    case 0x04: val = (uint32_t)g_pci_cmd | (0x0280U << 16); break;
    case 0x08: val = 0x0C030001U; break; /* UHCI USB 1.1 */
    case 0x0C: val = 0x00800000U; break; /* Multi-function: 0:4.0 UHCI + 0:4.1 HDA */
    case 0x20: val = (g_bar4 & ~0x1FU) | 1U; break; /* BAR4: 32B I/O */
    case 0x2C: val = 0x11001AF4U; break;
    case 0x3C: val = 0x00000100U | (uint32_t)g_irq_line; break; /* INTA#, GSI 5 */
    case 0x60: val = 0x00000010U; break; /* USB SBRN 1.0 */
    case 0xC0: val = (uint32_t)g_legsup; break;
    default:   val = 0; break;
    }
    pthread_mutex_unlock(&g_uhci_mu);
    val >>= ((reg & 3U) * 8U);
    if (size == 1) return val & 0xFFU;
    if (size == 2) return val & 0xFFFFU;
    return val;
}

void bm_uhci_pci_write(uint32_t reg, int size, uint32_t val) {
    uint32_t off = reg & ~3U;
    pthread_mutex_lock(&g_uhci_mu);
    if (off == 0x04 && (reg & 3U) == 0) {
        __atomic_store_n(&g_pci_cmd, (uint16_t)(val & 0x0547U), __ATOMIC_RELEASE);
    } else if (off == 0x20) {
        unsigned shift = (reg & 3U) * 8U;
        if ((size == 1 || size == 2 || size == 4) && (reg & 3U) + (unsigned)size <= 4) {
            uint32_t lanes = (size == 4 ? UINT32_MAX : (1U << (8 * size)) - 1U) << shift;
            uint32_t cur = __atomic_load_n(&g_bar4, __ATOMIC_RELAXED);
            uint32_t bar = (cur & ~lanes) | ((val << shift) & lanes);
            __atomic_store_n(&g_bar4, (bar & ~(BM_UHCI_BAR4_SIZE - 1U)) | 1U, __ATOMIC_RELEASE);
        }
    } else if (off == 0x3C && (reg & 3U) == 0) {
        if (val & 0xFFU) g_irq_line = (uint8_t)(val & 0xFFU);
    } else if (off == 0xC0) {
        uint16_t w = (uint16_t)(val & 0xFFFFU);
        uint16_t w1c = w & 0xAF00U;
        g_legsup = (uint16_t)((g_legsup & ~w1c) & ~0x50FFU) | (w & 0x50FFU);
    }
    publish_uhci_locked();
    pthread_mutex_unlock(&g_uhci_mu);
}

bool bm_uhci_io_hit(uint16_t port) {
    if (!__atomic_load_n(&g_ready, __ATOMIC_ACQUIRE)) return false;
    if (!(__atomic_load_n(&g_pci_cmd, __ATOMIC_ACQUIRE) & 1U)) return false;
    uint32_t base = __atomic_load_n(&g_bar4, __ATOMIC_ACQUIRE) & ~0x1FU;
    return base != 0 && port >= base && (uint32_t)port < base + BM_UHCI_BAR4_SIZE;
}

uint32_t bm_uhci_io_read(uint16_t port, int size) {
    /* USBSTS is sampled by the ISR. Do not wait behind frame-list scans.
     * Completion stores precede the snapshot, which precedes IRQ assertion.
     * Writes, including W1C and EP1 rearming, stay serialized. */
    uint32_t status_port = (__atomic_load_n(&g_bar4, __ATOMIC_ACQUIRE) & ~31U) + 2;
    if (port == status_port + 4 || port == status_port + 5) {
        uint16_t frame = __atomic_load_n(&published_frame, __ATOMIC_ACQUIRE);
        __atomic_fetch_add(&g_io_r, 1, __ATOMIC_RELAXED);
        if (port == status_port + 5) return frame >> 8;
        return size == 1 ? frame & 255U : frame;
    }
    if (port == status_port || port == status_port + 1) {
        uint16_t sts = __atomic_load_n(&published_status, __ATOMIC_ACQUIRE);
        __atomic_fetch_add(&g_io_r, 1, __ATOMIC_RELAXED);
        if (port != status_port) return sts >> 8;
        return size == 1 ? sts & 255U : sts;
    }
    pthread_mutex_lock(&g_uhci_mu);
    uint32_t base = g_bar4 & ~0x1FU;
    uint32_t off = (uint32_t)port - base;
    __atomic_fetch_add(&g_io_r, 1, __ATOMIC_RELAXED);
    uint32_t val = 0;
    if (off == 0x00) val = g_usbcmd;
    else if (off == 0x02) val = g_usbsts;
    else if (off == 0x04) val = g_usbintr;
    else if (off == 0x06) val = g_frnum;
    else if (off == 0x08) val = g_flbase;
    else if (off == 0x0C) val = g_sofmod;
    else if (off == 0x10) val = g_portsc[0];
    else if (off == 0x12) val = g_portsc[1];
    else if (off == 0x01) val = g_usbcmd >> 8;
    else if (off == 0x03) val = g_usbsts >> 8;
    else if (off == 0x05) val = g_usbintr >> 8;
    else if (off == 0x07) val = g_frnum >> 8;
    else if (off == 0x11) val = g_portsc[0] >> 8;
    else if (off == 0x13) val = g_portsc[1] >> 8;
    pthread_mutex_unlock(&g_uhci_mu);
    if (size == 1) return val & 0xFFU;
    if (size == 2) return val & 0xFFFFU;
    return val;
}

static bool uhci_kick_ep1_locked(void);

void bm_uhci_io_write(uint16_t port, int size, uint32_t val) {
    bool log_rst = false, log_en = false;
    pthread_mutex_lock(&g_uhci_mu);
    uint32_t base = g_bar4 & ~0x1FU;
    uint32_t off = (uint32_t)port - base;
    g_io_w++;
    if (off == 0x00) {
        if (val & 0x0002U) { /* HCRESET */
            uhci_hw_reset();
            pthread_mutex_unlock(&g_uhci_mu);
            return;
        }
        if (val & 0x0004U) { /* GRESET */
            usb_dev_reset();
        }
        __atomic_store_n(&g_usbcmd, (uint16_t)(val & 0x00FFU), __ATOMIC_RELEASE);
        if (g_usbcmd & 1U) g_usbsts &= (uint16_t)~0x0020U; /* clear HCHalted */
        else g_usbsts |= 0x0020U;
    } else if (off == 0x02) {
        g_usbsts &= (uint16_t)~(val & 0x001FU); /* W1C */
        if (g_rep_h != g_rep_t) uhci_kick_ep1_locked();
    } else if (off == 0x04) {
        g_usbintr = (uint16_t)(val & 0x000FU);
    } else if (off == 0x06) {
        g_frnum = (uint16_t)(val & 0x07FFU);
    } else if (off == 0x08) {
        if (size == 2) g_flbase = ((g_flbase & 0xFFFF0000U) | (val & 0xF000U));
        else g_flbase = val & ~0xFFFU;
    } else if (off == 0x0A) {
        g_flbase = (g_flbase & 0x0000F000U) | ((val & 0xFFFFU) << 16);
    } else if (off == 0x0C) {
        g_sofmod = (uint8_t)(val & 0xFFU);
    } else if (off == 0x10 || off == 0x12) {
        int p = (off == 0x10) ? 0 : 1;
        uint16_t old = g_portsc[p];
        uint16_t w = (uint16_t)val;
        uint16_t nw = (uint16_t)(old & 0x0081U); /* keep CCS & RES1 */
        nw |= (uint16_t)(w & 0x1204U);           /* PE(2), PR(9), SUSPEND(12) */
        /* W1C bits: CSC(1), PEC(3) */
        uint16_t csc = (uint16_t)((old & 0x0002U) & ~(w & 0x0002U));
        uint16_t pec = (uint16_t)((old & 0x0008U) & ~(w & 0x0008U));
        if (p == 0) {
            if ((old & 0x0200U) && !(w & 0x0200U)) {
                /* Falling edge of Port Reset */
                usb_dev_reset();
                log_rst = true;
            }
            if ((w & 0x0004U) && !(old & 0x0004U))
                log_en = true;
        }
        g_portsc[p] = (uint16_t)(nw | csc | pec);
    }
    uhci_sync_shadows_locked();
    pthread_mutex_unlock(&g_uhci_mu);
    if (log_rst) fprintf(stderr, "[UHCI] port1 reset complete\n");
    if (log_en)  fprintf(stderr, "[UHCI] port1 enabled\n");
    (void)size;
}

bool bm_uhci_mouse_abs(uint8_t buttons, uint16_t x, uint16_t y, int8_t wheel) {
    if (!bm_uhci_configured()) return false;
    bool pending = false;
    if (x > 32767) x = 32767;
    if (y > 32767) y = 32767;
    pthread_mutex_lock(&g_uhci_mu);
    if (!g_ready || g_dev_cfg == 0) goto out;
    // Wheel is a delta. A control read or reconfiguration must not replay it.
    tablet_state = (TabletRep){buttons & 7U, x, y, 0};
    have_position = true;
    /* Coalesce consecutive pure-move reports to keep pointer latency near zero */
    uint32_t h = g_rep_h, t = g_rep_t;
    bool move = !wheel && buttons == last_buttons;
    if (h != t && move) {
        uint32_t last = (t - 1U) & 63U;
        if (pure_move[last]) {
            g_rep_q[last].x = x;
            g_rep_q[last].y = y;
            goto kick;
        }
    }
    uint32_t nt = (t + 1U) & 63U;
    if (nt == h) goto out;
    pure_move[t] = move;
    last_buttons = buttons;
    g_rep_q[t].btns = buttons & 0x07U;
    g_rep_q[t].x = x;
    g_rep_q[t].y = y;
    g_rep_q[t].wheel = wheel;
    __atomic_store_n(&g_rep_t, nt, __ATOMIC_RELEASE);
    g_reps_pushed++;
kick:
    // The interrupt stays level until W1C. Still service every armed TD.
    {
        bool was_pending = g_irq_pend;
        pending = uhci_kick_ep1_locked() && !was_pending;
    }
out:
    pthread_mutex_unlock(&g_uhci_mu);
    return pending;
}

static void handle_setup(const uint8_t s[8]) {
    uint8_t  bmrt  = s[0];
    uint8_t  breq  = s[1];
    uint16_t wval  = (uint16_t)s[2] | ((uint16_t)s[3] << 8);
    uint16_t wlen  = (uint16_t)s[6] | ((uint16_t)s[7] << 8);
    g_ep0_len = 0;
    g_ep0_pos = 0;
    g_ep0_in = (bmrt & 0x80U) != 0;

    if ((bmrt & 0x60U) == 0x00U) { /* Standard request */
        switch (breq) {
        case 0x00: /* GET_STATUS */
            g_ep0_buf[0] = 0; g_ep0_buf[1] = 0; g_ep0_len = 2; break;
        case 0x01: /* CLEAR_FEATURE */
        case 0x03: /* SET_FEATURE */
            break;
        case 0x05: /* SET_ADDRESS */
            g_pending_addr = (uint8_t)(wval & 0x7FU);
            break;
        case 0x06: { /* GET_DESCRIPTOR */
            uint8_t dtype = (uint8_t)(wval >> 8);
            uint8_t didx  = (uint8_t)(wval & 0xFFU);
            if (dtype == 0x01) {
                memcpy(g_ep0_buf, g_dev_desc, sizeof(g_dev_desc));
                g_ep0_len = sizeof(g_dev_desc);
            } else if (dtype == 0x02) {
                g_ep0_len = build_cfg_desc(g_ep0_buf);
            } else if (dtype == 0x03) {
                g_ep0_len = build_str_desc(didx, g_ep0_buf);
            } else if (dtype == 0x21) {
                uint8_t tmp[64]; build_cfg_desc(tmp);
                memcpy(g_ep0_buf, tmp + 18, 9);
                g_ep0_len = 9;
            } else if (dtype == 0x22) {
                memcpy(g_ep0_buf, g_hid_report_desc, sizeof(g_hid_report_desc));
                g_ep0_len = (uint32_t)sizeof(g_hid_report_desc);
            }
            break;
        }
        case 0x08: /* GET_CONFIGURATION */
            g_ep0_buf[0] = g_dev_cfg; g_ep0_len = 1; break;
        case 0x09: /* SET_CONFIGURATION */
            // Report the physical absolute position once at enumeration.
            // A stationary tablet otherwise stays invisible until first motion.
            if (!wval) {
                g_rep_h = g_rep_t = 0;
            } else if (!g_dev_cfg && have_position && g_rep_h == g_rep_t) {
                last_buttons = tablet_state.btns;
                pure_move[g_rep_t] = !last_buttons;
                g_rep_q[g_rep_t] = tablet_state;
                g_rep_t = (g_rep_t + 1U) & 63U;
                g_reps_pushed++;
            }
            __atomic_store_n(&g_dev_cfg, (uint8_t)(wval & 0xFFU), __ATOMIC_RELEASE);
            g_ep1_toggle = 0;
            fprintf(stderr, "[UHCI] HID Tablet configured (addr=%u cfg=%u)\n", g_dev_addr, g_dev_cfg);
            break;
        default: break;
        }
    } else if ((bmrt & 0x60U) == 0x20U) { /* HID Class request */
        switch (breq) {
        case 0x01: /* GET_REPORT */
            g_ep0_buf[0] = tablet_state.btns;
            g_ep0_buf[1] = (uint8_t)tablet_state.x;
            g_ep0_buf[2] = tablet_state.x >> 8;
            g_ep0_buf[3] = (uint8_t)tablet_state.y;
            g_ep0_buf[4] = tablet_state.y >> 8;
            g_ep0_buf[5] = 0;
            g_ep0_len = 6;
            break;
        case 0x02: /* GET_IDLE */
            g_ep0_buf[0] = g_hid_idle; g_ep0_len = 1; break;
        case 0x03: /* GET_PROTOCOL */
            g_ep0_buf[0] = g_hid_proto; g_ep0_len = 1; break;
        case 0x0A: /* SET_IDLE */
            g_hid_idle = (uint8_t)(wval >> 8); break;
        case 0x0B: /* SET_PROTOCOL */
            g_hid_proto = (uint8_t)(wval & 0xFFU); break;
        default: break;
        }
    }
    if (g_ep0_in && g_ep0_len > wlen) g_ep0_len = wlen;
}

static inline bool mem_ok(uint64_t pa, uint64_t len) {
    return g_ram && pa + len <= g_ram_size;
}

/* Returns: 1 = completed, 0 = NAK (keep active), -1 = not for us / stall */
static int exec_td(uint32_t td_pa, uint32_t *next_out, bool *short_out) {
    *short_out = false;
    if (!mem_ok(td_pa, 16)) return -1;
    uint32_t *td = (uint32_t *)(g_ram + td_pa);
    uint32_t link = td[0], ctrl = td[1], tok = td[2], buf = td[3];
    *next_out = link;
    if (!(ctrl & (1U << 23))) return -1; /* not Active */

    uint8_t  pid  = (uint8_t)(tok & 0xFFU);
    uint8_t  addr = (uint8_t)((tok >> 8) & 0x7FU);
    uint8_t  ep   = (uint8_t)((tok >> 15) & 0x0FU);
    uint32_t mlen_raw = (tok >> 21) & 0x7FFU;
    uint32_t mlen = (mlen_raw == 0x7FFU) ? 0U : (mlen_raw + 1U);

    if (addr != g_dev_addr) {
        /* No device at this address -> CRC/TimeOut error */
        ctrl = (ctrl & ~(0x00FF07FFU)) | (1U << 18) | 0x7FFU;
        td[1] = ctrl;
        g_usbsts |= 0x0002U; /* USBERRINT */
        if (ctrl & (1U << 24)) g_usbsts |= 0x0001U;
        return 1;
    }

    uint32_t act = 0;
    if (ep == 0) {
        if (pid == 0x2DU) { /* SETUP */
            if (mlen >= 8 && mem_ok(buf, 8)) handle_setup(g_ram + buf);
            act = mlen;
        } else if (pid == 0x69U) { /* IN */
            if (g_ep0_in) {
                uint32_t rem = (g_ep0_pos < g_ep0_len) ? (g_ep0_len - g_ep0_pos) : 0U;
                act = (rem < mlen) ? rem : mlen;
                if (act > 0 && mem_ok(buf, act))
                    memcpy(g_ram + buf, g_ep0_buf + g_ep0_pos, act);
                g_ep0_pos += act;
                if (act < mlen) *short_out = true;
            } else {
                /* Status IN stage (0-byte) */
                if (g_pending_addr) {
                    g_dev_addr = g_pending_addr;
                    g_pending_addr = 0;
                    fprintf(stderr, "[UHCI] port1 SET_ADDRESS=%u\n", g_dev_addr);
                }
                act = 0;
            }
        } else if (pid == 0xE1U) { /* OUT */
            act = mlen;
        }
    } else if (ep == 1 && pid == 0x69U && g_dev_cfg != 0) { /* EP1 IN Interrupt */
        uint32_t h = g_rep_h, t = g_rep_t;
        if (h == t) {
            /* No new report: NAK without clearing Active */
            if (!(ctrl & (1U << 19))) td[1] = ctrl | (1U << 19);
            return 0;
        }
        TabletRep rep = g_rep_q[h];
        __atomic_store_n(&g_rep_h, (h + 1U) & 63U, __ATOMIC_RELEASE);
        uint8_t pkt[6] = {
            rep.btns,
            (uint8_t)(rep.x & 0xFFU), (uint8_t)(rep.x >> 8),
            (uint8_t)(rep.y & 0xFFU), (uint8_t)(rep.y >> 8),
            (uint8_t)rep.wheel,
        };
        act = (mlen < 6U) ? mlen : 6U;
        if (act > 0 && mem_ok(buf, act)) memcpy(g_ram + buf, pkt, act);
        g_ep1_toggle ^= 1U;
        g_reps_sent++;
        if (act < mlen) *short_out = true;
    } else {
        ctrl = (ctrl & ~(0x00FF07FFU)) | (1U << 22) | 0x7FFU; /* STALL */
        td[1] = ctrl;
        g_usbsts |= 0x0002U;
        return 1;
    }

    uint32_t act_enc = (act == 0U) ? 0x7FFU : (act - 1U);
    ctrl = (ctrl & ~(0x00FF07FFU)) | act_enc;
    td[1] = ctrl;
    g_tds_done++;
    if (ctrl & (1U << 24)) g_usbsts |= 0x0001U; /* IOC -> USBINT */
    return 1;
}

static void walk_qh(uint32_t qh_pa) {
    if (!mem_ok(qh_pa, 8)) return;
    uint32_t *qh = (uint32_t *)(g_ram + qh_pa);
    uint32_t elem = qh[1];
    int guard = 0;
    while (!(elem & 1U) && guard++ < 32) {
        if (elem & 2U) { walk_qh(elem & ~0xFU); break; }
        uint32_t td_pa = elem & ~0xFU;
        uint32_t next = 1U;
        bool is_short = false;
        int rc = exec_td(td_pa, &next, &is_short);
        if (rc == 0) {
            /* NAK: stay on this TD */
            return;
        }
        /* Linux appends requests by activating an inactive dummy TD.
         * Only successful transactions advance the QH element pointer. */
        if (rc < 0) return;
        if (is_short && (mem_ok(td_pa, 16))) {
            uint32_t tok = *(uint32_t *)(g_ram + td_pa + 8);
            uint32_t ctrl = *(uint32_t *)(g_ram + td_pa + 4);
            uint8_t ep = (uint8_t)((tok >> 15) & 0x0FU);
            /* Only halt QH on short packet for non-EP0 transfers with SPD set;
             * EP0 control transfers must continue to the STATUS stage TD. */
            if (ep != 0 && (ctrl & (1U << 29))) {
                qh[1] = 1U;
                return;
            }
        }
        qh[1] = next;
        elem = next;
    }
}

/* Look ahead without executing control traffic or moving FRNUM. */
static bool uhci_kick_ep1_locked(void) {
    if (!g_ready || !g_dev_cfg || !(g_usbcmd & 1) || !(g_portsc[0] & 4) ||
        !g_flbase || g_rep_h == g_rep_t || !mem_ok(g_flbase, 4096)) return false;
    uint32_t *frames = (void *)(g_ram + g_flbase);
    for (unsigned i = 0; i < 8; ++i) {
        uint32_t link = frames[(g_frnum + i) & 1023];
        for (unsigned n = 0; n < 64 && !(link & 1); ++n) {
            uint32_t pa = link & ~15U;
            if (!mem_ok(pa, 16)) break;
            uint32_t *entry = (void *)(g_ram + pa);
            uint32_t *qh = (link & 2) ? entry : NULL;
            uint32_t elem = qh ? qh[1] : link;
            link = entry[0];
            if (elem & 3) continue;
            pa = elem & ~15U;
            if (!mem_ok(pa, 16)) continue;
            uint32_t *td = (void *)(g_ram + pa);
            if (!(td[1] & (1U << 23)) ||
                (td[2] & 0x7ffffU) != (0x8069U | ((uint32_t)g_dev_addr << 8))) continue;
            uint32_t next;
            bool short_pkt;
            if (exec_td(pa, &next, &short_pkt) != 1) continue;
            if (qh) qh[1] = short_pkt && (td[1] & (1U << 29)) ? 1U : next;
            uhci_sync_shadows_locked();
            return g_irq_pend;
        }
    }
    return false;
}

void bm_uhci_poll(void) {
    if (!__atomic_load_n(&g_run_active, __ATOMIC_ACQUIRE)) return;
    uint64_t f = bm_pc_cntfrq();
    if (f == 0) return;
    uint64_t tick_ms = f / 1000ULL;
    if (tick_ms == 0) tick_ms = 1;
    uint64_t now = bm_pc_cntvct();
    uint64_t last_fast = __atomic_load_n(&g_last_frame_tick, __ATOMIC_ACQUIRE);
    // Input and W1C already try EP1 synchronously. A NAK or an unarmed
    // TD must never manufacture frames or trigger a scan on every BSP exit.
    if (now < last_fast || now - last_fast < tick_ms) return;

    pthread_mutex_lock(&g_uhci_mu);
    if (!g_ready || !(g_usbcmd & 1U) || g_flbase == 0) {
        uhci_sync_shadows_locked();
        pthread_mutex_unlock(&g_uhci_mu);
        return;
    }
    now = bm_pc_cntvct();
    uint64_t elapsed = (now - g_last_frame_tick) / tick_ms;
    if (elapsed == 0) {
        pthread_mutex_unlock(&g_uhci_mu);
        return;
    }
    // Keep the fractional frame remainder even when the scan is capped.
    __atomic_store_n(&g_last_frame_tick, g_last_frame_tick + elapsed * tick_ms, __ATOMIC_RELEASE);
    if (elapsed > 8) {
        g_frnum = (g_frnum + elapsed - 8) & 0x7ff;
        elapsed = 8;
    }


    bool port1_en = (g_portsc[0] & 0x0004U) != 0;
    for (uint64_t step = 0; step < elapsed; step++) {
        uint32_t idx = g_frnum & 1023U;
        g_frnum = (uint16_t)((g_frnum + 1U) & 0x07FFU);
        if (!port1_en || !mem_ok(g_flbase + idx * 4ULL, 4)) continue;
        uint32_t ptr = *(uint32_t *)(g_ram + g_flbase + idx * 4ULL);
        int guard = 0;
        while (!(ptr & 1U) && guard++ < 64) {
            if (ptr & 2U) {
                uint32_t qh_pa = ptr & ~0xFU;
                if (!mem_ok(qh_pa, 8)) break;
                uint32_t head = *(uint32_t *)(g_ram + qh_pa);
                walk_qh(qh_pa);
                ptr = head;
            } else {
                uint32_t next = 1U;
                bool sh = false;
                (void)exec_td(ptr & ~0xFU, &next, &sh);
                ptr = next;
            }
        }
    }
    uhci_sync_shadows_locked();
    pthread_mutex_unlock(&g_uhci_mu);
}

bool bm_uhci_irq_pending(void) {
    return __atomic_load_n(&g_irq_pend, __ATOMIC_ACQUIRE);
}

void bm_uhci_dump_stats(void) {
    pthread_mutex_lock(&g_uhci_mu);
    uint16_t cmd = g_usbcmd, sts = g_usbsts, intr = g_usbintr, p1 = g_portsc[0];
    uint8_t addr = g_dev_addr, cfg = g_dev_cfg;
    uint64_t tds = g_tds_done, sent = g_reps_sent, pushed = g_reps_pushed;
    uint64_t fast = io_mailbox ? __atomic_load_n(&io_mailbox->uhci_reads, __ATOMIC_RELAXED) : 0;
    uint64_t ior = __atomic_load_n(&g_io_r, __ATOMIC_RELAXED), iow = g_io_w;
    pthread_mutex_unlock(&g_uhci_mu);

    fprintf(stderr, "[UHCI] cmd=0x%x sts=0x%x intr=0x%x p1=0x%x addr=%u cfg=%u td=%llu abs=%llu/%llu io=%llu/%llu el1_reads=%llu\n",
            cmd, sts, intr, p1, addr, cfg,
            (unsigned long long)tds,
            (unsigned long long)sent, (unsigned long long)pushed,
            (unsigned long long)ior, (unsigned long long)iow, (unsigned long long)fast);
}
