#include "bm_xhci_pt.h"
#include <stdlib.h>

Shadow bm_xhci;
#define S bm_xhci

enum {
    XHCI_MAX_SLOTS = 32,
    XHCI_MAX_DCI = 32,
    XHCI_CMD_TRBS = 256,
    XHCI_EV_TRBS = 4096,
    XHCI_TR_POOL = 512,
    XHCI_TR_TRBS = 256,
    XHCI_PAGE = 4096,
    XHCI_MAX_SCRATCH = 128,
    XHCI_MAX_ERST = 64,
    /* Shadow DMA arena layout inside 8 MiB S.arena (PRIV + 2002 MiB): */
    OFF_DCBAA = 0x000000,      /* 4 KiB: DCBAA +0x000, Scratchpad Arr +0x400, ERST +0x800, PortBW +0xC00 */
    OFF_SCRATCH = 0x000400,
    OFF_ERST = 0x000800,
    OFF_PORT_BW = 0x000C00,
    OFF_CMD_RING = 0x001000,   /* 4 KiB: 256 Command TRBs */
    OFF_EV_RING = 0x002000,    /* 64 KiB: 4096 Event TRBs */
    OFF_INPUT_CTX = 0x012000,  /* 256 KiB: 64 * 4 KiB Input Contexts (no concurrent cmd overwrite) */
    OFF_DEV_CTX = 0x052000,    /* 128 KiB: 32 * 4 KiB Device Contexts */
    OFF_TR_POOL = 0x072000,    /* 2 MiB: 512 * 4 KiB Transfer Rings */
};

typedef struct {
    uint32_t dw[4];
} Trb;
_Static_assert(sizeof(Trb) == 16, "xHCI TRB");

typedef struct {
    uint64_t base;
    uint32_t size;
    uint32_t rsvd;
} ErstEntry;
_Static_assert(sizeof(ErstEntry) == 16, "xHCI ERST");

typedef struct {
    bool active;
    uint8_t slot, dci;
    uint64_t g_deq; /* guest next TRB GPA to read */
    uint32_t g_ccs; /* guest expected cycle bit */
    uint32_t s_enq; /* shadow ring enqueue index [0..254] */
    uint32_t s_pcs; /* shadow producer cycle bit */
    uint64_t g_trb_gpa[XHCI_TR_TRBS];
} TrRing;

typedef struct {
    bool active;
    uint64_t g_ctx_gpa;
    int tr_idx[XHCI_MAX_DCI]; /* index into x.tr[], -1 if unused */
} SlotState;

static struct {
    unsigned caplen, dboff, rtsoff;
    unsigned hw_slots, max_slots, max_ports, max_scratch, ctx_sz;
    bool running, fault;
    /* Guest Operational mirrors */
    uint64_t g_dcbaap, g_crcr, g_erstba, g_erdp;
    uint32_t g_crcr_ccs;
    uint32_t g_erstsz, g_iman, g_imod;
    /* Guest Event Ring 0 cursor */
    ErstEntry g_erst[XHCI_MAX_ERST];
    unsigned g_ev_seg, g_ev_idx, g_ev_pcs;
    bool g_ev_ready;
    /* Shadow Command Ring cursor */
    unsigned s_cmd_enq, s_cmd_pcs;
    uint64_t cmd_g_gpa[XHCI_CMD_TRBS];
    uint8_t cmd_type[XHCI_CMD_TRBS];
    uint8_t cmd_slot[XHCI_CMD_TRBS];
    uint64_t cmd_bw_gpa[XHCI_CMD_TRBS];
    /* Shadow Event Ring 0 cursor */
    unsigned s_ev_deq, s_ev_ccs;
    /* Slots & Transfer Rings */
    SlotState slots[XHCI_MAX_SLOTS + 1];
    TrRing tr[XHCI_TR_POOL];
    /* Stats */
    unsigned long long cmd_posted, cmd_done, tr_posted, ev_done;
} x;

static uint64_t xphys(unsigned off) { return S.dma + off; }
static uint8_t *xptr(unsigned off) { return S.arena + off; }
static uint32_t r32(unsigned off) {
    if (off + 4 > S.barlen[0]) return 0;
    return S.bar[0][off / 4];
}
static void w32(unsigned off, uint32_t val) {
    if (off + 4 > S.barlen[0]) return;
    barrier_dma();
    S.bar[0][off / 4] = val;
    barrier_dma();
}
static void w64(unsigned off, uint64_t val) {
    w32(off, (uint32_t)val);
    w32(off + 4, (uint32_t)(val >> 32));
}

static void init_ring_link(Trb *ring, unsigned count, uint64_t ring_pa, uint32_t pcs) {
    memset(ring, 0, count * sizeof(Trb));
    Trb *lnk = ring + (count - 1);
    lnk->dw[0] = (uint32_t)ring_pa;
    lnk->dw[1] = (uint32_t)(ring_pa >> 32);
    lnk->dw[2] = 0;
    /* Link TRB (type=6), TC=1 (bit 1), Cycle = !pcs initially so hardware stops before it until flipped */
    lnk->dw[3] = (6u << 10) | (1u << 1) | (pcs ^ 1u);
}

static int alloc_tr_ring(uint8_t slot, uint8_t dci, uint64_t g_deq, uint32_t g_ccs) {
    int idx = x.slots[slot].tr_idx[dci];
    if (idx < 0) {
        for (int i = 0; i < XHCI_TR_POOL; i++) {
            if (!x.tr[i].active) {
                idx = i;
                break;
            }
        }
    }
    if (idx < 0) return -1;
    TrRing *t = &x.tr[idx];
    memset(t, 0, sizeof *t);
    t->active = true;
    t->slot = slot;
    t->dci = dci;
    t->g_deq = g_deq & ~15ULL;
    t->g_ccs = g_ccs & 1u;
    t->s_enq = 0;
    t->s_pcs = 1u;
    unsigned off = OFF_TR_POOL + (unsigned)idx * XHCI_PAGE;
    init_ring_link((Trb *)xptr(off), XHCI_TR_TRBS, xphys(off), t->s_pcs);
    x.slots[slot].tr_idx[dci] = idx;
    return idx;
}

static void free_slot_rings(unsigned slot) {
    if (slot == 0 || slot > XHCI_MAX_SLOTS) return;
    for (unsigned d = 0; d < XHCI_MAX_DCI; d++) {
        int idx = x.slots[slot].tr_idx[d];
        if (idx >= 0 && idx < XHCI_TR_POOL)
            x.tr[idx].active = false;
        x.slots[slot].tr_idx[d] = -1;
    }
    x.slots[slot].active = false;
    x.slots[slot].g_ctx_gpa = 0;
    uint64_t *s_dcbaa = (uint64_t *)xptr(OFF_DCBAA);
    s_dcbaa[slot] = 0;
}

static void sync_dev_ctx_to_guest(unsigned slot) {
    if (slot == 0 || slot > XHCI_MAX_SLOTS || !x.slots[slot].g_ctx_gpa)
        return;
    unsigned total = 32u * x.ctx_sz;
    uint8_t *g_ctx = guest(&S, x.slots[slot].g_ctx_gpa, total);
    if (!g_ctx) return;
    const uint8_t *s_ctx = xptr(OFF_DEV_CTX + (slot - 1u) * XHCI_PAGE);
    /* Copy Slot Context + all 31 Endpoint Contexts, preserving guest TR Dequeue Pointers */
    memcpy(g_ctx, s_ctx, x.ctx_sz);
    for (unsigned dci = 1; dci < 32u; dci++) {
        uint8_t *gep = g_ctx + dci * x.ctx_sz;
        const uint8_t *sep = s_ctx + dci * x.ctx_sz;
        int idx = x.slots[slot].tr_idx[dci];
        memcpy(gep, sep, x.ctx_sz);
        if (idx >= 0 && x.tr[idx].active) {
            uint64_t gptr = (x.tr[idx].g_deq & ~15ULL) | (x.tr[idx].g_ccs & 1u);
            memcpy(gep + 8, &gptr, 8);
        }
    }
}

static bool prepare_dcbaa_slot(unsigned slot) {
    if (slot == 0 || slot > x.max_slots || !x.g_dcbaap)
        return false;
    uint64_t *g_dcbaa = guest(&S, x.g_dcbaap, (uint64_t)(slot + 1u) * 8ULL);
    if (!g_dcbaa) return false;
    uint64_t g_ctx = g_dcbaa[slot] & ~63ULL;
    if (!g_ctx || !guest(&S, g_ctx, 32u * x.ctx_sz))
        return false;
    x.slots[slot].g_ctx_gpa = g_ctx;
    x.slots[slot].active = true;
    unsigned off = OFF_DEV_CTX + (slot - 1u) * XHCI_PAGE;
    memset(xptr(off), 0, XHCI_PAGE);
    uint64_t *s_dcbaa = (uint64_t *)xptr(OFF_DCBAA);
    s_dcbaa[slot] = xphys(off);
    barrier_dma();
    return true;
}

static bool prepare_scratchpads(void) {
    if (!x.max_scratch) return true;
    if (!x.g_dcbaap) return false;
    uint64_t *g_dcbaa = guest(&S, x.g_dcbaap, 8);
    if (!g_dcbaa) return false;
    uint64_t g_arr_gpa = g_dcbaa[0] & ~63ULL;
    unsigned n = x.max_scratch > XHCI_MAX_SCRATCH ? XHCI_MAX_SCRATCH : x.max_scratch;
    if (!g_arr_gpa) return false;
    uint64_t *g_arr = guest(&S, g_arr_gpa, (uint64_t)n * 8ULL);
    if (!g_arr) return false;
    uint64_t *s_arr = (uint64_t *)xptr(OFF_SCRATCH);
    for (unsigned i = 0; i < n; i++) {
        uint64_t pg = g_arr[i] & ~4095ULL;
        if (!pg || !guest(&S, pg, XHCI_PAGE))
            return false;
        s_arr[i] = shadow_dma(&S, pg);
    }
    uint64_t *s_dcbaa = (uint64_t *)xptr(OFF_DCBAA);
    s_dcbaa[0] = xphys(OFF_SCRATCH);
    barrier_dma();
    return true;
}

static bool translate_input_context(unsigned slot, unsigned cmd_idx, bool is_eval, uint64_t g_ictx_gpa, uint64_t *s_ictx_pa) {
    if (slot == 0 || slot > x.max_slots) return false;
    unsigned total = 33u * x.ctx_sz;
    uint8_t *g_ictx = guest(&S, g_ictx_gpa & ~63ULL, total);
    if (!g_ictx) return false;
    unsigned off = OFF_INPUT_CTX + (cmd_idx & 63u) * XHCI_PAGE;
    uint8_t *s_ictx = xptr(off);
    memcpy(s_ictx, g_ictx, total);

    uint32_t drop_flags = 0, add_flags = 0;
    memcpy(&drop_flags, s_ictx + 0, 4);
    memcpy(&add_flags, s_ictx + 4, 4);

    if (is_eval) {
        /* Evaluate Context updates Slot/EP parameters (e.g. MaxPacketSize) without replacing TR rings */
        for (unsigned dci = 1; dci < 32u; dci++) {
            if (add_flags & (1u << dci)) {
                int idx = x.slots[slot].tr_idx[dci];
                if (idx >= 0 && x.tr[idx].active) {
                    uint8_t *ep = s_ictx + (1u + dci) * x.ctx_sz;
                    uint64_t s_pa = xphys(OFF_TR_POOL + (unsigned)idx * XHCI_PAGE) | (x.tr[idx].s_pcs & 1ULL);
                    memcpy(ep + 8, &s_pa, 8);
                }
            }
        }
        barrier_dma();
        *s_ictx_pa = xphys(off);
        return true;
    }

    for (unsigned dci = 1; dci < 32u; dci++) {
        if ((drop_flags & (1u << dci)) && !(add_flags & (1u << dci))) {
            int old = x.slots[slot].tr_idx[dci];
            if (old >= 0 && old < XHCI_TR_POOL) {
                x.tr[old].active = false;
                x.slots[slot].tr_idx[dci] = -1;
            }
        }
        if (add_flags & (1u << dci)) {
            /* Input Context: [0]=Control, [1]=Slot, [1+dci]=Endpoint dci */
            uint8_t *ep = s_ictx + (1u + dci) * x.ctx_sz;
            uint64_t tr_deq = 0;
            memcpy(&tr_deq, ep + 8, 8);
            uint32_t dcs = (uint32_t)(tr_deq & 1u);
            uint64_t g_ring = tr_deq & ~15ULL;
            if (!g_ring || !guest(&S, g_ring, 16))
                return false;
            int idx = alloc_tr_ring((uint8_t)slot, (uint8_t)dci, g_ring, dcs);
            if (idx < 0) return false;
            uint64_t s_pa = xphys(OFF_TR_POOL + (unsigned)idx * XHCI_PAGE) | 1ULL; /* shadow DCS = 1 */
            memcpy(ep + 8, &s_pa, 8);
        }
    }
    barrier_dma();
    *s_ictx_pa = xphys(off);
    return true;
}

static bool setup_guest_erst(void) {
    if (!x.g_erstsz || !x.g_erstba) return false;
    unsigned cnt = x.g_erstsz > XHCI_MAX_ERST ? XHCI_MAX_ERST : x.g_erstsz;
    ErstEntry *ge = guest(&S, x.g_erstba & ~63ULL, (uint64_t)cnt * sizeof(ErstEntry));
    if (!ge) return false;
    for (unsigned i = 0; i < cnt; i++) {
        if (!ge[i].size || (ge[i].base & 63ULL) || !guest(&S, ge[i].base, (uint64_t)ge[i].size * 16ULL))
            return false;
        x.g_erst[i] = ge[i];
    }
    x.g_ev_seg = 0;
    x.g_ev_idx = 0;
    x.g_ev_pcs = 1u;
    x.g_ev_ready = true;
    return true;
}

static bool push_guest_event(const Trb *ev) {
    if (!x.g_ev_ready && !setup_guest_erst())
        return false;
    unsigned cnt = x.g_erstsz > XHCI_MAX_ERST ? XHCI_MAX_ERST : x.g_erstsz;
    if (x.g_ev_seg >= cnt) return false;
    ErstEntry *seg = &x.g_erst[x.g_ev_seg];
    Trb *dst = guest(&S, seg->base + (uint64_t)x.g_ev_idx * 16ULL, 16);
    if (!dst) return false;
    Trb out = *ev;
    out.dw[3] = (out.dw[3] & ~1u) | (x.g_ev_pcs & 1u);
    memcpy(dst->dw, out.dw, 12);
    __atomic_store_n(&dst->dw[3], out.dw[3], __ATOMIC_RELEASE);

    if (++x.g_ev_idx >= seg->size) {
        x.g_ev_idx = 0;
        if (++x.g_ev_seg >= cnt) {
            x.g_ev_seg = 0;
            x.g_ev_pcs ^= 1u;
        }
    }
    return true;
}

static void sync_xhci_locked(void) {
    if (!x.running) return;
    Trb *s_ev = (Trb *)xptr(OFF_EV_RING);
    bool got = false;
    for (unsigned n = 0; n < XHCI_EV_TRBS; n++) {
        Trb *src = s_ev + x.s_ev_deq;
        uint32_t dw3 = __atomic_load_n(&src->dw[3], __ATOMIC_ACQUIRE);
        if ((dw3 & 1u) != x.s_ev_ccs)
            break;
        Trb ev;
        memcpy(&ev, src, sizeof ev);
        ev.dw[3] = dw3;
        unsigned type = (dw3 >> 10) & 63u;
        uint64_t ptr = (uint64_t)ev.dw[0] | ((uint64_t)ev.dw[1] << 32);

        if (type == 33u) { /* Command Completion Event */
            uint64_t cbase = xphys(OFF_CMD_RING);
            if (ptr >= cbase && ptr < cbase + XHCI_CMD_TRBS * 16ULL && !((ptr - cbase) & 15ULL)) {
                unsigned idx = (unsigned)((ptr - cbase) / 16ULL);
                uint64_t ggpa = x.cmd_g_gpa[idx];
                ev.dw[0] = (uint32_t)ggpa;
                ev.dw[1] = (uint32_t)(ggpa >> 32);
                unsigned ct = x.cmd_type[idx];
                unsigned sl = x.cmd_slot[idx];
                unsigned cc = ev.dw[2] >> 24;
                if (ct == 10u && cc == 1u) {
                    free_slot_rings(sl);
                } else if (ct == 11u || ct == 12u || ct == 13u || ct == 14u || ct == 15u || ct == 16u || ct == 17u) {
                    sync_dev_ctx_to_guest(sl);
                } else if (ct == 21u && cc == 1u && x.cmd_bw_gpa[idx]) {
                    uint8_t *gbw = guest(&S, x.cmd_bw_gpa[idx], x.max_ports + 1u);
                    if (gbw) memcpy(gbw, xptr(OFF_PORT_BW), x.max_ports + 1u);
                }
            }
            x.cmd_done++;
        } else if (type == 32u) { /* Transfer Event */
            bool ed = (dw3 & (1u << 2)) != 0;
            unsigned sl = (dw3 >> 24) & 255u;
            if (!ed) {
                uint64_t tbase = xphys(OFF_TR_POOL);
                uint64_t tend = tbase + (uint64_t)XHCI_TR_POOL * XHCI_PAGE;
                if (ptr >= tbase && ptr < tend && !((ptr - tbase) & 15ULL)) {
                    unsigned ring_i = (unsigned)((ptr - tbase) / XHCI_PAGE);
                    unsigned trb_i = (unsigned)(((ptr - tbase) % XHCI_PAGE) / 16ULL);
                    if (ring_i < XHCI_TR_POOL && trb_i < XHCI_TR_TRBS) {
                        uint64_t ggpa = x.tr[ring_i].g_trb_gpa[trb_i];
                        ev.dw[0] = (uint32_t)ggpa;
                        ev.dw[1] = (uint32_t)(ggpa >> 32);
                    }
                }
            }
            if (sl > 0 && sl <= XHCI_MAX_SLOTS)
                sync_dev_ctx_to_guest(sl);
        }

        if (!push_guest_event(&ev))
            S.errors++;
        S.completed++;
        x.ev_done++;
        got = true;

        if (++x.s_ev_deq == XHCI_EV_TRBS) {
            x.s_ev_deq = 0;
            x.s_ev_ccs ^= 1u;
        }
    }
    if (got) {
        /* Advance real hardware ERDP (clear EHB bit 3 by writing 1 to bit 3) */
        uint64_t s_erdp = xphys(OFF_EV_RING) + (uint64_t)x.s_ev_deq * 16ULL;
        w64(x.rtsoff + 0x38u, s_erdp | (1ULL << 3));
        /* Acknowledge real hardware IMAN.IP & USBSTS.EINT */
        w32(x.rtsoff + 0x20u, r32(x.rtsoff + 0x20u) | 1u);
        w32(x.caplen + 0x04u, (1u << 3));
        x.g_iman |= 1u; /* IP = 1 */
        if (x.g_iman & 2u) /* IE = 1 */
            shadow_signal(&S, 0);
    }
}

static void submit_cmd_ring_locked(void) {
    if (!x.running || !x.g_crcr) return;
    Trb *s_ring = (Trb *)xptr(OFF_CMD_RING);
    bool kicked = false;
    for (unsigned iter = 0; iter < XHCI_CMD_TRBS; iter++) {
        Trb *g_trb = guest(&S, x.g_crcr, 16);
        if (!g_trb) { S.errors++; break; }
        Trb t;
        memcpy(&t, g_trb, 16);
        if ((t.dw[3] & 1u) != x.g_crcr_ccs)
            break;
        unsigned type = (t.dw[3] >> 10) & 63u;
        if (type == 6u) { /* Link TRB on guest command ring */
            uint64_t next = ((uint64_t)t.dw[0] | ((uint64_t)t.dw[1] << 32)) & ~15ULL;
            if (!next || !guest(&S, next, 16)) { S.errors++; break; }
            x.g_crcr = next;
            if (t.dw[3] & 2u) x.g_crcr_ccs ^= 1u;
            continue;
        }
        uint64_t cur_g_gpa = x.g_crcr;
        x.g_crcr += 16ULL;

        unsigned slot = (t.dw[3] >> 24) & 255u;
        uint64_t ptr = (uint64_t)t.dw[0] | ((uint64_t)t.dw[1] << 32);
        uint64_t bw_gpa = 0;
        bool ok = true;

        if (type == 11u || type == 12u || type == 13u) {
            /* Address Device / Configure Endpoint / Evaluate Context */
            bool deconfig = (type == 12u) && ((t.dw[3] & (1u << 9)) != 0);
            if (deconfig) {
                if (slot > 0 && slot <= x.max_slots) {
                    for (unsigned d = 2; d < XHCI_MAX_DCI; d++) {
                        int old = x.slots[slot].tr_idx[d];
                        if (old >= 0 && old < XHCI_TR_POOL) x.tr[old].active = false;
                        x.slots[slot].tr_idx[d] = -1;
                    }
                }
            } else {
                if (type == 11u && !prepare_dcbaa_slot(slot)) ok = false;
                uint64_t s_ictx_pa = 0;
                if (ok && !translate_input_context(slot, x.s_cmd_enq, type == 13u, ptr, &s_ictx_pa)) ok = false;
                if (ok) {
                    t.dw[0] = (uint32_t)s_ictx_pa;
                    t.dw[1] = (uint32_t)(s_ictx_pa >> 32);
                }
            }
        } else if (type == 16u) { /* Set TR Dequeue Pointer */
            unsigned dci = (t.dw[3] >> 16) & 31u;
            if (slot == 0 || slot > x.max_slots || dci == 0 || dci >= XHCI_MAX_DCI) {
                ok = false;
            } else {
                int idx = alloc_tr_ring((uint8_t)slot, (uint8_t)dci, ptr & ~15ULL, (uint32_t)(ptr & 1u));
                if (idx < 0) ok = false;
                else {
                    uint64_t s_pa = xphys(OFF_TR_POOL + (unsigned)idx * XHCI_PAGE) | 1ULL;
                    t.dw[0] = (uint32_t)s_pa;
                    t.dw[1] = (uint32_t)(s_pa >> 32);
                }
            }
        } else if (type == 21u) { /* Get Port Bandwidth */
            bw_gpa = ptr & ~15ULL;
            if (!bw_gpa || !guest(&S, bw_gpa, x.max_ports + 1u)) ok = false;
            else {
                memset(xptr(OFF_PORT_BW), 0, x.max_ports + 1u);
                uint64_t s_bw = xphys(OFF_PORT_BW);
                t.dw[0] = (uint32_t)s_bw;
                t.dw[1] = (uint32_t)(s_bw >> 32);
            }
        }

        if (!ok) {
            S.errors++;
            fprintf(stderr, "[xHCI-PT] rejected cmd type=%u slot=%u ptr=%#llx\n",
                    type, slot, (unsigned long long)ptr);
            continue;
        }

        unsigned idx = x.s_cmd_enq;
        x.cmd_g_gpa[idx] = cur_g_gpa;
        x.cmd_type[idx] = (uint8_t)type;
        x.cmd_slot[idx] = (uint8_t)slot;
        x.cmd_bw_gpa[idx] = bw_gpa;

        Trb *dst = s_ring + idx;
        t.dw[3] = (t.dw[3] & ~1u) | (x.s_cmd_pcs & 1u);
        memcpy(dst->dw, t.dw, 12);
        __atomic_store_n(&dst->dw[3], t.dw[3], __ATOMIC_RELEASE);

        if (++x.s_cmd_enq == XHCI_CMD_TRBS - 1u) {
            /* Flip Link TRB cycle bit to let hardware wrap cleanly */
            Trb *lnk = s_ring + (XHCI_CMD_TRBS - 1u);
            uint32_t ldw3 = (6u << 10) | (1u << 1) | (x.s_cmd_pcs & 1u);
            __atomic_store_n(&lnk->dw[3], ldw3, __ATOMIC_RELEASE);
            x.s_cmd_enq = 0;
            x.s_cmd_pcs ^= 1u;
        }
        x.cmd_posted++;
        S.submitted++;
        kicked = true;
    }
    if (kicked)
        w32(x.dboff, 0);
}

static void submit_tr_ring_locked(unsigned slot, unsigned target) {
    unsigned dci = target & 255u;
    if (!x.running || slot == 0 || slot > x.max_slots || dci == 0 || dci >= XHCI_MAX_DCI)
        return;
    int ridx = x.slots[slot].tr_idx[dci];
    if (ridx < 0 || !x.tr[ridx].active)
        return;
    TrRing *tr = &x.tr[ridx];
    Trb *s_ring = (Trb *)xptr(OFF_TR_POOL + (unsigned)ridx * XHCI_PAGE);
    bool kicked = false;

    for (unsigned iter = 0; iter < XHCI_TR_TRBS; iter++) {
        Trb *g_trb = guest(&S, tr->g_deq, 16);
        if (!g_trb) { S.errors++; break; }
        Trb t;
        memcpy(&t, g_trb, 16);
        if ((t.dw[3] & 1u) != tr->g_ccs)
            break;
        unsigned type = (t.dw[3] >> 10) & 63u;
        if (type == 6u) { /* Link TRB on guest transfer ring */
            uint64_t next = ((uint64_t)t.dw[0] | ((uint64_t)t.dw[1] << 32)) & ~15ULL;
            if (!next || !guest(&S, next, 16)) { S.errors++; break; }
            tr->g_deq = next;
            if (t.dw[3] & 2u) tr->g_ccs ^= 1u;
            continue;
        }
        uint64_t cur_g_gpa = tr->g_deq;
        tr->g_deq += 16ULL;

        /* Translate DMA payload buffer pointer for Normal(1), Data Stage(3), Isoch(5) unless IDT(bit 6)=1 */
        if (type == 1u || type == 3u || type == 5u) {
            bool idt = (t.dw[3] & (1u << 6)) != 0;
            unsigned len = t.dw[2] & 0x1FFFFu;
            if (!idt && len > 0) {
                uint64_t buf = (uint64_t)t.dw[0] | ((uint64_t)t.dw[1] << 32);
                if (!guest(&S, buf, len)) {
                    S.errors++;
                    fprintf(stderr, "[xHCI-PT] bad TRB buf slot=%u dci=%u buf=%#llx len=%u\n",
                            slot, dci, (unsigned long long)buf, len);
                    break;
                }
                uint64_t hpa = shadow_dma(&S, buf);
                t.dw[0] = (uint32_t)hpa;
                t.dw[1] = (uint32_t)(hpa >> 32);
            }
        }

        unsigned idx = tr->s_enq;
        tr->g_trb_gpa[idx] = cur_g_gpa;
        Trb *dst = s_ring + idx;
        t.dw[3] = (t.dw[3] & ~1u) | (tr->s_pcs & 1u);
        memcpy(dst->dw, t.dw, 12);
        __atomic_store_n(&dst->dw[3], t.dw[3], __ATOMIC_RELEASE);

        if (++tr->s_enq == XHCI_TR_TRBS - 1u) {
            Trb *lnk = s_ring + (XHCI_TR_TRBS - 1u);
            uint32_t ldw3 = (6u << 10) | (1u << 1) | (tr->s_pcs & 1u);
            __atomic_store_n(&lnk->dw[3], ldw3, __ATOMIC_RELEASE);
            tr->s_enq = 0;
            tr->s_pcs ^= 1u;
        }
        x.tr_posted++;
        S.submitted++;
        kicked = true;
    }
    if (kicked)
        w32(x.dboff + slot * 4u, target);
}

static void hw_reset_xhci(void) {
    uint32_t cap0 = r32(0);
    x.caplen = cap0 & 0xFFu;
    if (x.caplen < 0x20u || x.caplen > 0x100u) x.caplen = 0x20u;
    uint32_t hcs1 = r32(4);
    uint32_t hcs2 = r32(8);
    uint32_t hcc1 = r32(16);
    x.hw_slots = hcs1 & 0xFFu;
    x.max_slots = x.hw_slots > XHCI_MAX_SLOTS ? XHCI_MAX_SLOTS : x.hw_slots;
    x.max_ports = (hcs1 >> 24) & 0xFFu;
    x.max_scratch = (((hcs2 >> 21) & 0x1Fu) << 5) | ((hcs2 >> 27) & 0x1Fu);
    x.ctx_sz = (hcc1 & (1u << 2)) ? 64u : 32u;
    x.dboff = r32(20) & ~3u;
    x.rtsoff = r32(24) & ~31u;

    /* Halt & HCRST real controller */
    w32(x.caplen + 0x00u, r32(x.caplen + 0x00u) & ~1u);
    for (int i = 0; i < 200 && !(r32(x.caplen + 0x04u) & 1u); i++)
        usleep(1000);
    w32(x.caplen + 0x00u, 2u); /* HCRST */
    for (int i = 0; i < 500 && (r32(x.caplen + 0x00u) & 2u); i++)
        usleep(1000);
    for (int i = 0; i < 500 && (r32(x.caplen + 0x04u) & (1u << 11)); i++)
        usleep(1000);

    x.running = false;
    x.fault = false;
    x.g_dcbaap = x.g_crcr = x.g_erstba = x.g_erdp = 0;
    x.g_crcr_ccs = 1u;
    x.g_erstsz = x.g_iman = x.g_imod = 0;
    x.g_ev_ready = false;
    x.g_ev_seg = x.g_ev_idx = 0;
    x.g_ev_pcs = 1u;
    x.s_cmd_enq = 0;
    x.s_cmd_pcs = 1u;
    x.s_ev_deq = 0;
    x.s_ev_ccs = 1u;
    for (unsigned s = 0; s <= XHCI_MAX_SLOTS; s++) {
        x.slots[s].active = false;
        x.slots[s].g_ctx_gpa = 0;
        for (unsigned d = 0; d < XHCI_MAX_DCI; d++)
            x.slots[s].tr_idx[d] = -1;
    }
    memset(x.tr, 0, sizeof x.tr);
    memset(xptr(OFF_DCBAA), 0, XHCI_PAGE);
    init_ring_link((Trb *)xptr(OFF_CMD_RING), XHCI_CMD_TRBS, xphys(OFF_CMD_RING), 1u);
    memset(xptr(OFF_EV_RING), 0, XHCI_EV_TRBS * sizeof(Trb));
    S.pending = false;
}

static bool start_hw_controller(void) {
    if (!prepare_scratchpads())
        return false;
    x.s_cmd_enq = 0;
    x.s_cmd_pcs = 1u;
    x.s_ev_deq = 0;
    x.s_ev_ccs = 1u;
    init_ring_link((Trb *)xptr(OFF_CMD_RING), XHCI_CMD_TRBS, xphys(OFF_CMD_RING), 1u);
    memset(xptr(OFF_EV_RING), 0, XHCI_EV_TRBS * sizeof(Trb));
    /* Program shadow DCBAA, Command Ring, and Event Ring 0 into real hardware */
    w64(x.caplen + 0x30u, xphys(OFF_DCBAA));
    w64(x.caplen + 0x18u, xphys(OFF_CMD_RING) | 1ULL); /* RCS = 1 */
    ErstEntry *se = (ErstEntry *)xptr(OFF_ERST);
    se[0].base = xphys(OFF_EV_RING);
    se[0].size = XHCI_EV_TRBS;
    se[0].rsvd = 0;
    barrier_dma();
    w32(x.rtsoff + 0x28u, 1u); /* ERSTSZ = 1 */
    w64(x.rtsoff + 0x38u, xphys(OFF_EV_RING)); /* ERDP = start */
    w64(x.rtsoff + 0x30u, xphys(OFF_ERST)); /* ERSTBA */
    w32(x.rtsoff + 0x24u, x.g_imod ? x.g_imod : 0x000001F4u); /* IMOD */
    w32(x.rtsoff + 0x20u, 3u); /* IMAN: IP=1 (W1C), IE=1 */
    x.running = true;
    return true;
}

static uint32_t xhci_access(unsigned o, bool write, uint32_t val) {
    if (o + 4 > S.barlen[0]) return 0;

    /* 1. Capability Registers [0 .. caplen) */
    if (o < x.caplen) {
        if (write) return 0;
        uint32_t v = r32(o);
        if (o == 4u) { /* HCSPARAMS1: clamp MaxSlots<=32, MaxIntrs=1 */
            v = (v & 0xFF000000u) | (1u << 8) | (x.max_slots & 0xFFu);
        }
        return v;
    }

    /* 2. Doorbell Registers [dboff .. dboff + (max_slots+1)*4) */
    if (o >= x.dboff && o < x.dboff + (x.max_slots + 1u) * 4u) {
        if (!write) return 0;
        unsigned slot = (o - x.dboff) / 4u;
        sync_xhci_locked();
        if (slot == 0) submit_cmd_ring_locked();
        else submit_tr_ring_locked(slot, val);
        return 0;
    }

    /* 3. Runtime Registers [rtsoff .. rtsoff + 0x20 + 32) */
    if (o >= x.rtsoff && o < x.rtsoff + 0x40u) {
        unsigned r = o - x.rtsoff;
        if (r == 0x00u) return write ? 0 : r32(o); /* MFINDEX */
        if (r == 0x20u) { /* IMAN0 */
            sync_xhci_locked();
            if (write) {
                if (val & 1u) {
                    x.g_iman &= ~1u;
                    S.pending = false;
                }
                x.g_iman = (x.g_iman & ~2u) | (val & 2u);
                if ((x.g_iman & 3u) == 3u)
                    shadow_signal(&S, 0);
            }
            return x.g_iman;
        }
        if (r == 0x24u) { /* IMOD0 */
            if (write) { x.g_imod = val; w32(o, val); }
            return x.g_imod;
        }
        if (r == 0x28u) { /* ERSTSZ0 */
            if (write) { x.g_erstsz = val & 0xFFFFu; x.g_ev_ready = false; }
            return x.g_erstsz;
        }
        if (r == 0x30u || r == 0x34u) { /* ERSTBA0 */
            unsigned sh = (r == 0x34u) ? 32u : 0u;
            if (write) {
                x.g_erstba = (x.g_erstba & ~(0xFFFFFFFFULL << sh)) | ((uint64_t)val << sh);
                x.g_ev_ready = false;
            }
            return (uint32_t)(x.g_erstba >> sh);
        }
        if (r == 0x38u || r == 0x3Cu) { /* ERDP0 */
            unsigned sh = (r == 0x3Cu) ? 32u : 0u;
            if (write) {
                if (r == 0x38u) val &= ~(1u << 3); /* EHB is RW1C */
                x.g_erdp = (x.g_erdp & ~(0xFFFFFFFFULL << sh)) | ((uint64_t)val << sh);
            }
            return (uint32_t)(x.g_erdp >> sh);
        }
        return 0;
    }

    /* 4. Operational Registers [caplen .. caplen + 0x400 + 16*max_ports) */
    unsigned op = o - x.caplen;
    if (op == 0x00u) { /* USBCMD */
        if (!write) return r32(o);
        if (val & 2u) { /* HCRST */
            hw_reset_xhci();
            return 0;
        }
        if ((val & 1u) && !x.running) {
            if (!start_hw_controller()) {
                S.errors++;
                return 0;
            }
        } else if (!(val & 1u) && x.running) {
            sync_xhci_locked();
            x.running = false;
        }
        w32(o, val);
        return 0;
    }
    if (op == 0x04u) { /* USBSTS */
        sync_xhci_locked();
        if (write) {
            if (val & (1u << 3)) S.pending = false;
            w32(o, val & ~((1u << 3)));
            return 0;
        }
        uint32_t st = r32(o);
        if (x.g_iman & 1u) st |= (1u << 3); /* EINT */
        return st;
    }
    if (op == 0x08u || op == 0x14u) /* PAGESIZE / DNCTRL */
        return write ? (w32(o, val), 0u) : r32(o);
    if (op == 0x18u || op == 0x1Cu) { /* CRCR */
        unsigned sh = (op == 0x1Cu) ? 32u : 0u;
        if (write) {
            if (op == 0x18u) {
                if (val & (6u)) { /* CS / CA: stop/abort command ring */
                    w32(o, val & 6u);
                    return 0;
                }
                x.g_crcr_ccs = val & 1u;
                val &= ~63u;
            }
            x.g_crcr = (x.g_crcr & ~(0xFFFFFFFFULL << sh)) | ((uint64_t)val << sh);
        }
        /* CRCR reads as 0 except CRR bit 3 */
        return (op == 0x18u) ? (r32(o) & (1u << 3)) : 0u;
    }
    if (op == 0x30u || op == 0x34u) { /* DCBAAP */
        unsigned sh = (op == 0x34u) ? 32u : 0u;
        if (write)
            x.g_dcbaap = (x.g_dcbaap & ~(0xFFFFFFFFULL << sh)) | ((uint64_t)val << sh);
        return (uint32_t)(x.g_dcbaap >> sh);
    }
    if (op == 0x38u) { /* CONFIG */
        if (write) {
            unsigned en = val & 0xFFu;
            if (en > x.max_slots) en = x.max_slots;
            w32(o, (val & ~0xFFu) | en);
        }
        return r32(o);
    }
    /* Port Registers [0x400 ..) + Extended Caps (USBLEGSUP, Supported Protocols) pass through directly */
    if (write) w32(o, val);
    return write ? 0u : r32(o);
}

static bool match(const struct chimera_pci_dev *d) {
    return d->class_code == 0x0c0330 && (!d->in_use || !strcmp(d->driver, "xhci_hcd"));
}

bool bm_xhci_pt_init(ShadowArgs args) {
    S.reset = hw_reset_xhci;
    S.sync = sync_xhci_locked;
    S.access = xhci_access;
    return shadow_start(&S, args, 7, match);
}

void bm_xhci_pt_shutdown(void) { shadow_stop(&S); }

void bm_xhci_pt_dump(void) {
    if (!S.active) return;
    pthread_mutex_lock(&S.lock);
    fprintf(stderr, "[xHCI-PT] cmd=%llu/%llu tr=%llu ev=%llu submitted=%llu completed=%llu errors=%llu\n",
            x.cmd_done, x.cmd_posted, x.tr_posted, x.ev_done, S.submitted, S.completed, S.errors);
    pthread_mutex_unlock(&S.lock);
}
void bm_xhci_pt_set_ram_layout(uint64_t ram_bytes, uint64_t below_4g, bool packed_va) {
    shadow_set_ram_layout(&S, ram_bytes, below_4g, packed_va);
}
void bm_xhci_pt_set_signal_vec(void (*fn)(void *opaque, unsigned vec), void *opaque) {
    pthread_mutex_lock(&S.lock);
    S.signal_vec = fn;
    S.signal_opaque = opaque;
    pthread_mutex_unlock(&S.lock);
}
bool bm_xhci_pt_probe_host(int dev_fd, uint32_t *pci_id_out, uint32_t *bar0_len_out) {
    struct chimera_pci_list list = {0};
    if (dev_fd < 0 || ioctl(dev_fd, CHIMERA_IOC_SCAN_PCI, &list))
        return false;
    for (unsigned j = 0; j < list.count && j < CHIMERA_MAX_PCI_DEVS; j++) {
        struct chimera_pci_dev *d = &list.devs[j];
        if (!match(d) || d->bar[0].len < 4096u || (d->bar[0].start & 4095u))
            continue;
        if (pci_id_out)
            *pci_id_out = (uint32_t)d->vendor | ((uint32_t)d->device << 16);
        if (bar0_len_out)
            *bar0_len_out = d->bar[0].len > 524288u ? 524288u : (uint32_t)d->bar[0].len;
        return true;
    }
    return false;
}
void bm_xhci_pt_reset_guest(void) {
    if (!S.active) return;
    pthread_mutex_lock(&S.lock);
    S.reset();
    S.pending = false;
    pthread_mutex_unlock(&S.lock);
}
bool bm_xhci_pt_active(void) { return S.active; }
bool bm_xhci_pt_irq_pending(void) { return S.active && S.pending; }
uint32_t bm_xhci_pt_bar0_size(void) { return S.barlen[0] ? S.barlen[0] : 65536u; }
uint64_t bm_xhci_pt_bar_access(unsigned bar, unsigned off, unsigned size, bool write, uint64_t val) {
    if (!S.active || bar != 0)
        return write ? 0 : UINT64_MAX;
    if (size == 8 && !(off & 7)) {
        pthread_mutex_lock(&S.lock);
        uint64_t v = 0;
        if (write) {
            S.access(off, true, (uint32_t)val);
            S.access(off + 4, true, (uint32_t)(val >> 32));
        } else {
            v = S.access(off, false, 0);
            v |= (uint64_t)S.access(off + 4, false, 0) << 32;
        }
        pthread_mutex_unlock(&S.lock);
        return v;
    }
    if (size != 4 && size != 2 && size != 1)
        return write ? 0 : UINT64_MAX;
    pthread_mutex_lock(&S.lock);
    uint64_t v = 0;
    if (size == 4 && !(off & 3)) {
        v = S.access(off, write, (uint32_t)val);
    } else if (!write) {
        uint32_t dw = S.access(off & ~3u, false, 0);
        uint32_t mask = (size == 2) ? 0xffffu : 0xffu;
        v = (dw >> ((off & 3u) * 8u)) & mask;
    } else {
        uint32_t sh = (off & 3u) * 8u;
        uint32_t mask = ((size == 2) ? 0xffffu : 0xffu) << sh;
        uint32_t dw = S.access(off & ~3u, false, 0);
        dw = (dw & ~mask) | (((uint32_t)val << sh) & mask);
        S.access(off & ~3u, true, dw);
    }
    pthread_mutex_unlock(&S.lock);
    return v;
}
