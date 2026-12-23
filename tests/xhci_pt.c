#include "../vmm/bm_xhci_pt.c"
#include "shadow_pt.h"

int main(void) {
    fixture(7, 1);
    /* Populate synthetic xHCI 1.2 BAR0 capability regs (CAPLENGTH=0x20, 64B contexts, 64 slots, 8 intrs, 4 ports, 2 scratchpads) */
    S.bar[0][0] = 0x01200020u; /* HCIVERSION=0x0120, CAPLENGTH=0x20 */
    S.bar[0][1] = (4u << 24) | (8u << 8) | 64u; /* HCSPARAMS1 */
    S.bar[0][2] = (2u << 27); /* HCSPARAMS2: MaxScratchpadBufsLo = 2 */
    S.bar[0][4] = (1u << 2) | 1u; /* HCCPARAMS1: CSZ=1 (64B), AC64=1 */
    S.bar[0][5] = 0x2000u; /* DBOFF */
    S.bar[0][6] = 0x1000u; /* RTSOFF */
    S.bar[0][(0x20 + 0x04) / 4] = 1u; /* USBSTS.HCH = 1 */

    hw_reset_xhci();
    assert(x.caplen == 0x20 && x.ctx_sz == 64 && x.max_slots == 32 && x.max_scratch == 2);
    /* Verify HCSPARAMS1 reports MaxIntrs=1 and MaxSlots=32 */
    uint32_t hcs1 = xhci_access(4, false, 0);
    assert((hcs1 & 0xFFu) == 32u && ((hcs1 >> 8) & 0x7FFu) == 1u);

    /* Guest memory layout */
    uint64_t g_dcbaa = 0x10000, g_scratch_arr = 0x11000, g_sp0 = 0x12000, g_sp1 = BM_HIGH_RAM_BASE;
    uint64_t g_cmd_ring = 0x14000, g_erst = 0x15000, g_ev0 = 0x16000, g_ev1 = 0x17000;
    uint64_t g_dev_ctx = 0x18000, g_ictx = 0x19000, g_ep0_ring = 0x1a000, g_ep2_ring = 0x1b000;
    uint64_t g_buf = BM_HIGH_RAM_BASE + 0x4000;

    uint64_t *dcbaa = (void *)(S.ram + g_dcbaa);
    dcbaa[0] = g_scratch_arr;
    dcbaa[1] = g_dev_ctx;
    uint64_t *sarr = (void *)(S.ram + g_scratch_arr);
    sarr[0] = g_sp0;
    sarr[1] = g_sp1;

    /* Guest 2-segment ERST (2 TRBs per segment to exercise multi-segment wrap + cycle flip!) */
    ErstEntry *ge = (void *)(S.ram + g_erst);
    ge[0] = (ErstEntry){.base = g_ev0, .size = 2};
    ge[1] = (ErstEntry){.base = g_ev1, .size = 2};

    /* Program operational + runtime regs */
    xhci_access(0x20 + 0x38, true, 32); /* CONFIG = 32 slots */
    xhci_access(0x20 + 0x30, true, (uint32_t)g_dcbaa);
    xhci_access(0x20 + 0x34, true, 0);
    xhci_access(0x20 + 0x18, true, (uint32_t)g_cmd_ring | 1u); /* CRCR RCS=1 */
    xhci_access(0x20 + 0x1C, true, 0);
    xhci_access(0x1000 + 0x28, true, 2); /* ERSTSZ = 2 */
    xhci_access(0x1000 + 0x30, true, (uint32_t)g_erst);
    xhci_access(0x1000 + 0x34, true, 0);
    xhci_access(0x1000 + 0x38, true, (uint32_t)g_ev0);
    xhci_access(0x1000 + 0x3C, true, 0);
    xhci_access(0x1000 + 0x20, true, 2u); /* IMAN.IE = 1 */
    xhci_access(0x20 + 0x00, true, 1u); /* USBCMD.RS = 1 */
    assert(x.running);

    /* Verify scratchpad array translated split high RAM properly */
    uint64_t *sh_sarr = (uint64_t *)xptr(OFF_SCRATCH);
    assert(sh_sarr[0] == S.pa + g_sp0 && sh_sarr[1] == S.pa + BM_LOW_RAM_LIMIT);

    /* Build Guest Input Context for Address Device (slot 1, add Slot + EP0 dci=1) */
    uint8_t *ictx = S.ram + g_ictx;
    *(uint32_t *)(ictx + 4) = 0x3u; /* add_flags: Slot(bit0) | EP0(bit1) */
    uint64_t ep0_deq = g_ep0_ring | 1ULL;
    memcpy(ictx + 2 * 64 + 8, &ep0_deq, 8); /* [2] = EP0 (dci=1) */

    /* Queue Address Device cmd TRB + Configure Endpoint cmd TRB (adding EP2 dci=3) on guest Command Ring */
    Trb *gcmd = (void *)(S.ram + g_cmd_ring);
    gcmd[0] = (Trb){.dw = {(uint32_t)g_ictx, 0, 0, (1u << 24) | (11u << 10) | 1u}};
    xhci_access(0x2000, true, 0); /* Ring Command Doorbell */
    assert(x.cmd_posted == 1 && x.slots[1].tr_idx[1] >= 0);

    /* Verify shadow command TRB points to Shadow Input Context & shadow EP0 dequeue points to shadow ring */
    Trb *scmd = (Trb *)xptr(OFF_CMD_RING);
    assert(scmd[0].dw[0] == (uint32_t)xphys(OFF_INPUT_CTX));
    uint64_t sh_ep0 = 0;
    memcpy(&sh_ep0, xptr(OFF_INPUT_CTX) + 2 * 64 + 8, 8);
    int ep0_ridx = x.slots[1].tr_idx[1];
    assert(sh_ep0 == (xphys(OFF_TR_POOL + (unsigned)ep0_ridx * XHCI_PAGE) | 1ULL));

    /* Hardware writes Device Context & posts Command Completion Event on shadow Event Ring */
    xptr(OFF_DEV_CTX)[0] = 0x5A; /* simulate hardware Slot Context update */
    Trb *sev = (Trb *)xptr(OFF_EV_RING);
    uint64_t scmd0_pa = xphys(OFF_CMD_RING);
    sev[0] = (Trb){.dw = {(uint32_t)scmd0_pa, (uint32_t)(scmd0_pa >> 32), 1u << 24, (1u << 24) | (33u << 10) | 1u}};
    sync_xhci_locked();
    assert(x.cmd_done == 1 && vectors == 1);
    /* Verify reverse-mapped Command TRB Pointer == g_cmd_ring and guest Device Context updated with guest EP0 ptr preserved! */
    Trb *gev0 = (void *)(S.ram + g_ev0);
    assert(gev0[0].dw[0] == g_cmd_ring && ((gev0[0].dw[3] >> 10) & 63u) == 33u);
    assert(S.ram[g_dev_ctx] == 0x5A);
    uint64_t g_ep0_check = 0;
    memcpy(&g_ep0_check, S.ram + g_dev_ctx + 1 * 64 + 8, 8);
    assert(g_ep0_check == (g_ep0_ring | 1ULL));

    /* Configure Endpoint (dci=3) */
    vectors = 0;
    *(uint32_t *)(ictx + 4) = (1u << 0) | (1u << 3);
    uint64_t ep2_deq = g_ep2_ring | 1ULL;
    memcpy(ictx + 4 * 64 + 8, &ep2_deq, 8);
    gcmd[1] = (Trb){.dw = {(uint32_t)g_ictx, 0, 0, (1u << 24) | (12u << 10) | 1u}};
    xhci_access(0x2000, true, 0);
    int ep2_ridx = x.slots[1].tr_idx[3];
    assert(ep2_ridx >= 0 && ep2_ridx != ep0_ridx);

    /* Submit 3 Transfer TRBs on EP2 (Normal with high RAM buf, Normal with IDT=1, Setup) */
    Trb *gtr = (void *)(S.ram + g_ep2_ring);
    gtr[0] = (Trb){.dw = {(uint32_t)g_buf, (uint32_t)(g_buf >> 32), 512, (1u << 10) | 1u}}; /* Normal DMA */
    gtr[1] = (Trb){.dw = {0x11223344u, 0x55667788u, 8, (1u << 10) | (1u << 6) | 1u}};      /* Normal IDT=1 */
    xhci_access(0x2000 + 4, true, 3); /* Doorbell slot 1, dci 3 */
    assert(x.tr_posted == 2);

    Trb *str = (Trb *)xptr(OFF_TR_POOL + (unsigned)ep2_ridx * XHCI_PAGE);
    uint64_t tr0_pa = (uint64_t)str[0].dw[0] | ((uint64_t)str[0].dw[1] << 32);
    assert(tr0_pa == S.pa + BM_LOW_RAM_LIMIT + 0x4000);
    assert(str[1].dw[0] == 0x11223344u && str[1].dw[1] == 0x55667788u); /* IDT preserved */

    /* Post 3 Transfer Events (testing normal reverse map, ED=1 cookie preservation, and 2-segment ERST wrap!) */
    uint64_t str0_pa = xphys(OFF_TR_POOL + (unsigned)ep2_ridx * XHCI_PAGE);
    sev[1] = (Trb){.dw = {(uint32_t)str0_pa, (uint32_t)(str0_pa >> 32), 1u << 24, (1u << 24) | (32u << 10) | 1u}};
    sev[2] = (Trb){.dw = {0xDEADBEEFu, 0xCAFEBABEu, 1u << 24, (1u << 24) | (32u << 10) | (1u << 2) | 1u}}; /* ED=1 */
    sev[3] = (Trb){.dw = {1u << 24, 0, 1u << 24, (34u << 10) | 1u}}; /* Port Status Change */
    sync_xhci_locked();
    assert(x.ev_done == 4 && vectors == 1 && !S.errors);
    assert(gev0[1].dw[0] == g_ep2_ring);
    Trb *gev1 = (void *)(S.ram + g_ev1);
    assert(gev1[0].dw[0] == 0xDEADBEEFu && gev1[0].dw[1] == 0xCAFEBABEu);
    assert(((gev1[1].dw[3] >> 10) & 63u) == 34u);
    assert(x.g_ev_seg == 0 && x.g_ev_idx == 0 && x.g_ev_pcs == 0); /* wrapped & flipped PCS! */

    /* HCRST clean reset */
    xhci_access(0x20 + 0x00, true, 2u);
    assert(!x.running && x.slots[1].tr_idx[1] == -1 && !S.errors);
    puts("PASS xHCI-PT scratchpad, cmd/tr rings, split DMA, IDT, ED, multi-ERST wrap, MSI-X, HCRST");
    return 0;
}
