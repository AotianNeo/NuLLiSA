#include <assert.h>

#if defined(TEST_SVGA)
static void observe_write(unsigned off);
#define SVGA_TEST_WRITE(off) observe_write(off)
#include "../vmm/bm_svga3_pt.c"

void linux_wake_signal(void) {}
bool bm_msi_enabled(unsigned slot) { assert(slot == 5); return false; }
static BmSvgaSelector box;
static uint32_t regs[1024];
static unsigned masks, doorbells;
static void observe_write(unsigned off) {
    // A hardware stall must leave the completion worker runnable.
    assert(!pthread_mutex_trylock(&g_cb_lock));
    pthread_mutex_unlock(&g_cb_lock);
    if (off == SVGA_REG_IRQMASK) masks++;
    if (off == SVGA_REG_CMD_LO || off == SVGA_REG_PREPEND_LO) {
        assert(regs[off/4 + 1] == g_dma_pa >> 32);
        assert(g_cb_active_mask);
        doorbells++;
    }
}

static void index_out(unsigned cpu, uint32_t idx) {
    assert(bm_selector_io(&box, cpu, 0, true, &idx));
}
static bool value_out(unsigned cpu, uint32_t v) {
    if (bm_selector_io(&box, cpu, 1, true, &v)) return true;
    assert(box.slot[cpu].pending);
    bm_svga3_selector_cpu(cpu);
    bm_svga3_pt_io_write(BM_SELECTOR_PORT + 1, 4, v);
    assert(!box.slot[cpu].pending);
    return false;
}

int main(void) {
    static SvgaCbHdr guest[CB_SLOTS];
    static _Alignas(64) uint8_t dma[8192];
    g_active = true;
    g_bar0 = (void *)regs;
    g_bar0_len = sizeof regs;
    g_ram = (void *)guest;
    g_ram_size = sizeof guest;
    g_dma_va = dma;
    g_dma_pa = 0x200000000ULL;
    g_dma_size = g_cb_buf_end = sizeof dma;
    bm_svga3_bind_selector(&box);
    assert(!unsetenv("CHIMERA_VSYNC_HZ"));
    configure_vsync();
    assert(g_vsync_hz == 60);
    index_out(0, 1023);
    assert(!value_out(0, 120) && g_vsync_hz == 60);
    index_out(0, 1023);
    assert(!value_out(0, 0) && g_vsync_hz == 60);
    assert(!setenv("CHIMERA_VSYNC_HZ", "120", 1));
    configure_vsync();
    index_out(0, 1023);
    assert(!value_out(0, 60) && g_vsync_hz == 120);
    assert(!setenv("CHIMERA_VSYNC_HZ", "120oops", 1));
    configure_vsync();
    assert(g_vsync_hz == 60 && !regs[1023]);

    index_out(0, 48);
    index_out(0, 33); // consecutive, most recent wins
    index_out(1, 54);
    assert(!value_out(0, 0x119) && regs[33] == 25 && masks == 1);
    assert(value_out(1, 7) && box.state.prepend_hi == 7);
    assert(bm_selector_get(&box, 0, false) == 54); // unpaired
    index_out(0, 33);
    assert(value_out(0, 0x119) && box.mask_skips == 1);
    index_out(0, 33);
    box.state.writes_in_flight = 1;
    assert(!value_out(0, 0x119) && masks == 1);
    box.state.writes_in_flight = 0;
    index_out(0, 33);
    assert(!value_out(0, 25) && masks == 1 && !vsync_enabled());
    index_out(0, 33);
    assert(!value_out(0, 0x119) && masks == 1 && vsync_enabled());
    index_out(0, 20);
    assert(!value_out(0, 1) && regs[20] == 1);
    pthread_mutex_lock(&g_cb_lock);
    index_out(0, 33);
    assert(bm_svga3_pt_io_read(BM_SELECTOR_PORT + 1, 4) == 0x119);
    pthread_mutex_unlock(&g_cb_lock);

    // Fill and recycle every slot. Neither LOW register may be elided.
    g_irq_th_run = true;
    for (unsigned pass = 0; pass < 2; pass++) {
        for (unsigned i = 0; i < CB_SLOTS; i++) {
            unsigned low = i & 1 ? 53 : 48;
            guest[i] = (SvgaCbHdr){.id = pass * CB_SLOTS + i, .flags = SVGA_CB_FLAG_NO_IRQ};
            index_out(0, low + 1);
            assert(value_out(0, 0));
            index_out(0, low);
            assert(!value_out(0, i * 64));
            assert(regs[low] == i * 64 && g_cb_track[i].active);
            assert(((SvgaCbHdr *)dma)[i].id == guest[i].id);
        }
        uint32_t v = 0;
        index_out(0, 22);
        assert(!bm_selector_io(&box, 0, 1, false, &v) && box.slot[0].pending);
        assert(bm_svga3_pt_io_read(BM_SELECTOR_PORT + 1, 4) == 1);
        for (unsigned i = 0; i < CB_SLOTS; i++)
            ((SvgaCbHdr *)dma)[i].status = SVGA_CB_STATUS_COMPLETED;
        bm_svga3_pt_poll();
        for (unsigned i = 0; i < CB_SLOTS; i++) assert(guest[i].status == SVGA_CB_STATUS_COMPLETED);
        index_out(0, 22);
        assert(bm_selector_io(&box, 0, 1, false, &v) && !v);
        index_out(0, 21);
        assert(value_out(0, 1) && !regs[21]);
    }
    assert(doorbells == 128 && g_cbs_submitted == 128 && g_cbs_completed == 128 && !g_cbs_dropped);
    puts("PASS SVGA default/cap=60 override=120 INDEX/VALUE IRQMASK BUSY/SYNC CB=128/128 drop=0");
}

#elif defined(TEST_UHCI)
#include "../vmm/bm_uhci.c"

static uint64_t tick;
uint64_t bm_pc_cntvct(void) { return tick; }
uint64_t bm_pc_cntfrq(void) { return 1000000; }
static BmSvgaSelector box;
static uint64_t read_port(unsigned off) {
    uint64_t result;
    assert(bm_uhci_fast_read(&box, BM_UHCI_FAST_BASE + off, 2, &result));
    return result;
}

int main(void) {
    static uint32_t ram[4096];
    uint32_t *frames = ram + 1024, *qh = ram + 2048, *td = qh + 4;
    uint64_t v;
    unsigned b = BM_UHCI_FAST_BASE;
    bm_uhci_bind_ports(&box);
    assert(!bm_uhci_fast_read(&box, b+2, 2, &v));
    bm_uhci_init((void *)ram, sizeof ram);
    assert(read_port(2) == 32);
    bm_uhci_pci_write(4, 2, 4);
    assert(!bm_uhci_fast_read(&box, b+2, 2, &v));
    bm_uhci_pci_write(4, 2, 5);
    bm_uhci_pci_write(0x20, 4, 0xc100);
    assert(!bm_uhci_fast_read(&box, b+6, 2, &v));
    assert(bm_uhci_fast_read(&box, 0xc100+2, 2, &v) && v == 32);
    bm_uhci_pci_write(0x20, 4, b);
    assert(!bm_uhci_fast_read(&box, b+2, 4, &v));
    assert(!bm_uhci_fast_read(&box, b+4, 2, &v));
    for (unsigned i = 0; i < 1024; i++) frames[i] = 0x2002;
    qh[0] = qh[1] = td[0] = 1;
    td[2] = 0x8069 | (5U << 21);
    td[3] = 0x2100;
    g_dev_cfg = 1;
    bm_uhci_io_write(b+8, 4, 4096);
    bm_uhci_io_write(b+16, 2, 4);
    bm_uhci_io_write(b+4, 2, 4);
    bm_uhci_io_write(b, 2, 1);
    pthread_mutex_lock(&g_uhci_mu);
    for (unsigned i = 0; i < 10000; i++)
        assert(!read_port(2) && !read_port(6));
    pthread_mutex_unlock(&g_uhci_mu);
    assert(!g_io_r && !bm_uhci_irq_pending());
    for (unsigned i = 0; i < 4096; i++) {
        uint16_t x = i * 7, y = 32767 - x;
        uint8_t *packet = g_ram + td[3];
        if (i & 1) {
            // A late rearm is visible on the next simulated 1 ms frame.
            assert(!bm_uhci_mouse_abs(i & 1, x, y, 0));
            qh[1] = 0x2010;
            td[1] = 3U << 23;
            tick += 999;
            bm_uhci_poll();
            assert(!read_port(2));
            tick++;
            bm_uhci_poll();
        } else {
            qh[1] = 0x2010;
            td[1] = 3U << 23;
            assert(bm_uhci_mouse_abs(0, x, y, 0));
        }
        assert(read_port(6) == ((tick / 1000) & 2047));
        assert(read_port(2) == 1 && bm_uhci_irq_pending());
        assert(packet[0] == (i & 1) && (packet[1] | packet[2]<<8) == x);
        assert((packet[3] | packet[4]<<8) == y && qh[1] == 1);
        bm_uhci_io_write(b+2, 2, 1);
        assert(!read_port(2) && !bm_uhci_irq_pending());
    }
    assert(g_reps_pushed == 4096 && g_reps_sent == 4096 && g_rep_h == g_rep_t);
    for (unsigned i = 0; i < 2; i++) {
        qh[1] = 0x2010;
        td[1] = 3U << 23;
        assert(bm_uhci_mouse_abs(i, 100, 200, 1) == (i == 0));
    }
    assert(g_reps_sent == 4098 && read_port(2) == 1);
    bm_uhci_io_write(b, 2, 2);
    assert(read_port(2) == 32 && !read_port(6));
    puts("PASS UHCI idle fast reads=20000 HID=4098/4098 immediate or next 1ms frame, pending IRQ deduplicated");
}

#elif defined(TEST_AHCI)
#define AHCI_PT_TEST
#include "../vmm/bm_ahci_pt.c"

static bool msi;
static unsigned edges;
bool bm_msi_enabled(unsigned slot) { assert(slot == 2); return msi; }
static void interrupt(void) { edges++; }

int main(void) {
    uint32_t regs[BM_AHCI_BAR5_SIZE/4] = {0};
    uint32_t guest[256] = {0}, shadow[256] = {0};
    a.io = regs;
    a.mask = 6;
    a.ram = (void *)guest;
    Port *p = &a.ports[1];
    p->va = (void *)shadow;
    active = true;
    command = 6;
    bar = 0x10000;
    notify = interrupt;
    wr(GHC, 2);
    for (unsigned mode = 0; mode < 2; mode++) {
        msi = mode;
        edges = 0;
        for (unsigned i = 0; i < 16; i++) shadow[i*8+1] = 512*(1+i+mode);
        unsigned before = a.completed;
        p->issued = 0x1ffff;
        wr(base(1)+SACT, BIT(16)); // CI cleared, one NCQ tag still live
        regs[IS/4] = 2;
        regs[(base(1)+PIS)/4] = 8;
        Callback cb = service(HOST_IRQ);
        assert(cb && pending && a.completed == before + 16 && p->issued == BIT(16));
        assert(!memcmp(guest, shadow, sizeof guest));
        cb();
        wr(base(1)+SACT, 0);
        assert(!service(HOST_IRQ) && a.completed == before + 17);
        for (unsigned j = 0; j < 64; j++) assert(!service(HOST_IRQ));
        bm_ahci_pt_mmio_write(bar+IS, 4, 0);
        assert(edges == 1 && pending);
        regs[(base(1)+PIS)/4] = 0;
        bm_ahci_pt_mmio_write(bar+IS, 4, 2);
        assert(!pending);
        p->issued = 1;
        regs[IS/4] = 2;
        irq_wait_failed = true;
        bm_ahci_pt_poll();
        assert(edges == 2 && pending && a.completed == before + 18);
        bm_ahci_pt_mmio_write(bar+IS, 4, 2);
        assert(!pending);
    }
    assert(a.notifications == 4 && a.coalesced == 130);
    puts("PASS AHCI INTx/MSI batch=16:1 pending repeats=0 extra IRQs isolated=1:1 in same pass");
}
#endif
