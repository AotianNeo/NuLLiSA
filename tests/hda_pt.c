#include <assert.h>
#include "../vmm/bm_hda_pt.c"
void bm_pci_pt_exclude_bdf(uint32_t d, uint8_t b, uint8_t s, uint8_t f) {
    (void)d;
    (void)b;
    (void)s;
    (void)f;
}
int main(void) {
    static _Alignas(128) uint8_t ram[65536], arena[128 * 1024], io[BAR];
    h.io = io;
    h.ram = ram;
    h.size = sizeof ram;
    h.pa = 0x100400000ULL;
    h.shadow = 0x220000000ULL;
    h.arena = arena;
    h.streams = 8;
    for (unsigned k = 0; k < 3; k++) {
        unsigned o = (unsigned[]){64, 80, 112}[k];
        bm_hda_pt_write(o, 4, 0x1000);
        assert(rd(o + 4, 4) == 1 && rd(o, 4) == 0x401000);
        bm_hda_pt_write(o + 1, 1, 0x20);
        bm_hda_pt_write(o + 2, 2, 0);
        bm_hda_pt_write(o, 1, k == 2);
        assert(rd(o, 8) == h.pa + 8192 + (k == 2));
        assert(bm_hda_pt_read(o, 8) == 8192 + (k == 2));
        assert(bm_hda_pt_read(o + 1, 1) == 32 && !bm_hda_pt_read(o + 4, 4));
        bm_hda_pt_write(o + 4, 4, 1);
        assert(!rd(o, 8));
    }
    Entry e[] = {{0x1000, 1920, 1}, {0x2000, 1920, 1}};
    memcpy(ram + 128, e, sizeof e);
    bm_hda_pt_write(0x118, 8, 128);
    bm_hda_pt_write(0x108, 4, 3840);
    bm_hda_pt_write(0x10c, 2, 1);
    bm_hda_pt_write(0x100, 1, 2);
    assert(rd(0x118, 8) == h.shadow + 4 * 4096 && h.sync == 1);
    Entry *x = (Entry *)(arena + 4 * 4096);
    assert(x[0].addr == h.pa + 4096 && x[1].addr == h.pa + 8192 && x[1].ioc == 1);
    bm_hda_pt_write(0x100, 1, 0);
    e[1].addr = UINT64_MAX - 15;
    memcpy(ram + 128, e, sizeof e);
    bm_hda_pt_write(0x100, 1, 2);
    assert(!rd(0x100, 1) && h.errors == 1);
    bm_hda_pt_write(8, 4, 0);
    for (unsigned i = 0; i < 3 + MAX_SD; i++)
        assert(!h.base[i]);
    /* Verify Fusion ALC885 (15ad:1977) stops hardware stream cleanly on guest RUN=0 (zero speaker keepalive noise) */
    h.pci_id = 0x197715adU;
    h.output = 4;
    Entry e2[] = {{0x1000, 1920, 1}, {0x2000, 1920, 1}};
    memcpy(ram + 128, e2, sizeof e2);
    bm_hda_pt_write(0x118, 8, 128);
    bm_hda_pt_write(0x108, 4, 3840);
    bm_hda_pt_write(0x10c, 2, 1);
    bm_hda_pt_write(0x112, 2, 0x11);
    bm_hda_pt_write(0x100, 4, 0x10001e); /* RUN=1, IOCE=1, stream=1 */
    assert((rd(0x100, 1) & 2) && !h.warm[4].coasting);
    /* Guest stops stream -> hardware RUN=0 immediately, no silent coasting */
    bm_hda_pt_write(0x100, 1, 0x1c);
    assert(!h.warm[4].coasting && !(rd(0x100, 1) & 2) && !(bm_hda_pt_read(0x100, 1) & 2));
    /* Guest pulses SRST 1->0 and restarts cleanly */
    bm_hda_pt_write(0x100, 1, 1);
    assert(bm_hda_pt_read(0x100, 1) == 1 && !(rd(0x100, 1) & 2));
    bm_hda_pt_write(0x100, 1, 0);
    assert(bm_hda_pt_read(0x100, 1) == 0);
    bm_hda_pt_write(0x100, 4, 0x10001e);
    assert((rd(0x100, 1) & 2) && !h.warm[4].coasting && h.warm_hits == 0);
    bm_hda_pt_write(8, 4, 0);
    assert(!h.warm[4].coasting && !h.warm[4].lpib_off);
    puts("PASS 64-bit DMA, partial access, DPL, BDL, bounds, clean stop, reset");
}
