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
    puts("PASS 64-bit DMA, partial access, DPL, BDL, bounds, reset");
}
