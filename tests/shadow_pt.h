#include <assert.h>
#include <sys/mman.h>
static unsigned vectors;
static int post(uint32_t vec, uint64_t route) {
    assert((route & 255) == vec && vec >= 64 && vec < 80);
    vectors |= 1u << (vec - 64);
    return 1;
}
static void fixture(unsigned slot, unsigned count) {
    S.slot = slot;
    S.top = BM_HIGH_RAM_BASE + 0x800000;
    S.pa = 0x200000000;
    S.dma = 0x400000000;
    S.ram = mmap(NULL, S.top, 3, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
    S.arena = mmap(NULL, 8 << 20, 3, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    static unsigned regs[2][16384];
    S.bar[0] = regs[0];
    S.bar[1] = regs[1];
    S.barlen[0] = 65536;
    bm_msi_init_n(slot, 0, slot == 3 ? 2 : 4, count, post);
    unsigned x = 0x80000000;
    assert(bm_msi_cfg(slot, 0x98, 4, true, &x));
    assert(bm_msi_cfg(slot, 0x98, 4, false, &x) && ((x >> 16) & 2047) == count - 1);
    for (unsigned i = 0; i < count; i++) {
        x = 0xfee01000;
        assert(bm_msix_mmio(slot, i * 16, 4, true, &x));
        x = 64 + i;
        assert(bm_msix_mmio(slot, i * 16 + 8, 4, true, &x));
        assert(bm_msi_signal_vec(slot, i));
    }
    assert(!vectors && bm_msix_mmio(slot, 2048, 4, false, &x) && x == (1u << count) - 1);
    x = 0;
    for (unsigned i = 0; i < count; i++)
        assert(bm_msix_mmio(slot, i * 16 + 12, 4, true, &x));
    assert(vectors == (1u << count) - 1);
    vectors = 0;
}
