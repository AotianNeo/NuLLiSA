#define AHCI_PT_TEST
#include <assert.h>
#include "../vmm/bm_ahci_pt.c"

static bool msi;
static unsigned edges;
bool bm_msi_enabled(unsigned slot) { return slot == 2 && msi; }
static void irq(void) { edges++; }

int main(void) {
    uint32_t regs[BM_AHCI_BAR5_SIZE / 4] = {0};
    uint8_t ram[1024] = {0}, shadow[1024] = {0};
    a.io = regs;
    a.mask = 6;
    a.ram = ram;
    active = true;
    command = 6;
    bar = 0x10000;
    notify = irq;
    wr(GHC, 2);
    for (int mode = 0; mode <= 1; mode++) {
        msi = mode;
        edges = 0;
        regs[IS / 4] = 6;
        bm_ahci_pt_poll();
        assert(edges == 1 && pending);
        bm_ahci_pt_mmio_write(bar + IS, 4, 2);
        assert(rd(IS) == 4 && pending && edges == 1u + mode);
        bm_ahci_pt_mmio_write(bar + IS, 4, 4);
        assert(!rd(IS) && !pending && edges == 1u + mode);
    }
    Port *p = &a.ports[1];
    p->va = shadow;
    shadow[4] = 42;
    p->issued = 7;
    p->staged = 4;
    wr(base(1) + CI, 2);
    wr(base(1) + SACT, 4);
    bm_ahci_pt_mmio_write(bar + base(1) + CMD, 4, 0);
    assert(!p->staged && p->issued == 6 && ram[4] == 42 && a.completed == 1);
    p->staged = 4;
    bm_ahci_pt_mmio_write(bar + base(1) + SCTL, 1, 1);
    assert(!p->issued && !p->staged && a.completed == 1);
    puts("PASS AHCI single MSI, INTx, engine stop and COMRESET");
}
