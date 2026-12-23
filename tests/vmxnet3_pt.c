#define VMXNET3_TEST
#include "../vmm/bm_vmxnet3_pt.c"
#include "shadow_pt.h"
int main(void) {
    fixture(3, 8);
    reset_net();
    Shared *ds = (void *)(S.ram + 4096);
    *ds = (Shared){.magic = 3133079265u,
                   .queues = 8192,
                   .qlen = 512,
                   .tx = 1,
                   .rx = 1,
                   .event = 5,
                   .mf = 65536,
                   .mf_len = 6};
    Queue *qs = (void *)(S.ram + 8192);
    qs[0] = (Queue){.base = {12288, 16384, 20480}, .count = {8, 8, 8}, .iv = 2};
    qs[1] = (Queue){.base = {24576, 28672, 32768}, .count = {8, 8, 16}, .iv = 4};
    net_access(0x1010, true, 4096);
    net_access(0x1018, true, 0);
    assert(!net_access(0x1020, true, 0xcafe0000) && v.running);
    assert(v.h->queues == S.dma + 4096 && v.h->nintr == 1 && !v.q[1].iv && v.h->mf == S.dma + 8192 &&
           vd()[6] == 4);
    for (unsigned j = 0; j < 3; j++) {
        Desc *d = (void *)(S.ram + (j ? qs[1].base[j - 1] : qs[0].base[0]));
        d->addr = BM_HIGH_RAM_BASE;
        d->flags = 512;
        net_access(0x600 + 512 * j, true, 1);
        assert(((Desc *)v.pair[!!j].ring[j == 2].h)->addr == S.pa + BM_LOW_RAM_LIMIT);
    }
    for (unsigned j = 0; j < 2; j++) {
        Desc *d = (void *)v.pair[j].ring[2].h;
        d->addr = 99;
        if (!j) {
            sync_net();
            assert(!S.completed);
        }
        d->last = 1u << 31;
    }
    v.h->ecr = 4;
    v.q[0].status_stats[20] = 90;
    net_access(0x1020, true, 0xf00d0001);
    assert(S.completed == 2 && !vectors && ds->ecr == 4 && qs[0].status_stats[20] == 90);
    for (unsigned i = 0; i < 8; i++)
        net_access(i * 8, true, 0);
    assert(vectors == 52 && ((Desc *)(S.ram + 32768))->last == 1u << 31);
    net_access(0x1020, true, 0xcafe0001);
    assert(!v.running);
    net_access(0x1020, true, 0xcafe0002);
    assert(!v.ds && !S.errors);
    puts("PASS VMXNET3 shadow rings, split DMA, gen, stats, ECR, masked MSI-X, reset");
}
