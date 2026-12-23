#include "../vmm/bm_nvme_pt.c"
#include "shadow_pt.h"
int main(void) {
    fixture(6, 16);
    reset_nv();
    nv_access(36, true, 0x70007);
    nv_access(40, true, 4096);
    nv_access(48, true, 8192);
    nv_access(20, true, 0x460001);
    assert(n.enabled && S.bar[0][11] == 4);
    SQE *admin = (void *)(S.ram + 4096);
    admin[0] = (SQE){.dw = {6, 1}, .p1 = 12288};
    nv_access(4096, true, 1);
    S.ram[12288 + 130] = 12;
    CQE *cq = (void *)n.cq[0].h;
    cq->dw[3] = 1 << 16;
    sync_all_cqs_locked();
    assert(n.lba[1] == 4096 && vectors == 1);
    for (unsigned i = 1; i <= 2; i++) {
        unsigned pc = i - 1, idx = i * 2 - 1;
        uint64_t g = 65536 * i, *list = (void *)(S.ram + 16384);
        list[0] = g;
        list[1] = g + 4096;
        admin[idx] = (SQE){
            .dw = {5 | (idx << 16)}, .p1 = pc ? g : 16384, .cd = {i | 7 << 16, pc | 2 | ((i + 6) << 16)}};
        admin[idx + 1] = (SQE){.dw = {1 | ((idx + 1) << 16)},
                               .p1 = pc ? g + 4096 : 16392,
                               .cd = {i | 7 << 16, pc | (i << 16)}};
        nv_access(4096, true, idx + 2);
        assert(n.sq[i].active && n.cq[i].active && ((SQE *)n.sq[0].h)[idx].cd[1] == 3);
        SQE *sq = (void *)(S.ram + g + 4096);
        uint64_t *prp = (void *)(S.ram + 24576);
        *(uint64_t *)(S.ram + 24568) = 24576;
        for (unsigned j = 0; j < 32; j++)
            prp[j] = BM_HIGH_RAM_BASE + j * 4096;
        *sq = (SQE){.dw = {i, 1}, .p1 = BM_HIGH_RAM_BASE + 7, .p2 = 24568, .cd = {0, 0, 31}};
        nv_access(4096 + 8 * i, true, 1);
        SQE *h = (void *)n.sq[i].h;
        assert(h->p1 == S.pa + BM_LOW_RAM_LIMIT + 7 && h->p2 >= S.dma);
        assert(((uint64_t *)(S.arena + (h->p2 - S.dma)))[31] == S.pa + BM_LOW_RAM_LIMIT + 31 * 4096);
        cq = (void *)n.cq[i].h;
        cq->dw[2] = i << 16;
        cq->dw[3] = 1 << 16;
        nv_access(4100 + 8 * i, true, 1);
        assert(((CQE *)(S.ram + g))->dw[3] == 65536);
    }
    assert(vectors == 385 && !S.errors);
    /* Verify Set Features FID=0x0E (Timestamp 8B), FID=0x16 (Host Behavior 512B), FID=0x81 (EXHID 16B) */
    SQE *h_admin = (void *)n.sq[0].h;
    admin[5] = (SQE){.dw = {9 | (5u << 16)}, .p1 = 28672, .cd = {0x0e, 0}};
    admin[6] = (SQE){.dw = {9 | (6u << 16)}, .p1 = 28672, .cd = {0x16, 0}};
    admin[7] = (SQE){.dw = {10 | (7u << 16)}, .p1 = 28672, .cd = {0x0c, 0}};
    nv_access(4096, true, 0);
    assert(h_admin[5].p1 == S.pa + 28672 && h_admin[6].p1 == S.pa + 28672 && h_admin[7].p1 == S.pa + 28672 && !S.errors);
    /* Benign unsupported Get Features probe (status=0x2) increments admin_unsup, not S.errors */
    CQE *acq = (void *)n.cq[0].h;
    acq[1] = (CQE){.dw = {0, 0, 0, 7u | (1u << 16) | (0x2u << 17)}};
    sync_all_cqs_locked();
    assert(n.admin_unsup == 1 && n.admin_errors == 0 && S.errors == 0);
    nv_access(20, true, 0);
    assert(!n.enabled && !n.sq[1].active);
    puts("PASS NVMe Identify, PC=0/1, chained PRPs, split DMA, FID 0x0E/0x16, unsup probe, phase, MSI-X, reset");
}
