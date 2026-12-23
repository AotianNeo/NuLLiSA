// clang -Wall -Wextra -Werror -Ivmm tests/ide_unit.c vmm/bm_ide.c -o build/ide_unit
#include "bm_ide.h"
#include "bm_host_ahci.h"
#include "bm_mmc.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t ram[65536], disk[512];
void irq_fast_notify(void) {}
uint64_t bm_host_ahci_port_sectors(int p) { return p == 1 ? 1 : 16; }
bool bm_host_ahci_read(int p, uint64_t l, uint32_t n, void *buf) {
    assert(!l && n == 1);
    if (p == 1) memcpy(buf, disk, 512);
    else memset(buf, 0xab, 2048);
    return true;
}
bool bm_host_ahci_write(int p, uint64_t l, uint32_t n, const void *buf) {
    assert(p == 1 && !l && n == 1);
    memcpy(disk, buf, 512);
    return true;
}
bool bm_host_ahci_flush(int p) { return p == 1; }
void bm_mmc_decode(BmMmc *m, int p, const uint8_t *cmd) {
    assert(p == 2 && cmd[0] == 0x28);
    m->count = 1;
}
static void out(int p, int n, uint32_t v) { assert(bm_ide_io(p,n,true,&v)); }
static uint32_t in(int p, int n) {
    uint32_t v = 0;
    assert(bm_ide_io(p,n,false,&v));
    return v;
}
static void ata(int op) {
    out(0x1f6,1,0xe0);
    for (int i = 0; i < 2; i++) {
        out(0x1f2,1,i);
        for (int j = 3; j <= 5; j++) out(0x1f0+j,1,0);
    }
    out(0x1f7,1,op);
}
int main(void) {
    bm_ide_init(ram,sizeof ram);
    assert(bm_ide_config(0,4,false,0)==0x70108086);
    assert(bm_ide_config(64,4,false,0)==0x80008000);
    ata(0x30);
    for (int i=0;i<256;i++) out(0x1f0,2,i);
    ata(0x20);
    for (int i=0;i<256;i++) assert(in(0x1f0,2)==(unsigned)i);
    ata(0xe7);
    assert(in(0x1f7,1)==0x50);
    uint32_t prd[]={4096,256,4352,0x80000100};
    memcpy(ram,prd,sizeof prd);
    for (int ext=0;ext<2;ext++) {
        memset(ram+4096,42+ext,512);
        ata(ext?0x35:0xca);
        out(0xc080,1,1);
        assert((in(0xc082,1)&7)==4);
        out(0xc080,1,0);
        memset(ram+4096,0,512);
        out(0xc080,1,9);
        ata(ext?0x25:0xc8);
        for(int i=4096;i<4608;i++) assert(ram[i]==42+ext);
        out(0xc080,1,0);
    }
    prd[1]=0x80000800;
    memcpy(ram,prd,sizeof prd);
    for(int dma=0;dma<2;dma++) {
        out(0x171,1,dma);
        out(0x177,1,0xa0);
        for(int i=0;i<6;i++) out(0x170,2,i?0:0x28);
        if(dma) {
            out(0xc088,1,9);
            assert((in(0xc08a,1)&7)==4);
            for(int i=4096;i<6144;i++) assert(ram[i]==0xab);
        } else for(int i=0;i<1024;i++) assert(in(0x170,2)==0xabab);
        assert(in(0x177,1)==0x50 && in(0x172,1)==3);
    }
    bm_ide_init(NULL,0);
    uint32_t v;
    assert(!bm_ide_io(0x1f7,1,false,&v) && !bm_ide_irq_mask());
    puts("IDE PIO, DMA28/48, ATAPI PIO/DMA, disable PASS");
}
