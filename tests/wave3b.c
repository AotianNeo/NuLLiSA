#include <assert.h>
#include <stdio.h>
#include "bm_pci_msi.h"
static int events;
static int post(uint32_t v,uint64_t route){
    assert(v==0x61 && route==0x0300000000000961ULL);
    ++events;
    return 3;
}
static uint32_t cfg(unsigned r,unsigned n,int w,uint32_t v){
    assert(bm_msi_cfg(3,r,n,w,&v));
    return v;
}
static uint32_t bar(unsigned r,int w,uint32_t v){
    assert(bm_msix_mmio(3,r,4,w,&v));
    return v;
}
int main(void){
    unsigned tpr[8]={0};
    for(int i=0;i<8;i++)assert(bm_irq_pick(255,tpr,8,i)==i);
    tpr[1]=32;
    assert(bm_irq_pick(6,tpr,8,1)==2 && bm_irq_pick(0,tpr,8,0)==-1);
    bm_msi_init(3,0xc8,2,post);
    assert(!bm_msi_signal(3) && cfg(0x80,4,0,0)==0x01809805);
    cfg(0x84,4,1,0xfee0300c);cfg(0x8c,2,1,0x161);
    cfg(0x90,1,1,1);cfg(0x82,1,1,1);
    assert(bm_msi_signal(3) && !events && cfg(0x94,4,0,0)==1);
    cfg(0x90,1,1,0);assert(events==1);
    cfg(0x82,1,1,0);assert(!bm_msi_signal(3));
    assert(cfg(0x98,2,0,0)==0xc811);
    bar(0,1,0xfee0300c);bar(8,1,0x161);
    cfg(0x9b,1,1,0xc0);assert(bm_msi_signal(3)&&bar(2048,0,0)==1);
    bar(12,1,0);assert(events==1);
    cfg(0x9b,1,1,0x80);assert(events==2 && !bar(2048,0,0));
    puts("MSI MSI-X routing PASS");
}
