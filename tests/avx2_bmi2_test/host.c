#include "bm_pc.c"
#include "engine_abi.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
    uint32_t r[4];
    for (int enabled=0; enabled<=1; enabled++) {
        bm_pc_set_avx2(enabled);
        bm_pc_cpuid(1,0,r);
        assert((r[2]&0x3c401000)==(enabled?0x34401000:0));
        bm_pc_cpuid(7,0,r);
        assert((r[1]&0x128)==(enabled?0x128:0));
        bm_pc_cpuid(0x80000001,0,r);
        assert((r[2]&32)==(enabled?32:0));
        for(unsigned i=0;i<3;i++) {
            bm_pc_cpuid(13,i,r);
            uint32_t expected[4]={0};
            if(enabled) xstate_cpuid(i,1,expected);
            for(unsigned k=0;k<4;k++) assert(r[k]==expected[k]);
        }
    }
    for(unsigned v=0;v<256;v++) for(int priv=0;priv<4;priv++)
    for(unsigned i=0;i<2;i++) for(unsigned hi=0;hi<2;hi++) {
        unsigned ok=!priv && !hi && !i && (v&1) && v<8 && v!=5;
        assert(xcr_fault(0,priv,i,1,v,hi)==6);
        assert(xcr_fault(1<<18,priv,i,1,v,hi)==(ok?0:13));
        assert(xcr_fault(1<<18,priv,i,0,v,hi)==(i?13:0));
    }
    for(unsigned v=1;v<=7;v=v*2+1) {
        xstate_cpuid(0,v,r);
        assert(r[0]==7 && r[1]==(v==7?832:576) && r[2]==832 && !r[3]);
        xstate_cpuid(1,v,r);
        assert(r[0]==1 && !r[1] && !r[2] && !r[3]);
        xstate_cpuid(2,v,r);
        assert(r[0]==256 && r[1]==576 && !r[2] && !r[3]);
    }
    printf("CPUID gate, XCR validation, layout PASS EngineCtx=%zu YMM=%zu\n",sizeof(EngineCtx),offsetof(EngineCtx,ymm_hi));
}
