#include "bm_pc.c"
#include <assert.h>
#include <stdio.h>
int main(void) {
    static uint8_t valid[0x700];
    static uint64_t values[0x700];
    uint32_t regs[4];
    bm_pc_set_cpu_count(8);
    bm_pc_cpuid(1,0,regs);
    assert((regs[1]>>16)==8);
    bm_pc_cpuid(0xb,1,regs);
    assert(regs[1]==8 && regs[0]==3);
    bm_pc_cpuid(0x40000005,0,regs);
    assert(regs[0]==8);
    bm_pc_cpuid(0x40000004,0,regs);
    assert(regs[0]==0xc2e);
    bm_pc_bind_msr_table(values,valid,sizeof valid);
    for (unsigned m=0;m<sizeof valid;m++) {
        uint64_t value;
        assert(bm_pc_rdmsr(m,&value)==!!valid[m]);
        if (!valid[m]) continue;
        if (m!=16) assert(value==values[m]);
        if (bm_pc_wrmsr(m,0x123456789ULL)) {
            assert(bm_pc_rdmsr(m,&value));
            if (m==16) assert(values[m]==g_tsc_base);
            else assert(value==values[m]);
        }
    }
    assert(!bm_pc_wrmsr(0x40000076,0));
    puts("8 VP topology, MSR mirrors and fallbacks PASS");
}
