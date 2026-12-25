#include "bm_pc.c"
#include <assert.h>
#include <stdio.h>

static void check_cpuid(bool enabled, bool avx2) {
    uint32_t regs[4];
    bm_pc_set_avx2(avx2);
    bm_pc_cpuid(1, 0, regs);
    assert(regs[0] == 0x000906EA);
    assert(!(regs[2] & (1u << 3)));  /* no MONITOR/MWAIT */
    assert(regs[2] & (1u << 20));    /* SSE4.2 */
    assert(!!(regs[2] & (1u << 28)) == avx2);

    bm_pc_cpuid(7, 0, regs);
    assert(regs[0] == (enabled ? 2u : (avx2 ? 1u : 0u)));
    assert(regs[1] == (avx2 ? (0x329u | (1u << 19) | (1u << 29)) : 0x201u));
    assert(regs[2] == (avx2 ? ((1u << 9) | (1u << 10)) : 0u));
    assert(regs[3] == (enabled ? 1u << 29 : 0));
    assert(!(regs[3] & ((1u << 26) | (1u << 27) | (1u << 31))));

    bm_pc_cpuid(7, 1, regs);
    assert(regs[0] == (avx2 ? (1u << 4) : 0u) && !(regs[1] | regs[2] | regs[3]));

    bm_pc_cpuid(7, 2, regs);
    assert(regs[3] == (enabled ? (1u << 4) : 0u) && !(regs[0] | regs[1] | regs[2]));
}

int main(int argc, char **argv) {
    static uint8_t valid[0x700];
    static uint64_t values[0x700];
    uint64_t value;
    assert(argc == 2);
    bool enabled = strcmp(argv[1], "on") == 0;
    assert(enabled || strcmp(argv[1], "off") == 0);
    const uint64_t expected = enabled ? 0x400000000910017BULL : 0;

    bm_pc_init();
    check_cpuid(enabled, false);
    check_cpuid(enabled, true);
    bm_pc_bind_msr_table(values, valid, sizeof valid);
    assert(valid[0x10A] && values[0x10A] == expected);
    assert(bm_pc_rdmsr(0x10A, &value) && value == expected);
    assert(!(value & ((1ULL << 2) | (1ULL << 7)))); /* RSBA, TSX_CTRL */
    assert(bm_pc_wrmsr(0x10A, ~expected));
    assert(bm_pc_rdmsr(0x10A, &value) && value == expected);
    assert(values[0x10A] == expected);

    assert(valid[0x48] && bm_pc_wrmsr(0x48, 1));
    assert(!valid[0x49] && bm_pc_wrmsr(0x49, 1));
    assert(!bm_pc_rdmsr(0x49, &value)); /* PRED_CMD is write-only */
    assert(bm_pc_rdmsr(0x48, &value) && value == 1 && values[0x48] == 1);
    assert(!valid[0x122] && !bm_pc_rdmsr(0x122, &value));
    assert(!bm_pc_wrmsr(0x122, 1));
    printf("ARCH_CAPABILITIES %s (MSR 0x10A = %#llx), CPUID and MSR mirrors PASS\n",
           argv[1], (unsigned long long)expected);
}
