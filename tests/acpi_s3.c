#include "bm_uefi_x64.c"
#include <assert.h>

static void verify(const char *path) {
    uint8_t *f = g_ram + X64_ACPI_BASE + 4096;
    uint8_t *d = g_ram + X64_ACPI_BASE;
    assert(*(uint32_t *)(f + 36) == 0x114000 && *(uint64_t *)(f + 132) == 0x114000);
    assert(*(uint32_t *)(f + 56) == 0x600 && *(uint32_t *)(f + 64) == 0x604);
    assert(*(uint32_t *)(f + 112) == 0x425);
    assert(*(uint32_t *)(f+80)==0x620 && f[92]==8 && f[220]==1 && f[221]==64 && *(uint64_t *)(f+224)==0x620);
    for (int i = 0; i < 2; i++) {
        uint8_t *t = i ? d : f;
        uint32_t n = *(uint32_t *)(t + 4);
        assert(n >= 36 && n <= 4096);
        unsigned sum = 0;
        for (unsigned j = 0; j < n; ++j) sum += t[j];
        assert(!(sum & 255));
        if (i) {
            const char *names[]={"PWRB","SLPB","ADP1","BAT0","_STA","_PSR","_BIF","_BST","_L00","CPWR"};
            for (unsigned k=0;k<sizeof names/sizeof names[0];k++) assert(memmem(d,n,names[k],4));
            FILE *fp = fopen(path, "wb");
            assert(fp && fwrite(d, 1, n, fp) == n && !fclose(fp));
            printf("%s FADT/DSDT checksum PASS length=%u\n", path, n);
        }
    }
}

int main(void) {
    g_ram_size = 0x200000;
    g_ram = calloc(1, g_ram_size);
    bm_uefi_x64_set_cpu_count(8);
    build_acpi20();
    verify("uefi.aml");
    bm_uefi_x64_build_acpi_for_bios(g_ram, g_ram_size);
    verify("bios.aml");
    free(g_ram);
}
