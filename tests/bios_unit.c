#include <assert.h>
#include <stdlib.h>
#include "bm_bios_csm.c"
static FILE *media[3];
static U pixels[1024 * 768];
static B memory[2 << 20];
static int mirrored;
void bm_bios_display(void) { mirrored++; }
int bm_bios_key(int *flags) {
    *flags = 0;
    return 0;
}
void bm_bios_io(bool open) { (void)open; }
Q bm_host_ahci_port_sectors(int port) {
    if (!media[port])
        return 0;
    fseek(media[port], 0, SEEK_END);
    return ftell(media[port]) / bm_host_ahci_port_blocksize(port);
}
U bm_host_ahci_port_blocksize(int port) { return port == 1 ? 512 : 2048; }
bool bm_host_ahci_read(int port, Q lba, U count, void *dst) {
    U n = bm_host_ahci_port_blocksize(port);
    return media[port] && !fseek(media[port], lba * n, SEEK_SET) &&
           fread(dst, n, count, media[port]) == count;
}
bool bm_host_ahci_write(int port, Q lba, U count, const void *src) {
    (void)port;
    (void)lba;
    (void)count;
    (void)src;
    abort();
}
U bm_pc_port_read(uint16_t p, int n) {
    (void)p;
    (void)n;
    return 255;
}
void bm_pc_port_write(uint16_t p, int n, U v) {
    (void)p;
    (void)n;
    (void)v;
}
void bm_pc_cpuid(U x, U y, U r[4]) {
    (void)x;
    (void)y;
    (void)r;
    abort();
}
bool bm_pc_rdmsr(U msr, Q *v) {
    (void)msr;
    (void)v;
    return false;
}
bool bm_pc_wrmsr(U msr, Q v) {
    (void)msr;
    (void)v;
    return false;
}
Q bm_pc_cntvct(void) { return 0; }
U bm_pc_pci_cfg_io_at(U addr, uint16_t p, int n, bool write, U v) {
    (void)addr;
    (void)p;
    (void)n;
    (void)write;
    (void)v;
    abort();
}
int main(void) {
    media[1] = fopen("disk", "rb");
    media[2] = fopen("cd.iso", "rb");
    for (int dl = 128; dl <= 224; dl += 96) {
        BmBiosCpu cpu;
        assert(bm_bios_csm_run(memory, sizeof memory, pixels, 1024, 768, dl, &cpu) == BIOS_HANDOFF_LONG64);
        assert(cpu.cr[3] == 65536 && cpu.efer == 0x500 && cpu.s[1].sel == 24 && cpu.s[1].attr & 8192);
        assert(cpu.s[2].limit == ~0u && cpu.r[4] == 0x7000 && cpu.gl == 31);
        assert(rd(0x40, 4) == 0xc0000040 && rd(0xc0000, 2) == 0xaa55);
        B checksum = 0;
        for (int i = 0; i < 512; i++) checksum += memory[0xc0000 + i];
        assert(!checksum);
        assert(memory[0xb8000] == 'B' && mirrored >= 2);
        int lit = 0;
        for (int i = 0; i < 16; i++)
            for (int j = 0; j < 8; j++)
                lit += pixels[(184 + i) * 1024 + 192 + j] != 0;
        assert(lit > 4 && lit < 90);
        printf("drive %02x VGA glyph %d pixels PASS\n", dl, lit);
    }
    c.cr[0] = 0;
    seg(3, 7);
    assert(c.s[3].base == 112 && c.s[3].limit == ~0u);
    for (int x = 0; x < 256; x++)
        for (int y = 0; y < 256; y++)
            for (int op = 0; op < 4; op++) {
                int sub = op & 1, carry = op >> 1;
                int expected = x + (sub ? -1 : 1) * (y + carry);
                int signed_result = (int8_t)x + (sub ? -1 : 1) * ((int8_t)y + carry);
                U t = mathop(x, y, 1, sub, carry);
                assert(t == lo((U)expected) && !!(F & 1) == (expected < 0 || expected > 255));
                assert(!!(F & 2048) == (signed_result > 127 || signed_result < -128));
                assert(!!(F & 64) == !t && !!(F & 128) == (t >= 128) && !!(F & 4) == !__builtin_parity(t));
                assert(!!(F & 16) == (sub ? (x & 15) < (y & 15) + carry : (x & 15) + (y & 15) + carry >= 16));
            }
    fclose(media[1]);
    media[1] = fopen("exit", "rb");
    BmBiosCpu cpu;
    assert(!bm_bios_csm_run(memory, sizeof memory, pixels, 1024, 768, 128, &cpu) && start == 0x460);
    assert(c.cr[0] == 16);
    // Chain through the original INT 12h vector with PUSHF / CALL FAR / IRET.
    static const B hook[] = {0x9c, 0x9a, 0x48, 0x04, 0x00, 0xf0, 0xcf};
    memcpy(memory+0x2000,hook,sizeof hook);
    wr(0x12*4,0x2000,4);
    seg(1,0);
    c.ip=0x3000;
    S=0x6000;
    F=0x202;
    wr(c.ip,0x12cd,2);
    assert(!setjmp(stop));
    for(int i=0;i<6;i++) step();
    assert(c.ip==0x3002 && S==0x6000 && word(A)==639 && F==0x202);
    // Toggle A20 and confirm the physical alias disappears.
    wr(0x100080,0x5a,1);
    out(0x92,1,0);
    assert(rd(0x100080,1)==rd(0x80,1));
    out(0x92,1,2);
    assert(rd(0x100080,1)==0x5a);
    puts("IVT far chaining and A20 PASS");
    J = 0x8000;
    A = 0x4f00;
    service(16);
    assert(A == 79 && !memcmp(memory + J, "VESA", 4));
    A = 0x4f01;
    C = 0x118;
    service(16);
    assert(A == 79 && rd(J + 18, 2) == 1024 && rd(J + 20, 2) == 768 && rd(J + 40, 4) == 0xfd000000);
    A = 0x4f02;
    R = 0x4118;
    service(16);
    wr(0xfd000004, 0x12345678, 4);
    assert(A == 79 && pixels[1] == 0x12345678);
    R = 0;
    /* The fixture stores only the low 2 MiB. Model the reported capacity separately. */
    size = BM_LOW_RAM_LIMIT;
    int entries = 0;
    do {
        C = 24;
        A = 0xe820;
        D = 0x534d4150;
        service(21);
        assert(!(F & 1) && A == D && rd(J + 20, 4) == 1);
        if (entries == 4)
            assert(rd(J, 8) == 0x110000 && rd(J + 16, 4) == 3);
        if (entries == 5)
            assert(rd(J, 8) == 0x114000 && rd(J + 8, 8) == 4096 && rd(J + 16, 4) == 4);
        entries++;
    } while (R && entries < 9);
    assert(!R && entries == 9 && rd(J, 8) + rd(J + 8, 8) == 0xe0000000);
    size = bm_top(8ULL << 30);
    R = 10;
    A = 0xe820;
    C = 24;
    D = 0x534d4150;
    service(21);
    assert(!R && rd(J,8) == BM_HIGH_RAM_BASE && rd(J+8,8) == (4608ULL<<20) && rd(J+16,4)==1);
    size = sizeof memory;
    assert(!bm_bios_cd_efi(memory, sizeof memory));
    assert(!bm_bios_cd_grub(memory, sizeof memory));
    const char *ubuntu = getenv("TEST_UBUNTU1204");
    if (ubuntu) {
        fclose(media[2]);
        media[2] = fopen(ubuntu, "rb");
        assert(media[2] && bm_bios_probe(224));
        assert(bm_bios_cd_efi(memory, sizeof memory) == 1355736);
        assert(!bm_bios_cd_grub(memory, 831351));
        assert(bm_bios_cd_grub(memory, sizeof memory) == 831352);
        puts("Ubuntu 12.04.5 El Torito BIOS, shim, GRUB and capacity PASS");
    }
    if (getenv("TEST_X64_CD")) {
        fclose(media[2]);
        media[2] = fopen("efi.iso", "rb");
        assert(media[2] && !bm_bios_probe(224));
        assert(bm_bios_cd_efi(memory, sizeof memory) == 2048);
        puts("x64 EFI El Torito FAT fallback PASS");
    }
    puts("VBE controller, mode, framebuffer and nine E820 ranges PASS");
    puts("unreal segment cache, 262144 arithmetic cases, INT18 PASS");
}
