/* vm3dmp 9.17.11.5. Keep all synthetic operations attributed to the
 * original PC for fault restart. Only control exits have a new guest PC. */
static int vm3d_site(u64 pc, int cpl, bool compat) {
    if (!cfg.enable_vm3dmp_hw_vsync || cpl || compat) return 0;
    u8 bytes[19];
#define MATCH(id,back,signature) do { \
    static const u8 sig[] = signature; \
    int n = sizeof(sig)-1; \
    return tr_fetch(pc-(back),bytes,n)==n && !memcmp(bytes,sig,n) ? id : 0; \
} while (0)
    switch (pc & 4095) {
    case 0x958: MATCH(1,0,"\x4c\x8b\xd1\x45\x33\xc0\x8b\x89\x04\x1f\x00\x00\x45\x38\x82\x68\x19\x00\x00");
    case 0xb00: MATCH(2,0,"\xba\x02\x00\x00\x00\xe8\xf6\x57\x00\x00\x48\x83\xc4\x28\xc3");
    case 0xc26: MATCH(3,4,"\x80\x79\x60\x00\x41\xb8\x19\x00\x00\x00\x44\x89\x41\x64\x74\x0d");
    case 0xc7d: MATCH(4,0,"\x8b\x43\x64\x45\x33\xf6\x23\xf0\x40\xf6\xc6\x01\x74\x21\x8b\x83\xa4\x18");
    default: return 0;
    }
#undef MATCH
}

static int vm3d_decode(int site, u64 pc, Insn *list) {
    /* In MMIO mode replay the first instruction and branch to stock code.
     * Otherwise use the SVGA2 port pair. No synthetic bytes enter guest RAM. */
#define MASK_OUT "\xb8\x21\0\0\0\xef\x66\xff\xc2\x8b\x41\x64\xef"
    static const u8 start[] =
        "\x4c\x8b\xd1\x80\x79\x60\0\x75\0"
        "\xf0\x81\x49\x64\0\x01\0\0\x0f\xb7\x51\x10"
        "\xb8\xff\x03\0\0\xef\x66\xff\xc2\x8b\x81\x04\x1f\0\0\xef\x66\xff\xca"
        MASK_OUT "\xc3";
    static const u8 stop[] =
        "\xba\x02\0\0\0\x80\x79\x60\0\x75\0"
        "\xf0\x81\x61\x64\xff\xfe\xff\xff\x0f\xb7\x51\x10"
        MASK_OUT "\xba\x02\0\0\0";
#undef MASK_OUT
    static const u8 enable[] =
        "\x44\x8b\x41\x64\x41\x81\xe0\0\x01\0\0\x41\x83\xc8\x19\x80\x79\x60\0";
    static const u8 isr[] =
        "\x8b\x43\x64\x45\x33\xf6\x23\xf0\xf7\xc6\0\x01\0\0\x74\0"
        "\x48\x8b\xcb\xba\x02\0\0\0\xe8\0\0\0\0";
    static const struct { const u8 *buf; int len, resume; } code[] = {
        {0}, {start,sizeof start-1,3}, {stop,sizeof stop-1,5},
        {enable,sizeof enable-1,6}, {isr,sizeof isr-1,8}
    };
    int n = 0;
    u64 resume = pc + code[site].resume;
    for (int off=0; off<code[site].len;) {
        int len;
        Insn *in = &list[n++];
        if (!x86_decode_one_buf(pc, code[site].buf+off, code[site].len-off,
                                false, in, &len) || in->op==OP_BAD || in->op==OP_UD)
            return 0;
        off += len;
        in->next = off == code[site].len ? resume : pc;
        if (in->op == OP_JCC) in->target = resume;
        if (in->op == OP_CALL) in->target = pc + 0x87a3;
    }
    return n;
}
