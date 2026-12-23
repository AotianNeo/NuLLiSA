#include <assert.h>
#include "../vendor_hh/CEngine/translate.c"
int main(void) {
    TrConfig tc={.enable_vm3dmp_hw_vsync=true,.priv=calloc(1,PRIV_SIZE),.ram=calloc(1,1<<22),.ram_size=1<<22,
                 .precise_flags=true,.stub_lookup=PRIV_VA+OFF_STUBS,.no_reuse=false};
    memset(tc.priv+OFF_PAGEINFO,PI_RAM|PI_CODE,1024);
    *(u64 *)(tc.ram+4096+256*8)=8192|7;
    *(u64 *)(tc.ram+8192)=12288|7;
    *(u64 *)(tc.ram+12288)=0x87;
    ((EngineCtx *)(tc.priv+OFF_CTX))->vcpu_count=getenv("SERIAL") ? 8 : 1;
    const char *path="/tmp/test.aot";
    setenv("LC_HVDBT_AOT_CACHE",path,1);
    tr_init(&tc);
    tr_set_walk_mode(0);
    u64 rip=0xffff800000010000ULL;
    u8 *page=tc.ram+65536;
    static const struct { int off, back, n, resume, outs; const char *sig; } cases[]={
        {0x958,0,19,3,4,"\x4c\x8b\xd1\x45\x33\xc0\x8b\x89\x04\x1f\x00\x00\x45\x38\x82\x68\x19\x00\x00"},
        {0xb00,0,15,5,2,"\xba\x02\x00\x00\x00\xe8\xf6\x57\x00\x00\x48\x83\xc4\x28\xc3"},
        {0xc26,4,16,6,0,"\x80\x79\x60\x00\x41\xb8\x19\x00\x00\x00\x44\x89\x41\x64\x74\x0d"},
        {0xc7d,0,18,8,0,"\x8b\x43\x64\x45\x33\xf6\x23\xf0\x40\xf6\xc6\x01\x74\x21\x8b\x83\xa4\x18"}
    };
    memset(page,0x90,4096);
    for(int i=0;i<4;i++) {
        const typeof(*cases) *t=&cases[i];
        u64 pc=rip+t->off;
        u8 *src=page+t->off-t->back;
        memcpy(src,t->sig,t->n);
        u64 before=stats.insns;
        TrResult pre=tr_translate(0,4096,0,false,pc-t->back-1,false);
        assert(pre.arm && stats.insns-before==(i==2 ? 2 : 1));
        cfg.enable_vm3dmp_hw_vsync=false;
        assert(!vm3d_site(pc,0,false));
        cfg.enable_vm3dmp_hw_vsync=true;
        assert(vm3d_site(pc,0,false)==i+1 && !vm3d_site(pc,3,false) && !vm3d_site(pc,0,true));
        for(int k=0;k<t->n;k++) {
            src[k]^=1; assert(!vm3d_site(pc,0,false)); src[k]^=1;
        }
        Insn list[32];
        int n=vm3d_decode(i+1,pc,list);
        assert(n>0 && list[n-1].next==pc+t->resume);
        if(i<2) {
            assert(list[2].op==OP_JCC && list[2].target==pc+t->resume);
            assert(list[3].lock && list[3].disp==0x64 && list[3].base==1);
            assert((u32)list[3].imm==(i ? ~0x100U : 0x100U));
            assert(list[4].disp==0x10);
            if(!i) assert(list[5].imm==1023 && list[8].disp==0x1f04);
            else assert(list[n-1].imm==2);
        }
        if(i==2) assert(list[0].disp==0x64 && list[1].imm==256 &&
                        list[2].imm==25 && list[3].disp==0x60 && list[3].writes);
        if(i==3) assert(list[n-1].op==OP_CALL && list[n-1].target==pc+0x87a3 && list[4].target==pc+8);
        if(i==0) assert(list[n-1].op==OP_RET);
        before=stats.insns;
        TrResult r=tr_translate(0,4096,0,false,pc,false);
        assert(stats.insns-before==n && r.arm && !memcmp(src,t->sig,t->n));
        u32 word=(r.arm-tr_cc_va(cc_base))/4;
        HostBlock *hb=block_at(word);
        assert(hb && !hb->t2_has_loop);
        int outs=0;
        for(int k=0;cc_base+word+k<tr_cc;k++) outs+=cc_base[word+k]==(0xd4000001u|(SVC_OUT<<5));
        assert(outs==t->outs);
        /* A separate page differing at just one fingerprint byte must
         * translate the stock first instruction, including via tr_translate. */
        u8 *bad=src+4096;
        memcpy(bad,src,t->n);
        bad[t->n-1]^=1;
        u8 saved[19]; memcpy(saved,bad,t->n);
        before=stats.insns;
        assert(tr_translate(0,4096,0,false,pc+4096,true).arm);
        assert(stats.insns-before==1 && !memcmp(saved,bad,t->n));
    }
    puts("vm3d_vsync PASS");
}
