#include <assert.h>
#include "../vendor_hh/CEngine/translate.c"
int main(void){
    TrConfig tc={.priv=calloc(1,PRIV_SIZE),.ram=calloc(1,1<<22),.ram_size=1<<22,
                 .precise_flags=true,.stub_lookup=PRIV_VA+OFF_STUBS,.no_reuse=true};
    memset(tc.priv+OFF_PAGEINFO,PI_RAM|PI_CODE,1024);
    *(u64 *)(tc.ram+4096+256*8)=8192|7;
    *(u64 *)(tc.ram+8192)=12288|7;
    *(u64 *)(tc.ram+12288)=0x87;
    memcpy(tc.ram+0x10000,"\x0f\x01\xc8\x0f\x01\xc9\xf4",7);
    ((EngineCtx *)(tc.priv+OFF_CTX))->vcpu_count=8;
    tr_init(&tc);
    tr_set_walk_mode(0);
    for (int i=0;i<3;i++){
        u64 rip=0xffff800000010000ULL+3*i;
        TrResult r;
        if(!tr_translate_fast(0,4096,0,false,rip,false,&r)){
            tr_translate_prepare();
            assert(tr_translate_commit(&r)>0);
        }
        Insn in;
        x86_decode(rip,&in);
        assert(in.op==OP_HLT && in.imm==(i==2?0:0xc8+i));
        assert(in.next==rip+(i==2?1:3));
        tr_translate_post();
    }
    puts("MONITOR MWAIT HLT translation PASS");
}
