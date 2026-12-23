// Exercise the actual translator, hash key, disk format and publication gate.
#include <assert.h>
#include "../vendor_hh/CEngine/translate.c"
static u32 gate;
static u16 mask;
static unsigned value;
static void *stress(void *p) {
    for (unsigned i=0;i<50000;i++) {
        if (p) {
            smc_enter(&gate);
            unsigned before=value;
            __atomic_fetch_or(&mask,smc_line_mask(256,1),__ATOMIC_RELEASE);
            assert(value==before);
            __atomic_fetch_sub(&gate,1,__ATOMIC_SEQ_CST);
        } else if (smc_try_write(&gate)) {
            value++;
            if (i&1) mask=0;
            __atomic_store_n(&gate,0,__ATOMIC_SEQ_CST);
        }
    }
    return NULL;
}
static u64 run(u64 rip) {
    TrResult res;
    if (!tr_translate_fast(0,4096,0,false,rip,false,&res)) {
        tr_translate_prepare();
        assert(tr_translate_commit(&res)>0);
        tr_translate_post();
    }
    assert(res.arm && !res.unprotected);
    tr_hash_insert(0,rip,res.arm);
    return res.arm;
}
int main(void) {
    assert(smc_line_mask(254,4)==3 && smc_line_mask(4095,2)==65535);
    assert(smc_line_mask(4095,1)==32768);
    smc_enter(&gate); assert(!smc_try_write(&gate)); gate=0;
    pthread_t threads[8];
    for(int i=0;i<8;i++) assert(!pthread_create(threads+i,NULL,stress,(void *)(uintptr_t)(i&1)));
    for(int i=0;i<8;i++) pthread_join(threads[i],NULL);
    TrConfig tc={.priv=calloc(1,PRIV_SIZE),.ram=calloc(1,1<<22),.ram_size=1<<22,
                 .precise_flags=true,.stub_lookup=PRIV_VA+OFF_STUBS,.no_reuse=false};
    memset(tc.priv+OFF_PAGEINFO,PI_RAM|PI_CODE,1024);
    *(u64 *)(tc.ram+4096+256*8)=8192|7;
    *(u64 *)(tc.ram+8192)=12288|7;
    *(u64 *)(tc.ram+12288)=0x87;
    ((EngineCtx *)(tc.priv+OFF_CTX))->vcpu_count=8;
    const char *path="/tmp/test.aot";
    setenv("LC_HVDBT_AOT_CACHE",path,1);
    tr_init(&tc);
    tr_set_walk_mode(0);
    u64 rip=0xffff800000010000ULL;
    u8 *page=tc.ram+65536;
    for(int i=0;i<3;i++) memcpy(page+256*i,"\xe9\xfb\x1f\0\0",5);
    memcpy(page+1024,"\xe9\xfb\x1f\0\0",5);
    u64 a=run(rip),b=run(rip+256),d=run(rip+512);
    u16 *bits=(u16 *)(tc.priv+OFF_SMC_LINES)+16;
    fprintf(stderr,"lines=%x\n",*bits); assert(*bits==7);
    assert(!(*bits & smc_line_mask(800,1)));
    u64 *fine=(u64 *)(tc.priv+OFF_SMC_FINE);
    assert(smc_fine_clear(fine,16,0,96,8));
    assert(!smc_fine_clear(fine,16,0,255,2));
    assert(!smc_fine_clear(fine,16,0,512,16));
    assert(tr_invalidate_frame_ex(65536+96,KILL_STORE,8,~0u)==0);
    assert(run(rip)==a && run(rip+256)==b && run(rip+512)==d);
    u32 *exclusive=(u32 *)(tc.priv+OFF_SMC_GATE);
    u32 ent=(u32)((a-PRIV_VA-OFF_CC)/4);
    assert(!tr_smc_around_writer(65536+256,8,ent,rip));
    assert(smc_try_write(exclusive));
    assert(!tr_smc_around_writer(65536,1,ent,rip));
    assert(!tr_smc_around_writer(65536+4090,8,ent,rip));
    assert(!tr_smc_around_writer(65536+256,8,ent+1,rip));
    assert(!tr_smc_around_writer(65536+4096,8,ent,rip));
    assert(*bits==7);
    assert(tr_smc_around_writer(65536+256,8,ent,rip));
    assert(*bits==5);
    *exclusive=0;
    assert(run(rip)==a && run(rip+512)==d);
    b=run(rip+256);
    assert(*bits==7);
    puts("PASS precise same-frame writer and partial invalidation");
    page[800]=1;
    assert(run(rip)==a && run(rip+256)==b);
    u64 h=aot_hash_frame_cached(aot_cache,65536,page);
    page[1]--;
    assert(tr_invalidate_frame_ex(65536,KILL_STORE,256,~0u)==1);
    assert(*bits==6 && aot_hash_frame_cached(aot_cache,65536,page)!=h);
    assert(run(rip)!=a && run(rip+256)==b);
    assert(tr_invalidate_frame_ex(65536,KILL_STORE,512,~0u)==2);
    assert(*bits==4 && run(rip+512)==d);
    assert(tr_invalidate_frame(65536,KILL_STORE)==1 && !*bits);
    assert(!fine[32] && !fine[33]);
    // Even when the byte-copy arena fills, keep exact frame bounds.
    u32 *cursor=p0_ring_enabled ? p0_read_copied : read_copied;
    u32 old_cursor=cursor[0];
    cursor[0]=p0_ring_enabled ? p0_read_copy_end(0) : READ_COPY_BYTES/2;
    u64 no_copy=run(rip+1024);
    assert(*bits==16 && tr_invalidate_frame_ex(65536+1088,KILL_STORE,1,~0u)==0);
    assert(run(rip+1024)==no_copy);
    assert(tr_invalidate_frame_ex(65536+1024,KILL_STORE,1,~0u)==1);
    assert(run(rip+1024)!=no_copy);
    assert(tr_invalidate_frame(65536,KILL_STORE)==1);
    cursor[0]=old_cursor;
    // Single-instruction retry records stay on the frame list but have
    // neither a reusable template nor permission to expand the footprint.
    TrResult one=tr_translate(0,4096,0,false,rip+256,true);
    assert(one.arm && *bits==2);
    HostBlock *temporary=&hblocks[frame_head[16]-1];
    assert(!temporary->registered && temporary->read_bytes && !temporary->read_copy);
    assert(smc_fine_clear(fine,16,256,320,8));
    assert(tr_invalidate_frame_ex(65536+320,KILL_STORE,8,~0u)==0);
    assert(tr_invalidate_frame(65536,KILL_STORE)==1);
    assert(run(rip+256)!=one.arm);
    assert(tr_invalidate_frame(65536,KILL_STORE)==1);
    tr_set_irq_context(true);
    fetch_hi=0;
    assert(flags_needed_at(rip,rip,3,NULL,0)==F_ARITH && !fetch_hi);
    tr_set_irq_context(false);
    // An overlapping forward write still takes the full path once.
    // On retranslation the writer ends its own block. The following
    // instruction is a separate translation with normal byte coverage.
    u64 start=rip+2048;
    memset(page+2048,0x90,64);
    memcpy(page+2048,"\x48\x89\x07",3);
    page[2112]=0xc3;
    ent=(run(start)-PRIV_VA-OFF_CC)/4;
    assert(smc_try_write(exclusive));
    assert(!tr_smc_around_writer(65536+2080,8,ent,start));
    assert(split_after_store(0,start)==start && !split_after_store(3,start));
    assert(!split_after_store(0,start+1));
    *exclusive=0;
    assert(tr_invalidate_frame(65536,KILL_STORE)==1);
    ent=(run(start)-PRIV_VA-OFF_CC)/4;
    fprintf(stderr,"split test off=%u len=%u entry=%u rip=%llx\n", block_at(ent)->read_off,block_at(ent)->read_bytes,ent,(unsigned long long)block_at(ent)->rip);
    assert(block_at(ent)->read_bytes <= 15 && block_at(ent)->read_bytes>=3);
    assert(smc_try_write(exclusive));
    assert(tr_smc_around_writer(65536+2080,8,ent,start));
    *exclusive=0;
    assert(tr_invalidate_frame(65536,KILL_STORE)==1);
    memset(page+2048,0,65);
    puts("PASS conservative forward-store retranslation");
    AotKey key={.page_hash=aot_hash_page(page),.abi_hash=aot_abi_hash,
                .mode_bits=aot_build_mode_bits(0,false,false),.flags=aot_build_flags()};
    const u64 orig_rip=0xfffff80010000100ULL, new_rip=0xfffff80020000100ULL;
    // Map the original kernel VA to the first 2 MiB physical frame.
    *(u64 *)(tc.ram+4096+496*8)=8192|7;
    *(u64 *)(tc.ram+12288+128*8)=0x87;
    memcpy(tc.ram+256,"\x0f\x01\xd1",3);
    run(orig_rip);
    AotKey xkey=key;
    xkey.page_hash=aot_hash_page(tc.ram);
    xkey.page_offset=256;
    aot_close(aot_cache,true);
    aot_cache=aot_open(path,aot_abi_hash,1<<20);
    AotBlockView v;
    assert(aot_lookup(aot_cache,&key,&v));
    u32 code[PAR_CODE_CAP]; PcMap maps[PAR_PCM_CAP];
    assert(aot_materialize(aot_cache,&v,rip,code,PAR_CODE_CAP,maps,PAR_PCM_CAP,0,0,&aot_stubs,NULL,NULL));
    AotBlockView x;
    assert(aot_lookup(aot_cache,&xkey,&x) && x.orig_rip==orig_rip);
    assert(aot_materialize(aot_cache,&x,new_rip,code,PAR_CODE_CAP,maps,PAR_PCM_CAP,0,0,&aot_stubs,NULL,NULL));
    // Decode 64-bit move-wide instructions targeting S1 before SVC_AVX_MODE.
    u64 loaded=0;
    bool initialized=false, checked=false;
    for (u32 i=0;i<x.code_words;i++) {
        u32 w=code[i];
        if (w==(0xd4000001u | (SVC_AVX_MODE<<5))) {
            assert(initialized && loaded==new_rip+3);
            checked=true;
            break;
        }
        if ((w&31)!=S1 || (w&0x9f800000u)!=0x92800000u) continue;
        unsigned shift=((w>>21)&3)*16;
        u64 imm=(u64)((w>>5)&65535)<<shift;
        switch ((w>>29)&3) {
        case 0: loaded=~imm; initialized=true; break; // MOVN
        case 2: loaded=imm; initialized=true; break; // MOVZ
        case 3: loaded=(loaded&~(0xffffULL<<shift))|imm; break; // MOVK
        }
    }
    assert(checked);
    puts("PASS XSETBV KASLR relocation");
    tr_aot_report();
    AotCache *bad=aot_open(path,aot_abi_hash+1,1<<20);
    assert(aot_get_stats(bad).abi_mismatches_ignored && !aot_lookup(bad,&key,&v));
    aot_close(bad,false);
    AotCache *tiny=aot_open("/tmp/room-test.aot",aot_abi_hash,1024);
    AotBlockView tiny_rec={.key=v.key,.code=code,.code_words=1,.priority=AOT_PRIO_TIER1};
    assert(aot_t1_room(tiny,1,0,0) && !aot_t1_room(tiny,256,0,0));
    assert(!aot_t1_room(tiny,1,512,0) && !aot_t1_room(tiny,1,0,512));
    AotKey first=tiny_rec.key;
    while (aot_t1_room(tiny,1,0,0)) {
        assert(aot_record(tiny,&tiny_rec));
        assert(++tiny_rec.key.page_offset<4096);
    }
    assert(!aot_record(tiny,&tiny_rec) && aot_lookup(tiny,&first,NULL));
    tiny_rec.priority=AOT_PRIO_PINNED;
    assert(aot_record(tiny,&tiny_rec) && aot_lookup(tiny,&tiny_rec.key,NULL));
    assert(aot_record(tiny,&tiny_rec) && !aot_t1_room(tiny,1,0,0));
    aot_close(tiny,false);
    puts("PASS saturated T1 staging, pinned reserve, lookup and duplicate handling");
    setenv("LC_HVDBT_AOT_USER_T1","1",1);
    AotCache *restricted=aot_open("/tmp/restricted.aot",aot_abi_hash,1<<20);
    assert(!aot_record(restricted,&v));
    v.key.mode_bits |= 3U;
    assert(aot_record(restricted,&v));
    assert(aot_lookup(restricted,&v.key,NULL));
    assert(!aot_materialize(restricted,&v,rip+4096,code,PAR_CODE_CAP,maps,PAR_PCM_CAP,0,0,&aot_stubs,NULL,NULL));
    v.key.mode_bits |= AOT_MODE_IS_T2;
    assert(!aot_record(restricted,&v));
    aot_close(restricted,false);
    puts("PASS subpage, gate, AOT reload and ABI rejection");
}
