// Exercise the production allocator, map, prepare/commit and eviction paths.
#include <assert.h>
#include <sys/stat.h>
#include "../vendor_hh/CEngine/translate.c"

#define MIB (1ULL << 20)
static void reach(u64 pc, u64 target) {
    i64 delta = (i64)target - (i64)pc;
    assert(!(delta & 3) && delta >= -(128LL << 20) && delta < (128LL << 20));
}

static void layout(void) {
    assert(PRIV_SIZE == 2048 * MIB);
    assert(OFF_BLOCKS + BLOCKS_MAX * sizeof(BlockEntry) <= OFF_PCMAP);
    assert(OFF_PCMAP + PCMAP_BYTES <= OFF_BLOCKS_T2);
    assert(OFF_PCMAP2 + 128*MIB <= OFF_SMC_LINES);
#ifndef CC_AOT_BASELINE
    assert(PART_MAP_ENTRIES(1)*sizeof(PcMap) == 128*MIB);
#endif
    assert(OFF_SMC_FINE + SMC_FINE_FRAMES * 16ULL <= 1920 * MIB);
    for (u32 s = 0; s < P0_SLOTS; s++) {
        u32 lo = engine_p0_slot_word_base(s), hi = lo + engine_p0_words(s);
        assert(engine_p0_slot_of_word(lo) == (int)s && engine_p0_slot_of_word(hi-1) == (int)s);
        assert(engine_p0_first(s) + engine_p0_capacity(s) == engine_p0_first(s+1));
        assert(engine_p0_map_base(s) < engine_p0_map_base(s+1));
        reach(lo*4, (hi-1)*4);
    }
    assert(engine_p0_first(P0_SLOTS) == BLOCKS_MAX);
    assert(engine_p0_map_base(P0_SLOTS) == PCMAP_ENTRIES);
    assert(engine_p0_slot_of_word(CC_T2_WORD0) == -1);
    for (int part = 0; part < 2; ++part) {
        u64 base = PRIV_VA + (part ? OFF_CC2 : OFF_CC);
        u64 edges[] = {0, 124*MIB-4, 124*MIB, CC_SIZE-4};
        for (unsigned i = 0; i < 4; ++i) {
            u64 pc = base + edges[i];
            reach(pc, base + CC_T2_OFF);
            reach(pc, base + CC_T2_OFF + CC_T2_SIZE - 4);
            for (int j = 0; j < 2; ++j) {
                AotStubTable table = {0};
                table.va[AOT_STUB_LOOKUP] = PRIV_VA + OFF_STUBS + (j ? 2*MIB-4 : 0);
                reach(pc, aot_resolve_stub_va(&table, AOT_STUB_LOOKUP, part, pc));
            }
        }
    }
    puts("PASS 2 GiB layout, slot boundaries, signed B/BL reach for both stub banks and T2");
}

#ifndef CC_AOT_BASELINE
static void roundtrip(const char *path) {
    const u64 abi = aot_compute_abi_hash(123, 0);
    const u64 budget = 64*MIB;
    AotCache *c = aot_open(path, abi, budget);
    assert(c);
    u32 words[96] = {WORD_NOP};
    PcMap map = {0};
    AotBlockView rec = {.key = {.abi_hash=abi, .mode_bits=3},
        .code=words, .code_words=96, .pcm=&map, .pcm_count=1,
        .priority=AOT_PRIO_TIER1, .t2_patch_word_off=AOT_NO_PATCH_WORD};
    u32 count = 0;
    while (aot_t1_room(c,96,1,0)) {
        words[1] = ++count;
        rec.key.page_hash = count;
        assert(aot_record(c,&rec));
    }
    assert(count > 100000);
    rec.key.page_hash = count + 1;
    assert(!aot_record(c,&rec));
    assert(!aot_lookup(c,&rec.key,NULL));
    assert(!aot_t1_candidate(c,&rec.key,96,1,0));
    assert(!aot_lookup(c,&rec.key,NULL));
    assert(aot_t1_candidate(c,&rec.key,96,1,0));
    assert(aot_record(c,&rec));
    assert(aot_save(c));
    aot_close(c,false);
    struct stat st;
    assert(!stat(path,&st) && st.st_size > 32*MIB && st.st_size <= budget);
    c = aot_open(path, abi, budget);
    AotBlockView loaded;
    assert(c && aot_lookup(c,&rec.key,&loaded));
    assert(loaded.pcm_count == 1 && loaded.code_words == 96 && !memcmp(loaded.code,words,sizeof words));
    u32 found = 0;
    for (u32 i=1; i<=count; i++) {
        rec.key.page_hash = i;
        if (!aot_lookup(c,&rec.key,&loaded)) continue;
        assert(loaded.code_words == 96 && loaded.code[1] == i);
        found++;
    }
    assert(found > 100000 && found+1 == aot_get_stats(c).loaded_from_disk);
    printf("PASS AOT staged=%u loaded=%u bytes=%ld late hot block retained\n",count+1,found+1,st.st_size);
    aot_close(c,false);
}
#endif

static const u64 kernel = 0xffff800000000000ULL;
static const u64 first = 0x10000;
static u32 relocations;
static TrResult publish(int cpl, u64 rip) {
    TrResult r;
    tr_reclaim_slice();
    if (tr_needs_flush()) tr_flush_parked(false);
    assert(!tr_translate_fast(cpl,4096,cpl,false,rip,false,&r));
    tr_translate_prepare();
    assert(tr_translate_commit(&r) == 1 && r.arm && !r.needs_flush && !r.unprotected && !r.fetch_fault_va);
    ParScratch *ps = tls_par;
    for (u32 j=0; j<ps->stub_cnt; ++j) {
        relocations++;
        u32 w = ps->stubs[j].word_off;
        u64 pc = r.arm + w*4;
        u64 va = aot_resolve_stub_va(&aot_stubs, ps->stubs[j].stub_id, cur_part, pc);
        reach(pc, va);
        assert((*cc_host(pc) & 0x3ffffffU) == (((va-pc)/4) & 0x3ffffffU));
    }
    tr_translate_post();
    return r;
}

static void residency(bool dense) {
    TrConfig tc = {.priv=calloc(1,PRIV_SIZE), .ram=calloc(1,64*MIB), .ram_size=64*MIB,
                   .invalidation_membership=true, .stub_lookup=PRIV_VA+OFF_STUBS};
    assert(tc.priv && tc.ram);
    memset(tc.priv+OFF_PAGEINFO, PI_RAM|PI_CODE, tc.ram_size/4096);
    *(u64 *)(tc.ram+4096+256*8) = *(u64 *)(tc.ram+4096) = 8192|7;
    *(u64 *)(tc.ram+8192) = 12288|7;
    for (u32 i=0; i<32; i++) *(u64 *)(tc.ram+12288+i*8) = (i*2*MIB)|0x85;
    if (dense) {
        // Long straight-line blocks stress code bytes independently of IDs.
        for (u32 i=0; i<550000; i++) {
            u8 *ptr = tc.ram+first+i*64;
            for (u32 j=0; j<19; j++) memcpy(ptr+3*j,"\x48\x31\x08",3);
            memcpy(ptr+57,"\xe9\xfb\x1f\0\0",5);
        }
    } else for (u32 i=0; i<1200000; i++) {
        // Small direct exits stress IDs, indirect jumps exercise stub relocation.
        memcpy(tc.ram+first+i*32, i%1024 ? "\xe9\xfb\x1f\0\0" : "\xff\xe0\x90\x90\x90", 5);
    }
    ((EngineCtx *)(tc.priv+OFF_CTX))->vcpu_count = 8;
    tr_init(&tc);
    tr_set_walk_mode(0);
    if (dense) {
        for (u32 i=0; i<420000; i++) publish(0,kernel+first+i*64);
        for (u32 i=0; i<550000; i++) publish(3,first+i*64);
        printf("dense kernel=420000 user=550000 words/block=%u rotations=%lu resets=%lu\n",
               tls_par->code_words,tr_ring_evictions()-kernel_resets,kernel_resets);
        tr_report_residency();
#ifndef CC_AOT_BASELINE
        assert(stats.blocks == 970000 && !stats.cache_resets);
        assert(!kernel_resets && tr_ring_evictions() >= 2 && user_limit[1] == tr_ring_evictions());
        assert(p0_block_count[0] == 420000);
        puts("PASS code-limited rotation and kernel retention");
#endif
        return;
    }
    TrResult r = publish(0,kernel+first), check;
    tr_hash_insert(0,kernel+first,r.arm);
    u32 original = p0_pcmap_used[0], misses = 0;
    p0_pcmap_used[0] = engine_p0_map_base(1)-1;
    for (int i=0; i<256; ++i) {
        tr_reclaim_slice();
        if (tr_cached(0,4096,0,false,kernel+first,&check)) continue;
        ++misses;
        tr_hash_insert(0,kernel+first,r.arm);
    }
    p0_pcmap_used[0] = original;
    printf("preclean repeated misses=%u/256\n", misses);
#ifndef CC_AOT_BASELINE
    assert(misses == 1);
    // A serial fallback racing a publication must return the winner.
    tls_par->res_kind = PAR_RES_FALLBACK_OVERFLOW;
    assert(tr_translate_commit(&check) == 1 && check.arm == r.arm);
    assert(stats.par_dups == 1 && !stats.par_fallbacks);
#endif
    for (u32 i=1; i<500000; ++i) publish(0,kernel+first+i*32);
    for (u32 i=0; i<1200000; ++i) publish(3,first+i*32);
    while (tr_reclaim_slice()) {}
    u64 rotations = tr_ring_evictions()-kernel_resets;
    printf("kernel=500000 user=1200000 rotations=%lu resets=%lu blocks=%lu\n",
           rotations,kernel_resets,stats.blocks);
    printf("verified B/BL relocations=%u\n",relocations);
    assert(relocations > 1000);
    tr_report_residency();
#ifndef CC_AOT_BASELINE
    assert(!kernel_resets && rotations >= 3 && !stats.cache_resets);
    assert(p0_block_count[0] == 500000 && stats.blocks == 1700000);
    assert(tr_cached(0,4096,0,false,kernel+first,&check) && check.arm == r.arm);
    assert(!map_find(block_key(3,4096,3,first),first));
    assert(user_limit[2] == rotations);
    puts("PASS residency, reinsert, duplicate fallback, rotation and stub relocations");

    // Model the transition made by a multi-page loop during prepare.
    const u64 va = 62*MIB;
    assert(!tr_translate_fast(3,4096,3,false,va,false,&check));
    tr_translate_prepare();
    int shared = tls_par->key;
    assert((shared & KEY_USER_FRAME) == KEY_USER_FRAME);
    uframe_priv_mark(tls_par->frame0 >> 12,va);
    tls_par->res_kind = PAR_RES_FALLBACK_REKEY;
    assert(!tr_translate_commit(&check) && private_retries == 1);
    check = publish(3,va);
    assert(!stats.par_fallbacks && check.key == 3 && !map_find(shared,va) && map_find(3,va));
    puts("PASS private rekey retry without serial fallback or stale publication");
#endif
}

int main(int argc, char **argv) {
    assert(argc == 2);
    if (!strcmp(argv[1],"--dense")) { residency(true); return 0; }
    layout();
#ifndef CC_AOT_BASELINE
    roundtrip(argv[1]);
#endif
    residency(false);
}
