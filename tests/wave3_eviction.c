// Uses production TLS prepare, commit, tail, invalidation and ring recycling.
// The write-side barrier excludes commits, but races with out-of-lock prepare.
#include <assert.h>
#include "../vendor_hh/CEngine/translate.c"
static pthread_rwlock_t gate=PTHREAD_RWLOCK_INITIALIZER;
static pthread_barrier_t round_gate;
static unsigned tails, publishes;
static void *worker(void *arg) {
    unsigned id=(uintptr_t)arg;
    u64 rip=0xffff800000010000ULL+4096*id;
    tr_set_walk_mode(0);
    for (int round=0;round<256;round++) {
        rip=(rip & ~4095ULL)+round*8;
        pthread_barrier_wait(&round_gate);
        pthread_rwlock_wrlock(&gate);
        tr_reclaim_slice();
        if (!id) {
            p0_ring_need_evict=true;
            tr_flush_parked(false);
        }
        TrResult r;
        if (!tr_translate_fast(id,4096,0,false,rip,false,&r)) {
            pthread_rwlock_unlock(&gate);
            tr_translate_prepare();
            pthread_rwlock_wrlock(&gate);
            if (tr_translate_commit(&r)<=0) {
                pthread_rwlock_unlock(&gate);
                continue;
            }
        }
        assert(r.arm && !r.fetch_fault_va && !r.unprotected);
        tr_hash_insert(id,rip,r.arm);
        TrResult check;
        assert(tr_cached(id,4096,0,false,rip,&check) && check.arm==r.arm);
        assert(*cc_host(r.arm)!=WORD_DEAD);
        publishes++;
        HostBlock *hb=block_at(cc_host(r.arm)-cc_base);
        assert(hb && hb->p0_slot==0);
        for (int off=0;off<32;off++) {
            u64 site=r.arm+4*off;
            if (block_at(cc_host(site)-cc_base)!=hb) break;
            if (*cc_host(site)==(0xd4000001u|(SVC_DIRECT<<5))) {
                tr_lookup_tail_ex(site,rip+0x2000);
                assert(tr_tail_done(site));
                tails++;
                break;
            }
        }
        if (round&1) tr_invalidate_frame_ex(rip & 0x1fffff,KILL_STORE,4096,~0u);
        else tr_invalidate_view_va(id,rip,0,false,false);
        pthread_rwlock_unlock(&gate);
        tr_translate_post();
    }
    return NULL;
}
static void test_shift(void) {
    // Invert the odd multiplicative hash to synthesize wrapped clusters.
    u64 inv = 1;
    for (int i=0;i<6;i++) inv *= 2 - inv * 0x9E3779B97F4A7C15ULL;
    u64 keys[257];
    bool live[257] = {0};
    for (u32 i=0;i<257;i++) {
        u32 h = (MAP_SIZE - 3 + i%7) & (MAP_SIZE-1);
        keys[i] = (((u64)h << (64-MAP_BITS)) | i) * inv;
        assert(map_hash(0, keys[i]) == h);
        map_insert(0,keys[i],i+1);
        live[i] = true;
    }
    for (u32 i=0;i<257;i++) {
        u32 j = i*97%257;
        map_remove_exact(0,keys[j],j+2);
        assert(map_find(0,keys[j]) == j+1);
        map_remove_exact(0,keys[j],j+1);
        live[j] = false;
        for (u32 k=0;k<257;k++)
            assert(map_find(0,keys[k]) == (live[k]? k+1:0));
        assert(!map_dead && map_live == 256-i);
    }
}

static void test_retire(void) {
    const u32 vslot = p0_next_ring_slot(p0_next_ring_slot(p0_cur_slot));
    const u32 n = engine_p0_capacity(vslot) - 512U, base = engine_p0_first(vslot);
    for (u32 i=0;i<n;i++) {
        HostBlock *b = &hblocks[base+i];
        b->rip = 4096ULL * (i+1);
        b->entry_word = engine_p0_slot_word_base(vslot)+4*i;
        block_table[base+i].arm_off=b->entry_word;
        block_table[base+i].arm_words=4;
        b->registered = true;
        b->view = KEY_DOMAIN;
        memset(b->frame, 0xff, sizeof b->frame);
        b->frame[0] = 4096ULL * (i%1024);
        link_block(base+i);
        map_insert(KEY_DOMAIN,b->rip,base+i+1);
    }
    // A dead snapshot, an indirect lookup and a surviving T1 patch.
    u32 dead = base+n-1;
    HostBlock *old = &hblocks[dead];
    map_remove_exact(KEY_DOMAIN,old->rip,dead+1);
    old->dead = true;
    old->read_bytes = 1;
    u32 ds = dead_slot(KEY_DOMAIN,old->rip);
    dead_slots[ds] = dead+1;
    p0_block_count[vslot] = n;
    u64 arm = tr_cc_va(cc_base + engine_p0_slot_word_base(vslot));
    hblocks[base].entry_word = engine_p0_slot_word_base(vslot);
    tr_hash_insert(0,4096,arm);
    assert(stats.invalidation_membership_reliable && shared_hash_views[base][0]);
    u32 h = crc32c64(4096) & (HASH_ENTRIES-1);
    assert(hash_table(0)[2*h]==4096);
    assert(t2_enabled());
    t2_pcmap_used[0] = T2_PCMAP_ENTRIES;
    t2_block_cnt[0] = 1;
    t2_meta[0][0] = (T2BlockMeta){.t1_idx=0,.p0_slot=0};
    hblocks[0].t2_meta_idx = 1;
    hblocks[0].t2_patch_word = 8;
    hblocks[0].t2_entry_word = CC_T2_WORD0;
    cc_base[8] = WORD_DEAD;
    // Touch the private surfaces before timing steady state.
    memset(cfg.priv+OFF_FEX_L1,0,8*FEX_L1_BYTES);
    u64 *l1=(u64 *)(cfg.priv+OFF_FEX_L1);
    l1[0]=tr_cc_va(cc_base+12);
    l1[1]=123;
    l1[2]=arm;
    l1[3]=456;
    p0_ring_need_evict = true;
    u64 start = mach_absolute_time();
    tr_flush_parked(false);
    u64 us = invalidation_ns(mach_absolute_time()-start)/1000;
    fprintf(stderr,"retire blocks=%u park_us=%llu\n",n,(unsigned long long)us);
    assert(us < 1000 && retired_count == n && !map_find(KEY_DOMAIN,4096));
    assert(l1[1]==123 && !l1[3]);
    unsigned waiters=1;
    assert(tr_reclaim_cooperative(&waiters) && !retired_done);
    assert(cc_base[8] == WORD_NOP && !hblocks[0].t2_meta_idx);
    assert(hash_table(0)[2*h]==1);
    TrResult res = {0};
    assert(!reuse_dead_block(KEY_DOMAIN,0,old->rip,&res));
    map_insert(KEY_DOMAIN,4096,1);
    assert(map_find(KEY_DOMAIN,4096)==1);
    tr_invalidate_frame_ex(4096,KILL_STORE,4096,~0u);
    assert(tr_reclaim_slice() && retired_done <= 64);
    // Even under permanent contention, never force the entire old
    // range through the next allocation or park. Model a producer that
    // has consumed a quarter of a slot with a waiter on every call.
    u32 original = p0_block_count[p0_cur_slot];
    p0_block_count[p0_cur_slot] = n / 4;
    while (retired_done < n / 2) {
        u32 before = retired_done;
        assert(tr_reclaim_cooperative(&waiters) && retired_done == before + 4);
        assert(map_find(KEY_DOMAIN,4096)==1);
    }
    assert(tr_reclaim_cooperative(&waiters) && retired_done == n / 2);
    p0_block_count[p0_cur_slot] = original;
    while (tr_reclaim_slice()) assert(map_find(KEY_DOMAIN,4096)==1);
    assert(map_live==1 && !map_dead && !dead_slots[ds]);
    map_remove_exact(KEY_DOMAIN,4096,1);
    for (u32 i=0;i<1024;i++) assert(!frame_head[i]);
    for (u32 i=0;i<PAGE_HEADS;i++) assert(!page_head[i]);
}

static void test_kernel_frontier(void) {
    const u32 n = 160;
    u32 user = p0_cur_slot;
    for (u32 i=0; i<n; i++) {
        HostBlock *b = &hblocks[i];
        memset(b,0,sizeof *b);
        memset(b->frame,0xff,sizeof b->frame);
        b->view = KEY_DOMAIN;
        b->registered = true;
        b->rip = 4096ULL*(i+1);
        b->frame[0] = b->rip;
        link_block(i);
        map_insert(KEY_DOMAIN,b->rip,i+1);
    }
    p0_block_count[0] = n;
    p0_exhausted_slots = 1;
    tr_flush_parked(false);
    assert(p0_cur_slot == user && retired_count == n && retired(0));
    assert(!map_find(KEY_DOMAIN,4096));
    assert(p0_claim_id(0)==0 && !retired(0) && retired(n-1));
    // Put a fresh ID on the same frame and page as the last victim.
    HostBlock *fresh = &hblocks[0];
    fresh->rip = fresh->frame[0] = 4096ULL*n;
    link_block(0);
    map_insert(KEY_DOMAIN,fresh->rip,1);
    while (tr_reclaim_slice()) assert(map_find(KEY_DOMAIN,fresh->rip)==1);
    assert(frame_head[n]==1 && page_head[page_slot(fresh->rip)]==1);
    assert(!fresh->next_on_frame[0] && !fresh->next_on_page[0]);
    assert(map_live==1 && map_find(KEY_DOMAIN,fresh->rip)==1);
    p0_exhausted_slots = 1;
    tr_flush_parked(false);
    while (tr_reclaim_slice()) {}
    assert(!map_live && !frame_head[n] && !page_head[page_slot(fresh->rip)]);
}

static void test_t2_detach(void) {
    // An old execution can still trap or be killed after T1 switches
    // back to the original NOP, until the next park.
    HostBlock *hb = &hblocks[7];
    memset(hb,0,sizeof *hb);
    hb->t2_meta_idx = 1;
    hb->t2_entry_word = CC_T2_WORD0;
    hb->t2_patch_word = 128;
    cc_base[128] = 0x14000000;
    t2_meta[0][0] = (T2BlockMeta){.t1_idx=7,.p0_slot=0,.entry_word=CC_T2_WORD0};
    t2_pcmap_used[0] = T2_PCMAP_ENTRIES;
    t2_block_cnt[0] = 1;
    cc_t2_cursor[0] = cc_base + CC_T2_WORD0 + 32768;
    memset(cc_base+CC_T2_WORD0,0x4a,32768*4);
    for (int attempt=0; !t2_detached && attempt<10; ++attempt)
        preclean_t2(mach_absolute_time());
    assert(t2_detached==1 && cc_base[128]==WORD_NOP);
    t2_check_owner(hb,7,0);
    assert(hb->t2_entry_word && hb->t2_meta_idx==1);
    assert(cc_base[CC_T2_WORD0]==0x4a4a4a4a);
    p0_ring_need_evict = true;
    tr_flush_parked(false);
    assert(!t2_detached && !t2_block_cnt[0]);
    for (u32 i=0; i<P0_PREFETCH_GUARD_WORDS; ++i) assert(!cc_base[CC_T2_WORD0+i]);
    assert(cc_base[CC_T2_WORD0+16384]==0x4a4a4a4a);
    // Simulate a new generation occupying the exact same address.
    t2_meta[0][0].t1_idx=8;
    t2_block_cnt[0]=1;
    t2_check_owner(hb,7,0);
    assert(!hb->t2_entry_word && !hb->t2_meta_idx && !t2_meta[0][0].dead);
    t2_block_cnt[0]=0;
    t2_guard(cc_base+CC_T2_WORD0+16384);
    assert(!cc_base[CC_T2_WORD0+16384] && !cc_base[CC_T2_WORD0+17407]);
}

static void test_user_ring(void) {
    // Exercise the real advance path, including the first inline switch,
    // a stale indirect entry reinserted after preclean and a full wrap.
    tr_cpl = 3;
    for (unsigned step = 0; step < P0_SLOTS + 6U; ++step) {
        u32 cur = p0_cur_slot, next = p0_next_ring_slot(cur);
        u32 old = p0_next_ring_slot(next);
        assert(next != old && !p0_block_count[next] && !retired_count);
        u32 id = p0_claim_id(cur);
        HostBlock *b = &hblocks[id];
        memset(b, 0, sizeof *b);
        memset(b->frame, 0xff, sizeof b->frame);
        b->rip = 0x20000 + cur * 4096;
        b->view = KEY_DOMAIN;
        b->registered = true;
        b->entry_word = engine_p0_slot_word_base(cur);
        b->p0_slot = cur;
        block_table[id].arm_off = b->entry_word;
        block_table[id].arm_words = 4;
        link_block(id);
        map_insert(KEY_DOMAIN,b->rip,id+1);
        p0_pcmap_used[cur] = engine_p0_map_base(cur+1);
        if (step < P0_SLOTS - 3U) {
            assert(!part_full(0) && p0_try_advance_empty_slot());
        } else {
            assert(part_full(0) && !p0_try_advance_empty_slot());
            u32 victim = engine_p0_first(old);
            HostBlock *v = &hblocks[victim];
            u64 arm = tr_cc_va(cc_base+v->entry_word);
            u32 h = crc32c64(v->rip) & (HASH_ENTRIES-1);
            tr_hash_insert(0,v->rip,arm);
            for (unsigned i=0; i<64; ++i) tr_reclaim_slice();
            assert(hash_table(0)[2*h]==1);
            tr_hash_insert(0,v->rip,arm);
            tr_flush_parked(false);
            assert(retired(victim) && !p0_block_count[old] && !p0_slot_gen[old]);
            assert(hash_table(0)[2*h]==1 && !map_find(KEY_DOMAIN,v->rip));
            assert(map_find(KEY_DOMAIN,b->rip)==id+1);
            while (tr_reclaim_slice()) {}
        }
        assert(p0_cur_slot==next && p0_slot_gen[next] && !p0_block_count[next]);
    }
    tr_cpl = 0;
}

static void test_view_slices(void) {
    const int v = 7;
    const u32 base = BLOCK_BASE(1);
    for (u32 i = 0; i < 129; i++) {
        HostBlock *hb = &hblocks[base+i];
        memset(hb->frame, 0xff, sizeof hb->frame);
        hb->view = v;
        hb->registered = hb->on_view = true;
        hb->entry_word = CC_PART2_WORD + i*8;
        hb->rip = 0x10000 + i*16;
        hb->next_in_view = view_head[v];
        view_head[v] = base+i+1;
        map_insert(v, hb->rip, base+i+1);
    }
    assert(tr_view_drop_slice(v, true));
    assert(tr_view_drop_slice(v, false) && map_live == 65);
    assert(tr_view_drop_slice(v, false) && map_live == 1);
    assert(!tr_view_drop_slice(v, false) && !map_live && !view_head[v]);
    for (u32 i = 0; i < 129; i++)
        assert(hblocks[base+i].dead && cc_base[CC_PART2_WORD+i*8]==WORD_DEAD);
    memset(hblocks+base, 0, 129*sizeof(HostBlock));
}

int main(void) {
    TrConfig tc={.priv=calloc(1,PRIV_SIZE),.ram=calloc(1,1<<22),.ram_size=1<<22,
                 .invalidation_membership=true,.precise_flags=false,.stub_lookup=PRIV_VA+OFF_STUBS,.no_reuse=false};
    memset(tc.priv+OFF_PAGEINFO,PI_RAM|PI_CODE,1024);
    *(u64 *)(tc.ram+4096+256*8)=8192|7;
    *(u64 *)(tc.ram+8192)=12288|7;
    *(u64 *)(tc.ram+12288)=0x87;
    for (int i=0;i<8;i++) for(int j=0;j<256;j++) memcpy(tc.ram+0x10000+4096*i+8*j,"\xe9\xfb\x1f\0\0",5);
    ((EngineCtx *)(tc.priv+OFF_CTX))->vcpu_count=8;
    setenv("LC_HVDBT_T2_EAGER","1",1);
    tr_init(&tc);
    tr_cpl=0;
    assert(p0_alloc_slot()==0);
    tr_cpl=3;
    assert(p0_alloc_slot()==1 && p0_next_ring_slot(P0_SLOTS - 1U)==1);
    test_shift();
    test_view_slices();
    test_retire();
    for (u32 slot=0;slot<P0_SLOTS;slot++) {
        u32 b=engine_p0_first(slot),w=engine_p0_slot_word_base(slot);
        assert(engine_p0_block_slot(b)==slot && engine_p0_block_slot(engine_p0_first(slot+1)-1)==slot);
        assert(engine_p0_slot_of_word(w)==slot && engine_p0_slot_of_word(w+engine_p0_words(slot)-1)==slot);
        assert(b+engine_p0_capacity(slot)==engine_p0_first(slot+1));
    }
    assert(engine_p0_first(P0_SLOTS)==BLOCKS_MAX && engine_p0_map_base(P0_SLOTS)==PCMAP_ENTRIES);
    assert(engine_p0_slot_of_word(CC_T2_WORD0)==-1 && engine_p0_slot_of_word(CC_SIZE/4)==-1);
    test_kernel_frontier();
    test_t2_detach();
    test_user_ring();
    p0_ring_evictions=0;
    pthread_t th[8];
    pthread_barrier_init(&round_gate,NULL,8);
    for(uintptr_t i=0;i<8;i++) assert(!pthread_create(th+i,NULL,worker,(void*)i));
    for(int i=0;i<8;i++) pthread_join(th[i],NULL);
    printf("evictions=%llu publishes=%u tails=%u\n",(unsigned long long)p0_ring_evictions,publishes,tails);
    assert(p0_ring_evictions==256 && tails>200);
}
