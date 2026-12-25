// Exercise production descriptor access under the same metadata lock as the worker.
#include <assert.h>
#include "../vendor_hh/CEngine/tier2.c"

static T2LoopDesc desc[T2_BUCKETS][4];

int main(void) {
    EngineCtx cpu = {.p0_ring_active = 1};
    t2_ctx = &cpu;
    t2_t1_map = calloc(T2_INDEX_COUNT, sizeof *t2_t1_map);
    assert(t2_t1_map);
    for (unsigned b=0; b<T2_BUCKETS; ++b) {
        t2_buckets[b] = desc[b];
        t2_bucket_cnt[b] = 4;
        u32 id = b == P0_SLOTS ? BLOCKS_MAX : engine_p0_first(b);
        u32 word = b == P0_SLOTS ? CC_PART2_WORD : engine_p0_slot_word_base(b);
        for (unsigned i=0; i<4; ++i) {
            desc[b][i] = (T2LoopDesc){
                .part=b==P0_SLOTS, .p0_slot=b, .t1_idx=id+i,
                .epoch=(1ULL<<32)|17, .entry_word=word+i*8, .arm_words=8,
                .state=i==3?T2_DEAD:i==2?T2_COMPILING:i==1?T2_PROMOTED:T2_IDLE,
                .hits=64, .attempts=1, .has_pending_ic=i==0, .prio_eager_pending=i==0
            };
            t2_t1_map_insert(id+i,b,i);
        }
    }
    t2_recount_pending_ic_locked();
    assert(t2_pending_prio_cnt==T2_BUCKETS && t2_pending_ic_cnt==T2_BUCKETS);
    t2_on_flush(false,2,true,2,1);
    assert(t2_pending_prio_cnt==1 && t2_pending_ic_cnt==1);
    assert(!t2_bucket_cnt[2] && t2_bucket_cnt[P0_SLOTS]==4);
    pthread_mutex_lock(&t2_meta_lock);
    assert(!t2_t1_map_find(engine_p0_first(2)));
    assert(!t2_t1_map_find(3) && !t2_t1_map_find(engine_p0_first(1)+3));
    assert(t2_t1_map_find(BLOCKS_MAX)->has_pending_ic);
    T2LoopDesc *ld = t2_find_by_word_locked(engine_p0_slot_word_base(1)+8);
    assert(ld && ld->state==T2_IDLE && ld->epoch==((2ULL<<32)|17));
    assert(!ld->hits && !ld->attempts);
    ld = t2_t1_map_find(2);
    assert(ld->state==T2_IDLE && ld->epoch==((2ULL<<32)|17));
    assert(!t2_t1_map_find(0)->has_pending_ic && !desc[0][0].prio_eager_pending);
    t2_claim_locked(ld);
    assert(t2_t1_map_find(2)->state==T2_COMPILING);
    pthread_mutex_unlock(&t2_meta_lock);
    t2_on_flush(false,1,true,3,1);
    assert(t2_t1_map_find(2)->epoch==((3ULL<<32)|17));
    assert(t2_pending_ic_cnt==1 && t2_pending_prio_cnt==1);
    t2_on_flush(false,-1,false,3,2);
    assert(!t2_pending_ic_cnt && !t2_pending_prio_cnt);
    t2_on_flush(true,-1,true,4,3);
    assert(!t2_t1_map_find(2));
    puts("PASS T2 rotation, pending work, old compile, kill and private isolation");
    free(t2_t1_map);
}
