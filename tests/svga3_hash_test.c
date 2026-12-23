#include "../vmm/svga3_hash.h"
#include <assert.h>
#include <stdio.h>
static LeafCache h;
int main(void) {
    uint64_t v, k[5];
    unsigned n = 0;
    for (uint64_t i = 1; n < 5; ++i)
        if (leaf_set(i, 0) == 0) k[n++] = i;
    for (int i = 0; i < 4; i++) leaf_put(&h,k[i],0,i);
    leaf_put(&h,k[2],0,42);
    assert(leaf_get(&h,k[2],0,&v) && v == 42);
    leaf_put(&h,k[4],0,5);
    assert(h.evict == 1 && !leaf_get(&h,k[0],0,&v));
    leaf_delete(&h,k[2],0);
    assert(!leaf_get(&h,k[2],0,&v) && leaf_get(&h,k[4],0,&v));
    leaf_clear(&h);
    assert(!leaf_get(&h,k[4],0,&v));
    uint32_t seed = 7;
    for (int i = 0; i < 100000; i++) {
        seed = seed * 1664525u + 1013904223u;
        uint64_t gen = (seed >> 24) + 1, page = (seed >> 16) & 31;
        uint64_t expected = gen * 32 + page;
        if (!leaf_get(&h,gen,page,&v)) {
            leaf_put(&h,gen,page,expected);
            assert(leaf_get(&h,gen,page,&v));
        }
        assert(v == expected);
    }
    puts("100000 random lookups, 0 mismatches");
}
