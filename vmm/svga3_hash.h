#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

// Four bounded probes per key. Zero generation is reserved for empty ways.
// The caller serializes mutation and supplies a fresh generation on MOB redefine.
typedef struct { uint64_t generation, page, ppn; } Leaf;
typedef struct {
    Leaf slot[1024][4];
    uint64_t hit, miss, evict;
    uint8_t next[1024];
} LeafCache;

static inline unsigned leaf_set(uint64_t gen, uint64_t page) {
    return (unsigned)(((gen ^ (page * 0xbf58476d1ce4e5b9ULL)) *
                       0x9e3779b97f4a7c15ULL) >> 54);
}

static inline void leaf_clear(LeafCache *h) {
    memset(h->slot, 0, sizeof h->slot);
}

static inline Leaf *leaf_find(LeafCache *h, uint64_t gen, uint64_t page) {
    Leaf *set = h->slot[leaf_set(gen, page)];
    for (unsigned i = 0; i < 4; i++)
        if (set[i].generation == gen && set[i].page == page) return &set[i];
    return NULL;
}

static inline bool leaf_get(LeafCache *h, uint64_t gen, uint64_t page, uint64_t *out) {
    Leaf *p = leaf_find(h, gen, page);
    if (!p) { h->miss++; return false; }
    h->hit++;
    *out = p->ppn;
    return true;
}

static inline void leaf_delete(LeafCache *h, uint64_t gen, uint64_t page) {
    Leaf *p = leaf_find(h, gen, page);
    if (p) p->generation = 0;
}

static inline void leaf_put(LeafCache *h, uint64_t gen, uint64_t page, uint64_t ppn) {
    unsigned index = leaf_set(gen, page);
    Leaf *set = h->slot[index], *p = leaf_find(h, gen, page);
    for (unsigned i = 0; !p && i < 4; i++)
        if (!set[i].generation) p = &set[i];
    if (!p) {
        h->evict++;
        p = &set[h->next[index]++ & 3];
    }
    *p = (Leaf){gen, page, ppn};
}
