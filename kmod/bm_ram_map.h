#ifndef BM_RAM_MAP_H
#define BM_RAM_MAP_H
/* The wire ABI carries packed byte counts. GPA-indexed views use exclusive top. */
typedef unsigned long long bm_addr;
#define BM_LOW_RAM_LIMIT 0xe0000000ULL
#define BM_HIGH_RAM_BASE 0x100000000ULL
#define BM_RAM_GAP (BM_HIGH_RAM_BASE - BM_LOW_RAM_LIMIT)
static inline bm_addr bm_low(bm_addr n) { return n < BM_LOW_RAM_LIMIT ? n : BM_LOW_RAM_LIMIT; }
static inline bm_addr bm_top(bm_addr bytes) { return bytes + (bytes > BM_LOW_RAM_LIMIT ? BM_RAM_GAP : 0); }
static inline bm_addr bm_high(bm_addr top) { return top > BM_HIGH_RAM_BASE ? top - BM_HIGH_RAM_BASE : 0; }
static inline int bm_gpa_is_ram(bm_addr g, bm_addr low, bm_addr high) {
    return g < low || (g >= BM_HIGH_RAM_BASE && g - BM_HIGH_RAM_BASE < high);
}
static inline bm_addr bm_gpa_to_ram_off(bm_addr g, bm_addr low, bm_addr high) {
    if (!bm_gpa_is_ram(g, low, high)) return ~0ULL;
    return g < low ? g : low + (g - BM_HIGH_RAM_BASE);
}
static inline bm_addr bm_gpa_to_hpa(bm_addr g, bm_addr pa, bm_addr low, bm_addr high) {
    bm_addr off = bm_gpa_to_ram_off(g, low, high);
    return off == ~0ULL || off > ~pa ? 0 : pa + off;
}
static inline bm_addr bm_gpa_range_contiguous_len(bm_addr g, bm_addr n, bm_addr low, bm_addr high) {
    if (!bm_gpa_is_ram(g, low, high)) return 0;
    bm_addr left = g < low ? low - g : high - (g - BM_HIGH_RAM_BASE);
    return n < left ? n : left;
}
static inline int bm_span(bm_addr g, bm_addr n, bm_addr top) {
    return n && bm_gpa_range_contiguous_len(g,n,bm_low(top),bm_high(top)) == n;
}
static inline bm_addr bm_dma(bm_addr g, bm_addr pa, bm_addr top) {
    return bm_gpa_to_hpa(g,pa,bm_low(top),bm_high(top));
}
#endif
