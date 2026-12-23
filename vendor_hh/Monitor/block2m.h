/* Caller holds the monitor writer lock. No writable leaf is published before
 * its reverse map exists. Under rmap pressure, writes refault on demand. */
static inline void split_tracked_block(u64 *slot, u64 old, u64 tracked,
                                       u32 view, u64 va) {
    u32 limit = c->pool_limit ? c->pool_limit : POOL_PAGES;
    *slot = 0;
    tlbi_va(view_asid(view), va);
    /* Leave the normal fault path its emergency reserve. */
    if (pool_next + 32 >= limit && pool_free_count < 32) return;
    u32 idx = pool_alloc(view, 0, ~0ULL, va);
    desc[idx].parent = slot;
    u64 *child = pool_page(idx);
    u64 base = bm_pa_to_gpa(old & PTE_ADDR);
    for (u32 i = 0; i < 512; ++i) {
        u64 g = base + ((u64)i << 12);
        u64 leaf = (old | PTE_VALID) + ((u64)i << 12);
        u32 node = (g == (tracked & ~4095ULL) || (page_info[g >> 12] & (PI_PT | PI_CODE)))
                     ? 0 : rmap_node_alloc_try();
        if (node) rmap_insert_node(g, child + i, node);
        else leaf |= AP_RO;
        child[i] = leaf;
    }
    __atomic_store_n(slot, VA_TO_IPA((u64)child) | PTE_VALID, __ATOMIC_RELEASE);
}
