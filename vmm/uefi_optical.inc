/* General hole-preserving UEFI page & pool allocator.
 * GRUB2 / Ventoy / EDK2 Shell place fixed high allocations (e.g. GRUB's heap
 * near the top of low RAM). Keeping holes below those allocations visible to
 * GetMemoryMap and reusable by AllocatePages/AllocatePool prevents OOM. */
static uint64_t optical_alloc_range(uint64_t start, uint64_t end, uint32_t type,
                                    uint64_t pages, bool exact, uint64_t *address) {
    uint64_t bytes = pages * 4096ULL;
    if (start >= end || bytes > end - start) return XEFI_OUT_OF_RESOURCES;
    uint64_t pos = start;
    int i = 0;
    for (; i < g_seg_cnt; i++) {
        MemSeg s = g_segs[i];
        if (pos <= s.base && bytes <= s.base - pos) break;
        if (pos < s.base + s.pages * 4096ULL) {
            if (exact) return XEFI_OUT_OF_RESOURCES;
            pos = s.base + s.pages * 4096ULL;
        }
    }
    if (pos > end || bytes > end - pos) return XEFI_OUT_OF_RESOURCES;
    memmove(g_segs + i + 1, g_segs + i, (size_t)(g_seg_cnt - i) * sizeof(MemSeg));
    g_segs[i] = (MemSeg){pos, pages, type, 1};
    g_seg_cnt++;
    g_map_key++;
    *address = pos;
    return XEFI_SUCCESS;
}

static uint64_t optical_allocate(int kind, uint32_t type, uint64_t pages, uint64_t *address) {
    uint64_t max_pages = g_ram_size ? (g_ram_size >> 12) : (X64_ALLOC_END >> 12);
    if (!pages || pages > max_pages || kind < 0 || kind > 2) {
        fprintf(stderr, "[UEFI-ALLOC-INVAL] kind=%d type=%u pages=%llu req=0x%llx end=0x%llx\n",
                kind, type, (unsigned long long)pages,
                (unsigned long long)(address ? *address : 0),
                (unsigned long long)X64_ALLOC_END);
        return XEFI_INVALID_PARAMETER;
    }
    if (g_seg_cnt >= MAX_SEGS) {
        fprintf(stderr, "[UEFI-ALLOC-MAXSEGS] segs=%d\n", g_seg_cnt);
        return XEFI_OUT_OF_RESOURCES;
    }
    if (kind == 2 /* AllocateAddress */) {
        uint64_t pos = *address;
        if (pos & 4095ULL) return XEFI_INVALID_PARAMETER;
        uint64_t end = X64_ALLOC_END;
        uint64_t low_min = g_fw_end ? 0x100000ULL : 0x200000ULL;
        uint64_t hi_sz = bm_high(g_ram_size);
        if (pos >= 0x20000ULL && pos < 0x90000ULL) end = 0x90000ULL;
        else if (pos >= low_min && pos < X64_IMAGE_BASE) end = X64_IMAGE_BASE;
        else if (hi_sz && pos >= BM_HIGH_RAM_BASE && pos < BM_HIGH_RAM_BASE + hi_sz)
            end = BM_HIGH_RAM_BASE + hi_sz;
        else if (pos < X64_ALLOC_BASE) {
            static int s_low_log = 0;
            if (s_low_log++ < 8)
                fprintf(stderr, "[UEFI-ALLOC-ADDR-LOW] pos=0x%llx pages=%llu\n", (unsigned long long)pos, (unsigned long long)pages);
            return XEFI_OUT_OF_RESOURCES;
        }
        uint64_t rc = optical_alloc_range(pos, end, type, pages, true, address);
        if (rc != XEFI_SUCCESS) {
            static int s_fail_log = 0;
            if (s_fail_log++ < 12) {
                uint64_t cbase = 0, cend = 0;
                uint32_t ctype = 0;
                for (int k = 0; k < g_seg_cnt; k++) {
                    uint64_t sb = g_segs[k].base, se = sb + g_segs[k].pages * 4096ULL;
                    if (sb < pos + pages * 4096ULL && se > pos) {
                        cbase = sb; cend = se; ctype = g_segs[k].type; break;
                    }
                }
                fprintf(stderr, "[UEFI-ALLOC-ADDR-FAIL] pos=0x%llx pages=%llu end=0x%llx segs=%d conflict=[0x%llx..0x%llx t=%u]\n",
                        (unsigned long long)pos, (unsigned long long)pages, (unsigned long long)end,
                        g_seg_cnt, (unsigned long long)cbase, (unsigned long long)cend, ctype);
            }
        }
        return rc;
    }
    uint64_t limit = X64_ALLOC_END;
    if (kind == 1 /* AllocateMaxAddress */ && *address < limit)
        limit = *address + 1ULL;
    if (limit > X64_ALLOC_BASE) {
        if (optical_alloc_range(X64_ALLOC_BASE, limit, type, pages, false, address) == XEFI_SUCCESS)
            return XEFI_SUCCESS;
    }
    if (kind == 1 /* AllocateMaxAddress */) {
        uint64_t low_min = g_fw_end ? 0x100000ULL : 0x200000ULL;
        uint64_t low_end = limit < X64_IMAGE_BASE ? limit : X64_IMAGE_BASE;
        if (low_end > low_min &&
            optical_alloc_range(low_min, low_end, type, pages, false, address) == XEFI_SUCCESS)
            return XEFI_SUCCESS;
        uint64_t sub1m_end = limit < 0x90000ULL ? limit : 0x90000ULL;
        if (sub1m_end > 0x30000ULL &&
            optical_alloc_range(0x30000ULL, sub1m_end, type, pages, false, address) == XEFI_SUCCESS)
            return XEFI_SUCCESS;
    }
    static int s_af_log = 0;
    if (s_af_log++ < 12)
        fprintf(stderr, "[UEFI-ALLOC-FAIL] kind=%d type=%u pages=%llu req=0x%llx end=0x%llx segs=%d\n",
                kind, type, (unsigned long long)pages,
                (unsigned long long)(address ? *address : 0),
                (unsigned long long)X64_ALLOC_END, g_seg_cnt);
    return XEFI_OUT_OF_RESOURCES;
}

static uint64_t optical_release(uint64_t base, uint64_t pages) {
    if (!pages) {
        /* Exact-base release used by uefi_pool_free() for large page-backed pool allocations */
        for (int i = 0; i < g_seg_cnt; i++) {
            if (g_segs[i].base != base) continue;
            g_seg_cnt--;
            memmove(g_segs + i, g_segs + i + 1, (size_t)(g_seg_cnt - i) * sizeof(MemSeg));
            g_map_key++;
            return XEFI_SUCCESS;
        }
        return XEFI_NOT_FOUND;
    }
    if (base & 4095ULL) return XEFI_INVALID_PARAMETER;
    uint64_t req_s = base;
    uint64_t req_e = base + pages * 4096ULL;
    if (req_e < req_s) return XEFI_INVALID_PARAMETER;
    int freed = 0;
    for (int i = 0; i < g_seg_cnt; ) {
        uint64_t s_s = g_segs[i].base;
        uint64_t s_e = s_s + g_segs[i].pages * 4096ULL;
        if (s_e <= req_s) { i++; continue; }
        if (s_s >= req_e) break;
        freed = 1;
        if (req_s <= s_s && req_e >= s_e) {
            /* Entire segment covered -> remove */
            g_seg_cnt--;
            memmove(g_segs + i, g_segs + i + 1, (size_t)(g_seg_cnt - i) * sizeof(MemSeg));
            continue;
        } else if (req_s <= s_s && req_e < s_e) {
            /* Trim prefix */
            g_segs[i].base = req_e;
            g_segs[i].pages = (s_e - req_e) >> 12;
            i++;
        } else if (req_s > s_s && req_e >= s_e) {
            /* Trim suffix */
            g_segs[i].pages = (req_s - s_s) >> 12;
            i++;
        } else {
            /* Punch hole in middle -> split into two segments */
            if (g_seg_cnt >= MAX_SEGS) return XEFI_OUT_OF_RESOURCES;
            memmove(g_segs + i + 2, g_segs + i + 1, (size_t)(g_seg_cnt - i - 1) * sizeof(MemSeg));
            g_segs[i + 1] = (MemSeg){req_e, (s_e - req_e) >> 12, g_segs[i].type, g_segs[i].used};
            g_segs[i].pages = (req_s - s_s) >> 12;
            g_seg_cnt++;
            i += 2;
        }
    }
    if (!freed) return XEFI_NOT_FOUND;
    g_map_key++;
    return XEFI_SUCCESS;
}

typedef struct {
    uint64_t base;
    uint32_t used;
    uint32_t cap;
} UefiPoolSlab;
static UefiPoolSlab g_pool_slabs[16];

static void uefi_pool_reset(void) {
    memset(g_pool_slabs, 0, sizeof(g_pool_slabs));
}

static uint64_t uefi_pool_alloc_typed(uint32_t mem_type, uint64_t size) {
    if (!size) size = 8ULL;
    uint64_t aligned = (size + 15ULL) & ~15ULL;
    if (aligned >= 8192ULL) {
        uint64_t pages = (aligned + 4095ULL) >> 12;
        uint64_t addr = 0;
        if (optical_allocate(0, mem_type, pages, &addr) != XEFI_SUCCESS) return 0;
        memset(g_ram + addr, 0, (size_t)aligned);
        return addr;
    }
    uint32_t b = (mem_type < 16U) ? mem_type : 4U;
    UefiPoolSlab *sl = &g_pool_slabs[b];
    if (!sl->base || sl->used + (uint32_t)aligned > sl->cap) {
        uint64_t chunk = 0;
        if (optical_allocate(0, mem_type, 16ULL /* 64 KiB */, &chunk) != XEFI_SUCCESS) return 0;
        sl->base = chunk;
        sl->used = 0;
        sl->cap  = 16U * 4096U;
    }
    uint64_t p = sl->base + sl->used;
    sl->used += (uint32_t)aligned;
    memset(g_ram + p, 0, (size_t)aligned);
    return p;
}

static uint64_t uefi_pool_free(uint64_t ptr) {
    if (!ptr) return XEFI_INVALID_PARAMETER;
    for (int b = 0; b < 16; b++) {
        if (g_pool_slabs[b].base && ptr >= g_pool_slabs[b].base &&
            ptr < g_pool_slabs[b].base + g_pool_slabs[b].cap)
            return XEFI_SUCCESS;
    }
    (void)optical_release(ptr, 0);
    return XEFI_SUCCESS;
}

static int optical_map(XMemDesc *out, int count) {
    XMemDesc original[32];
    if (count > 32) count = 32;
    memcpy(original, out, (size_t)count * sizeof(*out));
    int n = 0;
    for (int i = 0; i < count && n < MAP_CAPACITY - 2; i++) {
        XMemDesc d = original[i];
        if (d.type == 7) {
            uint64_t end = d.phys + d.pages * 4096ULL;
            for (int j = 0; j < g_seg_cnt && n < MAP_CAPACITY - 2; j++) {
                MemSeg s = g_segs[j];
                if (s.base < d.phys || s.base >= end) continue;
                uint64_t attr = (s.type == 5 || s.type == 6) ? 0x800000000000000FULL : 0xFULL;
                if (s.base > d.phys)
                    out[n++] = (XMemDesc){7, 0, d.phys, 0, (s.base - d.phys) / 4096ULL, 0xFULL};
                if (n && out[n - 1].type == s.type && out[n - 1].attr == attr &&
                    out[n - 1].phys + out[n - 1].pages * 4096ULL == s.base)
                    out[n - 1].pages += s.pages;
                else
                    out[n++] = (XMemDesc){s.type, 0, s.base, 0, s.pages, attr};
                d.phys = s.base + s.pages * 4096ULL;
                d.pages = (end > d.phys) ? (end - d.phys) / 4096ULL : 0;
            }
        }
        if (d.pages && n < MAP_CAPACITY) out[n++] = d;
    }
    return n;
}
