/* GRUB places its heap at fixed high addresses. Keep the holes below
 * those allocations visible to GetMemoryMap and usable by AllocatePool. */
static uint64_t optical_allocate(int kind, uint32_t type, uint64_t pages, uint64_t *address) {
    if (!pages || pages > X64_ALLOC_END / 4096 || kind < 0 || kind > 2)
        return XEFI_INVALID_PARAMETER;
    if (g_seg_cnt >= MAX_SEGS) return XEFI_OUT_OF_RESOURCES;
    uint64_t bytes = pages * 4096;
    uint64_t pos = kind == 2 ? *address : X64_ALLOC_BASE;
    uint64_t end = X64_ALLOC_END;
    if (kind == 1 && *address < end) end = *address + 1;
    if (kind == 2) {
        if (pos & 4095) return XEFI_INVALID_PARAMETER;
        if (pos >= 0x20000 && pos < 0x90000) end = 0x90000;
        else if (pos >= 0x200000 && pos < X64_IMAGE_BASE) end = X64_IMAGE_BASE;
        else if (pos < X64_ALLOC_BASE) return XEFI_OUT_OF_RESOURCES;
    }
    int i = 0;
    for (; i < g_seg_cnt; i++) {
        MemSeg s = g_segs[i];
        if (pos <= s.base && bytes <= s.base - pos) break;
        if (pos < s.base + s.pages * 4096) {
            if (kind == 2) return XEFI_OUT_OF_RESOURCES;
            pos = s.base + s.pages * 4096;
        }
    }
    if (pos > end || bytes > end - pos) return XEFI_OUT_OF_RESOURCES;
    memmove(g_segs+i+1, g_segs+i, (g_seg_cnt-i)*sizeof(MemSeg));
    g_segs[i] = (MemSeg){pos, pages, type, 1};
    g_seg_cnt++;
    g_map_key++;
    *address = pos;
    return XEFI_SUCCESS;
}

static uint64_t optical_release(uint64_t base, uint64_t pages) {
    for (int i = 0; i < g_seg_cnt; i++) {
        if (g_segs[i].base != base || (pages && g_segs[i].pages != pages)) continue;
        g_seg_cnt--;
        memmove(g_segs+i, g_segs+i+1, (g_seg_cnt-i)*sizeof(MemSeg));
        g_map_key++;
        return XEFI_SUCCESS;
    }
    return XEFI_NOT_FOUND;
}

static int optical_map(XMemDesc *out, int count) {
    XMemDesc original[16];
    memcpy(original, out, count * sizeof(*out));
    int n = 0;
    for (int i = 0; i < count; i++) {
        XMemDesc d = original[i];
        if (d.type == 7) {
            uint64_t end = d.phys + d.pages * 4096;
            for (int j = 0; j < g_seg_cnt; j++) {
                MemSeg s = g_segs[j];
                if (s.base < d.phys || s.base >= end) continue;
                if (s.base > d.phys)
                    out[n++] = (XMemDesc){7,0,d.phys,0,(s.base-d.phys)/4096,15};
                if (n && out[n-1].type == s.type && out[n-1].phys + out[n-1].pages*4096 == s.base)
                    out[n-1].pages += s.pages;
                else out[n++] = (XMemDesc){s.type,0,s.base,0,s.pages,15};
                d.phys = s.base + s.pages * 4096;
                d.pages = (end - d.phys)/4096;
            }
        }
        if (d.pages) out[n++] = d;
    }
    return n;
}
