// Runtime buffers may cross non-contiguous pages after SetVirtualAddressMap.
static bool var_copy(EngineCtx *ctx, uint64_t addr, void *buf, size_t len, bool out) {
    while (len) {
        size_t n = 4096 - (addr & 4095);
        if (n > len)
            n = len;
        uint8_t *p = rt_ptr(ctx, addr);
        if (!p || !bm_span((size_t)(p - g_ram),n,g_ram_size))
            return false;
        if (out)
            memcpy(p, buf, n);
        else
            memcpy(buf, p, n);
        addr += n;
        buf = (uint8_t *)buf + n;
        len -= n;
    }
    return true;
}
#define GET(addr, x) var_copy(ctx, addr, &(x), sizeof(x), false)
#define PUT(addr, x) var_copy(ctx, addr, &(x), sizeof(x), true)
static uint64_t variable_service(EngineCtx *ctx, uint32_t id, uint64_t a, uint64_t b, uint64_t c,
                                 uint64_t d) {
    if (id == SVC_RT_QUERY_VAR_INFO) {
        if (!(a & 2) || (g_ebs_done && !(a & 4)) || !b || !c || !d)
            return XEFI_INVALID_PARAMETER;
        if (a & ~7ULL)
            return XEFI_UNSUPPORTED;
        uint64_t max = (a & 1) ? NV_LIMIT - sizeof(NvHeader) : SLOTS * MAX_DATA, remaining = max,
                 limit = MAX_DATA;
        int free_slots = 0;
        for (int i = 0; i < SLOTS; i++) {
            EfiVar *v = &g_vars[i];
            if (!v->attr)
                free_slots++;
            else if ((v->attr & 1) == (a & 1)) {
                unsigned bytes = (a & 1) ? entry_bytes(v) : MAX_DATA;
                remaining = bytes > remaining ? 0 : remaining - bytes;
            }
        }
        if (remaining > (unsigned)free_slots * MAX_DATA)
            remaining = free_slots * MAX_DATA;
        return PUT(b, max) && PUT(c, remaining) && PUT(d, limit) ? 0 : XEFI_INVALID_PARAMETER;
    }
    bool next = id == SVC_RT_GET_NEXT_VAR;
    char16_t name[NAME_UNITS];
    XGuid guid;
    uint64_t size = sizeof name;
    if (!GET(next ? c : b, guid) || (next && !GET(a, size)))
        return XEFI_INVALID_PARAMETER;
    for (unsigned i = 0;; i++) {
        if (i >= NAME_UNITS || 2 * i + 2 > size || !GET((next ? b : a) + 2 * i, name[i]))
            return XEFI_INVALID_PARAMETER;
        if (!name[i])
            break;
    }
    EfiVar *v = lookup(name, &guid);
    if (next) {
        if (*name && (!v || (g_ebs_done && !(v->attr & 4))))
            return XEFI_INVALID_PARAMETER;
        for (int i = v ? v - g_vars + 1 : 0; i < SLOTS; i++) {
            v = &g_vars[i];
            if (!v->attr || (g_ebs_done && !(v->attr & 4)))
                continue;
            uint64_t bytes = (ulen(v->name) + 1) * 2;
            if (!PUT(a, bytes))
                return XEFI_INVALID_PARAMETER;
            if (bytes > size)
                return XEFI_BUFFER_TOO_SMALL;
            return PUT(c, v->guid) && var_copy(ctx, b, v->name, bytes, true) ? 0
                                                                             : XEFI_INVALID_PARAMETER;
        }
        return XEFI_NOT_FOUND;
    }
    uint64_t data = 0;
    if (!var_copy(ctx, ctx->x[4] + 0x28, &data, sizeof data, false))
        return XEFI_INVALID_PARAMETER;
    if (id == SVC_RT_SET_VAR) {
        uint8_t tmp[MAX_DATA];
        if (c && d > sizeof tmp)
            return XEFI_OUT_OF_RESOURCES;
        if (c && d && !var_copy(ctx, data, tmp, d, false))
            return XEFI_INVALID_PARAMETER;
        return set_var(name, &guid, c, tmp, d, false);
    }
    if (!*name || !GET(d, size))
        return XEFI_INVALID_PARAMETER;
    if (!v || (g_ebs_done && !(v->attr & 4)))
        return XEFI_NOT_FOUND;
    uint64_t bytes = v->size;
    if (!PUT(d, bytes) || (c && !PUT(c, v->attr)))
        return XEFI_INVALID_PARAMETER;
    if (size < bytes)
        return XEFI_BUFFER_TOO_SMALL;
    return var_copy(ctx, data, v->data, bytes, true) ? 0 : XEFI_INVALID_PARAMETER;
}
#undef GET
#undef PUT
