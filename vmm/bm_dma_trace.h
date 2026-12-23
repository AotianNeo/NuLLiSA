#pragma once
#include "../kmod/bm_ram_map.h"
#include <stdio.h>
static bm_addr device_dma(bm_addr g, bm_addr pa, bm_addr top) {
    static unsigned seen;
    bm_addr out = bm_dma(g, pa, top);
    if (out && g >= BM_HIGH_RAM_BASE && !__atomic_load_n(&seen, __ATOMIC_RELAXED) &&
        !__atomic_exchange_n(&seen, 1, __ATOMIC_RELAXED))
        fprintf(stderr, "[%s-PT] DMA64 gpa=%llx hpa=%llx\n", BM_DMA_DEVICE, g, out);
    return out;
}
