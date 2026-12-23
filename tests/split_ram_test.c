#include <assert.h>
#define BM_DMA_DEVICE "TEST"
#include "../vmm/bm_dma_trace.h"
int main(void) {
    bm_addr low = BM_LOW_RAM_LIMIT, high = 4608ULL << 20;
    bm_addr top = bm_top(8192ULL << 20), pa = 0x140000000ULL;
    assert(top == 0x220000000ULL && bm_top(low)==low);
    assert(bm_gpa_to_ram_off(low-4096,low,high)==0xdffff000);
    assert(bm_gpa_range_contiguous_len(low-4096,8192,low,high)==4096);
    assert(!bm_span(low-4096,8192,top));
    assert(!bm_span(0xfffff000,8192,top));
    assert(!bm_span(~0ULL-1,8,top));
    assert(!bm_span(BM_HIGH_RAM_BASE,1,low));
    assert(!bm_span(top-4096,4097,top));
    assert(bm_span(0x21ffff000ULL,4096,top));
    assert(bm_gpa_to_ram_off(low,low,high)==~0ULL);
    assert(bm_gpa_to_ram_off(BM_HIGH_RAM_BASE,low,high)==low);
    /* All four drivers call device_dma. SVGA3 uses page numbers. */
    assert(device_dma(0x100000ULL<<12,pa,top)>>12 == (pa+low)>>12);
    assert(device_dma(0x100000080ULL,pa,top)==pa+low+128);
    assert(device_dma(top-16,pa,top)==pa+(8ULL<<30)-16);
    assert(device_dma(low,pa,top)==0 && device_dma(top,pa,top)==0);
    assert(device_dma(0x400000000ULL,pa,bm_top(16ULL<<30))==pa+0x3e0000000ULL);
    puts("split RAM PASS");
}
