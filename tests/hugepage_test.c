#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "../kmod/bm_ram_map.h"
typedef uint64_t u64;
typedef uint32_t u32;
enum { PI_PT=2, PI_CODE=1, POOL_PAGES=128, PTE_VALID=3, AP_RO=192 };
#define PTE_ADDR 0xfffffffff000ULL
#define VA_TO_IPA(x) (x)
static struct { u32 pool_limit; } cpu,*c=&cpu;
static struct { u64 *parent; } desc[1];
static unsigned char page_info[0x220000];
static u64 table[512] __attribute__((aligned(4096))), slot, base;
static u32 pool_next,pool_free_count,tlbis,links;
static u64 bm_pa_to_gpa(u64 pa) { assert(pa==bm_dma(base,0x140000000ULL,0x220000000ULL)); return base; }
static u32 view_asid(u32 v) { return v+1; }
static void tlbi_va(u32 asid,u64 va) { assert(!slot && va==base && asid==2); ++tlbis; }
static u32 pool_alloc(u32 view,u32 level,u64 gt,u64 va) {
    assert(tlbis && view==1 && level==0 && gt==~0ULL && va==base);
    return pool_next++;
}
static u64 *pool_page(u32 i) { assert(!i); return table; }
static u32 rmap_node_alloc_try(void) { return ++links; }
static void rmap_insert_node(u64 g,u64 *p,u32 node) {
    assert(!slot && node && p==table+((g-base)>>12));
}
#include "../vendor_hh/Monitor/block2m.h"
int main(void) {
    for (int high=0;high<2;high++) {
        base=high?0x21fe00000ULL:0xdfe00000ULL;
        u64 pa=bm_dma(base,0x140000000ULL,high?0x220000000ULL:BM_LOW_RAM_LIMIT);
        slot=pa|0x741;
        assert((slot&3)==1 && !(pa&0x1fffff));
        page_info[(base>>12)+17]=high?PI_PT:PI_CODE;
        split_tracked_block(&slot,slot,base+17*4096,1,base);
        assert(slot==((u64)table|3) && desc[0].parent==&slot && links==511);
        for (int i=0;i<512;i++) assert(table[i]==((pa+4096*i)|0x743|(i==17?AP_RO:0)));
        slot=0; tlbi_va(2,base);
        memset(table,0,sizeof table);
        pool_next=links=0;
    }
    assert(tlbis==4);
    puts("block fracture and mocked TLBI ordering PASS");
}
