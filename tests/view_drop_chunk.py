"""Compile the monitor's reaper and zap_table with synthetic shadow memory."""
from pathlib import Path
import subprocess
s=Path('vendor_hh/Monitor/monitor.c').read_text()
def part(a,b): return s[s.index(a):s.index(b,s.index(a))]
for guard in ['hinted->valid == 1','views[i].valid == 1 && !views[i].keeper','if (views[d->view].valid != 1 || d->level != lvl','if (views[d->view].valid != 1)']:
 assert guard in s
src=r'''
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <stdio.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define LOCK_REQUIRED() assert(locked)
#define RSR(x) 0
#define MAX_VIEWS 2
#define PRIV_VA 0ULL
#define RAM_ALIAS_VA 0ULL
#define POOL_MARGIN 8
#define POOL_PAGES 300
static int locked=1,evicting,in_zap_table,smp=1;
static struct {u32 level,view,next_mirror,writes; u64 va_base,guest_table;} desc[300];
typedef __typeof__(desc[0]) ShadowDesc;
typedef uint16_t u16;
typedef struct {u32 valid;u64 root0,root1,cr3;u32 cpl;} View;
static View views[2];
static struct {u64 ram_size,hugepages_disabled,pool_limit,stat_pool_reclaim;} cpu={65536},*c=&cpu;
static struct {int lock_depth,lock_site,need_reclaim_drain;} local={1},*me=&local;
static u32 pool_next=300,mirror_head[16],pool_free_count,pool_free_head,view_count=1;
static u64 mem[300][512];
#define pool_page(i) mem[i]
#define pool_index(p) ((u64(*)[512])(p)-mem)
#define is_block_desc(v) false
#define tlbi_all()
#define reset_all_return_stacks()
#define pic_bump_view_epoch_el1(i)
#define pool_drain_all_slabs()
#define KILL_RECLAIM 1
static u32 view_evict(void);
#define keepers_release_stale() false
#define stop(...) assert(0)
int zap_why;
static void zap_table(u32 idx);
''' + part('static u32 dying_head','static void reclaim_drain')+r'''
static void zap_entry(u64 *p,const ShadowDesc *d){
 assert(evicting && views[d->view].valid==2);
 if(d->level)reclaim_push(*p-1);
 *p=0;
}
''' +part('static void zap_table(u32 idx) {','// A guest wrote').replace('        __asm__ volatile("dsb ishst\\n tlbi aside1is, %0\\n dsb ish\\n isb" : : "r"((u64)view_asid(d->view) << 48));','        assert(0);')+part('static void shadow_drop_all(void) {','static View *view_find_locked')+r'''
static int evictions, releases;
static u32 view_evict(void){
 assert(locked && views[0].valid==1 && !dying_head);
 ++evictions;
 views[0].valid=2;
 reclaim_push(0);reclaim_push(1);
 return 0;
}
static void view_build(u32 idx,u64 key,u32 mode){
 assert(!views[idx].valid && !pending_tables[idx]);
 views[idx]=(View){.valid=1,.cr3=key,.cpl=mode};
}
static void mon_lock(void){assert(!locked);locked=1;}
static void mon_unlock(void){assert(locked);locked=0;releases++;}
''' +part('static void reclaim_drain(void) {','static void view_retire(u32 best) {')+part('static View *view_find_locked','// A pinned view')+r'''
int main(void){
 for(int round=0;round<3;round++){
 pool_free_count=pool_free_head=0;
 __builtin_memset(mem,0,sizeof mem);
 views[0].valid=2;
 for(int i=0;i<300;i++){
 int fr=i%13;
 desc[i]=(ShadowDesc){i<2?3:i<4?2:i<6?1:0,0,mirror_head[fr],41,1,fr*4096};
 mirror_head[fr]=i+1;
 if(i>=2)mem[i<6?i-2:4+i%2][i]=i+1;
 if(i>=6)for(int j=0;j<512;j++)mem[i][j]=1;
 }
 reclaim_push(0);reclaim_push(1);
 assert(!pool_reclaim());
 while(dying_head){
 assert(views[0].valid==2);
 shadow_drop_all();
 u32 old=pool_free_count;
 view_reclaim_step(8);
 assert(pool_free_count>old && pool_free_count-old<=8);
 locked=0;
 for(int i=0;i<13;i++)for(u32 n=mirror_head[i];n;n=desc[n-1].next_mirror){
 assert(desc[n-1].guest_table==i*4096);
 assert(views[desc[n-1].view].valid!=1);
 }
 locked=1;
 }
 assert(!views[0].valid && !pending_tables[0] && pool_free_count==300 && pool_reclaim());
 int seen[300]={0},n=0;
 for(u32 k=pool_free_head;k;k=*(u32*)mem[k-1]){assert(k<=300&&!seen[k-1]++);n++;}
 assert(n==300);
 for(int i=0;i<13;i++)assert(!mirror_head[i]);
 }
 view_count=MAX_VIEWS;
 views[1].valid=1;
 views[0].valid=1;
 for(int i=0;i<2;i++){__builtin_memset(mem[i],0,sizeof mem[i]);desc[i].guest_table=~0ULL;}
 pool_free_count-=2;
 pool_free_head=0;
 assert(view_find_locked(42,3)==views);
 assert(locked && evictions==1 && releases>=2 && !dying_head && pool_free_count==300);
 assert(view_find_locked(42,3)==views && evictions==1);
 views[0].valid=2;
 views[1]=(View){.valid=1,.cr3=42,.cpl=3};
 assert(view_find_locked(42,3)==views+1);
 puts("view_drop_chunk PASS");
}
'''
subprocess.run(['clang','-O2','-x','c','-','-o','/tmp/viewdrop'],input=src,text=True,check=True)
subprocess.run(['/tmp/viewdrop'],check=True)
