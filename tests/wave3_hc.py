"""Compile production handlers with simulated register, guest RAM and wake interfaces."""
from pathlib import Path
import subprocess
m=Path('vendor_hh/Monitor/monitor.c').read_text()
k=Path('kmod/chimeravm_el1_main.c').read_text()
def part(a,b,source=m):
    i=source.index(a)
    return source[i:source.index(b,i)]
def fn(a,source=m):
    return part(a,'\n}',source)+'\n}\n'
src='''
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "chimeravm_el1.h"
#include "engine_abi.h"
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef struct {u64 config,count,exp_ns,deadline_cnt;} HvFastStimer;
static struct {u32 lazy_eoi_vec,rs_epoch; bool nmi_active,shadow_stepping,tf_stepping,tf_armed,tf_just_set; u64 shadow_step_rip; HvFastStimer stimer[4];u64 pending_timer[4],syn_ctl,syn_msg,sint[16];u32 auto_eoi[8];} cpu,*me=&cpu;
static EngineCtx cpus[8],*c=cpus,*c0=cpus;
static u64 mem[512];
static u8 page_info[1];
static unsigned kicks,flushes;
#define cpu_index() 0
#define PRIV(x) ((u8 *)cpus+(((x)-OFF_CTX)/CTX_SLOT)*sizeof(EngineCtx))
#define RAM(x) ((void *)((u8 *)mem+(x)))
#define is_ram(x) ((x)<4096)
#define hv_active() true
#define apic_host_irr_any() false
#define hostcall(x) (kicks++)
#define tlbi_all() (flushes++)
#define mon_lock()
#define mon_unlock()
#define notes_drain()
#define hv_vm_ns_now() 1200ULL
#define hybrid_fast_irr_prio_raise(a,b)
static void apic_set_irr(unsigned v){c->apic_irr[v/32]|=1u<<(v%32);}
'''+part('#define HV_FEAT_VP_RUNTIME','typedef struct {\n    u32 tsc_sequence')+'''
static HvSharedBlock block;
#define hv_blk (&block)
'''+fn('static inline u32 apic_highest(')+fn('static u32 apic_ppr(')+fn('static void lazy_sync(bool cancel) {')+fn('static void lazy_offer(u32 vec) {')+fn('static inline u64 hv_ns_to_deadline_cnt(')+fn('static inline u64 hv_stimer_earliest_deadline(')+fn('static void synic_retry(')+fn('static void hv_stimer_deliver_local(')+'''
// Drive the production exit path with IF closed and a synthetic PC map.
static bool mapped, boundary, stepping, event_delivered;
static unsigned rs_epoch_shared;
#define RF_IF (1u<<9)
#define stack_check()
#define reset_my_return_stacks()
#define step_off() (stepping=false)
#define step_on() (stepping=true)
#define pt_step_slot 0
#define sync_host_irq(x) assert(0)
#define zap_why dummy_reason
static int dummy_reason;
#define KILL_DEVICE_MOVED 0
#define shadow_drop_all() assert(0)
#define apic_merge_host() assert(0)
#define apic_ready_vector() 0
#define find_block(x) ((BlockEntry*)0)
#define rip_of_pc(pc,e,f) (*(e)=boundary,*(f)=mapped,1)
#define t2_sync_on_trap() false
#define fex_unspill_state()
#define x87_flush_fast_cache()
#define host_resync()
#define translate_here(...) 0
#define deliver(...) assert(0)
#define irq_deliver_now(...) assert(0)
'''+fn('static void exit_check(bool after_sync_progress, bool refresh_host_irq) {')+'''
#undef apic_ready_vector
static void eoi(void) {
 switch (0xB0) {
'''+part('        case 0xB0: { // EOI','        case 0xD0:')+'''
 }
}
static u64 hc(u64 ctrl,u64 input,u64 mask) {
 bool leg32=false;
 c->x[1]=ctrl;c->x[2]=input;c->x[8]=mask;
'''+part('    u64 in_ctrl = leg32','            case HVCALL_NOTIFY_LONG_SPIN_WAIT:')+part('            case HVCALL_FLUSH_VIRTUAL_ADDRESS_SPACE:', '            default:')+'''
 }}
 return result;
}
#include "bm_svga_port.h"
static unsigned rcu_depth;
#define __iomem
#define rcu_read_lock() (++rcu_depth)
#define rcu_read_unlock() (--rcu_depth)
#define rcu_dereference(x) (x)
#define readl(x) (assert(rcu_depth==1),*(const u32 *)(x))
#define writel(v,x) (assert(rcu_depth==1),*(u32 *)(x)=(u32)(v))
#define BIT(n) (1U << (n))
static inline unsigned __ffs(unsigned long x) { return (unsigned)__builtin_ctzl(x); }
#define WRITE_ONCE(x,v) ((x)=(v))
typedef struct { int64_t counter; } atomic64_t;
static inline void atomic64_inc(atomic64_t *v) { v->counter++; }
struct chimera_dev {bool ready;u8 *priv_va;struct {void *fast_bar0;void *fast_bar5;} irq_slots[2];} dev;
#define CH_OFF_MON_DATA 0
#define READ_ONCE(x) (x)
#define smp_load_acquire(x) (*(x))
#define smp_store_release(x,y) (*(x)=(y))
#define ARRAY_SIZE(x) (sizeof(x)/sizeof((x)[0]))
#define min_t(t,a,b) ((a)<(b)?(a):(b))
#define arch_timer_read_cntvct_el0() 3
#define signal_pending(x) 0
#define fast_ipi(d,q,c,m) ((m)==3)
'''+fn('static bool fast_call(',k)+'''
static struct chimera_hlt_fast hlt;
#define hlt_ctrl(d) (&hlt)
#define spill_monitor_fp(d,cs)
#define kernel_neon_end()
#define kernel_neon_begin()
#define cond_resched()
static bool try_yield(struct chimera_dev *d,u8 *ctx_k) {
 struct chimera_run r={0};u64 exit_code=CH_HC_YIELD;
 for (;;) {
'''+part('            if (exit_code == CH_HC_YIELD)', '            if (exit_code == CH_HC_HLT)',k).replace('continue;','return true;')+'''
 }
 return false;
}
int main(void){
 static _Alignas(8) u8 data[CH_TABLE_OFF+sizeof(struct chimera_fast_tables)];
 dev=(struct chimera_dev){true,data};
 struct chimera_fast_tables *t=(void*)(data+CH_TABLE_OFF);
 t->magic=CH_TABLE_MAGIC;t->count=1;t->cpuid[0].leaf=1;
 hlt.park_req=1;
 assert(try_yield(&dev,(void*)c) && c->stop_requested && t->stat[0].yld==1);
 #define run(code) fast_call(&dev,NULL,(void*)c,5,code)
 c->req_a[0]=1;assert(run(CH_HC_CPUID)&&c->req_r[1]==5u<<24);
 c->req_a[0]=3;assert(!run(CH_HC_CPUID)&&run(CH_HC_IPI));
 c->req_a[1]=1;assert(!run(CH_HC_IPI));
 c->req_a[0]=16;assert(!run(CH_HC_RDMSR));
 t->valid[16]=1;t->msr[16]=10;assert(run(CH_HC_RDMSR)&&c->req_r[0]==115);
 BmSvgaSelector *box=(void *)(data+BM_SELECTOR_OFF);
 box->enabled=BM_SELECTOR_MAGIC;
 u32 bar[128]={0}; bar[4]=8192;
 c->req_a[0]=BM_SELECTOR_PORT+1;c->req_a[1]=4;c->req_a[2]=0;
 bm_selector_set(box,5,4);
 assert(!run(CH_HC_PORT) && !rcu_depth && box->slot[5].pending);
 dev.irq_slots[1].fast_bar0=bar;
 assert(run(CH_HC_PORT) && !rcu_depth && c->req_r[0]==8192 && !box->slot[5].pending);
 assert(!run(CH_HC_PORT));
 bm_selector_set(box,5,82);assert(!run(CH_HC_PORT));
 bm_selector_set(box,5,22);assert(!run(CH_HC_PORT));
 bm_selector_set(box,5,4);c->req_a[2]=1;assert(!run(CH_HC_PORT));
 c->req_a[2]=0;box->enabled=0;assert(!run(CH_HC_PORT));
 puts("SVGA3 BAR reads, teardown and virtualized register exclusion PASS");
 c->vcpu_count=8;
 assert(!hc(0x1000b,65,3)&&cpus[1].apic_host_irr[2]==2&&c->apic_irr[2]==2&&kicks==1);
 assert(hc(11,1,0)==4&&hc(0x1000b,15,2)==5);
 mem[0]=70;mem[1]=0;mem[2]=1;mem[3]=128;
 assert(!hc(0x20015,0,0)&&cpus[7].apic_host_irr[2]==64);
 mem[1]=1;mem[2]=0;assert(!hc(21,0,0)&&cpus[6].apic_host_irr[2]==64);
 assert(!hc(2,0,0)&&!hc(19,0,0));
 assert(hc((2ULL<<32)|3,0,0)==2ULL<<32&&hc((1ULL<<32)|20,0,0)==1ULL<<32);
 assert(flushes==4&&hc(3,0,0)==3);
 c->apic_irr[2]=0;block.cpu[0].apic_assist_msr=1;c->apic_isr[2]=2;
 lazy_offer(65);
 u32 loaded=mem[0];assert(loaded==1);
 apic_set_irr(64);
 mapped=true;
 exit_check(false,false); // IRQ after LDR
 assert(stepping && mem[0]==1 && me->lazy_eoi_vec==65 && c->apic_isr[2]==2);
 exit_check(false,false); // after AND
 assert(stepping && mem[0]==1 && me->lazy_eoi_vec==65);
 mem[0]=loaded & ~1u;
 boundary=true;
 exit_check(false,false);
 assert(!stepping && !me->lazy_eoi_vec && !c->apic_isr[2]);
 c->apic_irr[2]=0;c->apic_isr[2]=2;lazy_offer(65);apic_set_irr(64);
 mapped=false;
 exit_check(false,false);
 assert(!stepping && mem[0]==1 && me->lazy_eoi_vec==65);
 mapped=true;
 exit_check(false,false);
 assert(!stepping && !mem[0] && !me->lazy_eoi_vec && c->apic_isr[2]==2);
 c->apic_irr[2]=0;
 c->apic_isr[2]=2;lazy_offer(65);lazy_sync(true);assert(!mem[0]&&c->apic_isr[2]==2&&!me->lazy_eoi_vec);
 c->apic_tmr[2]=2;lazy_offer(65);assert(!mem[0]);
 c->apic_tmr[2]=0;lazy_offer(65);eoi();assert(!mem[0]&&!c->apic_isr[2]);
 // BSP stall replay. The interrupt in service must block the whole
 // pending set until an explicit EOI, then E1 is eligible again.
 c->apic_tpr=0;
 for(u32 v=0xd0;v<=0xff;v++){
  c->apic_isr[v/32]=1u<<(v%32);
  lazy_offer(v);
  assert(!mem[0]&&!me->lazy_eoi_vec);
  if(v==0xe1){
   apic_set_irr(47);apic_set_irr(80);apic_set_irr(112);apic_set_irr(209);apic_set_irr(225);
   assert(apic_ppr()==0xe0 && apic_highest(c->apic_irr)==225);
  }
  eoi();
  assert(!apic_ppr());
  if(v==0xe1){
   assert(apic_highest(c->apic_irr)==225);
   memset(c->apic_irr,0,sizeof c->apic_irr);
  }
 }
 HvFastStimer *st=me->stimer;st->deadline_cnt=hv_ns_to_deadline_cnt(1000,0,100);
 assert(hv_stimer_earliest_deadline()==125);
 st->config=4097|(67<<4);hv_stimer_deliver_local(st,1000,125);
 assert(c->apic_irr[2]==8&&!hv_stimer_earliest_deadline()&&block.cpu[0].stat_stimer_fire==1);
 me->syn_ctl=me->syn_msg=1;me->sint[3]=0xd1;
 st->config=0x30009;st->exp_ns=1000;
 hv_stimer_deliver_local(st,1200,128);
 assert(mem[96]==(24ULL<<32|0x80000010)&&mem[99]==10&&mem[100]==12);
 assert(c->apic_irr[6]==(1u<<17)&&block.cpu[0].stat_timer_message==1);
 me->pending_timer[0]=14;synic_retry();
 assert(mem[99]==10&&me->pending_timer[0]==14&&(mem[96]&(1ULL<<40)));
 mem[96]=0;synic_retry();
 assert(mem[99]==14&&!me->pending_timer[0]);
 puts("kernel calls, cluster IPI, VP sets, flushes, lazy EOI, STIMER PASS");
}
'''
Path('/tmp/w3.c').write_text(src)
subprocess.run(['clang','-O2','-Ikmod','-Ivendor_hh/CEngine/include','/tmp/w3.c','-o','/tmp/w3'],check=True)
subprocess.run(['/tmp/w3'],check=True)
