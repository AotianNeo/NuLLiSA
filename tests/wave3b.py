"""Exercise production function bodies with instrumented MMIO and mocked IRQs."""
from pathlib import Path
import subprocess as sp
def fn(path,name):
    s=Path(path).read_text()
    i=s.index(name+'(')
    return s[s.rfind('\n',0,i)+1:s.index('\n}',i)+2]
k='kmod/chimeravm_el1_main.c'
e='vmm/bm_e1000_pt.c'
s='vmm/bm_svga3_pt.c'
code='''
#include <assert.h>
#include <pthread.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdatomic.h>
#include "chimeravm_el1.h"
typedef uint8_t u8;
typedef uint32_t u32;
#define smp_load_acquire(p) __atomic_load_n(p,__ATOMIC_ACQUIRE)
typedef struct {uint64_t base,wb; unsigned sync,tail;} Ring;
static struct {Ring ring[4];unsigned errors;} n;
enum {ICR=192, ITR=196, HEAD=16, WB=56, STATUS=8};
static unsigned reads,syncs,pending;
static int irq_op(int op){return 0;}
static void sync_all(void){syncs++;}
static unsigned rd(unsigned off){reads++;return off;}
static pthread_mutex_t g_cb_lock=PTHREAD_MUTEX_INITIALIZER,g_irq_lock=PTHREAD_MUTEX_INITIALIZER;
static uint64_t g_cb_active_mask;
static bool sync_completed_cbs_locked(void){return false;}
static unsigned g_irq_status_latch,g_guest_irq_mask=1,g_irq_sample,g_irq_reassert,g_irq_th_run=1;
static _Atomic uint64_t irq_read_max_us;
static uint64_t clock_us(void){return 1;}
#define record_max(a,b) ((void)0)
static bool poll_irq_locked(void){return false;}
static void svga_notify_irq(void){}
#include "bm_svga_port.h"
static BmSvgaState dev, *svga_state=&dev;
'''
for path,name in [(k,'hlt_irq'),(e,'ack'),(e,'queue'),(e,'read_reg'),(s,'guest_irq_enter'),(s,'guest_irq_leave'),(s,'latch_irq_held'),(s,'latch_irq_locked'),(s,'read_irq_status')]:
    code+=fn(path,name)+'\n'
code+='''
int main(void){
    u32 ctx[2048]={0};ctx[CH_CTX_OFF_APIC_IRR/4+5]=1;
    assert(!hlt_irq((u8*)ctx));
    ctx[CH_CTX_OFF_HOST_IRR/4]=1;
    assert(hlt_irq((u8*)ctx));
    assert(read_reg(ICR)==ICR && reads==1 && syncs==0);
    pending=1;read_reg(ICR);assert(reads==3 && syncs==1 && !pending);
    pthread_mutex_lock(&g_cb_lock);
    assert(latch_irq_locked(1)&&read_irq_status()==1);
    latch_irq_locked(1);assert(g_irq_reassert==1);
    pthread_mutex_unlock(&g_cb_lock);
}
'''
Path('/tmp/w3b.c').write_text(code)
sp.run('clang -Ikmod /tmp/w3b.c -o /tmp/irqtest'.split(),check=True)
sp.run(['/tmp/irqtest'],timeout=3,check=True)
print('masked IRR, host wake, idle/busy ICR, IRQ lock and reassert PASS')
