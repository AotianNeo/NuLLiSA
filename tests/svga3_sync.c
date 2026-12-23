#include <assert.h>
static void stall_write(unsigned);
#define SVGA_TEST_WRITE(off) stall_write(off)
#include "../vmm/bm_svga3_pt.c"
void bm_pin_worker(unsigned core) { assert(core==5); }
bool bm_msi_enabled(unsigned slot) { assert(slot==5); return false; }
static void wr(unsigned idx, unsigned value) {
    bm_svga3_pt_io_write(0x1000,4,idx);
    bm_svga3_pt_io_write(0x1001,4,value);
}
static unsigned busy_read(void) {
    bm_svga3_pt_io_write(0x1000,4,22);
    return bm_svga3_pt_io_read(0x1001,4);
}
static atomic_uint stalled, target;
static void stall_write(unsigned off) {
    if (target && off == target) {
        stalled = 1;
        while (target) sched_yield();
    }
}
static void *writer(void *unused) {
    (void)unused;
    if (target == SVGA_REG_SYNC) wr(21,1);
    else {
        pthread_mutex_lock(&g_cb_lock);
        hw_w32(SVGA_REG_CMD_LO,1);
        pthread_mutex_unlock(&g_cb_lock);
    }
    return NULL;
}
static void contention(unsigned reg) {
    pthread_t th;
    alarm(5);
    target = reg;
    stalled = 0;
    g_irq_th_run = true;
    g_cb_active_mask = 1;
    assert(!pthread_create(&th,NULL,writer,NULL));
    while (!stalled) sched_yield();
    if (reg == SVGA_REG_SYNC) {
        assert(!pthread_mutex_trylock(&g_cb_lock));
        assert(sync_inflight && g_sync_pending);
        pthread_mutex_unlock(&g_cb_lock);
        assert(busy_read());
    }
    g_irq_status_latch = 4;
    assert(bm_svga3_pt_io_read(0x1008,4)==4);
    bm_svga3_pt_io_write(0x1008,4,4);
    assert(!g_irq_status_latch);
    target = 0;
    pthread_join(th,NULL);
    g_irq_th_run = false;
    g_cb_active_mask = 0;
    alarm(0);
}
int main(void) {
    uint32_t bar[1024]={0}, guest[16]={0}, dma[16]={SVGA_CB_STATUS_COMPLETED,7};
    g_active=true; g_io_base=0x1000; g_bar0=(void*)bar; g_bar0_len=sizeof bar;
    g_ram=(void*)guest; g_ram_size=sizeof guest; g_dma_va=(void*)dma;
    BmSvgaSelector box={.enabled=BM_SELECTOR_MAGIC};
    selector=&box; svga_state=&box.state;
    uint32_t high=0xabc;
    bm_selector_set(&box,0,49);
    assert(bm_selector_io(&box,0,1,true,&high));
    assert(svga_reg_read_off(SVGA_REG_CMD_HI,4)==high && !box.slot[0].pending);
    svga_reg_write_off(SVGA_REG_CMD_HI,4,0x1234);
    bm_selector_set(&box,1,49);
    assert(bm_selector_io(&box,1,1,false,&high) && high==0x1234);
    assert(!bar[49] && !bar[48]);
    selector=NULL; svga_state=&standalone;
    contention(SVGA_REG_SYNC);
    contention(SVGA_REG_CMD_LO);
    /* Do not wait for a descheduled latch owner on the BSP. A retry
     * must still publish both the output header and the cause. */
    alarm(5);
    g_irq_th_run = true;
    g_cb_track[0]=(CbTrack){.active=true,.cb_seq=41};
    g_cb_active_mask=1;
    pthread_mutex_lock(&g_irq_lock);
    bm_svga3_pt_poll();
    assert(g_cb_active_mask==1 && !guest[0] && !guest[1] && !g_irq_status_latch);
    pthread_mutex_unlock(&g_irq_lock);
    bm_svga3_pt_poll();
    assert(!g_cb_active_mask && guest[0]==dma[0] && guest[1]==7);
    assert(g_irq_status_latch==SVGA_IRQFLAG_COMMAND_BUFFER);
    bm_svga3_pt_io_write(0x1008,4,SVGA_IRQFLAG_COMMAND_BUFFER);
    assert(!g_irq_status_latch);
    g_irq_th_run = false;
    alarm(0);
    for (int i=0;i<3;i++) {
        g_cb_track[0]=(CbTrack){.active=true,.no_irq=true,.cb_seq=42};
        g_cb_active_mask=1;
        guest[0]=guest[1]=0;
        if (!i) wr(21,1);
        else {
            bar[22]=i-1;
            bm_svga3_pt_io_write(0x1000,4,22);
            assert(bm_svga3_pt_io_read(0x1001,4)==bar[22]);
        }
        assert(guest[0]==dma[0] && guest[1]==7 && !g_cb_active_mask && !g_irq_status_latch);
    }
    assert(bar[21]==1);
    wr(1023,300); assert(!bar[1023] && g_vsync_hz==240);
    wr(1023,120);
    start_vsync(); wr(33,0x119);
    usleep(50000);
    assert(bar[33]==25 && g_vsync_irqs==1);
    /* CB-only polling must not use a stale physical BUSY value. */
    uint32_t fifo[5]={4096,BM_SVGA2_FIFO_SIZE,4096,4096,0};
    g_fifo=(uint8_t*)fifo;
    mmio_write_locked(g_fifo_gpa+8,4,0x48c);
    assert(!g_warned_fifo_cmd);
    mmio_write_locked(g_fifo_gpa+12,4,0x48c);
    mmio_write_locked(g_fifo_gpa,4,0x48c);
    mmio_write_locked(g_fifo_gpa+4,4,BM_SVGA2_FIFO_SIZE);
    assert(!g_warned_fifo_cmd);
    guest_cb_mode=false;
    wr(21,1);
    uint64_t first_sync=g_sync_generation;
    wr(21,1);
    assert(accept_busy_locked(first_sync,0)==1 && g_sync_pending);
    assert(accept_busy_locked(g_sync_generation,0)==0 && !g_sync_pending);
    unsigned regs[]={21,1,2,3,7};
    for(unsigned i=0;i<5;i++){
        wr(regs[i],1);
        guest_cb_mode=true;
        bar[22]=1;
        assert(busy_read() && busy_read() && g_sync_pending);
        bar[22]=0;
        assert(!busy_read() && !g_sync_pending);
        bar[22]=1;
        assert(!busy_read());
    }
    bar[22]=0;
    dma[0]=guest[0]=0;
    g_cb_track[0]=(CbTrack){.active=true,.no_irq=true,.cb_seq=43};
    g_cb_active_mask=1;
    wr(22,0); bm_svga3_pt_io_write(0x1000,4,22);
    assert(bm_svga3_pt_io_read(0x1001,4)==1 && !guest[0]);
    uint64_t generation=g_sync_generation;
    wr(21,7);
    assert(bar[21]==7 && !g_sync_pending && generation==g_sync_generation);
    for(int i=0;i<128;i++) assert(busy_read()); // physical BUSY reads zero
    usleep(51000);
    // A second completion restarts the timeout even with slot zero busy.
    dma[4]=SVGA_CB_STATUS_COMPLETED;
    g_cb_track[1]=(CbTrack){.active=true,.no_irq=true,.shadow_hdr_off=16,.guest_hdr_gpa=16};
    g_cb_active_mask=3;
    assert(busy_read() && guest[4]==dma[4] && g_cb_active_mask==1);
    assert(busy_read());
    usleep(51000);
    assert(!busy_read() && !guest[0]);
    dma[0]=SVGA_CB_STATUS_COMPLETED;
    bar[22]=1;
    pthread_mutex_lock(&g_cb_lock);
    bm_svga3_pt_io_write(0x1000,4,22);
    assert(bm_svga3_pt_io_read(0x1001,4)==1);
    pthread_mutex_unlock(&g_cb_lock);
    bm_svga3_pt_io_write(0x1000,4,22);
    assert(!bm_svga3_pt_io_read(0x1001,4) && guest[0]==dma[0]);
    mmio_write_locked(g_fifo_gpa+8,4,0x490);
    assert(g_warned_fifo_cmd);
    wr(21,1); assert(g_sync_pending);
    g_fifo=NULL;
    bm_svga3_pt_io_write(0x1000,4,22);
    assert(bm_svga3_pt_io_read(0x1001,4)==1);
    wr(33,25); usleep(20000);
    assert(!g_irq_status_latch && g_vsync_irqs==1);
    /* Simulate a physical event awaiting publication by the ISR worker. */
    bar[SVGA_REG_IRQ_STATUS/4]=SVGA_IRQFLAG_COMMAND_BUFFER;
    g_irq_th_run=true;
    assert(read_irq_status()==0);
    g_irq_th_run=false;
    assert(read_irq_status()==SVGA_IRQFLAG_COMMAND_BUFFER);
    bm_svga3_pt_io_write(0x1008,4,SVGA_IRQFLAG_COMMAND_BUFFER);
    assert(!g_irq_status_latch);
    bm_svga3_pt_suspend();
    puts("svga3_sync PASS");
}
void linux_wake_signal(void) {}
