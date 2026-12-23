#include <assert.h>
#include "../vmm/bm_uhci.c"

uint64_t bm_pc_cntvct(void) { return 0; }
uint64_t bm_pc_cntfrq(void) { return 1000000; }

int main(void) {
    static uint32_t ram[4096];
    uint8_t cfg[34];
    assert(build_cfg_desc(cfg) == 34 && cfg[33] == 1);
    bm_uhci_init((void *)ram, sizeof ram);
    g_dev_cfg = 1;
    bm_uhci_mouse_abs(0, 1, 1, 0);
    bm_uhci_mouse_abs(0, 2, 2, 0);
    bm_uhci_mouse_abs(1, 3, 3, 0);
    bm_uhci_mouse_abs(1, 4, 4, 0);
    bm_uhci_mouse_abs(1, 5, 5, -1);
    bm_uhci_mouse_abs(0, 6, 6, 0);
    assert(g_rep_t == 5 && g_rep_q[0].x == 2 && g_rep_q[1].x == 3);
    assert(g_rep_q[1].btns && g_rep_q[2].x == 4 && g_rep_q[3].wheel == -1);
    assert(!g_rep_q[4].btns && g_rep_q[4].x == 6);
    usb_dev_reset();
    g_dev_cfg = g_usbcmd = 1;
    g_usbintr = g_portsc[0] = 4;
    g_flbase = 4096;
    uint32_t *frames = ram + 1024, *qh = ram + 2048, *td = qh + 4;
    for (int i = 0; i < 7; i++) frames[i] = 1;
    frames[7] = 0x2002;
    qh[0] = td[0] = 1;
    qh[1] = 0x2010;
    td[1] = 3U << 23;
    td[2] = 0x8069 | (5U << 21);
    td[3] = 0x2100;
    assert(bm_uhci_mouse_abs(1, 123, 456, 0));
    assert(bm_uhci_irq_pending() && qh[1] == 1 && !(td[1] & (1U << 23)));
    uint8_t *packet = g_ram + td[3];
    assert(packet[0] == 1 && packet[1] == 123 && packet[3] == 200 && packet[4] == 1);
    bm_uhci_mouse_abs(0, 7, 8, 1);
    td[1] = 3U << 23;
    qh[1] = 0x2010;
    bm_uhci_io_write((g_bar4 & ~31U) + 2, 2, 1);
    assert(packet[5] == 1 && bm_uhci_irq_pending() && g_rep_h == g_rep_t);
    uint16_t sts = (g_bar4 & ~31U) + 2;
    pthread_mutex_lock(&g_uhci_mu);
    assert(bm_uhci_io_read(sts,2) & 1);
    assert(bm_uhci_io_read(sts,1) & 1);
    assert(!bm_uhci_io_read(sts+1,1));
    pthread_mutex_unlock(&g_uhci_mu);
    bm_uhci_io_write(sts,2,1);
    assert(!(bm_uhci_io_read(sts,2) & 1) && !bm_uhci_irq_pending());
    bm_uhci_io_write(sts-2,2,2);
    assert(bm_uhci_io_read(sts,2)==0x20);
    puts("UHCI latency PASS");
}
