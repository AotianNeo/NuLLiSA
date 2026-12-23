#include "bm_pc.c"
#include "linux_power.h"
#include <assert.h>

int main(void) {
    const uint64_t route=0x8059;
    g_ioapic_redir[9]=route;
    bm_pc_supply(mock_supply("ac=1,state=2"));
    bm_pc_port_write(0x620,4,~0u);
    bm_pc_port_write(0x624,1,1);
    bm_pc_supply(mock_supply("ac=0,cap=72,state=1,rate=12000,volt=11400,full=50000,design=52000"));
    assert(bm_pc_port_read(0x630,1)==3 && !bm_pc_port_read(0x631,1));
    assert(bm_pc_port_read(0x632,1)==1 && bm_pc_port_read(0x634,4)==12000);
    assert(bm_pc_port_read(0x638,4)==36000 && bm_pc_port_read(0x63c,4)==11400);
    assert(bm_pc_port_read(0x640,4)==52000 && bm_pc_port_read(0x644,4)==50000);
    assert(bm_pc_port_read(0x648,4)==11400 && bm_pc_port_read(0x620,4)==1);
    uint64_t out=0;
    assert(bm_pc_poll_irq_devs(true,0,&out)==0x59 && out==route);
    bm_pc_port_write(0x620,1,1);
    assert(!bm_pc_poll_irq_devs(true,0,&out));
    bm_pc_port_write(0x603,1,1);
    bm_pc_button(false);
    assert(bm_pc_port_read(0x600,2)==256);
    assert(bm_pc_poll_irq_devs(true,0,&out)==0x59);
    bm_pc_port_write(0x601,1,1);
    assert(!bm_pc_port_read(0x600,2) && !bm_pc_poll_irq_devs(true,0,&out));
    puts("CPWR, GPE, SCI, power button PASS");
}

bool bm_ide_enabled(void) { return false; }
bool bm_bios_vga_enabled(void) { return false; }
bool bm_ide_io(uint16_t p,int n,bool w,uint32_t *v) {
    (void)p; (void)n; (void)w; (void)v; abort();
}
bool bm_bios_vga_io(uint16_t p,int n,bool w,uint32_t *v) { return bm_ide_io(p,n,w,v); }
uint32_t bm_ide_irq_mask(void) { return 0; }
void bm_ide_ack_edge(int i) { (void)i; abort(); }
void bm_engine_request_s3(void) { abort(); }
bool bm_host_ahci_flush(int i) { (void)i; abort(); }
void bm_host_system_reset(bool off) { (void)off; abort(); }
void fb_console_put_hex(uint64_t v) { (void)v; abort(); }
void fb_console_putc(char v) { (void)v; abort(); }
void fb_console_puts(const char *v) { (void)v; abort(); }
