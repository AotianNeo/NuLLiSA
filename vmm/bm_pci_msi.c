#define _GNU_SOURCE 1
#include "bm_pci_msi.h"
#include "linux_compat/linux_pthread_compat.h"
#include <dirent.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <unistd.h>
#include <sched.h>

typedef struct {
    pthread_mutex_t lock;
    uint32_t cfg[9], table[64], pba, nvecs;
    MsiPost post;
    atomic_bool enabled;
    unsigned long long count;
    int guest_cpu;
    unsigned vec;
} Endpoint;
static Endpoint devices[12];

/* IRQ_OP_ENABLE overrides irqaffinity=0 before starting each worker. Restore
 * only lines registered by chimeravm_pt, including after a dynamic claim.
 * The ioctl returns no Linux IRQ number, so match the proc handler directory. */
static void pin_passthrough_irqs(void) {
    DIR *irqs = opendir("/proc/irq");
    if (!irqs) {
        perror("[AFFINITY] /proc/irq");
        return;
    }
    struct dirent *entry;
    while ((entry = readdir(irqs))) {
        unsigned irq;
        char extra;
        if (sscanf(entry->d_name, "%u%c", &irq, &extra) != 1) continue;
        int dir = openat(dirfd(irqs), entry->d_name, O_DIRECTORY | O_RDONLY | O_CLOEXEC);
        if (dir < 0) continue;
        if (faccessat(dir, "chimeravm_pt", F_OK, 0) == 0) {
            int fd = openat(dir, "smp_affinity_list", O_RDWR | O_CLOEXEC);
            char mask[3];
            if (fd < 0) {
                fprintf(stderr, "[AFFINITY] cannot open irq=%u affinity: %s\n", irq, strerror(errno));
            } else if (pread(fd, mask, sizeof mask, 0) != 2 || memcmp(mask, "0\n", 2)) {
                ssize_t written = write(fd, "0\n", 2);
                int err = written < 0 ? errno : written == 2 ? 0 : EIO;
                fprintf(stderr, "[AFFINITY] passthrough irq=%u host_cpu=0 rc=%d\n", irq, err);
            }
            if (fd >= 0) close(fd);
        }
        close(dir);
    }
    closedir(irqs);
}

void bm_pin_worker(unsigned host_hint) {
    /* The device hints are Linux CPU IDs, never guest APIC destinations. */
    int reserve = linux_reserve_cpu0_requested();
    unsigned host = reserve ? 0 : host_hint;
    int rc = linux_pin_host_cpu(host);
    if (rc == EINVAL && host) {
        host = 0;
        rc = linux_pin_host_cpu(host);
    }
    fprintf(stderr,"[AFFINITY] PCI worker host_cpu=%u rc=%d\n", host, rc);
    if (reserve) pin_passthrough_irqs();
}
/* All masks, priorities, cursor positions and results are guest-relative. */
int bm_irq_pick(unsigned mask,const unsigned *tpr,unsigned n,unsigned cursor) {
    int best=-1;
    for(unsigned i=0;i<n;i++){
        unsigned j=(cursor+i)%n;
        if((mask&(1u<<j)) && (best<0 || tpr[j]<tpr[best])) best=j;
    }
    return best;
}
void bm_msi_init(unsigned slot,unsigned next,int bar,MsiPost post) {
    bm_msi_init_n(slot,next,bar,1,post);
}
void bm_msi_init_n(unsigned slot,unsigned next,int bar,unsigned nvecs,MsiPost post){
    if(slot>=12 || !nvecs || nvecs>16)return;
    Endpoint *e=devices+slot;
    e->nvecs=nvecs;
    pthread_mutex_init(&e->lock,NULL);
    e->guest_cpu=-1;
    e->post=post;
    e->cfg[0]=0x01800005 | ((bar>=0 ? 0x98u : next)<<8);
    if(bar>=0){
        e->cfg[6]=0x11|(next<<8)|((nvecs-1)<<16);
        e->cfg[7]=bar;
        e->cfg[8]=bar|0x800;
        for(unsigned i=0;i<nvecs;i++)e->table[4*i+3]=1;
    }
}
bool bm_msi_enabled(unsigned slot){return atomic_load(&devices[slot].enabled);}
static void send_locked(Endpoint *e,bool event,unsigned i){
    bool x=e->cfg[6]>>31;
    uint32_t *msg=x?e->table+4*i:e->cfg+1;
    uint32_t *pending=x?&e->pba:e->cfg+5;
    uint32_t bit=x?1u<<i:1;
    if(!e->post || !e->enabled || (!event && !(*pending&bit)))return;
    if((x && (e->cfg[6]&(1u<<30))) || (msg[3]&1)){
        *pending|=bit;
        return;
    }
    uint32_t addr=msg[0],data=msg[2],mode=(data>>8)&7,vec=data&255;
    if(msg[1] || (addr&0xfff00000)!=0xfee00000 || mode>1 || vec<16 ||
       ((data&0xc000)==0x8000))return;
    uint64_t route=((uint64_t)((addr>>12)&255)<<56)|((addr&4)<<9)|(mode<<8)|vec;
    int guest_cpu=e->post(vec,route);
    if(guest_cpu>=0){e->guest_cpu=guest_cpu;e->vec=vec;e->count++;*pending&=~bit;}
}
bool bm_msi_signal(unsigned slot){return bm_msi_signal_vec(slot,0);}
bool bm_msi_signal_vec(unsigned slot,unsigned i){
    if(slot>=12 || i>=devices[slot].nvecs)return false;
    Endpoint *e=devices+slot;
    pthread_mutex_lock(&e->lock);
    bool on=e->enabled;
    if(on)send_locked(e,true,i);
    pthread_mutex_unlock(&e->lock);
    return on;
}
static bool access_reg(Endpoint *e,unsigned off,unsigned n,bool wr,uint32_t *v,uint32_t *reg,uint32_t writable){
    if((n!=1 && n!=2 && n!=4) || off&(n-1))return false;
    unsigned shift=8*(off&3);
    uint32_t mask=UINT32_MAX>>(32-8*n);
    pthread_mutex_lock(&e->lock);
    if(wr){
        mask=(mask<<shift)&writable;
        *reg=(*reg&~mask)|((*v<<shift)&mask);
        e->enabled=(e->cfg[0]&0x10000) || (e->cfg[6]>>31);
        for(unsigned i=0;i<e->nvecs;i++)send_locked(e,false,i);
    }else *v=(*reg>>shift)&mask;
    pthread_mutex_unlock(&e->lock);
    return true;
}
bool bm_msi_cfg(unsigned slot,unsigned reg,unsigned n,bool wr,uint32_t *v){
    Endpoint *e=devices+slot;
    static const uint32_t rw[]={0x10000,~3u,~0u,65535,1,0,0xc0000000,0,0};
    if(reg<0x80 || reg>=(e->cfg[7]||e->cfg[8]?0xa4u:0x98u))return false;
    unsigned i=(reg-0x80)/4;
    return access_reg(e,reg,n,wr,v,e->cfg+i,rw[i]);
}
bool bm_msix_mmio(unsigned slot,unsigned off,unsigned n,bool wr,uint32_t *v){
    Endpoint *e=devices+slot;
    if(!e->cfg[8])return false;
    if(off<16*e->nvecs)return access_reg(e,off,n,wr,v,e->table+off/4,(off&15)>=12?1:~0u);
    if(off>=0x800 && off<0x804)return access_reg(e,off,n,wr,v,&e->pba,0);
    if(off>=0x804 && off<0x808){if(!wr)*v=0;return true;}
    return false;
}
void bm_msi_dump(void){
    for(int i=2;i<=7;i++){
        Endpoint *e=devices+i;
        if(!e->post)continue;
        char line[512];
        pthread_mutex_lock(&e->lock);
        snprintf(line, sizeof line,"[MSI] slot=%d mode=%s guest_vcpu=%d vec=%#x count=%llu\n",i,
            e->cfg[6]>>31?"MSIX":e->enabled?"MSI":"INTx",e->guest_cpu,e->vec,e->count);
        pthread_mutex_unlock(&e->lock);
        fputs(line, stderr);
    }
}
