// Exercise the real audio worker with a synthetic ALSA fd and two DMA buffers.
#define _GNU_SOURCE
#include <assert.h>
#include <fcntl.h>
#include <stdarg.h>
#include <sys/ioctl.h>
#include <stdatomic.h>
#include <string.h>
static int mock_ioctl(int,unsigned long,...);
static int mock_open(const char *name,int flags,...) {
    (void)flags;
    return strstr(name,"pcmC0D0p") ? 1234 : -1;
}
#define open mock_open
#define ioctl mock_ioctl
#include "../vmm/bm_hda_alsa.c"
#undef open
#undef ioctl

bool bm_hda_guest_parked(void) {return false;}
void linux_wake_signal(void) {}
static atomic_uint writes, nonzero;
static int mock_ioctl(int fd,unsigned long req,...) {
    assert(fd==1234);
    if(req==SNDRV_PCM_IOCTL_WRITEI_FRAMES) {
        va_list args;
        va_start(args,req);
        struct snd_xferi *x=va_arg(args,struct snd_xferi *);
        const Frame *samples=x->buf;
        if(!atomic_fetch_add(&writes,1)) assert(x->frames==2160);
        for(unsigned i=0;i<x->frames;i++) if(samples[i].l) atomic_store(&nonzero,1);
        x->result=x->frames;
        va_end(args);
    } else if (req==SNDRV_PCM_IOCTL_DELAY) {
        va_list ap; va_start(ap,req); *va_arg(ap,snd_pcm_sframes_t *)=2064; va_end(ap);
    } else assert(req==SNDRV_PCM_IOCTL_PREPARE || req==SNDRV_PCM_IOCTL_SW_PARAMS || req==SNDRV_PCM_IOCTL_HW_PARAMS);
    return 0;
}
int main(void) {
    static uint8_t ram[8192];
    uint64_t base=4096;
    uint32_t length=3840;
    memcpy(ram+128,&base,8);
    memcpy(ram+136,&length,4);
    memset(ram+base,1,length);
    assert(bm_hda_init(ram,sizeof ram,0));
    for(int i=0;i<1000;i++) {
        pthread_mutex_lock(&g_hda_mu);
        if(g_alsa_active)break;
        pthread_mutex_unlock(&g_hda_mu);
        usleep(1000);
        assert(i<999);
    }
    assert(writes);
    g_sd_bdpl=128;
    g_sd_cbl=length;
    g_sd_ctl=2;
    stream_locked(false);
    pthread_mutex_unlock(&g_hda_mu);
    for(int i=0;i<1000&&!nonzero;i++)usleep(1000);
    assert(nonzero && writes>=2);
    puts("PASS 2160 frames primed -> RUN -> nonzero DMA");
}
