// Standalone Linux test. Model the PCM clock independently of guest DMA.
#define _GNU_SOURCE
#include <assert.h>
#include <stdarg.h>
#include <sys/ioctl.h>
static int fake_ioctl(int, unsigned long, ...);
#define ioctl fake_ioctl
#include "../vmm/bm_hda_alsa.c"
#undef ioctl

bool bm_hda_guest_parked(void) { return false; }
void linux_wake_signal(void) {}
static long queued;
static bool playing;
static int fake_ioctl(int fd, unsigned long req, ...) {
    (void)fd;
    va_list args;
    va_start(args, req);
    if (req == SNDRV_PCM_IOCTL_PREPARE) {
        queued = 0;
        playing = false;
    } else if (req == SNDRV_PCM_IOCTL_DELAY) {
        *va_arg(args, snd_pcm_sframes_t *) = queued;
    } else {
        assert(req == SNDRV_PCM_IOCTL_WRITEI_FRAMES);
        struct snd_xferi *x = va_arg(args, struct snd_xferi *);
        queued += x->frames;
        assert(queued <= g_alsa_buffer);
        x->result = x->frames;
        if (queued >= g_alsa_start_thr) playing = true;
    }
    va_end(args);
    return 0;
}

int main(void) {
    static uint8_t ram[8192];
    g_ram = ram;
    g_ram_size = sizeof ram;
    g_sd_bdpl = 128;
    g_sd_cbl = 3840;
    uint64_t addr = 4096;
    memcpy(ram + 128, &addr, 8);
    memcpy(ram + 136, &g_sd_cbl, 4);
    memset(ram + addr, 1, g_sd_cbl);
    g_alsa_buffer = 4096;
    g_alsa_period = 256;
    assert(g_alsa_start_thr == 960);
    g_sd_lvi = 1;
    uint32_t half = g_sd_cbl/2, ioc = 1;
    for (int i=0;i<2;i++) {
        uint64_t a=addr+i*half;
        memcpy(ram+128+16*i,&a,8);
        memcpy(ram+136+16*i,&half,4);
        memcpy(ram+140+16*i,&ioc,4);
        memset(ram+a,i+1,half);
    }
    HostQueue q={0};
    prime(&q);
    playback(&q,NULL,0);
    assert(playing && queued==2160);
    g_running=true;
    for (unsigned i=0;i<100000;i++) {
        Frame pcm[STEP_FRAMES];
        g_epoch=now_ns()-STEP_NS;
        unsigned pos=link_position_locked();
        assert(pos==g_sd_lpib+4*(i%5==4?95:96));
        consume_locked(pcm,STEP_FRAMES);
        assert(pcm[0].l==257*(1+(i/5)%2));
        assert(g_sd_lpib==(i+1)*384%3840);
        assert(!!(g_sd_sts&4)==(i%5==4));
        g_sd_sts=0;
        if(i%8==7) queued-=768;
        playback(&q,pcm,STEP_FRAMES);
        assert(!q.used && !q.xruns);
    }
    assert(queued==2160 && g_ioc_count==20000);
    // Windows WaveRT polls the alias page exclusively on this controller.
    g_dplbase=257;
    g_epoch=now_ns()-STEP_NS;
    assert(bm_hda_mmio_read(g_bar0+0x2104,4)==384);
    assert(bm_hda_mmio_read(g_bar0+0x104,4)==384);
    uint32_t dpl;
    memcpy(&dpl,ram+256+8*HDA_OUT_STREAM,4);
    assert(dpl==384 && alias_reads==1 && pos_reads==2);
    puts("100000 ticks, coarse sink, IOC and interpolation OK");
}
