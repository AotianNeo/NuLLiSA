#include "../kmod/bm_ram_map.h"
/*
 * bm_hda_alsa.c — Virtual Intel ICH6 HDA controller (PCI 0:4.1, 8086:2668, GSI 17)
 * with an emulated Stereo Output Codec (AFG=1, DAC=2, LineOut/Speaker Pin=3)
 * backed directly by Linux ALSA kernel ioctls (/dev/snd/pcmC0D0p, zero libasound).
 *
 * Falls back smoothly to a real-time dummy clock sink if the host virtual HDA
 * has no working PCM playback device, so Windows audio never stalls or errors.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "bm_hda.h"
#include "bm_hda_pt.h"
#include <stdatomic.h>
#include <stdlib.h>
#include "linux_backends.h"
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <sound/asound.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

static uint8_t *g_ram = NULL;
static uint64_t g_ram_size = 0;
static _Atomic bool g_ready = false;
static pthread_t g_audio_th;
static pthread_mutex_t g_hda_mu = PTHREAD_MUTEX_INITIALIZER;

/* PCI config (0:4.1) */
static uint16_t g_pci_cmd = 0x0006U;
static _Atomic uint32_t g_bar0 = (uint32_t)BM_HDA_BAR0_DEFAULT;
static uint8_t  g_irq_line = 17U;

/* HDA Global / CORB / RIRB / DPL regs */
static uint32_t g_gctl = 0;
static uint16_t g_wakeen = 0;
static uint16_t g_statests = 0x0001U; /* Codec 0 present */
static uint32_t g_intctl = 0;
static uint32_t g_intsts = 0;
static uint32_t g_corblbase = 0, g_corbubase = 0;
static uint16_t g_corbwp = 0, g_corbrp = 0;
static uint8_t  g_corbctl = 0, g_corbsts = 0, g_corbsize = 0x42U; /* 256 entries */
static uint32_t g_rirblbase = 0, g_rirbubase = 0;
static uint16_t g_rirbwp = 0, g_rirbintcnt = 1;
static uint8_t  g_rirbctl = 0, g_rirbsts = 0, g_rirbsize = 0x42U;
static uint32_t g_dplbase = 0, g_dplubase = 0;

/* Output stream 4 (SD4 @ BAR0 + 0x100; GCAP=0x4401 -> 4 ISS, 4 OSS, 1 BSS) */
#define HDA_OUT_STREAM 4
static uint32_t g_sd_ctl = 0;
static uint8_t  g_sd_sts = 0;
static uint32_t g_sd_lpib = 0;
static uint32_t g_sd_cbl = 0;
static uint16_t g_sd_lvi = 0;
static uint16_t g_sd_fmt = 0x0011U; /* 48 kHz, 16-bit, 2ch */
static uint32_t g_sd_bdpl = 0, g_sd_bdpu = 0;
static bool     g_sd_restart = false;

/* Codec 0 shadow state */
static uint8_t  g_dac_stream_ch = 0;
static uint16_t g_dac_fmt = 0x0011U;
static uint8_t  g_dac_gain[2] = { 0x7F, 0x7F };
static uint8_t  g_pin_ctl = 0x40U; /* OUT_EN */
static uint8_t  g_pin_eapd = 0x02U;
static uint32_t g_power_state = 0;
static uint32_t g_subsys_id = 0x10EC0887U;
static uint32_t g_cfg_default = 0x01014010U; /* Line Out, Green, Rear */

/* Stats */
static uint64_t g_corb_cmds = 0, g_frames_out = 0, g_alsa_writes = 0;
static uint64_t g_alsa_xruns = 0, g_lpib_updates = 0, g_ioc_count = 0;
static int      g_alsa_fd = -1;
static bool     g_alsa_active = false;
static uint32_t g_alsa_rate = 48000;
static uint32_t g_alsa_period = 480;
static uint32_t g_alsa_buffer = 2400;
static uint32_t g_alsa_start_thr = 960;
static uint32_t g_log_corb = 0;
static uint32_t g_max_peak = 0;
static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static inline bool mem_ok(uint64_t pa, uint64_t len) {
    return g_ram && bm_span(pa,len,g_ram_size);
}

static uint32_t corb_entries(void) {
    uint8_t s = g_corbsize & 3U;
    return (s == 0) ? 2U : (s == 1 ? 16U : 256U);
}
static uint32_t rirb_entries(void) {
    uint8_t s = g_rirbsize & 3U;
    return (s == 0) ? 2U : (s == 1 ? 16U : 256U);
}

static void rirb_push(uint32_t resp, uint32_t ex) {
    uint64_t base = ((uint64_t)g_rirbubase << 32) | (g_rirblbase & ~0x7FU);
    uint32_t n = rirb_entries();
    if (!base || !n || !(g_rirbctl & 2U) || !mem_ok(base, n * 8U)) return;
    uint16_t wp = (uint16_t)((g_rirbwp + 1U) % n);
    if (mem_ok(base + (uint64_t)wp * 8ULL, 8)) {
        uint32_t *e = (uint32_t *)(g_ram + base + (uint64_t)wp * 8ULL);
        e[0] = resp;
        e[1] = ex;
    }
    g_rirbwp = wp;
    g_rirbsts |= 0x01U; /* RINTFL */
}

static uint32_t codec_verb(uint8_t nid, uint32_t verb, uint32_t param) {
    /* Standard 12-bit verb / 8-bit param OR 4-bit verb / 16-bit param */
    uint32_t v12 = verb & 0xFFFU;
    uint32_t v4  = (verb >> 8) & 0xFU;

    if (v12 == 0xF00U) { /* GET_PARAM */
        if (nid == 0) {
            if (param == 0x00) return 0x10EC0887U; /* Vendor: Realtek ALC887 */
            if (param == 0x02) return 0x00100100U; /* Rev 1.0 */
            if (param == 0x04) return 0x00010001U; /* 1 subnode: AFG at nid 1 */
        } else if (nid == 1) { /* AFG */
            if (param == 0x04) return 0x00020002U; /* 2 subnodes: DAC(2), Pin(3) */
            if (param == 0x05) return 0x00000001U; /* Audio Function Group */
            if (param == 0x08) return 0x00000001U; /* Audio FG caps */
            if (param == 0x0A) return 0x00020040U; /* PCM: 16-bit, 48 kHz (matches host ALSA) */
            if (param == 0x0B) return 0x00000001U; /* PCM stream format */
            if (param == 0x0D) return 0x00000000U; /* In amp caps */
            if (param == 0x0F) return 0x0000000FU; /* Supported power states D0..D3 */
            if (param == 0x11) return 0x00000000U; /* GPIO count */
            if (param == 0x12) return 0x00000000U; /* No AFG out amp; DAC nid 2 overrides */
        } else if (nid == 2) { /* Audio Output (DAC) */
            if (param == 0x09) return 0x0000041DU; /* PowerCntrl|FormatOvrd|AmpParOvrd|OutAmp|Stereo */
            if (param == 0x0A) return 0x00020040U; /* 16-bit, 48 kHz (matches host ALSA) */
            if (param == 0x0B) return 0x00000001U; /* PCM */
            if (param == 0x0F) return 0x0000000FU;
            if (param == 0x12) return 0x80027F7FU; /* Mute, 0.75 dB/step, 128 steps, 0 dB @ 0x7F */
        } else if (nid == 3) { /* Pin Complex (Line Out) */
            if (param == 0x09) return 0x00400101U; /* Pin Complex, ConnList, Stereo */
            if (param == 0x0C) return 0x00010014U; /* EAPD, Out capable, Presence detect */
            if (param == 0x0E) return 0x00000001U; /* Conn list length = 1 */
            if (param == 0x0F) return 0x0000000FU;
        }
        return 0;
    }
    if (v12 == 0xF02U && nid == 3) return 2U; /* Conn list: DAC nid 2 */
    if (v12 == 0xF01U && nid == 3) return 0U; /* Selected conn idx 0 */
    if (v12 == 0xF05U) return g_power_state | (g_power_state << 4); /* PS-Set | PS-Act */
    if (v12 == 0x705U) { g_power_state = param & 3U; return 0; }
    if (v12 == 0xF06U && nid == 2) return g_dac_stream_ch;
    if (v12 == 0x706U && nid == 2) { g_dac_stream_ch = (uint8_t)param; return 0; }
    if (v12 == 0xF07U && nid == 3) return g_pin_ctl;
    if (v12 == 0x707U && nid == 3) { g_pin_ctl = (uint8_t)param; return 0; }
    if (v12 == 0xF09U && nid == 3) return 0x80000000U; /* Sense: plugged in! */
    if (v12 == 0xF0CU && nid == 3) return g_pin_eapd;
    if (v12 == 0x70CU && nid == 3) { g_pin_eapd = (uint8_t)param; return 0; }
    if (v12 == 0xF1CU && nid == 3) return g_cfg_default;
    if (v12 == 0xF20U && nid == 1) return g_subsys_id;
    if (v12 == 0x7FFU) return 0; /* Function Reset */
    if (v4 == 0xAU && nid == 2) return g_dac_fmt;
    if (v4 == 0x2U && nid == 2) { g_dac_fmt = (uint16_t)(((verb & 0xFFU) << 8) | param); return 0; }
    if (v4 == 0xBU && nid == 2) {
        /* HDA GET_AMP_GAIN_MUTE: bit 13 of 16-bit payload (bit 5 of verb) selects Left=1/Right=0 */
        uint8_t ch = (verb & 0x20U) ? 0U : 1U;
        return g_dac_gain[ch];
    }
    if (v4 == 0x3U && nid == 2) {
        uint16_t p16 = (uint16_t)(((verb & 0xFFU) << 8) | param);
        if (p16 & (1U << 15)) { /* Set Output Amp */
            uint8_t g = (uint8_t)(p16 & 0xFFU);
            if (p16 & (1U << 13)) g_dac_gain[0] = g;
            if (p16 & (1U << 12)) g_dac_gain[1] = g;
        }
        return 0;
    }
    return 0;
}

static void process_corb(void) {
    if (!(g_corbctl & 0x02U)) return;
    uint64_t base = ((uint64_t)g_corbubase << 32) | (g_corblbase & ~0x7FU);
    uint32_t n = corb_entries();
    if (!base || !n || !mem_ok(base, n * 4U)) return;
    int guard = 0;
    while (g_corbrp != g_corbwp && guard++ < 64) {
        uint16_t rp = (uint16_t)((g_corbrp + 1U) % n);
        g_corbrp = rp;
        if (!mem_ok(base + (uint64_t)rp * 4ULL, 4)) break;
        uint32_t cmd = *(uint32_t *)(g_ram + base + (uint64_t)rp * 4ULL);
        uint8_t cad  = (uint8_t)((cmd >> 28) & 0x0FU);
        uint8_t nid  = (uint8_t)((cmd >> 20) & 0x7FU);
        uint32_t verb = (cmd >> 8) & 0xFFFU;
        uint32_t param = cmd & 0xFFU;
        g_corb_cmds++;
        if (cad == 0) {
            uint32_t resp = codec_verb(nid, verb, param);
            if (g_log_corb < 64U) {
                g_log_corb++;
                fprintf(stderr, "[HDA-VERB] #%u nid=%u verb=0x%03x param=0x%02x -> 0x%08x\n",
                        g_log_corb, (unsigned)nid, verb, param, resp);
            }
            rirb_push(resp, 0);
        }
    }
}

/* Raw Linux ALSA ioctl helpers (no libasound needed) */
static void hw_mask_set(struct snd_pcm_hw_params *p, int var, unsigned int val) {
    struct snd_mask *m = &p->masks[var - SNDRV_PCM_HW_PARAM_FIRST_MASK];
    memset(m, 0, sizeof(*m));
    m->bits[val / 32U] = 1U << (val % 32U);
}
static void hw_interval_set(struct snd_pcm_hw_params *p, int var, unsigned int min, unsigned int max) {
    struct snd_interval *iv = &p->intervals[var - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL];
    memset(iv, 0, sizeof(*iv));
    iv->min = min; iv->max = max; iv->integer = 1;
}

static void unmute_host_alsa(const char *ctl_path) {
    int cfd = open(ctl_path, O_RDWR | O_CLOEXEC);
    if (cfd < 0 && strcmp(ctl_path, "/dev/snd/controlC1") != 0)
        cfd = open("/dev/snd/controlC1", O_RDWR | O_CLOEXEC);
    if (cfd < 0) return;

    struct snd_ctl_elem_list list;
    memset(&list, 0, sizeof(list));
    if (ioctl(cfd, SNDRV_CTL_IOCTL_ELEM_LIST, &list) < 0) {
        close(cfd);
        return;
    }
    unsigned int total = list.count;
    unsigned int logged = 0;
    for (unsigned int idx = 0; idx < total && idx < 256U; idx++) {
        struct snd_ctl_elem_id id;
        memset(&id, 0, sizeof(id));
        memset(&list, 0, sizeof(list));
        list.offset = idx;
        list.space = 1;
        list.pids = &id;
        if (ioctl(cfd, SNDRV_CTL_IOCTL_ELEM_LIST, &list) < 0 || list.used == 0)
            break;
        if (id.iface != SNDRV_CTL_ELEM_IFACE_MIXER)
            continue;

        char name[sizeof(id.name) + 1];
        memcpy(name, id.name, sizeof(id.name));
        name[sizeof(id.name)] = '\0';
        bool is_pb_sw  = (strstr(name, "Playback Switch") != NULL);
        bool is_pb_vol = (strstr(name, "Playback Volume") != NULL);
        if (!is_pb_sw && !is_pb_vol)
            continue;

        struct snd_ctl_elem_info info;
        memset(&info, 0, sizeof(info));
        info.id = id;
        if (ioctl(cfd, SNDRV_CTL_IOCTL_ELEM_INFO, &info) < 0)
            continue;
        unsigned int cnt = info.count;
        if (cnt == 0) continue;
        if (cnt > 128U) cnt = 128U;

        long target = 0;
        if (is_pb_sw && info.type == SNDRV_CTL_ELEM_TYPE_BOOLEAN) {
            target = 1;
        } else if (is_pb_vol && info.type == SNDRV_CTL_ELEM_TYPE_INTEGER) {
            target = info.value.integer.max;
            if (target < info.value.integer.min) target = info.value.integer.min;
        } else {
            continue;
        }

        struct snd_ctl_elem_value val;
        memset(&val, 0, sizeof(val));
        val.id = id;
        (void)ioctl(cfd, SNDRV_CTL_IOCTL_ELEM_READ, &val);
        for (unsigned int c = 0; c < cnt; c++)
            val.value.integer.value[c] = target;
        if (ioctl(cfd, SNDRV_CTL_IOCTL_ELEM_WRITE, &val) == 0 && logged < 24U) {
            logged++;
            fprintf(stderr, "[ALSA-CTL] name='%s' type=%d -> %lld\n",
                    name, (int)info.type, (long long)target);
        }
    }
    close(cfd);
}

static int open_host_alsa(uint32_t rate) {
    static const char *const devs[] = {
        "/dev/snd/pcmC0D0p", "/dev/snd/pcmC0D1p", "/dev/snd/pcmC1D0p", NULL
    };
    static const char *const ctls[] = {
        "/dev/snd/controlC0", "/dev/snd/controlC0", "/dev/snd/controlC1", NULL
    };
    static const struct {
        unsigned int pmin, pmax, bmin, bmax;
    } profs[2] = {
        { 240U, 256U,  4096U, 4096U },
        { 512U, 2048U, 2048U, 8192U },
    };
    for (int i = 0; devs[i]; i++) {
        int fd = open(devs[i], O_RDWR | O_CLOEXEC | O_NONBLOCK);
        if (fd < 0) continue;
        bool configured = false;
        for (int pi = 0; pi < 2; pi++) {
            struct snd_pcm_hw_params hp;
            memset(&hp, 0, sizeof(hp));
            hp.rmask = ~0U;
            /* Set every mask/interval wildcard first, then tighten desired params */
            for (int m = SNDRV_PCM_HW_PARAM_FIRST_MASK; m <= SNDRV_PCM_HW_PARAM_LAST_MASK; m++)
                memset(&hp.masks[m - SNDRV_PCM_HW_PARAM_FIRST_MASK], 0xFF, sizeof(struct snd_mask));
            for (int iv = SNDRV_PCM_HW_PARAM_FIRST_INTERVAL; iv <= SNDRV_PCM_HW_PARAM_LAST_INTERVAL; iv++) {
                hp.intervals[iv - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL].min = 0;
                hp.intervals[iv - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL].max = ~0U;
            }
            hw_mask_set(&hp, SNDRV_PCM_HW_PARAM_ACCESS, SNDRV_PCM_ACCESS_RW_INTERLEAVED);
            hw_mask_set(&hp, SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_FORMAT_S16_LE);
            hw_interval_set(&hp, SNDRV_PCM_HW_PARAM_CHANNELS, 2, 2);
            hw_interval_set(&hp, SNDRV_PCM_HW_PARAM_RATE, rate, rate);
            hw_interval_set(&hp, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, profs[pi].pmin, profs[pi].pmax);
            hw_interval_set(&hp, SNDRV_PCM_HW_PARAM_BUFFER_SIZE, profs[pi].bmin, profs[pi].bmax);
            if (ioctl(fd, SNDRV_PCM_IOCTL_HW_PARAMS, &hp) == 0) {
                g_alsa_rate = hp.intervals[SNDRV_PCM_HW_PARAM_RATE - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL].min;
                g_alsa_period = hp.intervals[SNDRV_PCM_HW_PARAM_PERIOD_SIZE - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL].min;
                g_alsa_buffer = hp.intervals[SNDRV_PCM_HW_PARAM_BUFFER_SIZE - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL].min;
                if (!g_alsa_rate) g_alsa_rate = rate;
                if (!g_alsa_period) g_alsa_period = 480U;
                if (!g_alsa_buffer) g_alsa_buffer = 2400U;
                configured = true;
                break;
            }
        }
        if (configured) {
            uint32_t start_thr = 960U;
            if (start_thr > g_alsa_buffer / 2U) start_thr = g_alsa_buffer / 2U;
            if (!start_thr) start_thr = 1U;
            g_alsa_start_thr = start_thr;

            struct snd_pcm_sw_params sp;
            memset(&sp, 0, sizeof(sp));
            sp.tstamp_mode = SNDRV_PCM_TSTAMP_NONE;
            sp.period_step = 1U;
            sp.avail_min = g_alsa_period;
            sp.xfer_align = 1U;
            sp.start_threshold = g_alsa_start_thr;
            sp.stop_threshold = g_alsa_buffer;
            sp.proto = SNDRV_PCM_VERSION;
            if (ioctl(fd, SNDRV_PCM_IOCTL_SW_PARAMS, &sp) < 0) {
                fprintf(stderr, "[ALSA] SW_PARAMS failed: %s\n", strerror(errno));
                close(fd);
                continue;
            }
            if (ioctl(fd, SNDRV_PCM_IOCTL_PREPARE) == 0) {
                unmute_host_alsa(ctls[i]);
                fprintf(stderr, "[ALSA] opened %s (S16_LE 2ch %uHz period=%u buf=%u start_thr=%u)\n",
                        devs[i], g_alsa_rate, g_alsa_period, g_alsa_buffer, g_alsa_start_thr);
                return fd;
            }
        }
        close(fd);
    }
    return -1;
}

/* All controller state is protected by g_hda_mu. Only the audio thread
 * owns the PCM fd, negotiated parameters and pending host samples. */
static pthread_cond_t g_audio_cv;
static uint32_t g_ssync, g_bdl_idx, g_bdl_pos;
static bool g_running, dma_held;
static unsigned parked_ticks, stale_ticks, alias_reads, pos_reads;
static uint64_t g_epoch, bcis_since;
static unsigned ack_max, late_count, ack_window;
static _Atomic bool g_poll_needed;
static _Atomic uint32_t g_enabled;
static _Atomic(void (*)(void)) g_notify;

void bm_hda_set_irq_notify(void (*fn)(void)) {
    atomic_store_explicit(&g_notify, fn, memory_order_release);
}

/* Publish level changes before releasing the lock. A second source can
 * need a wake even while the other source keeps GSI 5 high. */
static void publish_and_unlock(void) {
    g_intsts = 0;
    if ((g_sd_sts & 4U) && (g_sd_ctl & 4U)) g_intsts |= 1U << HDA_OUT_STREAM;
    if ((g_rirbsts & 1U) && (g_rirbctl & 1U)) g_intsts |= 1U << 30;
    uint32_t enabled = (g_intctl >> 31) ? g_intctl & g_intsts : 0;
    uint32_t old = atomic_load_explicit(&g_enabled, memory_order_relaxed);
    atomic_store_explicit(&g_enabled, enabled, memory_order_release);
    atomic_store_explicit(&g_poll_needed, (g_corbctl & 2U) && g_corbrp != g_corbwp,
                          memory_order_release);
    pthread_mutex_unlock(&g_hda_mu);
    if (enabled & ~old) {
        void (*fn)(void) = atomic_load_explicit(&g_notify, memory_order_acquire);
        if (fn) fn();
        else linux_wake_signal();
    }
}

static void publish_position_locked(uint32_t pos) {
    uint64_t base = ((uint64_t)g_dplubase << 32) | (g_dplbase & ~127U);
    uint32_t offset = HDA_OUT_STREAM * 8U;
    if ((g_dplbase & 1U) && mem_ok(base, offset + 4U))
        __atomic_store_n((uint32_t *)(g_ram + base + offset), pos, __ATOMIC_RELEASE);
}

static void position_locked(uint32_t pos) {
    g_sd_lpib = pos;
    publish_position_locked(pos);
}

static void stream_locked(bool reset) {
    if (reset) {
        g_running = false;
        g_bdl_idx = g_bdl_pos = 0;
        position_locked(0);
    } else if (g_ssync & (1U << HDA_OUT_STREAM)) {
        return; /* defer RUN transitions until the synchronization release */
    }
    bool run = !reset && (g_sd_ctl & 2U) && g_sd_cbl >= 8 &&
               (g_sd_bdpu || (g_sd_bdpl & ~127U));
    if (!reset && run == g_running) return;
    g_running = run;
    dma_held = false;
    g_epoch = now_ns();
    g_sd_restart = true;
    if (g_ready) pthread_cond_signal(&g_audio_cv);
}

#define STEP_NS 2000000ULL
#define STEP_FRAMES 96U
#define MAX_FRAMES 480U
typedef struct { int16_t l, r; } Frame;

/* Consume only elapsed guest time. Copy before advertising reusable bytes. */
#ifdef HDA_CAPTURE
#include "hda_capture.h"
#endif
static void consume_locked(Frame *dst, uint32_t frames) {
    uint64_t base = ((uint64_t)g_sd_bdpu << 32) | (g_sd_bdpl & ~127U);
    uint32_t count = g_sd_lvi + 1U, copied = 0;
    for (uint32_t i = 0; i <= count && copied < frames; ++i) {
        g_bdl_idx %= count;
        uint32_t offset = g_bdl_idx * 16U;
        if (!mem_ok(base, offset + 16U)) break;
        const uint8_t *entry = g_ram + base + offset;
        uint64_t addr;
        uint32_t len, flags;
        memcpy(&addr, entry, 8);
        memcpy(&len, entry + 8, 4);
        memcpy(&flags, entry + 12, 4);
        len &= ~3U;
        if (g_bdl_pos < len) {
            uint32_t n = (len - g_bdl_pos) / 4U;
            if (n > frames - copied) n = frames - copied;
            if (mem_ok(addr, g_bdl_pos + 4U * n))
                memcpy(dst + copied, g_ram + addr + g_bdl_pos, n * 4U);
            else memset(dst + copied, 0, n * 4U);
            copied += n;
            g_bdl_pos += 4U * n;
            if (g_bdl_pos < len) break;
            if (flags & 1U) {
                ++g_ioc_count;
                if (!(g_sd_sts & 4U)) bcis_since=now_ns();
                else ++late_count;
                g_sd_sts |= 4U;
            }
        }
        g_bdl_pos = 0;
        g_bdl_idx = (g_bdl_idx + 1U) % count;
    }
    if (copied < frames) memset(dst + copied, 0, (frames - copied) * 4U);
    position_locked(((uint64_t)g_sd_lpib + 4U * copied) % g_sd_cbl);
    ++g_lpib_updates;
    g_frames_out += copied;
    for (uint32_t i = 0; i < copied; ++i) {
        uint32_t l = abs(dst[i].l), r = abs(dst[i].r);
        if (l > g_max_peak) g_max_peak = l;
        if (r > g_max_peak) g_max_peak = r;
    }
}



/* Interpolate only within the current descriptor. Do not cross an IOC
 * until the audio worker has copied its last sample and posted BCIS. */
static uint32_t link_position_locked(void) {
    if (!g_running || dma_held || !g_sd_cbl) return g_sd_lpib;
    uint64_t base = ((uint64_t)g_sd_bdpu << 32) | (g_sd_bdpl & ~127U);
    uint32_t off = g_bdl_idx * 16U + 8U, len;
    if (!mem_ok(base, off + 4)) return g_sd_lpib;
    memcpy(&len, g_ram + base + off, 4);
    if (len <= g_bdl_pos || len - g_bdl_pos < 4) return g_sd_lpib;
    uint32_t limit = (len - g_bdl_pos)/4 - 1;
    uint64_t elapsed = now_ns() - g_epoch;
    unsigned frames = elapsed >= STEP_NS ? STEP_FRAMES : elapsed * STEP_FRAMES / STEP_NS;
    if (frames > limit) frames = limit;
    return ((uint64_t)g_sd_lpib + 4U*frames) % g_sd_cbl;
}

#define TARGET_FRAMES 2160U
typedef struct {
    Frame data[TARGET_FRAMES + 4 * MAX_FRAMES];
    uint32_t used, writes, xruns;
    bool prepare;
    Frame tail;
} HostQueue;

static uint32_t host_target(void) {
    uint32_t room = g_alsa_buffer > g_alsa_period ?
                    g_alsa_buffer - g_alsa_period : g_alsa_buffer / 2U;
    return room < TARGET_FRAMES ? room : TARGET_FRAMES;
}

static void prime(HostQueue *q) {
    q->prepare = ioctl(g_alsa_fd, SNDRV_PCM_IOCTL_PREPARE) < 0;
    q->used = host_target();
    q->tail = (Frame){0};
    memset(q->data, 0, q->used * sizeof(Frame));
}

static void playback(HostQueue *q, const Frame *src, uint32_t out) {
    if (q->prepare) prime(q);
    if (q->prepare) return;
    if (q->used + out > sizeof(q->data)/sizeof(Frame)) {
        ++q->xruns;
        q->prepare = true;
        return;
    }
    if (out) {
        q->tail = src[out-1];
        memcpy(q->data + q->used, src, out*sizeof(Frame));
        q->used += out;
    }
    for (unsigned i = 0; i < 4 && q->used && !q->prepare; ++i) {
        struct snd_xferi xf = { .buf = q->data, .frames = q->used };
#ifdef HDA_CAPTURE
        struct snd_pcm_status status={0};
        ioctl(g_alsa_fd,SNDRV_PCM_IOCTL_STATUS,&status);
#endif
        int rc = ioctl(g_alsa_fd, SNDRV_PCM_IOCTL_WRITEI_FRAMES, &xf);
        long done = rc < 0 ? -errno : xf.result;
#ifdef HDA_CAPTURE
        tap(2,q->data,done>0 && done<=q->used?done:0,status.delay,status.avail,done);
#endif
        if (done == -EPIPE) {
            ++q->xruns;
            if (out > q->used) out = q->used;
            memmove(q->data + host_target(), q->data + q->used - out,
                    out * sizeof(Frame));
            prime(q);
            q->used += out;
        } else if (done == -EINTR) {
            continue;
        } else if (done <= 0 || done > q->used) {
            break;
        } else {
            ++q->writes;
            q->used -= done;
            memmove(q->data, q->data + done, q->used * sizeof(Frame));
        }
    }
}

static void *audio_thread(void *arg) {
    (void)arg;
#ifdef HDA_CAPTURE
    start_tap();
#endif
    g_alsa_fd = open_host_alsa(48000);
    if (g_alsa_fd < 0)
        fprintf(stderr, "[ALSA] no host PCM device available; using timed dummy sink\n");
    HostQueue q = {0};
    Frame pcm[MAX_FRAMES];
    uint64_t next = now_ns() + STEP_NS;
    long ema = host_target();
    bool audible = false;
    struct sched_param param = { .sched_priority = 20 };
    int rt = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
    fprintf(stderr, "[ALSA] FIFO/20 rc=%d target=%u\n", rt, host_target());
    pthread_mutex_lock(&g_hda_mu);
    g_alsa_active = g_alsa_fd >= 0;
    pthread_mutex_unlock(&g_hda_mu);
    if (g_alsa_fd >= 0) {
        prime(&q);
        playback(&q, NULL, 0);
    }
    pthread_mutex_lock(&g_hda_mu);
    for (;;) {
        g_alsa_writes += q.writes;
        g_alsa_xruns += q.xruns;
        q.writes = q.xruns = 0;
        uint64_t now = now_ns();
        if (g_sd_restart) {
            g_sd_restart = false;
            if (g_running) next = g_epoch + STEP_NS;
        }
        if (now < next) {
            struct timespec ts = { next / 1000000000ULL, next % 1000000000ULL };
            pthread_cond_timedwait(&g_audio_cv, &g_hda_mu, &ts);
            continue;
        }
        // Absolute cadence. Never race through stale descriptors after a
        // long deschedule. Keep an unacknowledged IOC level asserted.
        if (now-next >= 5*STEP_NS) next = now;
        g_epoch = next;
        next += STEP_NS;
        bool stale = (g_sd_sts & 4U) && (g_sd_ctl & 4U) &&
                     now-bcis_since >= 10000000ULL;
        bool parked = g_running && bm_hda_guest_parked();
        if (parked) ++parked_ticks;
        if (g_running && stale) ++stale_ticks;
        dma_held = parked || stale;
        bool run = g_running && !dma_held;
        unsigned frames = STEP_FRAMES;
        if (run) {
            consume_locked(pcm, frames);
#ifdef HDA_CAPTURE
            tap_ack = ack_window;
            ack_window = 0;
            tap_late = late_count;
            tap(1, pcm, frames, 0, 0, g_sd_lpib);
#endif
        } else memset(pcm, 0, sizeof(Frame)*frames);
        publish_and_unlock();
        // Fusion initially drains faster than nominal while its audio
        // clock settles. Correct the level only in idle silence, never
        // stretch a live packet or drop the guest's first samples.
        if (!run && !audible && g_alsa_fd >= 0 && !q.used) {
            snd_pcm_sframes_t level;
            if (!ioctl(g_alsa_fd, SNDRV_PCM_IOCTL_DELAY, &level)) {
                long room = (long)host_target() - level;
                frames = room <= 0 ? 0 : room > MAX_FRAMES ? MAX_FRAMES : room;
                memset(pcm, 0, frames*sizeof(Frame));
            }
        }
        // Smooth device delay over ~64 ms. Correct at most one frame per tick.
        if (run && g_alsa_fd >= 0) {
            snd_pcm_sframes_t delay;
            if (!ioctl(g_alsa_fd, SNDRV_PCM_IOCTL_DELAY, &delay)) {
                ema += (delay + q.used + STEP_FRAMES - ema) / 32;
                if (ema + 3 * (long)STEP_FRAMES < (long)host_target()) {
                    pcm[frames] = pcm[frames-1];
                    frames++;
                } else if (ema > (long)host_target() + 3 * (long)STEP_FRAMES) frames--;
            }
        } else ema = host_target();
        if (run != audible) {
            for (unsigned i=0; i<64; ++i) {
                Frame f = run ? pcm[i] : q.tail;
                int gain = run ? i+1 : 63-i;
                pcm[i] = (Frame){f.l*gain/64, f.r*gain/64};
            }
            audible = run;
        }
        if (g_alsa_fd >= 0) playback(&q, pcm, frames);
        pthread_mutex_lock(&g_hda_mu);
    }
}

bool bm_hda_init(uint8_t *ram, uint64_t ram_size, uint64_t ram_pa) {
    (void)ram_pa;
    if (bm_hda_pt_active()) { g_ready = true; return true; }
    pthread_mutex_lock(&g_hda_mu);
    if (g_ready) {
        pthread_mutex_unlock(&g_hda_mu);
        return true;
    }
    pthread_condattr_t attr;
    int rc = pthread_condattr_init(&attr);
    if (!rc) {
        rc = pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
        if (!rc) rc = pthread_cond_init(&g_audio_cv, &attr);
        pthread_condattr_destroy(&attr);
    }
    if (!rc) {
        g_ram = ram;
        g_ram_size = ram_size;
        rc = pthread_create(&g_audio_th, NULL, audio_thread, NULL);
        if (rc) pthread_cond_destroy(&g_audio_cv);
    }
    atomic_store_explicit(&g_ready, !rc, memory_order_release);
    uint32_t bar = g_bar0, irq = g_irq_line;
    pthread_mutex_unlock(&g_hda_mu);
    if (!rc) fprintf(stderr, "[HDA] 8086:2668 @ 0:4.1 BAR0=0x%x GSI=%u (ALSA backend)\n", bar, irq);
    return !rc;
}

bool bm_hda_ready(void) { return atomic_load_explicit(&g_ready, memory_order_acquire); }

uint32_t bm_hda_pci_read(uint32_t reg, int size) {
    pthread_mutex_lock(&g_hda_mu);
    uint32_t off = reg & ~3U;
    uint32_t val = 0;
    switch (off) {
    case 0x00: val = bm_hda_pt_active() ? bm_hda_pt_pci_id() : 0x26688086U; break;
    case 0x04: val = __atomic_load_n(&g_pci_cmd, __ATOMIC_RELAXED) | (0x0010U << 16); break; /* CapList */
    case 0x08: val = 0x04030001U; break; /* Multimedia Audio (HDA) */
    case 0x0C: val = 0x00000000U; break;
    case 0x10: val = g_bar0 & ~0x3FFFU; break;
    case 0x2C: val = 0x1AF41100U; break;
    case 0x34: val = bm_hda_pt_active() ? 0x80U : 0x50U; break; /* PM cap */
    case 0x3C: val = 0x00000200U | (uint32_t)g_irq_line; break; /* INTB#, GSI 17 */
    case 0x50: val = 0x00010001U; break; /* PM cap D0 */
    default:   val = 0; break;
    }
    pthread_mutex_unlock(&g_hda_mu);
    val >>= ((reg & 3U) * 8U);
    if (size == 1) return val & 0xFFU;
    if (size == 2) return val & 0xFFFFU;
    return val;
}

void bm_hda_pci_write(uint32_t reg, int size, uint32_t val) {
    pthread_mutex_lock(&g_hda_mu);
    uint32_t off = reg & ~3U;
    if (off == 0x04 && (reg & 3U) == 0)
        __atomic_store_n(&g_pci_cmd, (uint16_t)(val & 0x0546U), __ATOMIC_RELEASE);
    else if (off == 0x10) {
        if (val == 0xFFFFFFFFU) g_bar0 = ~(uint32_t)(BM_HDA_BAR0_SIZE - 1U);
        else g_bar0 = val & ~(uint32_t)(BM_HDA_BAR0_SIZE - 1U);
    } else if (off == 0x3C && (reg & 3U) == 0 && (val & 0xFFU)) {
        g_irq_line = (uint8_t)(val & 0xFFU);
    }
    (void)size;
    pthread_mutex_unlock(&g_hda_mu);
}

bool bm_hda_mmio_hit(uint64_t gpa) {
    if (!bm_hda_ready()) return false;
    if (!(__atomic_load_n(&g_pci_cmd, __ATOMIC_ACQUIRE) & 2U)) return false;
    uint64_t base = atomic_load_explicit(&g_bar0, memory_order_acquire);
    return base != 0 && gpa >= base && gpa < base + BM_HDA_BAR0_SIZE;
}

uint64_t bm_hda_mmio_read(uint64_t gpa, int size) { 
    if (bm_hda_pt_active()) {
        uint64_t base = g_bar0;
        if (!base || gpa < base || gpa-base >= BM_HDA_BAR0_SIZE) return 0;
        return bm_hda_pt_read(gpa - base, size);
    }
    pthread_mutex_lock(&g_hda_mu);
    if (!g_bar0 || gpa < g_bar0 || gpa - g_bar0 >= BM_HDA_BAR0_SIZE) {
        pthread_mutex_unlock(&g_hda_mu);
        return 0;
    }
    uint32_t off = (uint32_t)(gpa - g_bar0);
    uint32_t val = 0;

    switch (off & ~3U) {
    case 0x00: val = 0x00014401U; break; /* GCAP=0x4401 (4 ISS,4 OSS,64b), VMIN=0, VMAJ=1 */
    case 0x04: val = 0x001D003CU; break; /* OUTPAY=0x003C (60 words), INPAY=0x001D (29 words) */
    case 0x08: val = g_gctl; break;
    case 0x0C: val = (uint32_t)g_wakeen | ((uint32_t)g_statests << 16); break;
    case 0x20: val = g_intctl; break;
    case 0x24:
        val = g_intsts;
        if (g_enabled) val |= 0x80000000U;
        break;
    case 0x30: val = (uint32_t)(now_ns() * 3ULL / 125ULL); break; /* 24 MHz */
    case 0x34: case 0x38: val = g_ssync; break;
    case 0x40: val = g_corblbase; break;
    case 0x44: val = g_corbubase; break;
    case 0x48: val = (uint32_t)g_corbwp | ((uint32_t)g_corbrp << 16); break;
    case 0x4C: val = (uint32_t)g_corbctl | ((uint32_t)g_corbsts << 8) | ((uint32_t)g_corbsize << 16); break;
    case 0x50: val = g_rirblbase; break;
    case 0x54: val = g_rirbubase; break;
    case 0x58: val = (uint32_t)g_rirbwp | ((uint32_t)g_rirbintcnt << 16); break;
    case 0x5C: val = (uint32_t)g_rirbctl | ((uint32_t)g_rirbsts << 8) | ((uint32_t)g_rirbsize << 16); break;
    case 0x70: val = g_dplbase; break;
    case 0x74: val = g_dplubase; break;
    /* SD4 (Output Stream 0) @ 0x80 + 4*0x20 = 0x100 */
    case 0x100: val = (g_sd_ctl & 0x00FFFFFFU) | ((uint32_t)(g_sd_sts | ((g_sd_ctl & 2U) ? 0x20U : 0)) << 24); break;
    case 0x2104: /* SD4 LPIB alias */
    case 0x104:
        if (off >= 0x2000) ++alias_reads;
        ++pos_reads;
        val = link_position_locked();
        publish_position_locked(val);
        break;
    case 0x108: val = g_sd_cbl; break;
    case 0x10C: val = (uint32_t)g_sd_lvi; break;
    case 0x110: val = ((uint32_t)g_sd_fmt << 16) | 0x0020U; break; /* FIFOS=32 */
    case 0x118: val = g_sd_bdpl; break;
    case 0x11C: val = g_sd_bdpu; break;
    default: val = 0; break;
    }
    pthread_mutex_unlock(&g_hda_mu);
    val >>= ((off & 3U) * 8U);
    if (size == 1) return val & 0xFFU;
    if (size == 2) return val & 0xFFFFU;
    return val;
}

void bm_hda_mmio_write(uint64_t gpa, int size, uint64_t v64) { 
    if (bm_hda_pt_active()) {
        uint64_t base = g_bar0;
        if (!base || gpa < base || gpa-base >= BM_HDA_BAR0_SIZE) return;
        bm_hda_pt_write(gpa - base, size, v64); return;
    }
    pthread_mutex_lock(&g_hda_mu);
    if (!g_bar0 || gpa < g_bar0 || gpa - g_bar0 >= BM_HDA_BAR0_SIZE) {
        pthread_mutex_unlock(&g_hda_mu);
        return;
    }
    uint32_t off = (uint32_t)(gpa - g_bar0);
    uint64_t vmask = (size == 1) ? 0xFFULL : (size == 2) ? 0xFFFFULL : (size == 4) ? 0xFFFFFFFFULL : ~0ULL;
    uint32_t val = (uint32_t)(v64 & vmask);

    uint32_t aoff = off & ~3U;
    uint32_t sh = (off & 3U) * 8U;
    uint32_t wmask = (size == 1) ? (0xFFU << sh) : (size == 2 ? (0xFFFFU << sh) : 0xFFFFFFFFU);
    uint32_t wval = (val << sh) & wmask;
    if (aoff == 0x08) {
        g_gctl = (g_gctl & ~wmask) | wval;
        if (!(g_gctl & 1U)) { /* in reset */
            g_statests = 0;
            g_corbrp = g_corbwp = 0;
            g_corbctl = 0;
            g_rirbwp = 0;
            g_rirbctl = 0;
            g_intctl = g_ssync = g_dplbase = g_dplubase = 0;
            g_rirbsts = 0;
            g_sd_ctl = 0;
            g_sd_sts = 0;
            stream_locked(true);
        } else {
            g_statests = 0x0001U; /* Codec 0 enumerated! */
        }
    } else if (aoff == 0x0C) {
        uint32_t wm = wmask & 0xFFFFU;
        if (wm) g_wakeen = (uint16_t)((g_wakeen & ~wm) | (wval & wm));
        if (wmask & 0xFFFF0000U)
            g_statests &= (uint16_t)~(wval >> 16);
    } else if (aoff == 0x20) {
        g_intctl = (g_intctl & ~wmask) | wval;
    } else if (aoff == 0x34 || aoff == 0x38) {
        g_ssync = ((g_ssync & ~wmask) | wval) & 0xffU;
        stream_locked(false);
    } else if (aoff == 0x40) g_corblbase = (g_corblbase & ~wmask) | wval;
    else if (aoff == 0x44) g_corbubase = (g_corbubase & ~wmask) | wval;
    else if (aoff == 0x48) {
        if (wmask & 0x000000FFU) {
            g_corbwp = (uint16_t)(wval & 0xFFU); /* HDA CORBWP is [7:0] */
            process_corb();
        }
        if (wmask & 0xFFFF0000U) {
            if ((wval >> 16) & 0x8000U) g_corbrp = 0; /* CORB RP reset */
        }
    } else if (aoff == 0x4C) {
        if (wmask & 0x000000FFU) {
            g_corbctl = (uint8_t)(wval & 0xFFU);
            if (g_corbctl & 2U) process_corb();
        }
        if (wmask & 0x0000FF00U)
            g_corbsts &= (uint8_t)~((wval >> 8) & 0x01U);
    } else if (aoff == 0x50) g_rirblbase = (g_rirblbase & ~wmask) | wval;
    else if (aoff == 0x54) g_rirbubase = (g_rirbubase & ~wmask) | wval;
    else if (aoff == 0x58) {
        if ((wmask & 0x0000FFFFU) && (wval & 0x8000U)) g_rirbwp = 0;
        if (wmask & 0xFFFF0000U) {
            uint32_t m = (wmask >> 16) & 0xFFFFU;
            g_rirbintcnt = (uint16_t)((g_rirbintcnt & ~m) | ((wval >> 16) & m));
        }
    } else if (aoff == 0x5C) {
        if (wmask & 0x000000FFU) g_rirbctl = (uint8_t)(wval & 0xFFU);
        if (wmask & 0x0000FF00U) {
            g_rirbsts &= (uint8_t)~((wval >> 8) & 0x05U);
        }
    } else if (aoff == 0x70) {
        g_dplbase = ((g_dplbase & ~wmask) | wval) & ~126U;
        if (size == 8) g_dplubase = v64 >> 32;
        position_locked(g_sd_lpib);
    }
    else if (aoff == 0x74) {
        g_dplubase = (g_dplubase & ~wmask) | wval;
        position_locked(g_sd_lpib);
    }
    else if (aoff == 0x100) {
        uint32_t ctl_mask = wmask & 0x00FFFFFFU;
        if (ctl_mask) {
            g_sd_ctl = (g_sd_ctl & ~ctl_mask) | (wval & ctl_mask);
            if (g_sd_ctl & 1U) { /* SRST */
                g_sd_ctl = 1U; /* held until software releases SRST */
                g_sd_sts = 0;
                stream_locked(true);
            }
        }
        if (wmask & 0xFF000000U) {
            if ((g_sd_sts & 4U) && (wval & (4U<<24))) {
                unsigned us=(now_ns()-bcis_since)/1000;
                if(us>ack_max) ack_max=us;
                if(us>ack_window) ack_window=us;
            }
            g_sd_sts &= (uint8_t)~((wval >> 24) & 0x1CU);
        }
    } else if (aoff == 0x108) g_sd_cbl = (g_sd_cbl & ~wmask) | wval;
    else if (aoff == 0x10C) {
        if (wmask & 0x000000FFU) g_sd_lvi = (uint16_t)(wval & 0xFFU); /* HDA SD_LVI is 8-bit [7:0] */
    } else if (aoff == 0x110) {
        if (wmask & 0xFFFF0000U) {
            uint32_t m = (wmask >> 16) & 0xFFFFU;
            g_sd_fmt = (uint16_t)((g_sd_fmt & ~m) | ((wval >> 16) & m));
        }
    } else if (aoff == 0x118) g_sd_bdpl = (g_sd_bdpl & ~wmask) | wval;
    else if (aoff == 0x11C) g_sd_bdpu = (g_sd_bdpu & ~wmask) | wval;
    if (aoff >= 0x100 && aoff <= 0x11c && !(g_sd_ctl & 1U))
        stream_locked(false);
    publish_and_unlock();
}

void bm_hda_poll(void) {
    if (!bm_hda_ready() || !atomic_load_explicit(&g_poll_needed, memory_order_acquire)) return;
    pthread_mutex_lock(&g_hda_mu);
    if (g_corbrp != g_corbwp) process_corb();
    publish_and_unlock();
}

bool bm_hda_irq_pending(void) {
    if (bm_hda_pt_active()) return bm_hda_pt_irq_pending();
    return bm_hda_ready() && atomic_load_explicit(&g_enabled, memory_order_acquire) != 0;
}

void bm_hda_dump_stats(void) {
    if (bm_hda_pt_active()) { bm_hda_pt_dump_stats(); return; }
    pthread_mutex_lock(&g_hda_mu);
    unsigned active = g_alsa_active, ctl = g_gctl, sd = g_sd_ctl, dpl = g_dplbase & 1U;
    unsigned ack = ack_max, late = late_count, parked = parked_ticks, stalled = stale_ticks;
    unsigned reads = pos_reads, aliases = alias_reads;
    unsigned pos = g_sd_lpib, fmt = g_sd_fmt, peak = g_max_peak;
    unsigned long long corb = g_corb_cmds, updates = g_lpib_updates, xruns = g_alsa_xruns;
    unsigned long long ioc = g_ioc_count, frames = g_frames_out, writes = g_alsa_writes;
    pthread_mutex_unlock(&g_hda_mu);
    fprintf(stderr, "[HDA] alsa=%u gctl=0x%x corb=%llu sdctl=0x%x dpl=%u lpib=%u(%llu) xrun=%llu ioc=%llu fmt=0x%x frames=%llu wr=%llu peak=%u ack_max_us=%u late_ioc=%u parked=%u stalled=%u pos_reads=%u alias=%u\n",
            active, ctl, corb, sd, dpl, pos, updates, xruns, ioc, fmt, frames, writes, peak, ack, late, parked, stalled, reads, aliases);
}
