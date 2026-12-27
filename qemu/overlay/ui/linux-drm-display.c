/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Linux DRM/KMS dumb-buffer (+ /dev/fb0 fallback) and evdev direct display
 * backend for NuLLiSA / ChimeraVM-Linux standalone appliance mode.
 *
 * Activated when QEMU runs with `-display none` and `NULLISA_DISPLAY=1`.
 * Zero X11/Wayland/SDL/Mesa dependencies: renders directly via DRM dumb buffer
 * (with DRM_IOCTL_MODE_DIRTYFB for vmwgfx/simpledrm/virtio-gpu) or /dev/fb0,
 * and feeds /dev/input/event* directly into QEMU's input subsystem.
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"
#include "system/runstate.h"
#include "ui/console.h"
#include "ui/input.h"
#include "ui/linux-drm-display.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/fb.h>
#include <linux/input.h>
#include <linux/kd.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#if __has_include(<drm/drm.h>) && __has_include(<drm/drm_mode.h>)
#include <drm/drm.h>
#include <drm/drm_mode.h>
#elif __has_include(<libdrm/drm.h>) && __has_include(<libdrm/drm_mode.h>)
#include <libdrm/drm.h>
#include <libdrm/drm_mode.h>
#else
/* Stable Linux kernel DRM/KMS UAPI structs & ioctls (zero libdrm-dev dependency) */
#define DRM_IOCTL_BASE 'd'
#define DRM_IOWR(nr, type) _IOWR(DRM_IOCTL_BASE, nr, type)
struct drm_clip_rect { unsigned short x1, y1, x2, y2; };
struct drm_mode_modeinfo {
    uint32_t clock;
    uint16_t hdisplay, hsync_start, hsync_end, htotal, hskew;
    uint16_t vdisplay, vsync_start, vsync_end, vtotal, vscan;
    uint32_t vrefresh, flags, type;
    char name[32];
};
struct drm_mode_card_res {
    uint64_t fb_id_ptr, crtc_id_ptr, connector_id_ptr, encoder_id_ptr;
    uint32_t count_fbs, count_crtcs, count_connectors, count_encoders;
    uint32_t min_width, max_width, min_height, max_height;
};
struct drm_mode_crtc {
    uint64_t set_connectors_ptr;
    uint32_t count_connectors, crtc_id, fb_id, x, y, gamma_size, mode_valid;
    struct drm_mode_modeinfo mode;
};
struct drm_mode_get_connector {
    uint64_t encoders_ptr, modes_ptr, props_ptr, prop_values_ptr;
    uint32_t count_modes, count_props, count_encoders;
    uint32_t encoder_id, connector_id, connector_type, connector_type_id;
    uint32_t connection, mm_width, mm_height, subpixel, pad;
};
struct drm_mode_fb_cmd {
    uint32_t fb_id, width, height, pitch, bpp, depth, handle;
};
struct drm_mode_fb_dirty_cmd {
    uint32_t fb_id, flags, color, num_clips;
    uint64_t clips_ptr;
};
struct drm_mode_create_dumb {
    uint32_t height, width, bpp, flags, handle, pitch;
    uint64_t size;
};
struct drm_mode_map_dumb {
    uint32_t handle, pad;
    uint64_t offset;
};
struct drm_mode_destroy_dumb { uint32_t handle; };
#define DRM_IOCTL_MODE_GETRESOURCES DRM_IOWR(0xA0, struct drm_mode_card_res)
#define DRM_IOCTL_MODE_SETCRTC      DRM_IOWR(0xA2, struct drm_mode_crtc)
#define DRM_IOCTL_MODE_GETCONNECTOR DRM_IOWR(0xA7, struct drm_mode_get_connector)
#define DRM_IOCTL_MODE_ADDFB        DRM_IOWR(0xAE, struct drm_mode_fb_cmd)
#define DRM_IOCTL_MODE_RMFB         DRM_IOWR(0xAF, unsigned int)
#define DRM_IOCTL_MODE_DIRTYFB      DRM_IOWR(0xB1, struct drm_mode_fb_dirty_cmd)
#define DRM_IOCTL_MODE_CREATE_DUMB  DRM_IOWR(0xB2, struct drm_mode_create_dumb)
#define DRM_IOCTL_MODE_MAP_DUMB     DRM_IOWR(0xB3, struct drm_mode_map_dumb)
#define DRM_IOCTL_MODE_DESTROY_DUMB DRM_IOWR(0xB4, struct drm_mode_destroy_dumb)
#endif

#define LDRM_MAX_EVDEV 32
#define LDRM_REFRESH_MS 16
#define LDRM_RESCAN_MS  500
#define LDRM_EXIT_PICKER_CODE 84

/* Weak hooks into libEngine_el1.a & nullisa-svga3-pt.c */
extern bool engine_el1_svga3_active(void) __attribute__((weak));
extern bool engine_el1_svga3_guest_display(void) __attribute__((weak));
extern void engine_el1_svga3_blit_fb(const uint32_t *src_fb, uint32_t w, uint32_t h,
                                     uint32_t src_pitch_px) __attribute__((weak));
extern bool nullisa_svga3_pt_handoff_activate(void) __attribute__((weak));
extern bool nullisa_fwswitch_enabled(void) __attribute__((weak));
extern void nullisa_fwswitch_request_uefi(const char *handoff_arg) __attribute__((weak));

typedef struct EvdevSlot {
    int fd;
    int ev_idx;
    char name[64];
    bool has_abs;
    int abs_min_x, abs_max_x;
    int abs_min_y, abs_max_y;
    int cur_x, cur_y;
    bool abs_dirty;
    int rel_dx, rel_dy, rel_wh;
    bool have_last_abs;
    int last_abs_sx, last_abs_sy;
} EvdevSlot;

typedef struct LinuxDrmDisplay {
    DisplayChangeListener dcl;
    DisplaySurface *surface;

    /* Host framebuffer (DRM dumb buffer or /dev/fb0) */
    int drm_fd;
    uint32_t drm_fb_id;
    uint32_t drm_dumb_handle;
    int fb_fd;
    uint8_t *fb_map;
    size_t fb_size;
    uint32_t host_w, host_h, host_pitch;
    pixman_image_t *host_pix;

    /* Shadow buffer for fast line-diff dirty tracking & cursor composition */
    uint32_t *shadow_buf;
    pixman_image_t *shadow_pix;
    bool shadow_valid;
    bool dirty_full;
    bool dirty_rect;
    int dirty_x0, dirty_y0, dirty_x1, dirty_y1;

    /* Async background DRM_IOCTL_MODE_DIRTYFB presenter (ZERO QEMU BQL held during ioctl) */
    pthread_t present_thr;
    bool present_thr_started;
    pthread_mutex_t present_lock;
    pthread_cond_t present_cond;
    bool present_stop;
    bool present_pending;
    int present_x0, present_y0, present_x1, present_y1;

    /* Lightweight present telemetry */
    uint64_t stat_frames;
    uint64_t stat_skipped;
    uint64_t stat_submitted;
    uint64_t stat_ioctls;
    uint64_t stat_dirty_pixels;

    /* Viewport rectangle inside host_w x host_h (letterboxed aspect-preserving) */
    int vp_x, vp_y, vp_w, vp_h;
    int guest_w, guest_h;

    /* Hardware cursor emulation (overlay when guest uses cursor sprite) */
    QEMUCursor *cursor;
    bool cursor_visible;
    int cursor_x, cursor_y;

    /* Input state */
    EvdevSlot slots[LDRM_MAX_EVDEV];
    uint32_t opened_mask;
    QEMUTimer *rescan_timer;
    uint8_t mod_ctrl, mod_alt;
    bool returning_to_picker;
    int abs_x, abs_y;
    bool abs_valid;
    uint32_t dbg_ptr_logs;

    /* VT graphics mode */
    int tty_fd;

    /* SVGA3-PT handoff mode (ramfb -> SVGA3 BAR2 blit until vm3dmp takes over) */
    bool svga3_pt_mode;

    /* Boot Picker background preload handoff state */
    bool display_activated;
    QemuConsole *con_pending;
    char *preload_fifo;
    QEMUBH *preload_bh;
} LinuxDrmDisplay;

static LinuxDrmDisplay *g_ldrm;

static void ldrm_mark_dirty(LinuxDrmDisplay *s, int x0, int y0, int x1, int y1)
{
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > (int)s->host_w) x1 = (int)s->host_w;
    if (y1 > (int)s->host_h) y1 = (int)s->host_h;
    if (x1 <= x0 || y1 <= y0) {
        return;
    }
    if (!s->dirty_rect) {
        s->dirty_x0 = x0;
        s->dirty_y0 = y0;
        s->dirty_x1 = x1;
        s->dirty_y1 = y1;
        s->dirty_rect = true;
    } else {
        if (x0 < s->dirty_x0) s->dirty_x0 = x0;
        if (y0 < s->dirty_y0) s->dirty_y0 = y0;
        if (x1 > s->dirty_x1) s->dirty_x1 = x1;
        if (y1 > s->dirty_y1) s->dirty_y1 = y1;
    }
}

static void ldrm_compute_viewport(LinuxDrmDisplay *s, int gw, int gh)
{
    if (gw <= 0 || gh <= 0 || s->host_w == 0 || s->host_h == 0) {
        s->vp_x = 0;
        s->vp_y = 0;
        s->vp_w = (int)s->host_w;
        s->vp_h = (int)s->host_h;
        return;
    }
    if (gw == (int)s->host_w && gh == (int)s->host_h) {
        s->vp_x = 0;
        s->vp_y = 0;
        s->vp_w = gw;
        s->vp_h = gh;
        return;
    }
    /* Aspect-preserving scale to fill host screen cleanly. */
    int64_t scaled_w = ((int64_t)gw * (int64_t)s->host_h) / (int64_t)gh;
    if (scaled_w <= (int64_t)s->host_w) {
        s->vp_w = (int)scaled_w;
        s->vp_h = (int)s->host_h;
    } else {
        s->vp_w = (int)s->host_w;
        s->vp_h = (int)(((int64_t)gh * (int64_t)s->host_w) / (int64_t)gw);
    }
    if (s->vp_w < 1) s->vp_w = 1;
    if (s->vp_h < 1) s->vp_h = 1;
    s->vp_x = ((int)s->host_w - s->vp_w) / 2;
    s->vp_y = ((int)s->host_h - s->vp_h) / 2;
}

static bool ldrm_can_direct_copy(const LinuxDrmDisplay *s)
{
    if (!s->surface || s->cursor_visible) {
        return false;
    }
    int sw = surface_width(s->surface);
    int sh = surface_height(s->surface);
    if (sw <= 0 || sh <= 0) {
        return false;
    }
    pixman_format_code_t fmt = surface_format(s->surface);
    bool fast32 = (fmt == PIXMAN_x8r8g8b8 || fmt == PIXMAN_a8r8g8b8);
    return fast32 && s->vp_x == 0 && s->vp_y == 0 &&
           s->vp_w == sw && s->vp_h == sh &&
           sw == (int)s->host_w && sh == (int)s->host_h;
}

static void ldrm_sync_shadow_full(LinuxDrmDisplay *s)
{
    if (!s->surface || !s->shadow_buf) {
        return;
    }
    int sw = surface_width(s->surface);
    int sh = surface_height(s->surface);
    if (sw != (int)s->host_w || sh != (int)s->host_h) {
        return;
    }
    pixman_format_code_t fmt = surface_format(s->surface);
    if (fmt != PIXMAN_x8r8g8b8 && fmt != PIXMAN_a8r8g8b8) {
        return;
    }
    const uint8_t *src = surface_data(s->surface);
    int sstride = surface_stride(s->surface);
    if (sstride == (int)s->host_w * 4) {
        memcpy(s->shadow_buf, src, (size_t)s->host_w * (size_t)s->host_h * 4u);
    } else {
        for (int y = 0; y < sh; y++) {
            memcpy(s->shadow_buf + (size_t)y * s->host_w,
                   src + (size_t)y * sstride, (size_t)sw * 4u);
        }
    }
}

static void *ldrm_present_thread(void *opaque)
{
    LinuxDrmDisplay *s = opaque;

    pthread_mutex_lock(&s->present_lock);
    for (;;) {
        while (!s->present_pending && !s->present_stop) {
            pthread_cond_wait(&s->present_cond, &s->present_lock);
        }
        if (s->present_stop) {
            break;
        }
        int x0 = s->present_x0;
        int y0 = s->present_y0;
        int x1 = s->present_x1;
        int y1 = s->present_y1;
        s->present_pending = false;
        pthread_mutex_unlock(&s->present_lock);

        if (s->drm_fd >= 0 && s->drm_fb_id != 0 && x1 > x0 && y1 > y0) {
            struct drm_clip_rect clip = {
                .x1 = (unsigned short)x0,
                .y1 = (unsigned short)y0,
                .x2 = (unsigned short)x1,
                .y2 = (unsigned short)y1,
            };
            struct drm_mode_fb_dirty_cmd dcmd = {
                .fb_id = s->drm_fb_id,
                .num_clips = 1,
                .clips_ptr = (uintptr_t)&clip,
            };
            (void)ioctl(s->drm_fd, DRM_IOCTL_MODE_DIRTYFB, &dcmd);
            __atomic_fetch_add(&s->stat_ioctls, 1ULL, __ATOMIC_RELAXED);
        }

        pthread_mutex_lock(&s->present_lock);
    }
    pthread_mutex_unlock(&s->present_lock);
    return NULL;
}

static void ldrm_queue_dirtyfb(LinuxDrmDisplay *s, int x0, int y0, int x1, int y1)
{
    if (s->drm_fd < 0 || s->drm_fb_id == 0 || x1 <= x0 || y1 <= y0) {
        return;
    }
    if (s->present_thr_started) {
        pthread_mutex_lock(&s->present_lock);
        if (!s->present_pending) {
            s->present_x0 = x0;
            s->present_y0 = y0;
            s->present_x1 = x1;
            s->present_y1 = y1;
            s->present_pending = true;
            pthread_cond_signal(&s->present_cond);
        } else {
            if (x0 < s->present_x0) s->present_x0 = x0;
            if (y0 < s->present_y0) s->present_y0 = y0;
            if (x1 > s->present_x1) s->present_x1 = x1;
            if (y1 > s->present_y1) s->present_y1 = y1;
        }
        pthread_mutex_unlock(&s->present_lock);
    } else {
        struct drm_clip_rect clip = {
            .x1 = (unsigned short)x0,
            .y1 = (unsigned short)y0,
            .x2 = (unsigned short)x1,
            .y2 = (unsigned short)y1,
        };
        struct drm_mode_fb_dirty_cmd dcmd = {
            .fb_id = s->drm_fb_id,
            .num_clips = 1,
            .clips_ptr = (uintptr_t)&clip,
        };
        (void)ioctl(s->drm_fd, DRM_IOCTL_MODE_DIRTYFB, &dcmd);
        s->stat_ioctls++;
    }
}

static void ldrm_present_rect(LinuxDrmDisplay *s, int x0, int y0, int x1, int y1)
{
    if (s->svga3_pt_mode) {
        if (engine_el1_svga3_guest_display && engine_el1_svga3_guest_display()) {
            return;
        }
        if (engine_el1_svga3_blit_fb && s->host_w > 0 && s->host_h > 0) {
            s->stat_frames++;
            s->stat_submitted++;
            if (ldrm_can_direct_copy(s)) {
                engine_el1_svga3_blit_fb((const uint32_t *)surface_data(s->surface),
                                         s->host_w, s->host_h,
                                         (uint32_t)(surface_stride(s->surface) / 4));
            } else if (s->shadow_buf) {
                engine_el1_svga3_blit_fb(s->shadow_buf, s->host_w, s->host_h, s->host_w);
            }
        }
        return;
    }
    if (!s->fb_map || !s->shadow_buf) {
        return;
    }
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > (int)s->host_w) x1 = (int)s->host_w;
    if (y1 > (int)s->host_h) y1 = (int)s->host_h;
    if (x1 <= x0 || y1 <= y0) {
        return;
    }

    s->stat_frames++;
    int rw = x1 - x0;
    int sub_x0 = x0, sub_y0 = y0, sub_x1 = x1, sub_y1 = y1;

    if (ldrm_can_direct_copy(s)) {
        /*
         * Fast scanline diff in cached RAM (surface_data vs shadow_buf):
         * hvdbt_direct_sync() marks vga.vram dirty every 16ms even when idle.
         * Diffing cached RAM avoids writing unchanged pixels to WC fb_map and
         * skips DRM_IOCTL_MODE_DIRTYFB completely on idle frames.
         */
        const uint8_t *src = surface_data(s->surface);
        int sstride = surface_stride(s->surface);
        if (!s->shadow_valid) {
            if (x0 == 0 && rw == (int)s->host_w &&
                sstride == (int)s->host_pitch && sstride == (int)s->host_w * 4) {
                size_t bytes = (size_t)(y1 - y0) * s->host_pitch;
                memcpy(s->shadow_buf + (size_t)y0 * s->host_w, src + (size_t)y0 * sstride, bytes);
                memcpy(s->fb_map + (size_t)y0 * s->host_pitch, src + (size_t)y0 * sstride, bytes);
            } else {
                for (int y = y0; y < y1; y++) {
                    const uint8_t *srow = src + (size_t)y * sstride + (size_t)x0 * 4u;
                    memcpy(s->shadow_buf + (size_t)y * s->host_w + (size_t)x0, srow, (size_t)rw * 4u);
                    memcpy(s->fb_map + (size_t)y * s->host_pitch + (size_t)x0 * 4u, srow, (size_t)rw * 4u);
                }
            }
            if (x0 == 0 && y0 == 0 && x1 == (int)s->host_w && y1 == (int)s->host_h) {
                s->shadow_valid = true;
            }
        } else {
            int dx0 = x1, dy0 = y1, dx1 = x0, dy1 = y0;
            size_t row_bytes = (size_t)rw * 4u;
            for (int y = y0; y < y1; y++) {
                const uint32_t *srow = (const uint32_t *)(src + (size_t)y * sstride) + x0;
                uint32_t *shrow = s->shadow_buf + (size_t)y * s->host_w + (size_t)x0;
                if (memcmp(srow, shrow, row_bytes) == 0) {
                    continue;
                }
                int lx = 0;
                int rx = rw;
                while (lx + 2 <= rx &&
                       *(const uint64_t *)(srow + lx) == *(const uint64_t *)(shrow + lx)) {
                    lx += 2;
                }
                while (lx < rx && srow[lx] == shrow[lx]) {
                    lx++;
                }
                while (rx - 2 >= lx &&
                       *(const uint64_t *)(srow + rx - 2) == *(const uint64_t *)(shrow + rx - 2)) {
                    rx -= 2;
                }
                while (rx > lx && srow[rx - 1] == shrow[rx - 1]) {
                    rx--;
                }
                if (rx > lx) {
                    size_t span_bytes = (size_t)(rx - lx) * 4u;
                    memcpy(shrow + lx, srow + lx, span_bytes);
                    memcpy(s->fb_map + (size_t)y * s->host_pitch + (size_t)(x0 + lx) * 4u,
                           srow + lx, span_bytes);
                    if (x0 + lx < dx0) dx0 = x0 + lx;
                    if (x0 + rx > dx1) dx1 = x0 + rx;
                    if (y < dy0) dy0 = y;
                    if (y + 1 > dy1) dy1 = y + 1;
                }
            }
            if (dx1 <= dx0 || dy1 <= dy0) {
                s->stat_skipped++;
                return;
            }
            sub_x0 = dx0;
            sub_y0 = dy0;
            sub_x1 = dx1;
            sub_y1 = dy1;
        }
    } else {
        for (int y = y0; y < y1; y++) {
            memcpy(s->fb_map + (size_t)y * s->host_pitch + (size_t)x0 * 4u,
                   s->shadow_buf + (size_t)y * s->host_w + (size_t)x0,
                   (size_t)rw * 4u);
        }
    }

    /* Overlay software cursor directly on live framebuffer if active */
    if (s->cursor_visible && s->cursor && s->guest_w > 0 && s->guest_h > 0) {
        int cx = s->vp_x + (int)(((int64_t)(s->cursor_x - s->cursor->hot_x) * s->vp_w) / s->guest_w);
        int cy = s->vp_y + (int)(((int64_t)(s->cursor_y - s->cursor->hot_y) * s->vp_h) / s->guest_h);
        int cw = s->cursor->width;
        int ch = s->cursor->height;
        for (int py = 0; py < ch; py++) {
            int dy = cy + py;
            if (dy < 0 || dy >= (int)s->host_h) {
                continue;
            }
            uint32_t *dst_row = (uint32_t *)(s->fb_map + (size_t)dy * s->host_pitch);
            const uint32_t *src_row = s->cursor->data + (size_t)py * cw;
            for (int px = 0; px < cw; px++) {
                int dx = cx + px;
                if (dx < 0 || dx >= (int)s->host_w) {
                    continue;
                }
                uint32_t sp = src_row[px];
                uint32_t a = sp >> 24;
                if (a == 0) {
                    continue;
                }
                if (a == 255) {
                    dst_row[dx] = sp & 0x00FFFFFFu;
                } else {
                    uint32_t dp = dst_row[dx];
                    uint32_t ia = 255u - a;
                    uint32_t r = ((((sp >> 16) & 0xFFu) * a) + (((dp >> 16) & 0xFFu) * ia)) / 255u;
                    uint32_t g = ((((sp >> 8) & 0xFFu) * a) + (((dp >> 8) & 0xFFu) * ia)) / 255u;
                    uint32_t b = (((sp & 0xFFu) * a) + ((dp & 0xFFu) * ia)) / 255u;
                    dst_row[dx] = (r << 16) | (g << 8) | b;
                }
            }
        }
        sub_x0 = 0;
        sub_y0 = 0;
        sub_x1 = (int)s->host_w;
        sub_y1 = (int)s->host_h;
    }

    s->stat_submitted++;
    s->stat_dirty_pixels += (uint64_t)(sub_x1 - sub_x0) * (uint64_t)(sub_y1 - sub_y0);
    ldrm_queue_dirtyfb(s, sub_x0, sub_y0, sub_x1, sub_y1);
}

static void ldrm_render_surface_rect(LinuxDrmDisplay *s, int gx, int gy, int gw, int gh)
{
    if (!s->surface || !s->shadow_buf || !s->shadow_pix ||
        (!s->fb_map && !s->svga3_pt_mode)) {
        return;
    }
    if (s->svga3_pt_mode && engine_el1_svga3_guest_display &&
        engine_el1_svga3_guest_display()) {
        return;
    }
    int sw = surface_width(s->surface);
    int sh = surface_height(s->surface);
    if (sw <= 0 || sh <= 0) {
        return;
    }

    /* Fast path: exact 1:1 32-bit xRGB/ARGB match */
    pixman_format_code_t fmt = surface_format(s->surface);
    bool fast32 = (fmt == PIXMAN_x8r8g8b8 || fmt == PIXMAN_a8r8g8b8);
    if (fast32 && s->vp_w == sw && s->vp_h == sh) {
        if (gx < 0) { gw += gx; gx = 0; }
        if (gy < 0) { gh += gy; gy = 0; }
        if (gx + gw > sw) gw = sw - gx;
        if (gy + gh > sh) gh = sh - gy;
        if (gw <= 0 || gh <= 0) {
            return;
        }
        if (ldrm_can_direct_copy(s)) {
            /* Deferred single-copy in ldrm_present_rect(): avoid shadow_buf hop. */
            ldrm_mark_dirty(s, gx, gy, gx + gw, gy + gh);
            return;
        }
        const uint8_t *src = surface_data(s->surface);
        int sstride = surface_stride(s->surface);
        for (int row = 0; row < gh; row++) {
            int dy = s->vp_y + gy + row;
            if (dy < 0 || dy >= (int)s->host_h) continue;
            memcpy(s->shadow_buf + (size_t)dy * s->host_w + (size_t)(s->vp_x + gx),
                   src + (size_t)(gy + row) * sstride + (size_t)gx * 4u,
                   (size_t)gw * 4u);
        }
        ldrm_mark_dirty(s, s->vp_x + gx, s->vp_y + gy,
                        s->vp_x + gx + gw, s->vp_y + gy + gh);
        return;
    }

    /* General pixman scale + format conversion */
    pixman_image_t *src_img = s->surface->image;
    if (!src_img) {
        return;
    }
    pixman_transform_t tf;
    pixman_transform_init_identity(&tf);
    double sx = (double)sw / (double)s->vp_w;
    double sy = (double)sh / (double)s->vp_h;
    pixman_transform_scale(&tf, NULL,
                           pixman_double_to_fixed(sx),
                           pixman_double_to_fixed(sy));
    pixman_image_set_transform(src_img, &tf);
    pixman_image_set_filter(src_img, PIXMAN_FILTER_BILINEAR, NULL, 0);

    int dx0 = s->vp_x + (int)(((int64_t)gx * s->vp_w) / sw) - 1;
    int dy0 = s->vp_y + (int)(((int64_t)gy * s->vp_h) / sh) - 1;
    int dx1 = s->vp_x + (int)(((int64_t)(gx + gw) * s->vp_w + sw - 1) / sw) + 1;
    int dy1 = s->vp_y + (int)(((int64_t)(gy + gh) * s->vp_h + sh - 1) / sh) + 1;
    if (dx0 < s->vp_x) dx0 = s->vp_x;
    if (dy0 < s->vp_y) dy0 = s->vp_y;
    if (dx1 > s->vp_x + s->vp_w) dx1 = s->vp_x + s->vp_w;
    if (dy1 > s->vp_y + s->vp_h) dy1 = s->vp_y + s->vp_h;

    if (dx1 > dx0 && dy1 > dy0) {
        pixman_image_composite32(PIXMAN_OP_SRC,
                                 src_img, NULL, s->shadow_pix,
                                 dx0 - s->vp_x, dy0 - s->vp_y,
                                 0, 0,
                                 dx0, dy0,
                                 dx1 - dx0, dy1 - dy0);
        ldrm_mark_dirty(s, dx0, dy0, dx1, dy1);
    }

    /* Reset transform on shared surface image */
    pixman_transform_init_identity(&tf);
    pixman_image_set_transform(src_img, &tf);
}

static void ldrm_gfx_update(DisplayChangeListener *dcl,
                            int x, int y, int w, int h)
{
    LinuxDrmDisplay *s = container_of(dcl, LinuxDrmDisplay, dcl);
    ldrm_render_surface_rect(s, x, y, w, h);
}

static void ldrm_gfx_switch(DisplayChangeListener *dcl,
                            DisplaySurface *new_surface)
{
    LinuxDrmDisplay *s = container_of(dcl, LinuxDrmDisplay, dcl);
    s->surface = new_surface;
    if (!new_surface || !s->shadow_buf) {
        return;
    }
    int sw = surface_width(new_surface);
    int sh = surface_height(new_surface);
    if (sw != s->guest_w || sh != s->guest_h) {
        s->guest_w = sw;
        s->guest_h = sh;
        ldrm_compute_viewport(s, sw, sh);
        memset(s->shadow_buf, 0, (size_t)s->host_w * (size_t)s->host_h * 4u);
        s->shadow_valid = false;
        s->dirty_full = true;
    }
    ldrm_render_surface_rect(s, 0, 0, sw, sh);
}

static void ldrm_mouse_set(DisplayChangeListener *dcl, int x, int y, bool on)
{
    LinuxDrmDisplay *s = container_of(dcl, LinuxDrmDisplay, dcl);
    if (s->cursor_visible != on || s->cursor_x != x || s->cursor_y != y) {
        bool turning_on = (!s->cursor_visible && on);
        if (turning_on && ldrm_can_direct_copy(s)) {
            ldrm_sync_shadow_full(s);
        }
        s->cursor_visible = on;
        s->cursor_x = x;
        s->cursor_y = y;
        s->dirty_full = true;
    }
}

static void ldrm_cursor_define(DisplayChangeListener *dcl, QEMUCursor *cursor)
{
    LinuxDrmDisplay *s = container_of(dcl, LinuxDrmDisplay, dcl);
    if (ldrm_can_direct_copy(s)) {
        ldrm_sync_shadow_full(s);
    }
    cursor_unref(s->cursor);
    s->cursor = cursor_ref(cursor);
    s->dirty_full = true;
}

static void ldrm_refresh(DisplayChangeListener *dcl)
{
    LinuxDrmDisplay *s = container_of(dcl, LinuxDrmDisplay, dcl);
    if (s->svga3_pt_mode && engine_el1_svga3_guest_display &&
        engine_el1_svga3_guest_display()) {
        return;
    }
    qemu_console_hw_update(dcl->con);
    if (!s->fb_map && !s->svga3_pt_mode) {
        return;
    }
    if (s->dirty_full) {
        s->dirty_full = false;
        s->dirty_rect = false;
        ldrm_present_rect(s, 0, 0, (int)s->host_w, (int)s->host_h);
    } else if (s->dirty_rect) {
        int x0 = s->dirty_x0, y0 = s->dirty_y0;
        int x1 = s->dirty_x1, y1 = s->dirty_y1;
        s->dirty_rect = false;
        ldrm_present_rect(s, x0, y0, x1, y1);
    }
}

static const DisplayChangeListenerOps ldrm_dcl_ops = {
    .dpy_name          = "linux-drm",
    .dpy_gfx_update    = ldrm_gfx_update,
    .dpy_gfx_switch    = ldrm_gfx_switch,
    .dpy_refresh       = ldrm_refresh,
    .dpy_mouse_set     = ldrm_mouse_set,
    .dpy_cursor_define = ldrm_cursor_define,
};

/* ---- Evdev input handling (integrated into QEMU main loop) ---- */

static void ldrm_close_evdev_slot(LinuxDrmDisplay *s, int slot_idx)
{
    EvdevSlot *sl = &s->slots[slot_idx];
    if (sl->fd >= 0) {
        qemu_set_fd_handler(sl->fd, NULL, NULL, NULL);
        (void)ioctl(sl->fd, EVIOCGRAB, 0);
        close(sl->fd);
        sl->fd = -1;
    }
    if (sl->ev_idx >= 0 && sl->ev_idx < LDRM_MAX_EVDEV) {
        s->opened_mask &= ~(1u << sl->ev_idx);
    }
    sl->ev_idx = -1;
}

static void ldrm_send_abs_mapped(LinuxDrmDisplay *s, EvdevSlot *sl)
{
    int64_t rx = (int64_t)sl->abs_max_x - sl->abs_min_x;
    int64_t ry = (int64_t)sl->abs_max_y - sl->abs_min_y;
    if (rx <= 0 || ry <= 0) {
        return;
    }

    /* Map host absolute coordinates into letterboxed viewport (skip letterbox once vm3dmp owns screen) */
    double nx = (double)(sl->cur_x - sl->abs_min_x) / (double)rx;
    double ny = (double)(sl->cur_y - sl->abs_min_y) / (double)ry;
    bool svga3_owned = s->svga3_pt_mode && engine_el1_svga3_guest_display &&
                       engine_el1_svga3_guest_display();
    if (!svga3_owned && s->host_w > 0 && s->host_h > 0 && s->vp_w > 0 && s->vp_h > 0) {
        double hx = nx * (double)s->host_w;
        double hy = ny * (double)s->host_h;
        nx = (hx - (double)s->vp_x) / (double)s->vp_w;
        ny = (hy - (double)s->vp_y) / (double)s->vp_h;
    }
    if (nx < 0.0) nx = 0.0;
    if (nx > 1.0) nx = 1.0;
    if (ny < 0.0) ny = 0.0;
    if (ny > 1.0) ny = 1.0;

    int qx = (int)(nx * INPUT_EVENT_ABS_MAX + 0.5);
    int qy = (int)(ny * INPUT_EVENT_ABS_MAX + 0.5);
    if (qx < 0) qx = 0; else if (qx > INPUT_EVENT_ABS_MAX) qx = INPUT_EVENT_ABS_MAX;
    if (qy < 0) qy = 0; else if (qy > INPUT_EVENT_ABS_MAX) qy = INPUT_EVENT_ABS_MAX;
    s->abs_x = qx;
    s->abs_y = qy;
    s->abs_valid = true;

    bool is_abs = qemu_input_is_absolute(s->dcl.con);
    if (s->dbg_ptr_logs < 4u) {
        s->dbg_ptr_logs++;
        fprintf(stderr, "[LINUX-DRM] evdev ABS '%s' raw=(%d,%d) -> q=(%d,%d) is_abs=%d svga3=%d\n",
                sl->name, sl->cur_x, sl->cur_y, qx, qy, is_abs ? 1 : 0, svga3_owned ? 1 : 0);
    }

    if (is_abs) {
        qemu_input_queue_abs(s->dcl.con, INPUT_AXIS_X, qx, 0, INPUT_EVENT_ABS_MAX);
        qemu_input_queue_abs(s->dcl.con, INPUT_AXIS_Y, qy, 0, INPUT_EVENT_ABS_MAX);
    } else {
        int gx = (int)(nx * (double)(s->guest_w > 0 ? s->guest_w : 1024));
        int gy = (int)(ny * (double)(s->guest_h > 0 ? s->guest_h : 768));
        if (sl->have_last_abs) {
            int dx = gx - sl->last_abs_sx;
            int dy = gy - sl->last_abs_sy;
            if (dx != 0) {
                qemu_input_queue_rel(s->dcl.con, INPUT_AXIS_X, dx);
            }
            if (dy != 0) {
                qemu_input_queue_rel(s->dcl.con, INPUT_AXIS_Y, dy);
            }
        }
        sl->last_abs_sx = gx;
        sl->last_abs_sy = gy;
        sl->have_last_abs = true;
    }
}

static void ldrm_evdev_read(void *opaque)
{
    EvdevSlot *sl = opaque;
    LinuxDrmDisplay *s = g_ldrm;
    if (!s || sl->fd < 0) {
        return;
    }

    struct input_event ev;
    bool need_sync = false;

    for (;;) {
        ssize_t n = read(sl->fd, &ev, sizeof(ev));
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            }
            /* Device unplugged */
            int idx = (int)(sl - s->slots);
            ldrm_close_evdev_slot(s, idx);
            return;
        }
        if (n != (ssize_t)sizeof(ev)) {
            break;
        }

        if (ev.type == EV_KEY) {
            /* Track Ctrl+Alt+Backspace -> return to Boot Picker */
            if (ev.code == KEY_LEFTCTRL) {
                if (ev.value) s->mod_ctrl |= 1u; else s->mod_ctrl &= (uint8_t)~1u;
            } else if (ev.code == KEY_RIGHTCTRL) {
                if (ev.value) s->mod_ctrl |= 2u; else s->mod_ctrl &= (uint8_t)~2u;
            } else if (ev.code == KEY_LEFTALT) {
                if (ev.value) s->mod_alt |= 1u; else s->mod_alt &= (uint8_t)~1u;
            } else if (ev.code == KEY_RIGHTALT) {
                if (ev.value) s->mod_alt |= 2u; else s->mod_alt &= (uint8_t)~2u;
            }

            if (ev.code == KEY_BACKSPACE && ev.value == 1 &&
                s->mod_ctrl && s->mod_alt) {
                if (nullisa_fwswitch_enabled && nullisa_fwswitch_enabled() &&
                    nullisa_fwswitch_request_uefi) {
                    fprintf(stderr, "[LINUX-DRM] Ctrl+Alt+Backspace -> hot-switching to UEFI Boot Picker\n");
                    nullisa_fwswitch_request_uefi(NULL);
                    return;
                }
                if (!s->returning_to_picker) {
                    s->returning_to_picker = true;
                    fprintf(stderr, "[LINUX-DRM] Ctrl+Alt+Backspace -> returning to Boot Picker\n");
                    qemu_system_shutdown_request_with_code(SHUTDOWN_CAUSE_HOST_UI,
                                                           LDRM_EXIT_PICKER_CODE);
                    return;
                }
            }

            if (ev.code == BTN_LEFT || ev.code == BTN_RIGHT || ev.code == BTN_MIDDLE ||
                ev.code == BTN_SIDE || ev.code == BTN_EXTRA) {
                if (sl->abs_dirty) {
                    sl->abs_dirty = false;
                    ldrm_send_abs_mapped(s, sl);
                    qemu_input_event_sync();
                }
                InputButton btn = INPUT_BUTTON_LEFT;
                switch (ev.code) {
                case BTN_LEFT:   btn = INPUT_BUTTON_LEFT; break;
                case BTN_RIGHT:  btn = INPUT_BUTTON_RIGHT; break;
                case BTN_MIDDLE: btn = INPUT_BUTTON_MIDDLE; break;
                case BTN_SIDE:   btn = INPUT_BUTTON_SIDE; break;
                case BTN_EXTRA:  btn = INPUT_BUTTON_EXTRA; break;
                default: break;
                }
                qemu_input_queue_btn(s->dcl.con, btn, ev.value != 0);
                need_sync = true;
            } else if (ev.value == 0 || ev.value == 1 || ev.value == 2) {
                /* Skip auto-repeat (2) if guest handles repeat itself, or forward press */
                if (ev.value != 2) {
                    qemu_input_event_send_key_linux(s->dcl.con, ev.code, ev.value != 0);
                }
            }
        } else if (ev.type == EV_REL) {
            if (ev.code == REL_X) {
                sl->rel_dx += ev.value;
            } else if (ev.code == REL_Y) {
                sl->rel_dy += ev.value;
            } else if (ev.code == REL_WHEEL) {
                sl->rel_wh += ev.value;
            }
        } else if (ev.type == EV_ABS && sl->has_abs) {
            if (ev.code == ABS_X) {
                sl->cur_x = ev.value;
                sl->abs_dirty = true;
            } else if (ev.code == ABS_Y) {
                sl->cur_y = ev.value;
                sl->abs_dirty = true;
            }
        } else if (ev.type == EV_SYN && ev.code == SYN_REPORT) {
            if (sl->abs_dirty) {
                sl->abs_dirty = false;
                ldrm_send_abs_mapped(s, sl);
                need_sync = true;
            }
            if (sl->rel_dx != 0 || sl->rel_dy != 0) {
                int rdx = sl->rel_dx;
                int rdy = sl->rel_dy;
                sl->rel_dx = 0;
                sl->rel_dy = 0;
                bool is_abs = qemu_input_is_absolute(s->dcl.con);
                if (s->dbg_ptr_logs < 4u) {
                    s->dbg_ptr_logs++;
                    fprintf(stderr, "[LINUX-DRM] evdev REL '%s' d=(%d,%d) is_abs=%d\n",
                            sl->name, rdx, rdy, is_abs ? 1 : 0);
                }
                if (is_abs) {
                    /* Active guest pointer is usb-tablet (ABS-only): accumulate relative
                     * deltas into normalized absolute coordinates so event6 (REL mouse)
                     * moves the same cursor that receives BTN_LEFT/RIGHT clicks. */
                    int ref_w = (s->host_w > 0) ? (int)s->host_w : 1280;
                    int ref_h = (s->host_h > 0) ? (int)s->host_h : 800;
                    int dx_abs = (int)((int64_t)rdx * INPUT_EVENT_ABS_MAX / ref_w);
                    int dy_abs = (int)((int64_t)rdy * INPUT_EVENT_ABS_MAX / ref_h);
                    if (rdx != 0 && dx_abs == 0) dx_abs = (rdx > 0) ? 1 : -1;
                    if (rdy != 0 && dy_abs == 0) dy_abs = (rdy > 0) ? 1 : -1;
                    int nx_abs = s->abs_x + dx_abs;
                    int ny_abs = s->abs_y + dy_abs;
                    if (nx_abs < 0) nx_abs = 0;
                    else if (nx_abs > INPUT_EVENT_ABS_MAX) nx_abs = INPUT_EVENT_ABS_MAX;
                    if (ny_abs < 0) ny_abs = 0;
                    else if (ny_abs > INPUT_EVENT_ABS_MAX) ny_abs = INPUT_EVENT_ABS_MAX;
                    s->abs_x = nx_abs;
                    s->abs_y = ny_abs;
                    s->abs_valid = true;
                    qemu_input_queue_abs(s->dcl.con, INPUT_AXIS_X, nx_abs, 0, INPUT_EVENT_ABS_MAX);
                    qemu_input_queue_abs(s->dcl.con, INPUT_AXIS_Y, ny_abs, 0, INPUT_EVENT_ABS_MAX);
                } else {
                    if (rdx != 0) {
                        qemu_input_queue_rel(s->dcl.con, INPUT_AXIS_X, rdx);
                    }
                    if (rdy != 0) {
                        qemu_input_queue_rel(s->dcl.con, INPUT_AXIS_Y, rdy);
                    }
                }
                need_sync = true;
            }
            if (sl->rel_wh != 0) {
                InputButton wb = sl->rel_wh > 0 ? INPUT_BUTTON_WHEEL_UP : INPUT_BUTTON_WHEEL_DOWN;
                int steps = sl->rel_wh > 0 ? sl->rel_wh : -sl->rel_wh;
                if (steps > 8) steps = 8;
                for (int w = 0; w < steps; w++) {
                    qemu_input_queue_btn(s->dcl.con, wb, true);
                    qemu_input_event_sync();
                    qemu_input_queue_btn(s->dcl.con, wb, false);
                    qemu_input_event_sync();
                }
                sl->rel_wh = 0;
            }
            if (need_sync) {
                qemu_input_event_sync();
                need_sync = false;
            }
        }
    }

    if (need_sync) {
        qemu_input_event_sync();
    }
}

static void ldrm_rescan_evdev(LinuxDrmDisplay *s, bool initial)
{
    for (int i = 0; i < LDRM_MAX_EVDEV; i++) {
        if (s->opened_mask & (1u << i)) {
            continue;
        }
        int free_slot = -1;
        for (int j = 0; j < LDRM_MAX_EVDEV; j++) {
            if (s->slots[j].fd < 0) {
                free_slot = j;
                break;
            }
        }
        if (free_slot < 0) {
            break;
        }
        char path[32];
        snprintf(path, sizeof(path), "/dev/input/event%d", i);
        int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) {
            continue;
        }
        int grabbed = (ioctl(fd, EVIOCGRAB, 1) == 0) ? 1 : 0;
        EvdevSlot *sl = &s->slots[free_slot];
        memset(sl, 0, sizeof(*sl));
        sl->fd = fd;
        sl->ev_idx = i;
        snprintf(sl->name, sizeof(sl->name), "?");
        (void)ioctl(fd, EVIOCGNAME(sizeof(sl->name)), sl->name);

        struct input_absinfo ax, ay;
        if (ioctl(fd, EVIOCGABS(ABS_X), &ax) == 0 &&
            ioctl(fd, EVIOCGABS(ABS_Y), &ay) == 0 &&
            ax.maximum > ax.minimum && ay.maximum > ay.minimum) {
            sl->has_abs = true;
            sl->abs_min_x = ax.minimum;
            sl->abs_max_x = ax.maximum;
            sl->abs_min_y = ay.minimum;
            sl->abs_max_y = ay.maximum;
            sl->cur_x = ax.value;
            sl->cur_y = ay.value;
        }

        s->opened_mask |= (1u << i);
        qemu_set_fd_handler(fd, ldrm_evdev_read, NULL, sl);
        fprintf(stderr, "[LINUX-DRM] %sinput %s '%s' grab=%d abs=%d\n",
                initial ? "" : "hot-added ", path, sl->name, grabbed, sl->has_abs ? 1 : 0);
    }
}

static void ldrm_rescan_cb(void *opaque)
{
    LinuxDrmDisplay *s = opaque;
    ldrm_rescan_evdev(s, false);
    timer_mod(s->rescan_timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + LDRM_RESCAN_MS);
}

/* ---- Host DRM / fb0 open ---- */

static bool ldrm_open_drm(LinuxDrmDisplay *s)
{
    for (int card = 0; card < 4; card++) {
        char path[32];
        snprintf(path, sizeof(path), "/dev/dri/card%d", card);
        int fd = open(path, O_RDWR | O_CLOEXEC);
        if (fd < 0) {
            continue;
        }
        struct drm_mode_card_res res;
        memset(&res, 0, sizeof(res));
        if (ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) != 0 ||
            res.count_connectors == 0 || res.count_crtcs == 0) {
            close(fd);
            continue;
        }
        uint32_t conns[16] = {0}, crtcs[16] = {0};
        if (res.count_connectors > 16) res.count_connectors = 16;
        if (res.count_crtcs > 16) res.count_crtcs = 16;
        res.connector_id_ptr = (uintptr_t)conns;
        res.crtc_id_ptr = (uintptr_t)crtcs;
        res.count_fbs = 0;
        res.count_encoders = 0;
        if (ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) != 0) {
            close(fd);
            continue;
        }

        struct drm_mode_get_connector conn;
        memset(&conn, 0, sizeof(conn));
        uint32_t best_cid = 0;
        for (int pass = 0; pass < 2 && !best_cid; pass++) {
            for (uint32_t ci = 0; ci < res.count_connectors; ci++) {
                struct drm_mode_get_connector probe;
                memset(&probe, 0, sizeof(probe));
                probe.connector_id = conns[ci];
                if (ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &probe) == 0 &&
                    probe.count_modes > 0) {
                    if (pass == 0 && probe.connection != 1) {
                        continue;
                    }
                    conn = probe;
                    best_cid = conns[ci];
                    break;
                }
            }
        }
        if (!best_cid || conn.count_modes == 0) {
            close(fd);
            continue;
        }

        struct drm_mode_modeinfo modes[64];
        uint32_t props[32], encs[16];
        uint64_t pvals[32];
        memset(modes, 0, sizeof(modes));
        conn.modes_ptr = (uintptr_t)modes;
        if (conn.count_modes > 64) conn.count_modes = 64;
        conn.props_ptr = (uintptr_t)props;
        conn.prop_values_ptr = (uintptr_t)pvals;
        conn.encoders_ptr = (uintptr_t)encs;
        conn.count_props = 0;
        conn.count_encoders = 0;
        if (ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &conn) != 0) {
            close(fd);
            continue;
        }

        struct drm_mode_modeinfo mode = modes[0];
        struct drm_mode_create_dumb creq = {
            .width = mode.hdisplay,
            .height = mode.vdisplay,
            .bpp = 32,
        };
        if (ioctl(fd, DRM_IOCTL_MODE_CREATE_DUMB, &creq) != 0) {
            close(fd);
            continue;
        }
        struct drm_mode_fb_cmd fbcmd = {
            .width = mode.hdisplay,
            .height = mode.vdisplay,
            .pitch = creq.pitch,
            .bpp = 32,
            .depth = 24,
            .handle = creq.handle,
        };
        if (ioctl(fd, DRM_IOCTL_MODE_ADDFB, &fbcmd) != 0) {
            close(fd);
            continue;
        }
        struct drm_mode_map_dumb mreq = { .handle = creq.handle };
        if (ioctl(fd, DRM_IOCTL_MODE_MAP_DUMB, &mreq) != 0) {
            close(fd);
            continue;
        }
        uint8_t *map = mmap(NULL, creq.size, PROT_READ | PROT_WRITE,
                            MAP_SHARED, fd, (off_t)mreq.offset);
        if (map == MAP_FAILED) {
            close(fd);
            continue;
        }
        uint32_t cid = best_cid;
        struct drm_mode_crtc crtc = {
            .set_connectors_ptr = (uintptr_t)&cid,
            .count_connectors = 1,
            .crtc_id = crtcs[0],
            .fb_id = fbcmd.fb_id,
            .mode_valid = 1,
            .mode = mode,
        };
        if (ioctl(fd, DRM_IOCTL_MODE_SETCRTC, &crtc) != 0) {
            munmap(map, creq.size);
            close(fd);
            continue;
        }
        memset(map, 0, creq.size);
        s->drm_fd = fd;
        s->drm_fb_id = fbcmd.fb_id;
        s->drm_dumb_handle = creq.handle;
        s->fb_map = map;
        s->fb_size = creq.size;
        s->host_w = mode.hdisplay;
        s->host_h = mode.vdisplay;
        s->host_pitch = creq.pitch;
        fprintf(stderr, "[LINUX-DRM] active %s conn=%u %ux%u pitch=%u\n",
                path, cid, s->host_w, s->host_h, s->host_pitch);
        return true;
    }
    return false;
}

static bool ldrm_open_fb0(LinuxDrmDisplay *s)
{
    int fd = open("/dev/fb0", O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    struct fb_var_screeninfo vinfo;
    struct fb_fix_screeninfo finfo;
    if (ioctl(fd, FBIOGET_VSCREENINFO, &vinfo) != 0 ||
        ioctl(fd, FBIOGET_FSCREENINFO, &finfo) != 0 ||
        vinfo.bits_per_pixel != 32 ||
        finfo.line_length < vinfo.xres * 4u ||
        finfo.smem_len < (size_t)vinfo.yres * finfo.line_length) {
        close(fd);
        return false;
    }
    uint8_t *map = mmap(NULL, finfo.smem_len, PROT_READ | PROT_WRITE,
                        MAP_SHARED, fd, 0);
    if (map == MAP_FAILED) {
        close(fd);
        return false;
    }
    memset(map, 0, finfo.smem_len);
    s->fb_fd = fd;
    s->fb_map = map;
    s->fb_size = finfo.smem_len;
    s->host_w = vinfo.xres;
    s->host_h = vinfo.yres;
    s->host_pitch = finfo.line_length;
    fprintf(stderr, "[LINUX-DRM] active /dev/fb0 %ux%u pitch=%u\n",
            s->host_w, s->host_h, s->host_pitch);
    return true;
}

void linux_drm_display_cleanup(void)
{
    LinuxDrmDisplay *s = g_ldrm;
    if (!s) {
        return;
    }
    g_ldrm = NULL;

    if (s->present_thr_started) {
        pthread_mutex_lock(&s->present_lock);
        s->present_stop = true;
        pthread_cond_signal(&s->present_cond);
        pthread_mutex_unlock(&s->present_lock);
        pthread_join(s->present_thr, NULL);
        s->present_thr_started = false;
        pthread_cond_destroy(&s->present_cond);
        pthread_mutex_destroy(&s->present_lock);
    }
    if (s->stat_frames > 0) {
        double avg_pct = 0.0;
        if (s->stat_submitted > 0 && s->host_w > 0 && s->host_h > 0) {
            avg_pct = 100.0 * (double)s->stat_dirty_pixels /
                      ((double)s->stat_submitted * (double)s->host_w * (double)s->host_h);
        }
        fprintf(stderr,
                "[LINUX-DRM] present stats: frames=%" PRIu64 " skipped=%" PRIu64
                " submitted=%" PRIu64 " ioctls=%" PRIu64 " avg_dirty_pct=%.1f%%\n",
                s->stat_frames, s->stat_skipped, s->stat_submitted,
                __atomic_load_n(&s->stat_ioctls, __ATOMIC_RELAXED), avg_pct);
    }
    if (s->rescan_timer) {
        timer_free(s->rescan_timer);
        s->rescan_timer = NULL;
    }
    for (int i = 0; i < LDRM_MAX_EVDEV; i++) {
        ldrm_close_evdev_slot(s, i);
    }
    if (s->cursor) {
        cursor_unref(s->cursor);
        s->cursor = NULL;
    }
    if (s->shadow_pix) {
        pixman_image_unref(s->shadow_pix);
        s->shadow_pix = NULL;
    }
    g_clear_pointer(&s->shadow_buf, g_free);
    if (s->fb_map) {
        munmap(s->fb_map, s->fb_size);
        s->fb_map = NULL;
    }
    if (s->drm_fd >= 0) {
        if (s->drm_fb_id) {
            (void)ioctl(s->drm_fd, DRM_IOCTL_MODE_RMFB, &s->drm_fb_id);
        }
        if (s->drm_dumb_handle) {
            struct drm_mode_destroy_dumb dreq = { .handle = s->drm_dumb_handle };
            (void)ioctl(s->drm_fd, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
        }
        close(s->drm_fd);
        s->drm_fd = -1;
    }
    if (s->fb_fd >= 0) {
        close(s->fb_fd);
        s->fb_fd = -1;
    }
    if (s->tty_fd >= 0) {
        (void)ioctl(s->tty_fd, KDSETMODE, KD_TEXT);
        close(s->tty_fd);
        s->tty_fd = -1;
    }
}

static void ldrm_activate_display_and_input(LinuxDrmDisplay *s)
{
    if (!s || s->display_activated) {
        return;
    }
    s->display_activated = true;
    QemuConsole *con = s->con_pending;

    bool use_svga3 = (engine_el1_svga3_active && engine_el1_svga3_active());
    if (use_svga3) {
        const char *ew = getenv("NULLISA_DISP_W");
        const char *eh = getenv("NULLISA_DISP_H");
        unsigned w = ew ? (unsigned)atoi(ew) : 0U;
        unsigned h = eh ? (unsigned)atoi(eh) : 0U;
        if (w < 640U || w > 7680U) w = 1280U;
        if (h < 480U || h > 4320U) h = 800U;
        s->svga3_pt_mode = true;
        s->host_w = w;
        s->host_h = h;
        s->host_pitch = w * 4u;
        s->shadow_buf = g_malloc0((size_t)s->host_w * (size_t)s->host_h * 4u);
        s->shadow_pix = pixman_image_create_bits(PIXMAN_x8r8g8b8,
                                                 (int)s->host_w, (int)s->host_h,
                                                 s->shadow_buf,
                                                 (int)(s->host_w * 4u));
        s->vp_w = (int)s->host_w;
        s->vp_h = (int)s->host_h;
        fprintf(stderr, "[LINUX-DRM] SVGA3-PT handoff mode (%ux%u, ramfb->SVGA3 blit)\n",
                s->host_w, s->host_h);
    } else if (!ldrm_open_drm(s) && !ldrm_open_fb0(s)) {
        fprintf(stderr, "[LINUX-DRM] no DRM/fb0 device (headless fallback)\n");
    } else {
        s->shadow_buf = g_malloc0((size_t)s->host_w * (size_t)s->host_h * 4u);
        s->shadow_pix = pixman_image_create_bits(PIXMAN_x8r8g8b8,
                                                 (int)s->host_w, (int)s->host_h,
                                                 s->shadow_buf,
                                                 (int)(s->host_w * 4u));
        s->vp_w = (int)s->host_w;
        s->vp_h = (int)s->host_h;
        if (s->drm_fd >= 0 && s->drm_fb_id != 0) {
            pthread_mutex_init(&s->present_lock, NULL);
            pthread_cond_init(&s->present_cond, NULL);
            if (pthread_create(&s->present_thr, NULL, ldrm_present_thread, s) == 0) {
                s->present_thr_started = true;
            } else {
                pthread_cond_destroy(&s->present_cond);
                pthread_mutex_destroy(&s->present_lock);
            }
        }
        /* Do NOT call KDSETMODE(KD_GRAPHICS) after DRM SETCRTC: matches nullisa-picker
         * and prevents vmwgfx fbdev/CRTC blanking transitions. */
    }

    if (con) {
        s->dcl.con = con;
        s->dcl.update_interval = LDRM_REFRESH_MS;
        s->dcl.update_interval_ns = (uint64_t)LDRM_REFRESH_MS * 1000000ULL;
        qemu_console_register_listener(con, &s->dcl, &ldrm_dcl_ops);

        /* Advertise host display resolution to guest display devices (e.g. VGA/SVGA) */
        if (s->host_w > 0 && s->host_h > 0 && qemu_console_ui_info_supported(con)) {
            QemuUIInfo info = {
                .width = s->host_w,
                .height = s->host_h,
                .refresh_rate = 60000,
            };
            qemu_console_set_ui_info(con, &info, false);
        }
    }

    ldrm_rescan_evdev(s, true);
    s->rescan_timer = timer_new_ms(QEMU_CLOCK_REALTIME, ldrm_rescan_cb, s);
    timer_mod(s->rescan_timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + LDRM_RESCAN_MS);
    if (con && s->surface) {
        ldrm_refresh(&s->dcl);
    }
}

void linux_drm_display_init(void)
{
    const char *en = getenv("NULLISA_DISPLAY");
    if (!en || !en[0] || strcmp(en, "0") == 0) {
        return;
    }

    QemuConsole *con = qemu_console_lookup_default();
    if (!con) {
        fprintf(stderr, "[LINUX-DRM] no default graphical console\n");
        return;
    }

    LinuxDrmDisplay *s = g_new0(LinuxDrmDisplay, 1);
    s->drm_fd = -1;
    s->fb_fd = -1;
    s->tty_fd = -1;
    s->abs_x = INPUT_EVENT_ABS_MAX / 2;
    s->abs_y = INPUT_EVENT_ABS_MAX / 2;
    s->con_pending = con;
    for (int i = 0; i < LDRM_MAX_EVDEV; i++) {
        s->slots[i].fd = -1;
        s->slots[i].ev_idx = -1;
    }

    g_ldrm = s;
    atexit(linux_drm_display_cleanup);

    ldrm_activate_display_and_input(s);
}
