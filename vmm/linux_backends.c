/*
 * linux_backends.c — Universal ARM64 Linux host backends for ChimeraVM-Linux:
 *   - Block device (pread/pwrite/fdatasync) for /dev/vda, /dev/sda, /dev/nvme0n1
 *   - Raw Ethernet (AF_PACKET) for eth0/enp* (virtio-net, e1000e, r8169, vmxnet3)
 *   - Display (DRM/KMS dumb buffer with /dev/fb0 fallback)
 *   - Input (evdev /dev/input/event* -> PS/2 i8042)
 *   - Console logging (stderr -> ttyAMA0/ttyS0/DRM console)
 *   - Real sleep/wakeup (futex/condvar) + Linux reboot(RB_AUTOBOOT/RB_POWER_OFF)
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "linux_backends.h"
#include "bm_svga3_pt.h"
#include "bm_host_ahci.h"
#include "bm_host_net.h"
#include "bm_pc.h"
#include "bm_power.h"
#include "bm_uefi_x64.h"
#include "bm_uhci.h"
#include "fb_console.h"

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <sys/mount.h>
#include <sys/sysmacros.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <linux/fb.h>
#include <linux/if_ether.h>
#include <linux/if_packet.h>
#include <linux/input.h>
#include <linux/fs.h>
#include <linux/cdrom.h>
#include <net/if.h>
#include <poll.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/reboot.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <dirent.h>
#include <drm.h>
#include <drm_mode.h>

/* ---- Globals expected by reused bm_* files ---- */
uint64_t g_bm_fb_pa = 0;

/* ---- Console (stderr -> ttyAMA0 / ttyS0 + GUI error overlay & /dev/tty0) ---- */
static pthread_mutex_t g_con_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_disp_mu = PTHREAD_MUTEX_INITIALIZER;
static uint32_t *g_err_vfb = NULL;
static uint32_t  g_err_vfb_w = 0, g_err_vfb_h = 0, g_err_vfb_pitch_px = 0;
static uint8_t  *g_live_fb_map = NULL;
static uint32_t  g_live_fb_w = 0, g_live_fb_h = 0, g_live_fb_pitch = 0;
static int       g_live_drm_fd = -1;
static uint32_t  g_live_drm_fb_id = 0;
static volatile int g_err_shown = 0;
static char      g_toast_msg[256];
static uint64_t  g_toast_until_ns = 0;
static uint32_t  g_tty_warn_cnt = 0;

/* Classic 5x7 column-major ASCII bitmap font (0x20..0x7E; bit0=top, bit6=bottom). */
static const uint8_t g_font5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */ {0x00,0x00,0x5F,0x00,0x00}, /* '!' */
    {0x00,0x07,0x00,0x07,0x00}, /* '"' */ {0x14,0x7F,0x14,0x7F,0x14}, /* '#' */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* '$' */ {0x23,0x13,0x08,0x64,0x62}, /* '%' */
    {0x36,0x49,0x55,0x22,0x50}, /* '&' */ {0x00,0x05,0x03,0x00,0x00}, /* ''' */
    {0x00,0x1C,0x22,0x41,0x00}, /* '(' */ {0x00,0x41,0x22,0x1C,0x00}, /* ')' */
    {0x08,0x2A,0x1C,0x2A,0x08}, /* '*' */ {0x08,0x08,0x3E,0x08,0x08}, /* '+' */
    {0x00,0x50,0x30,0x00,0x00}, /* ',' */ {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.' */ {0x20,0x10,0x08,0x04,0x02}, /* '/' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* '0' */ {0x00,0x42,0x7F,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2' */ {0x21,0x41,0x45,0x4B,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* '4' */ {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* '6' */ {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8' */ {0x06,0x49,0x49,0x29,0x1E}, /* '9' */
    {0x00,0x36,0x36,0x00,0x00}, /* ':' */ {0x00,0x56,0x36,0x00,0x00}, /* ';' */
    {0x00,0x08,0x14,0x22,0x41}, /* '<' */ {0x14,0x14,0x14,0x14,0x14}, /* '=' */
    {0x41,0x22,0x14,0x08,0x00}, /* '>' */ {0x02,0x01,0x51,0x09,0x06}, /* '?' */
    {0x32,0x49,0x79,0x41,0x3E}, /* '@' */ {0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 'B' */ {0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */ {0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7F,0x09,0x09,0x01,0x01}, /* 'F' */ {0x3E,0x41,0x41,0x51,0x32}, /* 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */ {0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 'J' */ {0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 'L' */ {0x7F,0x02,0x04,0x02,0x7F}, /* 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */ {0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 'P' */ {0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 'R' */ {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 'T' */ {0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */ {0x7F,0x20,0x18,0x20,0x7F}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X' */ {0x03,0x04,0x78,0x04,0x03}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 'Z' */ {0x00,0x00,0x7F,0x41,0x41}, /* '[' */
    {0x02,0x04,0x08,0x10,0x20}, /* '\' */ {0x41,0x41,0x7F,0x00,0x00}, /* ']' */
    {0x04,0x02,0x01,0x02,0x04}, /* '^' */ {0x40,0x40,0x40,0x40,0x40}, /* '_' */
    {0x00,0x01,0x02,0x04,0x00}, /* '`' */ {0x20,0x54,0x54,0x54,0x78}, /* 'a' */
    {0x7F,0x48,0x44,0x44,0x38}, /* 'b' */ {0x38,0x44,0x44,0x44,0x20}, /* 'c' */
    {0x38,0x44,0x44,0x48,0x7F}, /* 'd' */ {0x38,0x54,0x54,0x54,0x18}, /* 'e' */
    {0x08,0x7E,0x09,0x01,0x02}, /* 'f' */ {0x08,0x14,0x54,0x54,0x3C}, /* 'g' */
    {0x7F,0x08,0x04,0x04,0x78}, /* 'h' */ {0x00,0x44,0x7D,0x40,0x00}, /* 'i' */
    {0x20,0x40,0x44,0x3D,0x00}, /* 'j' */ {0x00,0x7F,0x10,0x28,0x44}, /* 'k' */
    {0x00,0x41,0x7F,0x40,0x00}, /* 'l' */ {0x7C,0x04,0x18,0x04,0x78}, /* 'm' */
    {0x7C,0x08,0x04,0x04,0x78}, /* 'n' */ {0x38,0x44,0x44,0x44,0x38}, /* 'o' */
    {0x7C,0x14,0x14,0x14,0x08}, /* 'p' */ {0x08,0x14,0x14,0x18,0x7C}, /* 'q' */
    {0x7C,0x08,0x04,0x04,0x08}, /* 'r' */ {0x48,0x54,0x54,0x54,0x20}, /* 's' */
    {0x04,0x3F,0x44,0x40,0x20}, /* 't' */ {0x3C,0x40,0x40,0x20,0x7C}, /* 'u' */
    {0x1C,0x20,0x40,0x20,0x1C}, /* 'v' */ {0x3C,0x40,0x30,0x40,0x3C}, /* 'w' */
    {0x44,0x28,0x10,0x28,0x44}, /* 'x' */ {0x0C,0x50,0x50,0x50,0x3C}, /* 'y' */
    {0x44,0x64,0x54,0x4C,0x44}, /* 'z' */ {0x00,0x08,0x36,0x41,0x00}, /* '{' */
    {0x00,0x00,0x7F,0x00,0x00}, /* '|' */ {0x00,0x41,0x36,0x08,0x00}, /* '}' */
    {0x08,0x04,0x08,0x10,0x08}, /* '~' */
};

static uint64_t mono_now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static void tty0_write_str(const char *s, size_t len) {
    if (!s || len == 0) return;
    int fd = open("/dev/tty0", O_WRONLY | O_NOCTTY | O_CLOEXEC);
    if (fd >= 0) {
        (void)write(fd, s, len);
        close(fd);
    }
}

static void fb_fill_rect32(uint8_t *dst, uint32_t dw, uint32_t dh, uint32_t pitch_bytes,
                           uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t argb) {
    if (!dst || x >= dw || y >= dh) return;
    if (w > dw - x) w = dw - x;
    if (h > dh - y) h = dh - y;
    for (uint32_t row = 0; row < h; row++) {
        uint32_t *p = (uint32_t *)(dst + (size_t)(y + row) * pitch_bytes) + x;
        for (uint32_t col = 0; col < w; col++) p[col] = argb;
    }
}

static void fb_draw_char32(uint8_t *dst, uint32_t dw, uint32_t dh, uint32_t pitch_bytes,
                           uint32_t x, uint32_t y, char ch, uint32_t fg, uint32_t scale) {
    unsigned char uc = (unsigned char)ch;
    if (uc < 0x20 || uc > 0x7E) uc = '?';
    const uint8_t *g = g_font5x7[uc - 0x20];
    for (uint32_t col = 0; col < 5; col++) {
        uint8_t bits = g[col];
        for (uint32_t row = 0; row < 7; row++) {
            if (!(bits & (1U << row))) continue;
            fb_fill_rect32(dst, dw, dh, pitch_bytes,
                           x + col * scale, y + row * scale, scale, scale, fg);
        }
    }
}

static void fb_draw_text_wrapped32(uint8_t *dst, uint32_t dw, uint32_t dh, uint32_t pitch_bytes,
                                   uint32_t x0, uint32_t y0, uint32_t max_w, uint32_t max_y,
                                   const char *text, uint32_t fg, uint32_t scale) {
    if (!dst || !text || scale == 0) return;
    uint32_t cw = 6U * scale;
    uint32_t ch = 9U * scale;
    uint32_t x = x0, y = y0;
    for (const char *p = text; *p; p++) {
        if (*p == '\r') continue;
        if (*p == '\n') {
            x = x0;
            y += ch;
            if (y + ch > max_y) break;
            continue;
        }
        if (x + cw > x0 + max_w) {
            x = x0;
            y += ch;
            if (y + ch > max_y) break;
        }
        fb_draw_char32(dst, dw, dh, pitch_bytes, x, y, *p, fg, scale);
        x += cw;
    }
}

static void render_error_screen32(uint8_t *dst, uint32_t dw, uint32_t dh, uint32_t pitch_bytes,
                                  const char *title, const char *detail) {
    if (!dst || dw < 160 || dh < 120) return;
    uint32_t scale = (dw >= 640 && dh >= 400) ? 2U : 1U;
    uint32_t pad = 16U * scale;
    uint32_t hdr_h = (dh >= 240) ? (22U * scale) : 28U;
    fb_fill_rect32(dst, dw, dh, pitch_bytes, 0, 0, dw, dh, 0x00181018U);
    fb_fill_rect32(dst, dw, dh, pitch_bytes, 0, 0, dw, hdr_h, 0x008B0000U);
    fb_fill_rect32(dst, dw, dh, pitch_bytes, 0, hdr_h, dw, 2U * scale, 0x00FFD040U);
    fb_draw_text_wrapped32(dst, dw, dh, pitch_bytes, pad, (hdr_h > 7U * scale ? (hdr_h - 7U * scale) / 2U : 2U),
                           dw - 2U * pad, hdr_h, title ? title : "CHIMERAVM ERROR", 0x00FFFFFFU, scale);
    uint32_t body_y = hdr_h + 14U * scale;
    uint32_t foot_h = 16U * scale;
    uint32_t body_max_y = (dh > foot_h + body_y) ? (dh - foot_h) : dh;
    fb_draw_text_wrapped32(dst, dw, dh, pitch_bytes, pad, body_y,
                           dw - 2U * pad, body_max_y,
                           detail ? detail : "(no details)", 0x00FFE89AU, scale);
    fb_fill_rect32(dst, dw, dh, pitch_bytes, 0, dh - foot_h, dw, foot_h, 0x00241824U);
    fb_draw_text_wrapped32(dst, dw, dh, pitch_bytes, pad, dh - foot_h + 4U * scale,
                           dw - 2U * pad, dh,
                           "Serial log: ttyAMA0/ttyS0 | Dropping to rescue shell...", 0x00CCCCCCU, 1U);
}

static void render_toast32(uint8_t *dst, uint32_t dw, uint32_t dh, uint32_t pitch_bytes, const char *msg) {
    if (!dst || !msg || !msg[0] || dw < 160 || dh < 60) return;
    uint32_t bar_h = 24U;
    uint32_t y = dh - bar_h;
    fb_fill_rect32(dst, dw, dh, pitch_bytes, 0, y, dw, bar_h, 0x00662200U);
    fb_fill_rect32(dst, dw, dh, pitch_bytes, 0, y, dw, 2U, 0x00FFAA00U);
    fb_draw_text_wrapped32(dst, dw, dh, pitch_bytes, 8U, y + 6U, dw - 16U, dh, msg, 0x00FFFFFFU, 1U);
}

void fb_console_draw_boot_splash(uint32_t *vfb, uint32_t w, uint32_t h, uint32_t pitch_px,
                                 const char *title, const char *detail) {
    if (!vfb || w < 160 || h < 120) return;
    uint32_t pitch_bytes = (pitch_px ? pitch_px : w) * 4U;
    uint8_t *dst = (uint8_t *)vfb;
    fb_fill_rect32(dst, w, h, pitch_bytes, 0, 0, w, h, 0x000E1116U);
    uint32_t scale = (w >= 640 && h >= 400) ? 2U : 1U;
    uint32_t tw = title ? (uint32_t)strlen(title) * 6U * scale : 0U;
    uint32_t tx = (tw < w) ? (w - tw) / 2U : 16U;
    uint32_t ty = h / 2U - 24U * scale;
    if (title)
        fb_draw_text_wrapped32(dst, w, h, pitch_bytes, tx, ty, w - 32U, h, title, 0x00F0F4F8U, scale);
    if (detail) {
        uint32_t dw = (uint32_t)strlen(detail) * 6U;
        uint32_t dx = (dw < w) ? (w - dw) / 2U : 16U;
        fb_draw_text_wrapped32(dst, w, h, pitch_bytes, dx, ty + 16U * scale, w - 32U, h, detail, 0x008A95A5U, 1U);
    }
}

void fb_console_show_error_screen(const char *title, const char *detail) {
    const char *t = title ? title : "CHIMERAVM ERROR";
    const char *d = detail ? detail : "";
    char msg[1024];
    int n = snprintf(msg, sizeof(msg), "\n=== %s ===\n%s\n", t, d);
    if (n > 0) {
        size_t len = (size_t)n < sizeof(msg) ? (size_t)n : sizeof(msg) - 1;
        pthread_mutex_lock(&g_con_lock);
        (void)write(STDERR_FILENO, msg, len);
        pthread_mutex_unlock(&g_con_lock);
        tty0_write_str("\x1b[41;97m", 8);
        tty0_write_str(msg, len);
        tty0_write_str("\x1b[0m\n", 5);
    }

    __atomic_store_n(&g_err_shown, 1, __ATOMIC_RELEASE);

    /* 1. Render into guest/mirror VFB (covers SVGA3-PT BAR2 mirror & DRM/fb0 blit source) */
    if (g_err_vfb && g_err_vfb_w >= 160 && g_err_vfb_h >= 120) {
        render_error_screen32((uint8_t *)g_err_vfb, g_err_vfb_w, g_err_vfb_h,
                              g_err_vfb_pitch_px * 4U, t, d);
        /* ESP failures can precede the SVGA mirror thread. */
        if (bm_svga3_pt_active())
            bm_svga3_pt_blit_fb(g_err_vfb, g_err_vfb_w, g_err_vfb_h, g_err_vfb_pitch_px);
    }

    /* 2. Render directly onto live DRM dumb buffer / fb0 map if display_thread is active */
    bool drew_live = false;
    pthread_mutex_lock(&g_disp_mu);
    if (g_live_fb_map && g_live_fb_w >= 160 && g_live_fb_h >= 120) {
        render_error_screen32(g_live_fb_map, g_live_fb_w, g_live_fb_h, g_live_fb_pitch, t, d);
        if (g_live_drm_fd >= 0 && g_live_drm_fb_id != 0) {
            struct drm_clip_rect clip = {0, 0, (unsigned short)g_live_fb_w, (unsigned short)g_live_fb_h};
            struct drm_mode_fb_dirty_cmd dcmd = {
                .fb_id = g_live_drm_fb_id, .num_clips = 1, .clips_ptr = (uintptr_t)&clip
            };
            (void)ioctl(g_live_drm_fd, DRM_IOCTL_MODE_DIRTYFB, &dcmd);
        }
        drew_live = true;
    }
    pthread_mutex_unlock(&g_disp_mu);

    /* 3. Pre-display_thread fallback: open /dev/fb0 directly (handles early ESP/device errors) */
    if (!drew_live) {
        int fbfd = open("/dev/fb0", O_RDWR | O_CLOEXEC);
        if (fbfd >= 0) {
            struct fb_var_screeninfo vinfo;
            struct fb_fix_screeninfo finfo;
            if (ioctl(fbfd, FBIOGET_VSCREENINFO, &vinfo) == 0 &&
                ioctl(fbfd, FBIOGET_FSCREENINFO, &finfo) == 0 &&
                vinfo.bits_per_pixel == 32 && finfo.line_length >= vinfo.xres * 4U &&
                finfo.smem_len >= (size_t)vinfo.yres * finfo.line_length) {
                uint8_t *map = mmap(0, finfo.smem_len, PROT_READ | PROT_WRITE, MAP_SHARED, fbfd, 0);
                if (map != MAP_FAILED) {
                    render_error_screen32(map, vinfo.xres, vinfo.yres, finfo.line_length, t, d);
                    munmap(map, finfo.smem_len);
                }
            }
            close(fbfd);
        }
    }
}

void fb_console_init(uint32_t *fb, uint32_t w, uint32_t h, uint32_t pitch_px, uint32_t fmt) {
    (void)fmt;
    g_err_vfb = fb;
    g_err_vfb_w = w;
    g_err_vfb_h = h;
    g_err_vfb_pitch_px = pitch_px ? pitch_px : w;
}
void fb_console_clear(uint32_t bg_rgb) { (void)bg_rgb; }
/* Capture the PC diagnostics on this thread without touching the UART. */
static _Thread_local char *stats_buf;
static _Thread_local size_t stats_left;
void fb_stats_capture(char *buf, size_t size) {
    stats_buf = buf;
    stats_left = size;
    if (buf) *buf = 0;
}
static bool stats_append(const char *s, size_t n) {
    if (!stats_buf) return false;
    if (n >= stats_left) n = stats_left - 1;
    memcpy(stats_buf, s, n);
    stats_buf += n;
    stats_left -= n;
    *stats_buf = 0;
    return true;
}
void fb_console_putc(char c) {
    if (stats_append(&c, 1)) return;
    (void)write(STDERR_FILENO, &c, 1);
}
void fb_console_puts(const char *s) {
    if (!s) return;
    size_t len = strlen(s);
    if (stats_append(s, len)) return;
    pthread_mutex_lock(&g_con_lock);
    (void)write(STDERR_FILENO, s, len);
    pthread_mutex_unlock(&g_con_lock);

    /* Mirror critical/status lines to /dev/tty0 and keep normal [HB] chatter serial-only. */
    bool is_fatal = (strstr(s, "[STOP]") != NULL) || (strstr(s, "[CRASH]") != NULL) ||
                    (strstr(s, "ERROR:") != NULL) || (strstr(s, "[ESP] mount") != NULL);
    bool is_warn  = (strstr(s, "[MON WARN]") != NULL);
    bool is_state = (strstr(s, "[BOOT]") != NULL) || (strstr(s, "[RESET]") != NULL) ||
                    (strstr(s, "[POWEROFF]") != NULL);
    if (is_fatal) {
        fb_console_show_error_screen("CHIMERAVM ERROR", s);
    } else if (is_warn) {
        pthread_mutex_lock(&g_disp_mu);
        uint32_t wc = g_tty_warn_cnt++;
        if (wc < 8U) tty0_write_str(s, len);
        size_t copy = len < sizeof(g_toast_msg) - 1 ? len : sizeof(g_toast_msg) - 1;
        memcpy(g_toast_msg, s, copy);
        g_toast_msg[copy] = '\0';
        for (size_t i = 0; i < copy; i++) {
            if (g_toast_msg[i] == '\n' || g_toast_msg[i] == '\r') { g_toast_msg[i] = '\0'; break; }
        }
        g_toast_until_ns = mono_now_ns() + 3000000000ULL;
        pthread_mutex_unlock(&g_disp_mu);
    } else if (is_state) {
        tty0_write_str(s, len);
    }
}
void fb_console_put_hex(uint64_t v) {
    char b[32]; int n = snprintf(b, sizeof(b), "0x%llx", (unsigned long long)v);
    if (n > 0 && !stats_append(b, n)) (void)write(STDERR_FILENO, b, (size_t)n);
}
void fb_console_put_dec(uint64_t v) {
    char b[32]; int n = snprintf(b, sizeof(b), "%llu", (unsigned long long)v);
    if (n > 0 && !stats_append(b, n)) (void)write(STDERR_FILENO, b, (size_t)n);
}
void fb_console_set_color(uint32_t fg, uint32_t bg) { (void)fg; (void)bg; }
void fb_console_set_cursor(uint32_t c, uint32_t r) { (void)c; (void)r; }
void fb_console_set_overlay(bool on) { (void)on; }
void fb_console_set_serial(uint64_t base) { (void)base; }
const char *fb_console_log_ptr(void) { return ""; }
uint32_t fb_console_log_len(void) { return 0; }

/* ---- Power / Reboot ---- */
void bm_host_system_reset(bool poweroff) {
    char msg[96];
    int n = snprintf(msg, sizeof(msg), "[LINUX-HOST] %s requested -> sync + reboot()\n", poweroff ? "POWEROFF" : "RESET");
    if (n > 0) {
        (void)write(STDERR_FILENO, msg, (size_t)n);
        tty0_write_str(msg, (size_t)n);
    }
    extern void bm_finish_power(bool);
    bm_finish_power(poweroff);
}

/* ---- Idle wait / wake ---- */
#include "chimera_limits.h"
static _Atomic int g_stop;
static int idle_count = 1;
static pthread_once_t idle_once = PTHREAD_ONCE_INIT;
static struct idle_slot {
    pthread_mutex_t mu;
    pthread_cond_t cv;
    _Atomic uint64_t seq;
} g_idle_cpu[CHIMERA_MAX_VCPUS];

static void idle_setup(void) {
    pthread_condattr_t attr;
    if (pthread_condattr_init(&attr) || pthread_condattr_setclock(&attr, CLOCK_MONOTONIC)) abort();
    for (int i = 0; i < CHIMERA_MAX_VCPUS; i++) {
        if (pthread_mutex_init(&g_idle_cpu[i].mu, NULL) ||
            pthread_cond_init(&g_idle_cpu[i].cv, &attr)) abort();
    }
    pthread_condattr_destroy(&attr);
}

void linux_idle_init(int cpus) {
    pthread_once(&idle_once, idle_setup);
    idle_count = cpus;
}

uint64_t linux_wake_seq_cpu(int cpu) {
    return g_idle_cpu[cpu].seq;
}

void linux_wake_cpu(int cpu) {
    pthread_once(&idle_once, idle_setup);
    struct idle_slot *slot = &g_idle_cpu[cpu];
    pthread_mutex_lock(&slot->mu);
    slot->seq++;
    pthread_cond_signal(&slot->cv);
    pthread_mutex_unlock(&slot->mu);
}

void linux_wake_all(void) {
    for (int i = 0; i < idle_count; ++i) linux_wake_cpu(i);
}

void linux_wake_signal(void) { linux_wake_cpu(0); }
uint64_t linux_wake_seq(void) { return linux_wake_seq_cpu(0); }
void linux_wait_idle_us(uint64_t us) { linux_wait_idle_us_seq(us, linux_wake_seq()); }
void linux_wait_idle_us_seq(uint64_t us, uint64_t seq) { linux_wait_idle_cpu_us_seq(0, us, seq); }

void linux_wait_idle_cpu_us_seq(int cpu, uint64_t us, uint64_t expected_seq) {
    pthread_once(&idle_once, idle_setup);
    struct idle_slot *slot = &g_idle_cpu[cpu];
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts.tv_sec += (time_t)(us / 1000000ULL);
    ts.tv_nsec += (long)((us % 1000000ULL) * 1000ULL);
    if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
    pthread_mutex_lock(&slot->mu);
    if (slot->seq == expected_seq)
        pthread_cond_timedwait(&slot->cv, &slot->mu, &ts);
    pthread_mutex_unlock(&slot->mu);
}

/* ---- Block & Optical device backend (replaces bm_host_ahci.c) ---- */
static int      g_disk_fd = -1;
static uint64_t g_disk_bytes = 0;
static uint64_t g_disk_sectors = 0;
static char     g_disk_path[128];
static uint64_t g_disk_r = 0, g_disk_w = 0;
static volatile uint32_t g_disk_dirty = 0;

/* Optional secondary disk exposed on software AHCI port 3 (e.g. primary HDD while booting USB) */
static int      g_aux_disk_fd = -1;
static uint64_t g_aux_disk_bytes = 0;
static uint64_t g_aux_disk_sectors = 0;
static char     g_aux_disk_path[128];
static uint64_t g_aux_disk_r = 0, g_aux_disk_w = 0;
static volatile uint32_t g_aux_disk_dirty = 0;

static LinuxExtraDisk g_extra_disks[LINUX_MAX_EXTRA_DISKS];
static int      g_extra_disk_cnt = 0;
static int      g_active_extra_disk = -1;
static char     g_primary_disk_path[128];

static int      g_cdrom_fd = -1;
static uint64_t g_cdrom_bytes = 0;
static uint64_t g_cdrom_sectors = 0;
static uint32_t g_cdrom_bsz = 2048;
static char     g_cdrom_path[128];
static uint64_t g_cdrom_r = 0;
static int      g_cdrom_probed = 0;
static pthread_mutex_t g_cdrom_lock = PTHREAD_MUTEX_INITIALIZER;

static bool host_esp(const uint8_t *sector) {
    return memmem(sector, 512, "CHIMERA_EFI", 11) || memmem(sector, 512, "LINUXESP   ", 11);
}

static bool is_fat_superfloppy(const uint8_t *m) {
    if (host_esp(m) || m[510] != 0x55 || m[511] != 0xAA) return false;
    return !memcmp(m + 82, "FAT32   ", 8) || !memcmp(m + 54, "FAT16   ", 8) || !memcmp(m + 54, "FAT12   ", 8);
}

static bool guest_candidate(int fd, uint64_t bytes) {
    uint8_t m[512], boot[512];
    if (bytes < (1ULL << 20) || pread(fd, m, 512, 0) != 512 || m[510] != 85 || m[511] != 170 || host_esp(m))
        return false;
    if (is_fat_superfloppy(m))
        return true;
    for (int i = 446; i < 510; i += 16) {
        if (m[i + 4] == 0xee) {
            // The protective MBR points to the GPT header, not the FAT boot sector.
            uint8_t hdr[512], entry[128];
            if (pread(fd, hdr, 512, 512) != 512 || memcmp(hdr, "EFI PART", 8))
                return false;
            uint64_t table;
            uint32_t count, stride;
            memcpy(&table, hdr + 72, 8);
            memcpy(&count, hdr + 80, 4);
            memcpy(&stride, hdr + 84, 4);
            if (table >= bytes / 512 || stride < 128 || stride > 512)
                return false;
            for (uint32_t j = 0; j < count && j < 128; j++) {
                uint64_t offset = table * 512 + j * stride, start;
                if (offset > bytes - 128 || pread(fd, entry, 128, offset) != 128)
                    return false;
                memcpy(&start, entry + 32, 8);
                if (start && start < bytes / 512 && pread(fd, boot, 512, start * 512) == 512 &&
                    host_esp(boot))
                    return false;
            }
            continue;
        }
        uint32_t lba;
        memcpy(&lba, m + i + 8, 4);
        if (lba && (uint64_t)lba < bytes / 512 && pread(fd, boot, 512, (off_t)lba * 512) == 512 && host_esp(boot))
            return false;
    }
    return true;
}

static bool hw_read_line(const char *path, char *buf, size_t sz);
static bool hw_is_blk_target(const char *name);

static bool disk_is_usb_name(const char *name) {
    char p[128], resolved[PATH_MAX];
    snprintf(p, sizeof(p), "/sys/block/%.45s/device", name);
    if (!realpath(p, resolved)) return false;
    return strstr(resolved, "/usb") != NULL;
}

static bool disk_is_removable_name(const char *name) {
    char p[128], buf[16];
    snprintf(p, sizeof(p), "/sys/block/%.45s/removable", name);
    return hw_read_line(p, buf, sizeof(buf)) && buf[0] == '1';
}

static void disk_format_size(uint64_t bytes, char *out, size_t cap) {
    if (bytes >= (1ULL << 30)) {
        unsigned long long gb = (bytes + (1ULL << 29)) >> 30;
        snprintf(out, cap, "%lluG", gb);
    } else {
        unsigned long long mb = (bytes + (1ULL << 19)) >> 20;
        if (!mb) mb = 1;
        snprintf(out, cap, "%lluM", mb);
    }
}

static void trim_spaces(char *s) {
    char *p = s;
    while (*p && isspace((unsigned char)*p)) p++;
    if (p != s) memmove(s, p, strlen(p) + 1);
    size_t n = strlen(s);
    while (n > 0 && isspace((unsigned char)s[n - 1])) s[--n] = '\0';
    /* Collapse internal runs of whitespace */
    char *dst = s;
    bool sp = false;
    for (char *q = s; *q; q++) {
        if (isspace((unsigned char)*q)) {
            if (!sp) { *dst++ = ' '; sp = true; }
        } else {
            *dst++ = *q;
            sp = false;
        }
    }
    *dst = '\0';
}

static void disk_build_label(const char *name, uint64_t bytes, bool is_usb, char *out, size_t cap) {
    char p[160], vend[48] = "", model[64] = "", szs[16] = "";
    snprintf(p, sizeof(p), "/sys/block/%.45s/device/vendor", name);
    (void)hw_read_line(p, vend, sizeof(vend));
    snprintf(p, sizeof(p), "/sys/block/%.45s/device/model", name);
    (void)hw_read_line(p, model, sizeof(model));
    trim_spaces(vend);
    trim_spaces(model);
    disk_format_size(bytes, szs, sizeof(szs));

    char combined[96] = "";
    if (model[0] && vend[0] && strncasecmp(model, vend, strlen(vend)) != 0)
        snprintf(combined, sizeof(combined), "%.24s %.36s", vend, model);
    else if (model[0])
        snprintf(combined, sizeof(combined), "%.48s", model);
    else if (vend[0])
        snprintf(combined, sizeof(combined), "%.48s", vend);

    if (is_usb) {
        if (combined[0])
            snprintf(out, cap, "USB %.36s (%s)", combined, szs);
        else
            snprintf(out, cap, "USB Drive %.12s (%s)", name, szs);
    } else {
        if (combined[0])
            snprintf(out, cap, "%.38s (%s)", combined, szs);
        else
            snprintf(out, cap, "Disk %.12s (%s)", name, szs);
    }
}

static bool disk_has_bios_mbr_fd(int fd) {
    uint8_t b[512];
    if (pread(fd, b, 512, 0) != 512 || b[510] != 0x55 || b[511] != 0xAA)
        return false;
    for (int i = 0; i < 440; i++)
        if (b[i]) return true;
    for (int i = 446; i < 510; i += 16)
        if (b[i] == 0x80 && b[i + 4] != 0xEE) return true;
    return false;
}

static void make_part_path(const char *dev, uint32_t part, char *out, size_t cap) {
    size_t len = strlen(dev);
    if (len > 0 && isdigit((unsigned char)dev[len - 1]))
        snprintf(out, cap, "%.64sp%u", dev, part);
    else
        snprintf(out, cap, "%.64s%u", dev, part);
}

static bool dir_has_efi_tree(const char *mount_root) {
    struct stat st;
    char p[128];
    snprintf(p, sizeof(p), "%s/EFI", mount_root);
    if (stat(p, &st) == 0 && S_ISDIR(st.st_mode)) return true;
    snprintf(p, sizeof(p), "%s/efi", mount_root);
    if (stat(p, &st) == 0 && S_ISDIR(st.st_mode)) return true;
    return false;
}

static bool try_vfat_has_efi(const char *part_path) {
    mkdir("/tmp/esp", 0755);
    if (mount(part_path, "/tmp/esp", "vfat", MS_RDONLY | MS_NOATIME, NULL) != 0)
        return false;
    bool ok = dir_has_efi_tree("/tmp/esp");
    umount("/tmp/esp");
    return ok;
}

static bool probe_disk_efi_part(int fd, const char *dev_path, uint64_t bytes,
                                char *part_out, size_t part_cap,
                                uint32_t *part_num_out, uint64_t *lba_start_out,
                                uint64_t *lba_count_out, bool *is_gpt_out,
                                uint8_t guid_out[16]) {
    static const uint8_t esp_guid[16] = {
        0x28,0x73,0x2a,0xc1,0x1f,0xf8,0xd2,0x11,0xba,0x4b,0x00,0xa0,0xc9,0x3e,0xc9,0x3b
    };
    uint8_t mbr[512], hdr[512];
    uint64_t total_sec = bytes / 512ULL;
    if (part_out && part_cap) part_out[0] = '\0';
    if (part_num_out) *part_num_out = 1;
    if (lba_start_out) *lba_start_out = 0;
    if (lba_count_out) *lba_count_out = total_sec;
    if (is_gpt_out) *is_gpt_out = false;
    if (guid_out) memset(guid_out, 0, 16);

    if (pread(fd, mbr, 512, 0) != 512) return false;

    /* 1. GPT disk: pass 0 = official ESP GUID, pass 1 = any FAT partition with /EFI (e.g. Ventoy/Rufus) */
    if (total_sec > 34 && mbr[510] == 0x55 && mbr[511] == 0xAA &&
        pread(fd, hdr, 512, 512) == 512 && memcmp(hdr, "EFI PART", 8) == 0) {
        uint64_t table = 0;
        uint32_t nent = 0, stride = 0;
        memcpy(&table, hdr + 72, 8);
        memcpy(&nent, hdr + 80, 4);
        memcpy(&stride, hdr + 84, 4);
        if (table < total_sec && stride >= 128 && stride <= 512) {
            uint32_t max_check = nent > 16 ? 16 : nent;
            uint8_t ent[128];
            for (int pass = 0; pass < 2; pass++) {
                for (uint32_t j = 0; j < max_check; j++) {
                    uint64_t off = table * 512ULL + (uint64_t)j * stride;
                    if (off + 128 > bytes || pread(fd, ent, 128, (off_t)off) != 128) break;
                    bool is_esp_type = (memcmp(ent, esp_guid, 16) == 0);
                    if (pass == 0 && !is_esp_type) continue;
                    if (pass == 1 && is_esp_type) continue;
                    uint64_t s_lba = 0, e_lba = 0;
                    memcpy(&s_lba, ent + 32, 8);
                    memcpy(&e_lba, ent + 40, 8);
                    if (!s_lba || e_lba <= s_lba || e_lba >= total_sec) continue;
                    char pp[80];
                    make_part_path(dev_path, j + 1, pp, sizeof(pp));
                    if (try_vfat_has_efi(pp)) {
                        if (part_out) snprintf(part_out, part_cap, "%s", pp);
                        if (part_num_out) *part_num_out = j + 1;
                        if (lba_start_out) *lba_start_out = s_lba;
                        if (lba_count_out) *lba_count_out = e_lba - s_lba + 1;
                        if (is_gpt_out) *is_gpt_out = true;
                        if (guid_out) memcpy(guid_out, ent + 16, 16);
                        return true;
                    }
                }
            }
        }
    }

    /* 2. MBR partitions (pass 0 = FAT/ESP types, pass 1 = any remaining non-empty partition) */
    if (mbr[510] == 0x55 && mbr[511] == 0xAA) {
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i < 4; i++) {
                const uint8_t *pe = mbr + 446 + i * 16;
                uint8_t ptype = pe[4];
                if (!ptype || ptype == 0xEE) continue;
                bool fat_type = (ptype == 0xEF || ptype == 0x0C || ptype == 0x0B ||
                                 ptype == 0x0E || ptype == 0x06 || ptype == 0x04 || ptype == 0x01);
                if (pass == 0 && !fat_type) continue;
                if (pass == 1 && fat_type) continue;
                uint32_t s_lba = 0, cnt = 0;
                memcpy(&s_lba, pe + 8, 4);
                memcpy(&cnt, pe + 12, 4);
                if (!s_lba || !cnt || (uint64_t)s_lba + cnt > total_sec) continue;
                char pp[80];
                make_part_path(dev_path, (uint32_t)(i + 1), pp, sizeof(pp));
                if (try_vfat_has_efi(pp)) {
                    if (part_out) snprintf(part_out, part_cap, "%s", pp);
                    if (part_num_out) *part_num_out = (uint32_t)(i + 1);
                    if (lba_start_out) *lba_start_out = s_lba;
                    if (lba_count_out) *lba_count_out = cnt;
                    if (is_gpt_out) *is_gpt_out = false;
                    return true;
                }
            }
        }
    }

    /* 3. Superfloppy (whole-disk FAT32/FAT16 without partition table) */
    if (is_fat_superfloppy(mbr) && try_vfat_has_efi(dev_path)) {
        if (part_out) snprintf(part_out, part_cap, "%s", dev_path);
        if (part_num_out) *part_num_out = 1;
        if (lba_start_out) *lba_start_out = 0;
        if (lba_count_out) *lba_count_out = total_sec;
        if (is_gpt_out) *is_gpt_out = false;
        return true;
    }
    return false;
}

static int cmp_blk_name(const void *a, const void *b) {
    return strcmp((const char *)a, (const char *)b);
}

static int scan_all_block_names(char names[][64], int max_n) {
    DIR *dir = opendir("/sys/block");
    if (!dir) return 0;
    int n = 0;
    struct dirent *de;
    while ((de = readdir(dir)) != NULL && n < max_n) {
        const char *name = de->d_name;
        if (!hw_is_blk_target(name) || !strncmp(name, "sr", 2) || strlen(name) > 45) continue;
        snprintf(names[n++], 64, "%s", name);
    }
    closedir(dir);
    if (n > 1) qsort(names, (size_t)n, 64, cmp_blk_name);
    return n;
}

static void close_aux_disk(void) {
    if (g_aux_disk_fd >= 0) {
        close(g_aux_disk_fd);
        g_aux_disk_fd = -1;
    }
    g_aux_disk_bytes = g_aux_disk_sectors = 0;
    g_aux_disk_path[0] = '\0';
    g_aux_disk_dirty = 0;
}

static void linux_scan_extra_disks(void) {
    g_extra_disk_cnt = 0;
    memset(g_extra_disks, 0, sizeof(g_extra_disks));
    char names[32][64];
    int n = scan_all_block_names(names, 32);
    for (int i = 0; i < n && g_extra_disk_cnt < LINUX_MAX_EXTRA_DISKS; i++) {
        char dev[64];
        snprintf(dev, sizeof(dev), "/dev/%.45s", names[i]);
        if (g_disk_path[0] && strcmp(dev, g_disk_path) == 0)
            continue;
        int fd = open(dev, O_RDONLY | O_CLOEXEC);
        if (fd < 0) continue;
        uint64_t sz = 0;
        if (ioctl(fd, BLKGETSIZE64, &sz) < 0 || sz < (1ULL << 20) || !guest_candidate(fd, sz)) {
            close(fd);
            continue;
        }
        bool is_usb = disk_is_usb_name(names[i]);
        bool rem = disk_is_removable_name(names[i]);
        LinuxExtraDisk d;
        memset(&d, 0, sizeof(d));
        snprintf(d.dev_path, sizeof(d.dev_path), "%s", dev);
        disk_build_label(names[i], sz, is_usb, d.label, sizeof(d.label));
        d.bytes = sz;
        d.is_usb = is_usb;
        d.removable = rem;
        d.has_bios_mbr = disk_has_bios_mbr_fd(fd);
        bool has_esp = probe_disk_efi_part(fd, dev, sz, d.esp_part, sizeof(d.esp_part),
                                           &d.esp_part_num, &d.esp_lba_start, &d.esp_lba_count,
                                           &d.esp_is_gpt, d.esp_guid);
        close(fd);
        if (!has_esp && !d.has_bios_mbr)
            continue;
        g_extra_disks[g_extra_disk_cnt++] = d;
        fprintf(stderr, "[DISK-SCAN] extra #%d: %s '%s' usb=%d rem=%d efi=%s bios=%d (%llu MiB)\n",
                g_extra_disk_cnt - 1, d.dev_path, d.label, d.is_usb ? 1 : 0, d.removable ? 1 : 0,
                has_esp ? d.esp_part : "(none)", d.has_bios_mbr ? 1 : 0,
                (unsigned long long)(d.bytes >> 20));
    }
}

int linux_extra_disk_count(void) { return g_extra_disk_cnt; }
const LinuxExtraDisk *linux_extra_disk_get(int idx) {
    return (idx >= 0 && idx < g_extra_disk_cnt) ? &g_extra_disks[idx] : NULL;
}
bool linux_disk_extra_active(void) { return g_active_extra_disk >= 0; }

bool linux_disk_select_extra(int idx) {
    if (idx < 0 || idx >= g_extra_disk_cnt) return false;
    const LinuxExtraDisk *ed = &g_extra_disks[idx];
    int fd = open(ed->dev_path, O_RDWR | O_CLOEXEC);
    if (fd < 0) fd = open(ed->dev_path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        fprintf(stderr, "[DISK-SELECT] failed to open %s: %s\n", ed->dev_path, strerror(errno));
        return false;
    }
    uint64_t sz = ed->bytes;
    (void)ioctl(fd, BLKGETSIZE64, &sz);

    /* Preserve original primary HDD on software AHCI port 3 so USB installers can access it */
    close_aux_disk();
    if (g_disk_fd >= 0 && strcmp(g_disk_path, ed->dev_path) != 0) {
        g_aux_disk_fd = g_disk_fd;
        g_aux_disk_bytes = g_disk_bytes;
        g_aux_disk_sectors = g_disk_sectors;
        snprintf(g_aux_disk_path, sizeof(g_aux_disk_path), "%s", g_disk_path);
        g_aux_disk_dirty = g_disk_dirty;
        g_disk_fd = -1;
    } else if (g_disk_fd >= 0) {
        close(g_disk_fd);
        g_disk_fd = -1;
    }

    g_disk_fd = fd;
    g_disk_bytes = sz;
    g_disk_sectors = sz / 512ULL;
    g_disk_dirty = 0;
    snprintf(g_disk_path, sizeof(g_disk_path), "%s", ed->dev_path);
    g_active_extra_disk = idx;
    fprintf(stderr, "[DISK-SELECT] booting extra #%d %s ('%s', %llu MiB) on port 1 (aux=%s on port 3)\n",
            idx, g_disk_path, ed->label, (unsigned long long)(sz >> 20),
            g_aux_disk_fd >= 0 ? g_aux_disk_path : "none");
    return true;
}

static bool has_large_gpt(int fd, uint64_t sz) {
    if (sz < (4ULL << 30)) return false; /* Skip small firmware images. */
    uint8_t mbr[512], hdr[512];
    if (pread(fd, mbr, 512, 0) != 512) return false;
    if (mbr[510] != 0x55 || mbr[511] != 0xAA) return false;
    if (pread(fd, hdr, 512, 512) != 512) return false;
    return memcmp(hdr, "EFI PART", 8) == 0;
}

static bool probe_cdrom_size(int fd, uint64_t *sz_out) {
    uint64_t sz = 0;
    if (ioctl(fd, BLKGETSIZE64, &sz) == 0 && sz >= 2048ULL) {
        *sz_out = sz;
        return true;
    }
    struct cdrom_tochdr tochdr;
    memset(&tochdr, 0, sizeof(tochdr));
    if (ioctl(fd, CDROMREADTOCHDR, &tochdr) == 0) {
        struct cdrom_tocentry entry;
        memset(&entry, 0, sizeof(entry));
        entry.cdte_track = CDROM_LEADOUT;
        entry.cdte_format = CDROM_LBA;
        if (ioctl(fd, CDROMREADTOCENTRY, &entry) == 0 && entry.cdte_addr.lba > 0) {
            *sz_out = (uint64_t)(uint32_t)entry.cdte_addr.lba * 2048ULL;
            return true;
        }
    }
    struct stat st;
    if (fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_size >= 2048) {
        *sz_out = (uint64_t)st.st_size;
        return true;
    }
    off_t end = lseek(fd, 0, SEEK_END);
    if (end >= 2048) {
        (void)lseek(fd, 0, SEEK_SET);
        *sz_out = (uint64_t)end;
        return true;
    }
    return false;
}

// ataN is global, while libata exports the controller-local port as
// ap->port_no + 1. Verify the open block device, not a guessed sdX order.
static uint32_t ahci_port_bit(int fd) {
    struct stat st;
    char path[128], target[PATH_MAX];
    if (fstat(fd, &st) || !S_ISBLK(st.st_mode)) return 0;
    snprintf(path, sizeof(path), "/sys/dev/block/%u:%u/device", major(st.st_rdev), minor(st.st_rdev));
    if (!realpath(path, target)) return 0;
    const char *ata = strstr(target, "/0000:00:11.0/ata");
    unsigned id, port;
    char sep;
    if (!ata || sscanf(ata, "/0000:00:11.0/ata%u%c", &id, &sep) != 2 || sep != '/') return 0;
    snprintf(path, sizeof(path), "/sys/class/ata_port/ata%u/port_no", id);
    FILE *f = fopen(path, "r");
    if (!f) return 0;
    bool ok = fscanf(f, "%u", &port) == 1 && port >= 2 && port <= 32;
    fclose(f);
    return ok ? 1U << (port - 1) : 0;
}

static uint32_t restore_disk_port, restore_cd_port;

static bool blank_target(int fd, uint64_t sz) {
    uint8_t edge[4096];
    static const uint8_t zero[4096];
    return sz >= (1ULL << 30) &&
           pread(fd, edge, sizeof edge, 0) == sizeof edge && !memcmp(edge, zero, sizeof edge) &&
           pread(fd, edge, sizeof edge, sz - sizeof edge) == sizeof edge && !memcmp(edge, zero, sizeof edge);
}

static bool try_open_cdrom_dev(const char *path) {
    int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    bool nonblock = true;
    if (fd < 0) {
        fd = open(path, O_RDONLY | O_CLOEXEC);
        if (fd < 0) return false;
        nonblock = false;
    }

    if (restore_cd_port && ahci_port_bit(fd) != restore_cd_port) {
        close(fd);
        return false;
    }
    int st = ioctl(fd, CDROM_DRIVE_STATUS, CDSL_CURRENT);
    for (int retry = 0; st == CDS_DRIVE_NOT_READY && retry < 3; retry++) {
        usleep(20000);
        st = ioctl(fd, CDROM_DRIVE_STATUS, CDSL_CURRENT);
    }
    if (st == CDS_NO_DISC || st == CDS_TRAY_OPEN) {
        fprintf(stderr, "[ATAPI] %s present but no disc loaded (status=%d)\n", path, st);
        close(fd);
        return false;
    }

    uint64_t sz = 0;
    bool got_sz = probe_cdrom_size(fd, &sz);
    if (nonblock && (!got_sz || st == CDS_DISC_OK || st == CDS_NO_INFO)) {
        int bfd = open(path, O_RDONLY | O_CLOEXEC);
        if (bfd >= 0) {
            close(fd);
            fd = bfd;
            nonblock = false;
            if (!got_sz) got_sz = probe_cdrom_size(fd, &sz);
        } else {
            int fl = fcntl(fd, F_GETFL, 0);
            if (fl >= 0 && (fl & O_NONBLOCK)) (void)fcntl(fd, F_SETFL, fl & ~O_NONBLOCK);
            if (!got_sz) got_sz = probe_cdrom_size(fd, &sz);
        }
    }
    if (!got_sz || sz < 2048ULL) {
        fprintf(stderr, "[ATAPI] %s size probe failed (status=%d sz=%llu)\n",
                path, st, (unsigned long long)sz);
        close(fd);
        return false;
    }

    uint8_t sec0[2048];
    ssize_t r = pread(fd, sec0, sizeof(sec0), 0);
    if (r != (ssize_t)sizeof(sec0) && nonblock) {
        int bfd = open(path, O_RDONLY | O_CLOEXEC);
        if (bfd >= 0) {
            close(fd);
            fd = bfd;
            r = pread(fd, sec0, sizeof(sec0), 0);
        }
    }
    if (r != (ssize_t)sizeof(sec0)) {
        fprintf(stderr, "[ATAPI] %s media read test failed (r=%zd errno=%d)\n",
                path, r, r < 0 ? errno : 0);
        close(fd);
        return false;
    }

    g_cdrom_fd = fd;
    g_cdrom_bsz = 2048U;
    g_cdrom_bytes = sz;
    g_cdrom_sectors = sz / 2048ULL;
    snprintf(g_cdrom_path, sizeof(g_cdrom_path), "%s", path);
    fprintf(stderr, "[ATAPI] auto-detected optical drive %s (%llu MiB, %llu x %uB) -> AHCI port 2\n",
            g_cdrom_path, (unsigned long long)(sz >> 20),
            (unsigned long long)g_cdrom_sectors, g_cdrom_bsz);
    return true;
}

static void linux_cdrom_open(void) {
    static const char *const sr_cands[] = {
        "/dev/sr0", "/dev/sr1", "/dev/sr2", "/dev/sr3", NULL
    };
    pthread_mutex_lock(&g_cdrom_lock);
    if (g_cdrom_probed) {
        pthread_mutex_unlock(&g_cdrom_lock);
        return;
    }
    g_cdrom_probed = 1;
    for (int i = 0; sr_cands[i]; i++) {
        if (try_open_cdrom_dev(sr_cands[i])) {
            pthread_mutex_unlock(&g_cdrom_lock);
            return;
        }
    }
    fprintf(stderr, "[ATAPI] no optical media detected on /dev/sr0..sr3 (continuing without CD-ROM)\n");
    pthread_mutex_unlock(&g_cdrom_lock);
}

bool linux_disk_open(const char *path_or_null) {
    // Driver reattachment can enumerate asynchronously and renumber sdX.
    // Never trust the saved pathname alone after an attempted handoff.
    if (restore_disk_port) {
        for (int retry = 0; retry < 100; retry++) {
            char candidate[] = "/dev/sda";
            for (int i = -1; i < 26; i++) {
                if (i >= 0) candidate[7] = 'a' + i;
                const char *path = i < 0 ? path_or_null : candidate;
                if (!path) continue;
                int fd = open(path, O_RDWR | O_CLOEXEC);
                if (fd < 0) continue;
                uint64_t bytes;
                if (ahci_port_bit(fd) == restore_disk_port &&
                    !ioctl(fd, BLKGETSIZE64, &bytes) && bytes == g_disk_bytes &&
                    (guest_candidate(fd, bytes) || (restore_cd_port && blank_target(fd, bytes)))) {
                    g_disk_fd = fd;
                    snprintf(g_disk_path, sizeof(g_disk_path), "%s", path);
                    restore_disk_port = 0;
                    if (restore_cd_port) {
                        for (int k = 0; k < 30 && g_cdrom_fd < 0; k++) {
                            g_cdrom_probed = 0;
                            linux_cdrom_open();
                            if (g_cdrom_fd < 0) usleep(100000);
                        }
                        restore_cd_port = 0;
                    }
                    fprintf(stderr, "[DISK] restored %s after AHCI fallback\n", path);
                    return true;
                }
                close(fd);
            }
            usleep(100000);
        }
        return false;
    }
    if (path_or_null && path_or_null[0]) {
        int fd = open(path_or_null, O_RDWR);
        if (fd < 0) fd = open(path_or_null, O_RDONLY);
        if (fd < 0) { perror("open disk"); return false; }
        uint64_t sz = 0;
        if (ioctl(fd, BLKGETSIZE64, &sz) < 0) {
            struct stat st;
            if (fstat(fd, &st) < 0) { close(fd); return false; }
            sz = (uint64_t)st.st_size;
        }
        g_disk_fd = fd; g_disk_bytes = sz; g_disk_sectors = sz / 512ULL;
        snprintf(g_disk_path, sizeof(g_disk_path), "%s", path_or_null);
        snprintf(g_primary_disk_path, sizeof(g_primary_disk_path), "%s", g_disk_path);
        g_active_extra_disk = -1;
        fprintf(stderr, "[DISK] opened %s (%llu MiB)\n", g_disk_path, (unsigned long long)(sz >> 20));
        linux_cdrom_open();
        linux_scan_extra_disks();
        return true;
    }
    char blk_names[32][64];
    int blk_cnt = scan_all_block_names(blk_names, 32);
    /* Pass 0: non-USB large GPT OS disk; Pass 1: non-USB any bootable disk; Pass 2: USB bootable disk */
    for (int pass = 0; pass < 3; pass++) {
        for (int i = 0; i < blk_cnt; i++) {
            bool is_usb = disk_is_usb_name(blk_names[i]);
            if (pass < 2 && is_usb) continue;
            if (pass == 2 && !is_usb) continue;
            char dev[64];
            snprintf(dev, sizeof(dev), "/dev/%.45s", blk_names[i]);
            int fd = open(dev, O_RDWR | O_CLOEXEC);
            if (fd < 0) fd = open(dev, O_RDONLY | O_CLOEXEC);
            if (fd < 0) continue;
            uint64_t sz = 0;
            if (ioctl(fd, BLKGETSIZE64, &sz) < 0) { close(fd); continue; }
            if (guest_candidate(fd, sz) && (pass > 0 || has_large_gpt(fd, sz))) {
                g_disk_fd = fd; g_disk_bytes = sz; g_disk_sectors = sz / 512ULL;
                snprintf(g_disk_path, sizeof(g_disk_path), "%s", dev);
                snprintf(g_primary_disk_path, sizeof(g_primary_disk_path), "%s", g_disk_path);
                g_active_extra_disk = -1;
                fprintf(stderr, "[DISK] auto-selected guest disk %s (%llu MiB, usb=%d)\n",
                        g_disk_path, (unsigned long long)(sz >> 20), is_usb ? 1 : 0);
                linux_cdrom_open();
                linux_scan_extra_disks();
                return true;
            }
            close(fd);
        }
    }
    linux_cdrom_open();
    if (g_cdrom_fd < 0) return false;

    // An installer may have only an unpartitioned virtual disk. Never
    // promote an arbitrary host block device just because it lacks an MBR.
    // Prefer all existing partitioned targets above, and reject ambiguity.
    for (int i = 0; i < blk_cnt; ++i) {
        char dev[64];
        snprintf(dev, sizeof(dev), "/dev/%.45s", blk_names[i]);
        int fd = open(dev, O_RDWR | O_CLOEXEC);
        if (fd < 0) continue;
        uint64_t sz;
        if ((strncmp(dev, "/dev/vd", 7) && !ahci_port_bit(fd)) ||
            ioctl(fd, BLKGETSIZE64, &sz) || !blank_target(fd, sz)) {
            close(fd);
            continue;
        }
        if (g_disk_fd >= 0) {
            close(fd);
            close(g_disk_fd);
            g_disk_fd = -1;
            g_disk_path[0] = 0;
            fprintf(stderr, "[DISK] ambiguous blank targets, optical only\n");
            linux_scan_extra_disks();
            return true;
        }
        g_disk_fd = fd;
        g_disk_bytes = sz;
        g_disk_sectors = sz / 512;
        snprintf(g_disk_path, sizeof g_disk_path, "%s", dev);
        snprintf(g_primary_disk_path, sizeof g_primary_disk_path, "%s", dev);
    }
    if (g_disk_fd >= 0) fprintf(stderr, "[DISK] blank installation target %s\n", g_disk_path);
    linux_scan_extra_disks();
    return true;
}
uint32_t linux_disk_ahci_expose_mask(void) {
    if (g_active_extra_disk >= 0) return 0; /* Extra/USB boot uses software AHCI (with aux HDD on port 3) */
    if (g_disk_fd < 0 || (!guest_candidate(g_disk_fd, g_disk_bytes) &&
        !(g_cdrom_fd >= 0 && blank_target(g_disk_fd, g_disk_bytes)))) return 0;
    uint32_t disk = ahci_port_bit(g_disk_fd);
    if (!disk) return 0;
    uint32_t cd = 0;
    if (g_cdrom_fd >= 0) {
        cd = ahci_port_bit(g_cdrom_fd);
        if (!cd || cd == disk) return 0;
    }
    restore_disk_port = disk;
    restore_cd_port = cd;
    return (disk | cd) & ~1U;
}

void linux_disk_close_for_pt(void) {
    pthread_mutex_lock(&g_cdrom_lock);
    if (g_disk_fd >= 0) {
        if (!bm_host_ahci_flush(1) || fsync(g_disk_fd)) {
            restore_disk_port = restore_cd_port = 0;
            perror("[AHCI-PT] flush");
            pthread_mutex_unlock(&g_cdrom_lock);
            return;
        }
        close(g_disk_fd);
        g_disk_fd = -1;
    }
    if (g_cdrom_fd >= 0) {
        close(g_cdrom_fd);
        g_cdrom_fd = -1;
    }
    close_aux_disk();
    sync();
    pthread_mutex_unlock(&g_cdrom_lock);
}

// Called only in the picker, before guest I/O or passthrough starts.
static bool hw_is_blk_target(const char *);
bool linux_picker_poll(bool force) {
    static uint64_t previous;
    uint64_t sig = 1;
    DIR *dir = opendir("/sys/block");
    if (!dir) return false;
    struct dirent *de;
    char paths[32][64];
    unsigned count = 0;
    while ((de = readdir(dir))) {
        const char *name = de->d_name;
        if (!hw_is_blk_target(name) || strlen(name)>45) continue;
        char path[64],buf[128];
        uint64_t h = 5381;
        for (const char *p=name; *p; ++p) h=h*33+*p;
        snprintf(path,sizeof path,"/dev/%.45s",name);
        bool cd = !strncmp(name,"sr",2);
        if (!cd && count < 32) strcpy(paths[count++],path);
        for (int k=0;k<2;k++) {
            snprintf(buf,sizeof buf,"/sys/block/%s/%s",name,k?"diskseq":"size");
            FILE *fp=fopen(buf,"r");
            if (fp) {
                unsigned long long value=0;
                if (fscanf(fp,"%llu",&value)==1) h=h*1000003+value;
                fclose(fp);
            }
        }
        /* Include child partition entries so delayed USB partition nodes trigger a rescan */
        if (!cd) {
            snprintf(buf, sizeof buf, "/sys/block/%s", name);
            DIR *sdir = opendir(buf);
            if (sdir) {
                size_t nlen = strlen(name);
                struct dirent *sde;
                while ((sde = readdir(sdir))) {
                    if (strncmp(sde->d_name, name, nlen) != 0 || sde->d_name[nlen] == '\0')
                        continue;
                    uint64_t ph = 5381;
                    for (const char *p = sde->d_name; *p; ++p) ph = ph * 33 + (uint8_t)*p;
                    snprintf(buf, sizeof buf, "/sys/block/%s/%.48s/size", name, sde->d_name);
                    FILE *fp = fopen(buf, "r");
                    if (fp) {
                        unsigned long long psz = 0;
                        if (fscanf(fp, "%llu", &psz) == 1) ph = ph * 1000003 + psz;
                        fclose(fp);
                    }
                    h ^= ph * 1099511628211ULL;
                }
                closedir(sdir);
            }
        }
        if (cd) {
            int fd=open(path,O_RDONLY|O_NONBLOCK|O_CLOEXEC);
            if (fd>=0) {
                h=h*33+ioctl(fd,CDROM_DRIVE_STATUS,CDSL_CURRENT);
                // diskseq changes on media events. Also sample the PVD
                // for devices which replace a disc at unchanged capacity.
                unsigned char pvd[2048];
                if (pread(fd,pvd,sizeof pvd,16*2048)==sizeof pvd)
                    for (unsigned i=0;i<sizeof pvd;i++) h=h*33+pvd[i];
                close(fd);
            }
        }
        sig ^= h*1099511628211ULL;
    }
    closedir(dir);
    bool changed = force || (previous && previous!=sig);
    previous=sig;
    if (!changed) return false;
    if (g_cdrom_fd>=0) close(g_cdrom_fd);
    g_cdrom_fd=-1; g_cdrom_bytes=g_cdrom_sectors=0; g_cdrom_probed=0;
    linux_cdrom_open();
    close_aux_disk();
    g_active_extra_disk = -1;
    if (g_disk_fd>=0) close(g_disk_fd);
    g_disk_fd=-1; g_disk_bytes=g_disk_sectors=0;
    if (g_primary_disk_path[0]) snprintf(g_disk_path, sizeof(g_disk_path), "%s", g_primary_disk_path);
    for (int pass=0;pass<3 && g_disk_fd<0;pass++) for(unsigned i=0;i<count;i++) {
        if (pass == 0 && strcmp(paths[i], g_disk_path)) continue;
        const char *bname = paths[i] + 5; /* skip "/dev/" */
        bool is_usb = disk_is_usb_name(bname);
        if (pass == 1 && is_usb) continue;
        int fd=open(paths[i],O_RDWR|O_CLOEXEC);
        if (fd<0) fd=open(paths[i],O_RDONLY|O_CLOEXEC);
        if (fd<0) continue;
        uint64_t sz;
        if (!ioctl(fd,BLKGETSIZE64,&sz) && guest_candidate(fd,sz)) {
            g_disk_fd=fd; g_disk_bytes=sz; g_disk_sectors=sz/512;
            strcpy(g_disk_path,paths[i]);
            snprintf(g_primary_disk_path, sizeof(g_primary_disk_path), "%s", g_disk_path);
            break;
        }
        close(fd);
    }
    linux_scan_extra_disks();
    return true;
}

const char *linux_disk_path(void) { return g_disk_path; }

bool bm_host_ahci_init(void) {
    linux_cdrom_open();
    return g_disk_fd >= 0 || g_cdrom_fd >= 0;
}
int bm_host_ahci_port_type(int port) {
    if (port == 1 && g_disk_fd >= 0) return BM_HOST_AHCI_HDD;
    if (port == 2 && g_cdrom_fd >= 0) return BM_HOST_AHCI_CDROM;
    if (port == 3 && g_aux_disk_fd >= 0) return BM_HOST_AHCI_HDD;
    return BM_HOST_AHCI_NONE;
}
uint64_t bm_host_ahci_port_sectors(int port) {
    if (port == 1 && g_disk_fd >= 0) return g_disk_sectors;
    if (port == 2 && g_cdrom_fd >= 0) return g_cdrom_sectors;
    if (port == 3 && g_aux_disk_fd >= 0) return g_aux_disk_sectors;
    return 0;
}
uint32_t bm_host_ahci_port_blocksize(int port) {
    if (port == 2) return g_cdrom_bsz ? g_cdrom_bsz : 2048U;
    return 512U;
}
bool bm_host_ahci_read(int port, uint64_t lba, uint32_t count, void *dst) {
    if (!dst || count == 0) return false;
    int fd = -1;
    uint32_t bsz = 512U;
    uint64_t total_sec = 0;
    uint64_t *ctr = NULL;
    if (port == 1 && g_disk_fd >= 0) {
        fd = g_disk_fd; bsz = 512U; total_sec = g_disk_sectors; ctr = &g_disk_r;
    } else if (port == 2 && g_cdrom_fd >= 0) {
        fd = g_cdrom_fd; bsz = g_cdrom_bsz; total_sec = g_cdrom_sectors; ctr = &g_cdrom_r;
    } else if (port == 3 && g_aux_disk_fd >= 0) {
        fd = g_aux_disk_fd; bsz = 512U; total_sec = g_aux_disk_sectors; ctr = &g_aux_disk_r;
    } else {
        return false;
    }
    if (lba > total_sec || count > total_sec - lba) return false;
    size_t len = (size_t)count * (size_t)bsz, done = 0;
    off_t off = (off_t)(lba * (uint64_t)bsz);
    while (done < len) {
        ssize_t n = pread(fd, (uint8_t *)dst + done, len - done, off + (off_t)done);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
        done += (size_t)n;
    }
    __atomic_fetch_add(ctr, 1, __ATOMIC_RELAXED);
    return true;
}
bool bm_host_ahci_write(int port, uint64_t lba, uint32_t count, const void *src) {
    if (!src || count == 0) return false;
    int fd = -1;
    uint64_t total_sec = 0;
    volatile uint32_t *dirty = NULL;
    uint64_t *ctr = NULL;
    if (port == 1 && g_disk_fd >= 0) {
        fd = g_disk_fd; total_sec = g_disk_sectors; dirty = &g_disk_dirty; ctr = &g_disk_w;
    } else if (port == 3 && g_aux_disk_fd >= 0) {
        fd = g_aux_disk_fd; total_sec = g_aux_disk_sectors; dirty = &g_aux_disk_dirty; ctr = &g_aux_disk_w;
    } else {
        return false;
    }
    if (lba >= total_sec || count > total_sec - lba) return false;
    size_t len = (size_t)count * 512U, done = 0;
    off_t off = (off_t)(lba * 512ULL);
    while (done < len) {
        ssize_t n = pwrite(fd, (const uint8_t *)src + done, len - done, off + (off_t)done);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
        done += (size_t)n;
    }
    __atomic_store_n(dirty, 1U, __ATOMIC_RELEASE);
    __atomic_fetch_add(ctr, 1, __ATOMIC_RELAXED);
    return true;
}

static bool ahci_rwv_common(int port, uint64_t lba, uint32_t total_sectors,
                            const struct iovec *iov, int iovcnt, bool is_write) {
    if (!iov || iovcnt <= 0 || iovcnt > 64 || total_sectors == 0) return false;
    int fd = -1;
    uint32_t bsz = 512U;
    uint64_t total_sec = 0;
    uint64_t *ctr = NULL;
    volatile uint32_t *dirty = NULL;
    if (port == 1 && g_disk_fd >= 0) {
        fd = g_disk_fd; bsz = 512U; total_sec = g_disk_sectors;
        ctr = is_write ? &g_disk_w : &g_disk_r; dirty = &g_disk_dirty;
    } else if (port == 2 && !is_write && g_cdrom_fd >= 0) {
        fd = g_cdrom_fd; bsz = g_cdrom_bsz; total_sec = g_cdrom_sectors; ctr = &g_cdrom_r;
    } else if (port == 3 && g_aux_disk_fd >= 0) {
        fd = g_aux_disk_fd; bsz = 512U; total_sec = g_aux_disk_sectors;
        ctr = is_write ? &g_aux_disk_w : &g_aux_disk_r; dirty = &g_aux_disk_dirty;
    } else {
        return false;
    }
    if (bsz == 0 || lba >= total_sec || total_sectors > total_sec - lba) return false;
    if ((uint64_t)total_sectors > UINT64_MAX / (uint64_t)bsz) return false;
    uint64_t total_bytes = (uint64_t)total_sectors * (uint64_t)bsz;
    uint64_t sum = 0;
    for (int i = 0; i < iovcnt; i++) {
        if (!iov[i].iov_base && iov[i].iov_len > 0) return false;
        if (iov[i].iov_len > total_bytes - sum) return false;
        sum += iov[i].iov_len;
    }
    if (sum != total_bytes) return false;
    off_t off = (off_t)(lba * (uint64_t)bsz);
    ssize_t n;
    for (;;) {
        n = is_write ? pwritev(fd, iov, iovcnt, off) : preadv(fd, iov, iovcnt, off);
        if (n < 0 && errno == EINTR) continue;
        break;
    }
    if (n <= 0) return false;
    if (is_write && dirty) __atomic_store_n(dirty, 1U, __ATOMIC_RELEASE);
    if ((uint64_t)n < total_bytes) {
        struct iovec rem[64];
        memcpy(rem, iov, (size_t)iovcnt * sizeof(rem[0]));
        int idx = 0, cnt = iovcnt;
        uint64_t done = (uint64_t)n;
        off += (off_t)n;
        uint64_t skip = (uint64_t)n;
        while (idx < cnt && skip >= rem[idx].iov_len) {
            skip -= rem[idx].iov_len;
            idx++;
        }
        if (idx < cnt && skip > 0) {
            rem[idx].iov_base = (uint8_t *)rem[idx].iov_base + skip;
            rem[idx].iov_len -= (size_t)skip;
        }
        while (done < total_bytes && idx < cnt) {
            ssize_t r = is_write ? pwritev(fd, rem + idx, cnt - idx, off)
                                 : preadv(fd, rem + idx, cnt - idx, off);
            if (r < 0 && errno == EINTR) continue;
            if (r <= 0) return false;
            done += (uint64_t)r;
            off += (off_t)r;
            uint64_t adv = (uint64_t)r;
            while (idx < cnt && adv >= rem[idx].iov_len) {
                adv -= rem[idx].iov_len;
                idx++;
            }
            if (idx < cnt && adv > 0) {
                rem[idx].iov_base = (uint8_t *)rem[idx].iov_base + adv;
                rem[idx].iov_len -= (size_t)adv;
            }
        }
        if (done != total_bytes) return false;
    }
    __atomic_fetch_add(ctr, 1, __ATOMIC_RELAXED);
    return true;
}

bool bm_host_ahci_readv(int port, uint64_t lba, uint32_t total_sectors,
                        const struct iovec *iov, int iovcnt) {
    return ahci_rwv_common(port, lba, total_sectors, iov, iovcnt, false);
}

bool bm_host_ahci_writev(int port, uint64_t lba, uint32_t total_sectors,
                         const struct iovec *iov, int iovcnt) {
    return ahci_rwv_common(port, lba, total_sectors, iov, iovcnt, true);
}

bool bm_host_ahci_flush(int port) {
    int fd = -1;
    volatile uint32_t *dirty = NULL;
    if (port == 1 && g_disk_fd >= 0) {
        fd = g_disk_fd; dirty = &g_disk_dirty;
    } else if (port == 3 && g_aux_disk_fd >= 0) {
        fd = g_aux_disk_fd; dirty = &g_aux_disk_dirty;
    } else {
        return true;
    }
    /* Coalesce redundant back-to-back FLUSH CACHE calls when no writes intervened */
    if (__atomic_exchange_n(dirty, 0U, __ATOMIC_ACQ_REL) == 0U) return true;
    if (fdatasync(fd) != 0) {
        __atomic_store_n(dirty, 1U, __ATOMIC_RELEASE);
        return false;
    }
    return true;
}
void bm_host_ahci_dump_stats(void) {
    fprintf(stderr, "[DISK] %s r=%llu w=%llu\n", g_disk_path,
            (unsigned long long)g_disk_r, (unsigned long long)g_disk_w);
    if (g_aux_disk_fd >= 0) {
        fprintf(stderr, "[DISK-AUX] %s r=%llu w=%llu\n", g_aux_disk_path,
                (unsigned long long)g_aux_disk_r, (unsigned long long)g_aux_disk_w);
    }
    if (g_cdrom_fd >= 0) {
        fprintf(stderr, "[ATAPI] %s r=%llu (%llu x %uB)\n", g_cdrom_path,
                (unsigned long long)g_cdrom_r,
                (unsigned long long)g_cdrom_sectors, g_cdrom_bsz);
    }
}

/* ---- Automatic host hardware inventory scan ---- */
static bool hw_read_line(const char *path, char *buf, size_t sz) {
    if (!buf || sz == 0) return false;
    buf[0] = '\0';
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return false;
    ssize_t n = read(fd, buf, sz - 1);
    close(fd);
    if (n <= 0) return false;
    buf[n] = '\0';
    char *nl = strchr(buf, '\n');
    if (nl) *nl = '\0';
    size_t len = strlen(buf);
    while (len > 0 && (buf[len - 1] == ' ' || buf[len - 1] == '\t' || buf[len - 1] == '\r'))
        buf[--len] = '\0';
    return len > 0;
}

static void hw_read_link_base(const char *path, char *buf, size_t sz) {
    char tmp[512];
    ssize_t n = readlink(path, tmp, sizeof(tmp) - 1);
    if (n <= 0) {
        snprintf(buf, sz, "(none)");
        return;
    }
    tmp[n] = '\0';
    const char *base = strrchr(tmp, '/');
    snprintf(buf, sz, "%s", base ? base + 1 : tmp);
}

static bool hw_is_blk_target(const char *name) {
    return strncmp(name, "sd", 2) == 0 ||
           strncmp(name, "vd", 2) == 0 ||
           strncmp(name, "nvme", 4) == 0 ||
           strncmp(name, "sr", 2) == 0;
}

void linux_hw_inventory_dump(void) {
    int n_blk = 0, n_net = 0, n_drm = 0, n_snd = 0, n_inp = 0, n_pci = 0;
    DIR *dp;
    struct dirent *de;

    fprintf(stderr, "[HW-AUTO] ==== Host Hardware Inventory ====\n");

    /* 1. Block & optical devices */
    dp = opendir("/sys/block");
    if (dp) {
        while ((de = readdir(dp)) != NULL) {
            const char *name = de->d_name;
            if (!hw_is_blk_target(name)) continue;
            char p[512], szs[64] = "0", ros[16] = "?", rems[16] = "?", vend[64] = "", model[128] = "";
            snprintf(p, sizeof(p), "/sys/block/%s/size", name);
            (void)hw_read_line(p, szs, sizeof(szs));
            snprintf(p, sizeof(p), "/sys/block/%s/ro", name);
            (void)hw_read_line(p, ros, sizeof(ros));
            snprintf(p, sizeof(p), "/sys/block/%s/removable", name);
            (void)hw_read_line(p, rems, sizeof(rems));
            snprintf(p, sizeof(p), "/sys/block/%s/device/vendor", name);
            (void)hw_read_line(p, vend, sizeof(vend));
            snprintf(p, sizeof(p), "/sys/block/%s/device/model", name);
            (void)hw_read_line(p, model, sizeof(model));
            unsigned long long sec512 = strtoull(szs, NULL, 10);
            fprintf(stderr, "[HW-AUTO] BLK /dev/%s size=%llu MiB ro=%s rem=%s vendor='%s' model='%s'\n",
                    name, (sec512 * 512ULL) >> 20, ros, rems, vend, model);
            n_blk++;
        }
        closedir(dp);
    }

    /* 2. Network interfaces */
    dp = opendir("/sys/class/net");
    if (dp) {
        while ((de = readdir(dp)) != NULL) {
            const char *name = de->d_name;
            if (name[0] == '.') continue;
            char p[512], mac[64] = "?", state[32] = "?", mtu[32] = "?", speed[32] = "?", drv[64];
            snprintf(p, sizeof(p), "/sys/class/net/%s/address", name);
            (void)hw_read_line(p, mac, sizeof(mac));
            snprintf(p, sizeof(p), "/sys/class/net/%s/operstate", name);
            (void)hw_read_line(p, state, sizeof(state));
            snprintf(p, sizeof(p), "/sys/class/net/%s/mtu", name);
            (void)hw_read_line(p, mtu, sizeof(mtu));
            snprintf(p, sizeof(p), "/sys/class/net/%s/speed", name);
            if (!hw_read_line(p, speed, sizeof(speed))) snprintf(speed, sizeof(speed), "?");
            snprintf(p, sizeof(p), "/sys/class/net/%s/device/driver", name);
            hw_read_link_base(p, drv, sizeof(drv));
            fprintf(stderr, "[HW-AUTO] NET %s mac=%s state=%s mtu=%s speed=%s drv=%s\n",
                    name, mac, state, mtu, speed, drv);
            n_net++;
        }
        closedir(dp);
    }

    /* 3. DRM / GPU devices */
    dp = opendir("/dev/dri");
    if (dp) {
        while ((de = readdir(dp)) != NULL) {
            const char *name = de->d_name;
            if (name[0] == '.') continue;
            char p[512], drv[64], vid[32] = "?", did[32] = "?";
            snprintf(p, sizeof(p), "/sys/class/drm/%s/device/driver", name);
            hw_read_link_base(p, drv, sizeof(drv));
            snprintf(p, sizeof(p), "/sys/class/drm/%s/device/vendor", name);
            (void)hw_read_line(p, vid, sizeof(vid));
            snprintf(p, sizeof(p), "/sys/class/drm/%s/device/device", name);
            (void)hw_read_line(p, did, sizeof(did));
            fprintf(stderr, "[HW-AUTO] DRM /dev/dri/%s drv=%s id=%s:%s\n", name, drv, vid, did);
            n_drm++;
        }
        closedir(dp);
    }

    /* 4. Sound devices */
    dp = opendir("/dev/snd");
    if (dp) {
        while ((de = readdir(dp)) != NULL) {
            const char *name = de->d_name;
            if (name[0] == '.' || strcmp(name, "by-path") == 0 || strcmp(name, "by-id") == 0) continue;
            fprintf(stderr, "[HW-AUTO] SND /dev/snd/%s\n", name);
            n_snd++;
        }
        closedir(dp);
    }
    {
        FILE *cf = fopen("/proc/asound/cards", "r");
        if (cf) {
            char line[256];
            while (fgets(line, sizeof(line), cf)) {
                char *nl = strchr(line, '\n');
                if (nl) *nl = '\0';
                if (line[0]) fprintf(stderr, "[HW-AUTO] SND-CARD %s\n", line);
            }
            fclose(cf);
        }
    }

    /* 5. Input event devices */
    dp = opendir("/dev/input");
    if (dp) {
        while ((de = readdir(dp)) != NULL) {
            const char *name = de->d_name;
            if (strncmp(name, "event", 5) != 0) continue;
            char p[512], devname[128] = "?", abs_cap[64] = "0", rel_cap[64] = "0";
            snprintf(p, sizeof(p), "/sys/class/input/%s/device/name", name);
            if (!hw_read_line(p, devname, sizeof(devname))) {
                snprintf(p, sizeof(p), "/dev/input/%s", name);
                int fd = open(p, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
                if (fd >= 0) {
                    (void)ioctl(fd, EVIOCGNAME(sizeof(devname)), devname);
                    close(fd);
                }
            }
            snprintf(p, sizeof(p), "/sys/class/input/%s/device/capabilities/abs", name);
            (void)hw_read_line(p, abs_cap, sizeof(abs_cap));
            snprintf(p, sizeof(p), "/sys/class/input/%s/device/capabilities/rel", name);
            (void)hw_read_line(p, rel_cap, sizeof(rel_cap));
            fprintf(stderr, "[HW-AUTO] INPUT /dev/input/%s name='%s' abs=%s rel=%s\n",
                    name, devname, abs_cap, rel_cap);
            n_inp++;
        }
        closedir(dp);
    }

    /* 6. PCI summary */
    dp = opendir("/sys/bus/pci/devices");
    if (dp) {
        while ((de = readdir(dp)) != NULL) {
            const char *bdf = de->d_name;
            if (bdf[0] == '.') continue;
            char p[512], vid[32] = "?", did[32] = "?", cls[32] = "?", irq[32] = "?", drv[64];
            snprintf(p, sizeof(p), "/sys/bus/pci/devices/%s/vendor", bdf);
            (void)hw_read_line(p, vid, sizeof(vid));
            snprintf(p, sizeof(p), "/sys/bus/pci/devices/%s/device", bdf);
            (void)hw_read_line(p, did, sizeof(did));
            snprintf(p, sizeof(p), "/sys/bus/pci/devices/%s/class", bdf);
            (void)hw_read_line(p, cls, sizeof(cls));
            snprintf(p, sizeof(p), "/sys/bus/pci/devices/%s/irq", bdf);
            (void)hw_read_line(p, irq, sizeof(irq));
            snprintf(p, sizeof(p), "/sys/bus/pci/devices/%s/driver", bdf);
            hw_read_link_base(p, drv, sizeof(drv));
            fprintf(stderr, "[HW-AUTO] PCI %s %s:%s class=%s irq=%s drv=%s\n",
                    bdf, vid, did, cls, irq, drv);
            n_pci++;
        }
        closedir(dp);
    }

    fprintf(stderr, "[HW-AUTO] summary: blk=%d net=%d drm=%d snd=%d input=%d pci=%d\n",
            n_blk, n_net, n_drm, n_snd, n_inp, n_pci);
}

/* ---- Preload bootmgfw.efi + BCD + extra USB/disk EFI trees via host mount ---- */
static void preload_dir_rec_prefixed(const char *root, const char *rel, const char *prefix,
                                     uint8_t **cur, uint8_t *end, size_t max_bytes,
                                     BmRamFile *files, int max_files, int *cnt, size_t *bytes) {
    char full[512];
    snprintf(full, sizeof(full), "%s%s%s", root, rel[0] ? "/" : "", rel);
    DIR *dp = opendir(full);
    if (!dp) return;
    struct dirent *de;
    while ((de = readdir(dp)) != NULL && *cnt < max_files) {
        if (de->d_name[0] == '.' && (de->d_name[1] == 0 || (de->d_name[1] == '.' && de->d_name[2] == 0)))
            continue;
        char nrel[512], nfull[512];
        snprintf(nrel, sizeof(nrel), "%s%s%s", rel, rel[0] ? "/" : "", de->d_name);
        snprintf(nfull, sizeof(nfull), "%s/%s", root, nrel);
        struct stat st;
        if (stat(nfull, &st) != 0) continue;
        if (S_ISDIR(st.st_mode)) {
            preload_dir_rec_prefixed(root, nrel, prefix, cur, end, max_bytes, files, max_files, cnt, bytes);
        } else if (S_ISREG(st.st_mode) && st.st_size > 0 && st.st_size <= (64L << 20)) {
            size_t sz = (size_t)st.st_size;
            if (*cur + sz > end || *cnt >= max_files) continue;
            if (max_bytes && *bytes + sz > max_bytes) continue;
            int fd = open(nfull, O_RDONLY);
            if (fd < 0) continue;
            size_t got = 0;
            while (got < sz) {
                ssize_t r = read(fd, *cur + got, sz - got);
                if (r <= 0) break;
                got += (size_t)r;
            }
            close(fd);
            if (got != sz) continue;
            for (char *p = nrel; *p; p++) {
                if (*p == '\\') *p = '/';
                else if (*p >= 'A' && *p <= 'Z') *p = (char)(*p + 32);
            }
            if (prefix && prefix[0])
                snprintf(files[*cnt].path, sizeof(files[*cnt].path), "%s%s", prefix, nrel);
            else
                snprintf(files[*cnt].path, sizeof(files[*cnt].path), "%s", nrel);
            files[*cnt].data = *cur;
            files[*cnt].size = (uint64_t)sz;
            *cur += (sz + 15ULL) & ~15ULL;
            (*cnt)++;
            *bytes += sz;
        }
    }
    closedir(dp);
}

static int preload_esp_part(const char *part_path, const char *prefix, size_t max_bytes,
                            uint8_t **cur, uint8_t *end, BmRamFile *files, int max_files, int *cnt) {
    mkdir("/tmp/esp", 0755);
    if (mount(part_path, "/tmp/esp", "vfat", MS_RDONLY | MS_NOATIME, NULL) != 0) {
        fprintf(stderr, "[ESP] mount %s failed: %s\n", part_path, strerror(errno));
        return 0;
    }
    int before = *cnt;
    size_t bytes = 0;
    preload_dir_rec_prefixed("/tmp/esp", "EFI", prefix, cur, end, max_bytes, files, max_files, cnt, &bytes);
    if (*cnt == before)
        preload_dir_rec_prefixed("/tmp/esp", "efi", prefix, cur, end, max_bytes, files, max_files, cnt, &bytes);
    int before_vtoy = *cnt;
    preload_dir_rec_prefixed("/tmp/esp", "ventoy", prefix, cur, end, max_bytes, files, max_files, cnt, &bytes);
    if (*cnt == before_vtoy)
        preload_dir_rec_prefixed("/tmp/esp", "VENTOY", prefix, cur, end, max_bytes, files, max_files, cnt, &bytes);
    umount("/tmp/esp");
    int added = *cnt - before;
    fprintf(stderr, "[ESP] preloaded %d files (%zu KiB) from %s (prefix='%s')\n",
            added, bytes >> 10, part_path, prefix ? prefix : "");
    return added;
}

bool linux_disk_preload_esp(uint8_t *stage, uint8_t *stage_end, BmRamFile *files, int max_files, int *count_out) {
    uint8_t *cur = stage;
    int cnt = 0;

    /* 1. Primary disk ESP (smart GPT/MBR/superfloppy probe with p1/1 fallback) */
    if (g_disk_fd >= 0) {
        char p1[80] = "";
        if (!probe_disk_efi_part(g_disk_fd, g_disk_path, g_disk_bytes, p1, sizeof(p1),
                                 NULL, NULL, NULL, NULL, NULL)) {
            make_part_path(g_disk_path, 1, p1, sizeof(p1));
        }
        (void)preload_esp_part(p1, "", 0, &cur, stage_end, files, max_files, &cnt);
    }

    /* 2. Extra disks (USB flash drives, secondary SATA/NVMe disks) */
    for (int i = 0; i < g_extra_disk_cnt && cnt < max_files; i++) {
        g_extra_disks[i].has_efi = false;
        if (!g_extra_disks[i].esp_part[0]) continue;
        char prefix[24];
        snprintf(prefix, sizeof(prefix), "disk%d/", i);
        int added = preload_esp_part(g_extra_disks[i].esp_part, prefix, 24ULL << 20,
                                     &cur, stage_end, files, max_files, &cnt);
        if (added > 0) g_extra_disks[i].has_efi = true;
    }

    if (count_out) *count_out = cnt;
    if (cnt <= 0) {
        fprintf(stderr, "[ESP] no EFI boot files found on primary or extra disks\n");
        return false;
    }
    return true;
}

/* ---- Raw Ethernet backend (AF_PACKET) for bm_e1000.c ---- */
static int g_net_fd = -1;
static int g_net_ifidx = -1;
static uint8_t g_net_mac[6] = {0x02, 0xCA, 0xFE, 0xBA, 0xBE, 0x01};
static uint64_t g_net_tx = 0, g_net_rx = 0;

bool linux_net_open(const char *ifname_or_null) {
    struct ifaddrs *ifas = NULL;
    char chosen[IFNAMSIZ] = {0};
    if (ifname_or_null && ifname_or_null[0]) {
        snprintf(chosen, sizeof(chosen), "%s", ifname_or_null);
    } else if (getifaddrs(&ifas) == 0) {
        for (struct ifaddrs *p = ifas; p; p = p->ifa_next) {
            if (!p->ifa_name || (p->ifa_flags & IFF_LOOPBACK)) continue;
            if (p->ifa_addr && p->ifa_addr->sa_family == AF_PACKET) {
                snprintf(chosen, sizeof(chosen), "%s", p->ifa_name);
                break;
            }
        }
        freeifaddrs(ifas);
    }
    if (!chosen[0]) {
        fprintf(stderr, "[NET] no non-loopback NIC found (continuing offline)\n");
        return false;
    }
    int fd = socket(AF_PACKET, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, htons(ETH_P_ALL));
    if (fd < 0) {
        fprintf(stderr, "[NET] AF_PACKET failed: %s\n", strerror(errno));
        return false;
    }
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", chosen);
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) { close(fd); return false; }
    g_net_ifidx = ifr.ifr_ifindex;
    if (ioctl(fd, SIOCGIFHWADDR, &ifr) == 0)
        memcpy(g_net_mac, ifr.ifr_hwaddr.sa_data, 6);
    if (ioctl(fd, SIOCGIFFLAGS, &ifr) == 0 && !(ifr.ifr_flags & IFF_UP)) {
        ifr.ifr_flags |= IFF_UP | IFF_RUNNING | IFF_PROMISC;
        (void)ioctl(fd, SIOCSIFFLAGS, &ifr);
    } else {
        ifr.ifr_flags |= IFF_PROMISC;
        (void)ioctl(fd, SIOCSIFFLAGS, &ifr);
    }
    struct sockaddr_ll sll;
    memset(&sll, 0, sizeof(sll));
    sll.sll_family = AF_PACKET;
    sll.sll_protocol = htons(ETH_P_ALL);
    sll.sll_ifindex = g_net_ifidx;
    if (bind(fd, (struct sockaddr *)&sll, sizeof(sll)) < 0) {
        close(fd); return false;
    }
    g_net_fd = fd;
    fprintf(stderr, "[NET] bound %s (ifidx=%d mac=%02x:%02x:%02x:%02x:%02x:%02x)\n",
            chosen, g_net_ifidx, g_net_mac[0], g_net_mac[1], g_net_mac[2],
            g_net_mac[3], g_net_mac[4], g_net_mac[5]);
    return true;
}

bool bm_host_net_init(void) { return g_net_fd >= 0; }
bool bm_host_net_ready(void) { return g_net_fd >= 0; }
void bm_host_net_get_mac(uint8_t mac[6]) { memcpy(mac, g_net_mac, 6); }
bool bm_host_net_link_up(void) { return g_net_fd >= 0; }
bool bm_host_net_send(const void *frame, uint32_t len) {
    if (g_net_fd < 0 || !frame || len < 14) return false;
    ssize_t n = send(g_net_fd, frame, len, MSG_DONTWAIT);
    if (n > 0) { __atomic_fetch_add(&g_net_tx, 1, __ATOMIC_RELAXED); return true; }
    return false;
}
int bm_host_net_recv(void *dst, uint32_t max_len) {
    if (g_net_fd < 0) return 0;
    ssize_t n = recv(g_net_fd, dst, max_len, MSG_DONTWAIT);
    if (n > 0) { __atomic_fetch_add(&g_net_rx, 1, __ATOMIC_RELAXED); return (int)n; }
    return 0;
}
void bm_host_net_dump_stats(void) {
    fprintf(stderr, "[NET] fd=%d tx=%llu rx=%llu\n", g_net_fd,
            (unsigned long long)g_net_tx, (unsigned long long)g_net_rx);
}

/* ---- Display thread: /dev/dri/card0 dumb buffer -> fallback /dev/fb0 ---- */
static const uint8_t *g_vfb = NULL;
static uint32_t g_vfb_w = 1024, g_vfb_h = 768, g_vfb_pitch_px = 1024;
static bool display_started,input_started;
static pthread_t g_disp_th, g_inp_th;

static void blit_fb(uint8_t *dst, uint32_t dw, uint32_t dh, uint32_t dpitch_bytes) {
    uint32_t cw = (g_vfb_w < dw) ? g_vfb_w : dw;
    uint32_t ch = (g_vfb_h < dh) ? g_vfb_h : dh;
    for (uint32_t y = 0; y < ch; y++) {
        memcpy(dst + (size_t)y * dpitch_bytes,
               g_vfb + (size_t)y * g_vfb_pitch_px * 4ULL,
               (size_t)cw * 4ULL);
    }
}

static void *display_thread(void *arg) {
    (void)arg;
    /* Wait briefly for DRM/fb0 probe on slow physical hardware or post-rebind */
    for (int retry = 0; retry < 30 && !g_stop; retry++) {
        for (int card = 0; card < 4 && !g_stop; card++) {
            char card_path[32];
            snprintf(card_path, sizeof(card_path), "/dev/dri/card%d", card);
            int fd = open(card_path, O_RDWR | O_CLOEXEC);
            if (fd < 0) continue;
            struct drm_mode_card_res res;
            memset(&res, 0, sizeof(res));
            if (ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) == 0 && res.count_connectors > 0 && res.count_crtcs > 0) {
                uint32_t conns[16] = {0}, crtcs[16] = {0};
                res.connector_id_ptr = (uintptr_t)conns;
                res.crtc_id_ptr = (uintptr_t)crtcs;
                if (res.count_connectors > 16) res.count_connectors = 16;
                if (res.count_crtcs > 16) res.count_crtcs = 16;
                res.count_fbs = 0; res.count_encoders = 0;
                if (ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) == 0) {
                    struct drm_mode_get_connector conn;
                    memset(&conn, 0, sizeof(conn));
                    uint32_t best_cid = 0;
                    for (uint32_t pass = 0; pass < 2 && !best_cid; pass++) {
                        for (uint32_t ci = 0; ci < res.count_connectors; ci++) {
                            struct drm_mode_get_connector probe;
                            memset(&probe, 0, sizeof(probe));
                            probe.connector_id = conns[ci];
                            if (ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &probe) == 0 && probe.count_modes > 0) {
                                if (pass == 0 && probe.connection != 1) continue;
                                conn = probe;
                                best_cid = conns[ci];
                                break;
                            }
                        }
                    }
                    if (best_cid && conn.count_modes > 0) {
                        struct drm_mode_modeinfo modes[64];
                        uint32_t props[32]; uint64_t pvals[32]; uint32_t encs[16];
                        memset(modes, 0, sizeof(modes));
                        conn.modes_ptr = (uintptr_t)modes;
                        conn.count_modes = conn.count_modes > 64 ? 64 : conn.count_modes;
                        conn.props_ptr = (uintptr_t)props; conn.count_props = 0;
                        conn.prop_values_ptr = (uintptr_t)pvals;
                        conn.encoders_ptr = (uintptr_t)encs; conn.count_encoders = 0;
                        if (ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &conn) == 0) {
                            struct drm_mode_modeinfo mode = modes[0];
                            for (uint32_t m = 0; m < conn.count_modes; m++) {
                                if (modes[m].hdisplay == g_vfb_w && modes[m].vdisplay == g_vfb_h) {
                                    mode = modes[m]; break;
                                }
                            }
                            struct drm_mode_create_dumb creq = {
                                .width = mode.hdisplay, .height = mode.vdisplay, .bpp = 32
                            };
                            if (ioctl(fd, DRM_IOCTL_MODE_CREATE_DUMB, &creq) == 0) {
                                struct drm_mode_fb_cmd fbcmd = {
                                    .width = mode.hdisplay, .height = mode.vdisplay,
                                    .pitch = creq.pitch, .bpp = 32, .depth = 24, .handle = creq.handle
                                };
                                if (ioctl(fd, DRM_IOCTL_MODE_ADDFB, &fbcmd) == 0) {
                                    struct drm_mode_map_dumb mreq = { .handle = creq.handle };
                                    if (ioctl(fd, DRM_IOCTL_MODE_MAP_DUMB, &mreq) == 0) {
                                        uint8_t *map = mmap(0, creq.size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)mreq.offset);
                                        if (map != MAP_FAILED) {
                                            uint32_t cid = best_cid;
                                            struct drm_mode_crtc crtc = {
                                                .set_connectors_ptr = (uintptr_t)&cid,
                                                .count_connectors = 1,
                                                .crtc_id = crtcs[0],
                                                .fb_id = fbcmd.fb_id,
                                                .mode_valid = 1,
                                                .mode = mode
                                            };
                                            int crc = ioctl(fd, DRM_IOCTL_MODE_SETCRTC, &crtc);
                                            fprintf(stderr, "[DRM] %s conn=%u active %ux%u pitch=%u setcrtc=%d errno=%d\n",
                                                    card_path, cid, mode.hdisplay, mode.vdisplay, creq.pitch, crc, crc < 0 ? errno : 0);
                                            if (crc < 0) {
                                                munmap(map, creq.size);
                                                close(fd);
                                                fd = -1;
                                                continue;
                                            }
                                            struct drm_mode_crtc_page_flip pf;
                                            (void)pf;
                                            struct drm_clip_rect clip = {0, 0, mode.hdisplay, mode.vdisplay};
                                            struct drm_mode_fb_dirty_cmd dcmd = {
                                                .fb_id = fbcmd.fb_id, .num_clips = 1, .clips_ptr = (uintptr_t)&clip
                                            };
                                            size_t frame_bytes = (size_t)g_vfb_w * (size_t)g_vfb_h * 4ULL;
                                            uint8_t *prev = malloc(frame_bytes);
                                            int idle_ticks = 0;
                                            pthread_mutex_lock(&g_disp_mu);
                                            g_live_fb_map = map;
                                            g_live_fb_w = mode.hdisplay;
                                            g_live_fb_h = mode.vdisplay;
                                            g_live_fb_pitch = creq.pitch;
                                            g_live_drm_fd = fd;
                                            g_live_drm_fb_id = fbcmd.fb_id;
                                            pthread_mutex_unlock(&g_disp_mu);
                                            while (!g_stop) {
                                                if (__atomic_load_n(&g_err_shown, __ATOMIC_ACQUIRE)) {
                                                    usleep(33000);
                                                    continue;
                                                }
                                                bool dirty = !prev;
                                                if (prev) {
                                                    if (g_vfb_pitch_px == g_vfb_w) {
                                                        if (memcmp(prev, g_vfb, frame_bytes) != 0) dirty = true;
                                                    } else {
                                                        dirty = true;
                                                    }
                                                }
                                                char toast[256];
                                                toast[0] = '\0';
                                                pthread_mutex_lock(&g_disp_mu);
                                                if (g_toast_until_ns != 0 && mono_now_ns() < g_toast_until_ns && g_toast_msg[0]) {
                                                    memcpy(toast, g_toast_msg, sizeof(toast));
                                                    dirty = true;
                                                } else if (g_toast_until_ns != 0) {
                                                    g_toast_until_ns = 0;
                                                    dirty = true;
                                                }
                                                pthread_mutex_unlock(&g_disp_mu);
                                                if (dirty || ++idle_ticks >= 30) {
                                                    idle_ticks = 0;
                                                    if (prev && g_vfb_pitch_px == g_vfb_w) memcpy(prev, g_vfb, frame_bytes);
                                                    blit_fb(map, mode.hdisplay, mode.vdisplay, creq.pitch);
                                                    if (toast[0])
                                                        render_toast32(map, mode.hdisplay, mode.vdisplay, creq.pitch, toast);
                                                    (void)ioctl(fd, DRM_IOCTL_MODE_DIRTYFB, &dcmd);
                                                }
                                                usleep(33000);
                                            }
                                            pthread_mutex_lock(&g_disp_mu);
                                            g_live_fb_map = NULL;
                                            g_live_drm_fd = -1;
                                            g_live_drm_fb_id = 0;
                                            pthread_mutex_unlock(&g_disp_mu);
                                            free(prev);
                                            munmap(map, creq.size);
                                            close(fd);
                                            return NULL;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if (fd >= 0) close(fd);
        }
        int fbfd = open("/dev/fb0", O_RDWR | O_CLOEXEC);
        if (fbfd >= 0) {
            struct fb_var_screeninfo vinfo;
            struct fb_fix_screeninfo finfo;
            if (ioctl(fbfd, FBIOGET_VSCREENINFO, &vinfo) == 0 &&
                ioctl(fbfd, FBIOGET_FSCREENINFO, &finfo) == 0) {
                uint8_t *map = mmap(0, finfo.smem_len, PROT_READ | PROT_WRITE, MAP_SHARED, fbfd, 0);
                if (map != MAP_FAILED) {
                    fprintf(stderr, "[FB0] active %ux%u line=%u\n", vinfo.xres, vinfo.yres, finfo.line_length);
                    pthread_mutex_lock(&g_disp_mu);
                    g_live_fb_map = map;
                    g_live_fb_w = vinfo.xres;
                    g_live_fb_h = vinfo.yres;
                    g_live_fb_pitch = finfo.line_length;
                    g_live_drm_fd = -1;
                    g_live_drm_fb_id = 0;
                    pthread_mutex_unlock(&g_disp_mu);
                    while (!g_stop) {
                        if (!__atomic_load_n(&g_err_shown, __ATOMIC_ACQUIRE)) {
                            blit_fb(map, vinfo.xres, vinfo.yres, finfo.line_length);
                            pthread_mutex_lock(&g_disp_mu);
                            if (g_toast_until_ns != 0 && mono_now_ns() < g_toast_until_ns && g_toast_msg[0])
                                render_toast32(map, vinfo.xres, vinfo.yres, finfo.line_length, g_toast_msg);
                            else if (g_toast_until_ns != 0)
                                g_toast_until_ns = 0;
                            pthread_mutex_unlock(&g_disp_mu);
                        }
                        usleep(33000);
                    }
                    pthread_mutex_lock(&g_disp_mu);
                    g_live_fb_map = NULL;
                    pthread_mutex_unlock(&g_disp_mu);
                    munmap(map, finfo.smem_len);
                    close(fbfd);
                    return NULL;
                }
            }
            close(fbfd);
        }
        usleep(100000);
    }
    fprintf(stderr, "[DISP] no DRM/fb0 device (headless mode)\n");
    return NULL;
}

void linux_display_start(const uint8_t *vfb, uint32_t w, uint32_t h, uint32_t pitch_px) {
    g_vfb = vfb; g_vfb_w = w; g_vfb_h = h; g_vfb_pitch_px = pitch_px;
    display_started = !pthread_create(&g_disp_th, NULL, display_thread, NULL);
}

/* ---- Input thread: /dev/input/event* -> PS/2 i8042 (EV_KEY + EV_REL + EV_ABS USB tablet) ---- */
static uint32_t g_inp_w = 1024, g_inp_h = 768;
static void (*g_inp_lock)(void) = NULL;
static void (*g_inp_unlock)(void) = NULL;
static void (*g_inp_notify)(void) = NULL;

void linux_set_input_hooks(void (*lock_fn)(void), void (*unlock_fn)(void), void (*notify_fn)(void)) {
    g_inp_lock = lock_fn;
    g_inp_unlock = unlock_fn;
    g_inp_notify = notify_fn;
}

static inline void inp_lock(void) { if (g_inp_lock) g_inp_lock(); }
static inline void inp_unlock(void) { if (g_inp_unlock) g_inp_unlock(); }
static inline void inp_notify(void) { if (g_inp_notify) g_inp_notify(); else linux_wake_signal(); }

static bool map_ext_key_ps2(uint16_t code, uint8_t *sc_out) {
    switch (code) {
    case KEY_KPENTER:    *sc_out = 0x1C; return true;
    case KEY_RIGHTCTRL:  *sc_out = 0x1D; return true;
    case KEY_KPSLASH:    *sc_out = 0x35; return true;
    case KEY_RIGHTALT:   *sc_out = 0x38; return true;
    case KEY_HOME:       *sc_out = 0x47; return true;
    case KEY_UP:         *sc_out = 0x48; return true;
    case KEY_PAGEUP:     *sc_out = 0x49; return true;
    case KEY_LEFT:       *sc_out = 0x4B; return true;
    case KEY_RIGHT:      *sc_out = 0x4D; return true;
    case KEY_END:        *sc_out = 0x4F; return true;
    case KEY_DOWN:       *sc_out = 0x50; return true;
    case KEY_PAGEDOWN:   *sc_out = 0x51; return true;
    case KEY_INSERT:     *sc_out = 0x52; return true;
    case KEY_DELETE:     *sc_out = 0x53; return true;
    case KEY_LEFTMETA:   *sc_out = 0x5B; return true;
    case KEY_RIGHTMETA:  *sc_out = 0x5C; return true;
    case KEY_COMPOSE:    *sc_out = 0x5D; return true;
    default: return false;
    }
}

struct evdev_slot {
    char name[64];
    bool has_abs;
    int  abs_min_x, abs_max_x;
    int  abs_min_y, abs_max_y;
    int  cur_x, cur_y;
    bool abs_dirty;
    bool have_last;
    int  last_sx, last_sy;
    int  rel_dx, rel_dy, rel_wh;
};

static void push_uefi_key_from_evdev(uint16_t code, bool shift, bool ctrl) {
    uint16_t sc = 0, un = 0;
    static const char q1[] = "qwertyuiop";
    static const char q2[] = "asdfghjkl";
    static const char q3[] = "zxcvbnm";
    static const char dig_shift[] = "!@#$%^&*(";
    if (code >= KEY_1 && code <= KEY_9) un = (uint16_t)(shift ? dig_shift[code - KEY_1] : ('1' + (code - KEY_1)));
    else if (code == KEY_0) un = (uint16_t)(shift ? ')' : '0');
    else if (code >= KEY_Q && code <= KEY_P) { char c = q1[code - KEY_Q]; un = (uint16_t)(ctrl ? (c - 'a' + 1) : (shift ? c - 32 : c)); }
    else if (code >= KEY_A && code <= KEY_L) { char c = q2[code - KEY_A]; un = (uint16_t)(ctrl ? (c - 'a' + 1) : (shift ? c - 32 : c)); }
    else if (code >= KEY_Z && code <= KEY_M) { char c = q3[code - KEY_Z]; un = (uint16_t)(ctrl ? (c - 'a' + 1) : (shift ? c - 32 : c)); }
    else if (code >= KEY_F1 && code <= KEY_F10) sc = (uint16_t)(0x0B + (code - KEY_F1));
    else if (code == KEY_F11) sc = 0x15;
    else if (code == KEY_F12) sc = 0x16;
    else {
        switch (code) {
        case KEY_ENTER: case KEY_KPENTER: un = 0x000D; break;
        case KEY_ESC:       sc = 0x17; break;
        case KEY_BACKSPACE: un = 0x0008; break;
        case KEY_TAB:       un = 0x0009; break;
        case KEY_SPACE:     un = ' '; break;
        case KEY_UP:        sc = 0x01; break;
        case KEY_DOWN:      sc = 0x02; break;
        case KEY_RIGHT:     sc = 0x03; break;
        case KEY_LEFT:      sc = 0x04; break;
        case KEY_HOME:      sc = 0x05; break;
        case KEY_END:       sc = 0x06; break;
        case KEY_INSERT:    sc = 0x07; break;
        case KEY_DELETE:    sc = 0x08; break;
        case KEY_PAGEUP:    sc = 0x09; break;
        case KEY_PAGEDOWN:  sc = 0x0A; break;
        case KEY_MINUS:     un = shift ? '_' : '-'; break;
        case KEY_EQUAL:     un = shift ? '+' : '='; break;
        case KEY_LEFTBRACE: un = shift ? '{' : '['; break;
        case KEY_RIGHTBRACE:un = shift ? '}' : ']'; break;
        case KEY_SEMICOLON: un = shift ? ':' : ';'; break;
        case KEY_APOSTROPHE:un = shift ? '"' : '\''; break;
        case KEY_GRAVE:     un = shift ? '~' : '`'; break;
        case KEY_BACKSLASH: un = shift ? '|' : '\\'; break;
        case KEY_DOT:       un = shift ? '>' : '.'; break;
        case KEY_COMMA:     un = shift ? '<' : ','; break;
        case KEY_SLASH:     un = shift ? '?' : '/'; break;
        default: return;
        }
    }
    bm_uefi_x64_push_key(sc, un);
}

#include <sys/eventfd.h>
static int input_event_fd = -1;

static void tablet_push(uint8_t buttons, uint16_t x, uint16_t y, int8_t wheel) {
    if (bm_uhci_mouse_abs(buttons, x, y, wheel)) inp_notify();
}

static uint16_t tablet_axis(int value, int min, int max) {
    if (value <= min) return 0;
    if (value >= max) return 32767;
    return ((int64_t)value - min) * 32767 / ((int64_t)max - min);
}

static int input_rescan_evdev(struct pollfd *pfds, struct evdev_slot *slots, int *slot_ev,
                              uint32_t *opened_mask, int *nfd_p, bool *abs_seeded,
                              uint16_t *g_abs_x, uint16_t *g_abs_y, bool initial) {
    int added = 0;
    for (int i = 0; i < 32 && *nfd_p < 32; i++) {
        if (*opened_mask & (1U << i)) continue;
        char path[32];
        snprintf(path, sizeof(path), "/dev/input/event%d", i);
        int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        int grabbed = (ioctl(fd, EVIOCGRAB, 1) == 0) ? 1 : 0;
        char name[64] = "?";
        (void)ioctl(fd, EVIOCGNAME(sizeof(name)), name);
        struct input_absinfo ax, ay;
        bool is_abs = (ioctl(fd, EVIOCGABS(ABS_X), &ax) == 0 && ioctl(fd, EVIOCGABS(ABS_Y), &ay) == 0 &&
                       ax.maximum > ax.minimum && ay.maximum > ay.minimum);
        int idx = *nfd_p;
        memset(&slots[idx], 0, sizeof(slots[idx]));
        pfds[idx + 1].fd = fd;
        pfds[idx + 1].events = POLLIN;
        pfds[idx + 1].revents = 0;
        slot_ev[idx] = i;
        *opened_mask |= (1U << i);
        snprintf(slots[idx].name, sizeof(slots[idx].name), "%s", name);
        if (is_abs) {
            slots[idx].has_abs = true;
            slots[idx].abs_min_x = ax.minimum; slots[idx].abs_max_x = ax.maximum;
            slots[idx].abs_min_y = ay.minimum; slots[idx].abs_max_y = ay.maximum;
            slots[idx].cur_x = ax.value; slots[idx].cur_y = ay.value;
            if (!*abs_seeded) {
                *g_abs_x = tablet_axis(ax.value, ax.minimum, ax.maximum);
                *g_abs_y = tablet_axis(ay.value, ay.minimum, ay.maximum);
                bm_uhci_seed_abs(*g_abs_x, *g_abs_y);
                *abs_seeded = true;
            }
            fprintf(stderr, "[INPUT] %s%s: '%s' grab=%d ABS x=[%d..%d] y=[%d..%d]\n",
                    initial ? "" : "hot-added ", path, slots[idx].name, grabbed,
                    ax.minimum, ax.maximum, ay.minimum, ay.maximum);
        } else {
            fprintf(stderr, "[INPUT] %s%s: '%s' grab=%d\n",
                    initial ? "" : "hot-added ", path, slots[idx].name, grabbed);
        }
        (*nfd_p)++;
        added++;
    }
    return added;
}

static void *input_thread(void *arg) {
    (void)arg;
    struct pollfd pfds[33];
    struct evdev_slot slots[32];
    int slot_ev[32];
    uint32_t opened_mask = 0;
    memset(slots, 0, sizeof(slots));
    int nfd = 0;
    uint8_t btns = 0, mod_ctrl = 0, mod_alt = 0;
    uint16_t g_abs_x = 16384, g_abs_y = 16384;
    bool abs_seeded = false;
    pfds[0] = (struct pollfd){ .fd = input_event_fd, .events = POLLIN };
    input_rescan_evdev(pfds, slots, slot_ev, &opened_mask, &nfd, &abs_seeded, &g_abs_x, &g_abs_y, true);
    fprintf(stderr, "[INPUT] opened %d evdev device(s)\n", nfd);
    bool shift_down = false;
    int dbg_ev = 0, dbg_btn = 0, dbg_cad = 0;
    while (!g_stop) {
        int r = poll(pfds, (nfds_t)nfd + 1, 250);
        if (g_stop || (r > 0 && pfds[0].revents)) break;
        if (r == 0) {
            input_rescan_evdev(pfds, slots, slot_ev, &opened_mask, &nfd, &abs_seeded, &g_abs_x, &g_abs_y, false);
            continue;
        }
        if (r < 0) continue;
        bool need_rescan = false;
        for (int i = 0; i < nfd; i++) {
            if (pfds[i + 1].revents & (POLLERR | POLLHUP | POLLNVAL)) {
                close(pfds[i + 1].fd);
                opened_mask &= ~(1U << slot_ev[i]);
                for (int j = i; j + 1 < nfd; j++) {
                    pfds[j + 1] = pfds[j + 2];
                    slots[j] = slots[j + 1];
                    slot_ev[j] = slot_ev[j + 1];
                }
                nfd--;
                i--;
                need_rescan = true;
                continue;
            }
            if (!(pfds[i + 1].revents & POLLIN)) continue;
            struct evdev_slot *sl = &slots[i];
            bool pending = false;
            struct input_event ev;
            while (!g_stop && read(pfds[i + 1].fd, &ev, sizeof(ev)) == (ssize_t)sizeof(ev)) {
                bool button = ev.type == EV_KEY && ev.code >= BTN_LEFT && ev.code <= BTN_MIDDLE;
                bool wheel = ev.type == EV_REL && ev.code == REL_WHEEL;
                if ((button || wheel) && bm_uhci_configured()) {
                    if (sl->abs_dirty) {
                        g_abs_x = tablet_axis(sl->cur_x, sl->abs_min_x, sl->abs_max_x);
                        g_abs_y = tablet_axis(sl->cur_y, sl->abs_min_y, sl->abs_max_y);
                        sl->abs_dirty = false;
                        pending = true;
                    }
                    if (pending) tablet_push(btns, g_abs_x, g_abs_y, 0);
                    pending = false;
                    if (wheel) {
                        tablet_push(btns, g_abs_x, g_abs_y, (int8_t)ev.value);
                        continue;
                    }
                }
                if (ev.type == EV_KEY) {
                    if (ev.value == 1) bm_engine_s3_input();
                    if (ev.code == KEY_POWER || ev.code == KEY_SLEEP) {
                        if (ev.value == 1) {
                            inp_lock();
                            bm_pc_button(ev.code == KEY_SLEEP);
                            inp_unlock();
                            inp_notify();
                        }
                        continue;
                    }
                    if (dbg_ev < 16) {
                        fprintf(stderr, "[IN-EV] '%s' KEY code=%u val=%d\n", sl->name, ev.code, ev.value);
                        dbg_ev++;
                    }
                    if (ev.code == BTN_LEFT || ev.code == BTN_RIGHT || ev.code == BTN_MIDDLE) {
                        uint8_t mask = (ev.code == BTN_LEFT) ? 1 : (ev.code == BTN_RIGHT ? 2 : 4);
                        if (ev.value) btns |= mask; else btns &= (uint8_t)~mask;
                        if (dbg_btn < 32) {
                            fprintf(stderr, "[IN-BTN] '%s' code=%u val=%d btns=0x%x @ (%u,%u)\n",
                                    sl->name, ev.code, ev.value, btns, g_abs_x, g_abs_y);
                            dbg_btn++;
                        }
                        if (bm_uhci_configured()) {
                            tablet_push(btns, g_abs_x, g_abs_y, 0);
                        } else {
                            inp_lock();
                            bm_pc_mouse_push_rel(btns, 0, 0, 0);
                            inp_unlock();
                            inp_notify();
                        }
                    } else if (ev.code >= 1 && ev.code <= 0x58) {
                        if (ev.code == KEY_LEFTSHIFT || ev.code == KEY_RIGHTSHIFT) shift_down = (ev.value != 0);
                        if (ev.code == KEY_LEFTCTRL) { if (ev.value) mod_ctrl |= 1U; else mod_ctrl &= (uint8_t)~1U; }
                        else if (ev.code == KEY_LEFTALT) { if (ev.value) mod_alt |= 1U; else mod_alt &= (uint8_t)~1U; }
                        uint8_t sc = (uint8_t)ev.code | (ev.value ? 0 : 0x80);
                        inp_lock();
                        bm_pc_kbd_push_byte(sc);
                        if (ev.value) push_uefi_key_from_evdev(ev.code, shift_down, mod_ctrl != 0);
                        inp_unlock();
                        inp_notify();
                    } else {
                        if (ev.code == KEY_RIGHTCTRL) { if (ev.value) mod_ctrl |= 2U; else mod_ctrl &= (uint8_t)~2U; }
                        else if (ev.code == KEY_RIGHTALT) { if (ev.value) mod_alt |= 2U; else mod_alt &= (uint8_t)~2U; }
                        uint8_t sc = 0;
                        if (map_ext_key_ps2(ev.code, &sc)) {
                            if (ev.code == KEY_DELETE && ev.value == 1 && mod_ctrl && mod_alt && dbg_cad < 16) {
                                fprintf(stderr, "[IN-CAD] '%s' ctrl=0x%x alt=0x%x del -> PS/2 E0 53\n",
                                        sl->name, mod_ctrl, mod_alt);
                                dbg_cad++;
                            }
                            inp_lock();
                            bm_pc_kbd_push_byte(0xE0);
                            bm_pc_kbd_push_byte(sc | (ev.value ? 0 : 0x80));
                            if (ev.value) push_uefi_key_from_evdev(ev.code, shift_down, mod_ctrl != 0);
                            inp_unlock();
                            inp_notify();
                        }
                    }
                } else if (ev.type == EV_REL) {
                    if (ev.code == REL_X) sl->rel_dx += ev.value;
                    else if (ev.code == REL_Y) sl->rel_dy += ev.value;
                    else if (ev.code == REL_WHEEL) sl->rel_wh += ev.value;
                } else if (ev.type == EV_ABS && sl->has_abs) {
                    if (ev.code == ABS_X) { sl->cur_x = ev.value; sl->abs_dirty = true; }
                    else if (ev.code == ABS_Y) { sl->cur_y = ev.value; sl->abs_dirty = true; }
                } else if (ev.type == EV_SYN && ev.code == SYN_REPORT) {
                    int dx = sl->rel_dx, dy = sl->rel_dy, wh = sl->rel_wh;
                    sl->rel_dx = sl->rel_dy = sl->rel_wh = 0;
                    bool abs_evt = sl->abs_dirty;
                    int abs_norm_x = 0, abs_norm_y = 0;
                    if (sl->abs_dirty) {
                        sl->abs_dirty = false;
                        int64_t rx = (int64_t)sl->abs_max_x - sl->abs_min_x;
                        int64_t ry = (int64_t)sl->abs_max_y - sl->abs_min_y;
                        if (rx > 0 && ry > 0) {
                            abs_norm_x = (int)(((int64_t)(sl->cur_x - sl->abs_min_x) * 32767LL) / rx);
                            abs_norm_y = (int)(((int64_t)(sl->cur_y - sl->abs_min_y) * 32767LL) / ry);
                            if (abs_norm_x < 0) abs_norm_x = 0; if (abs_norm_x > 32767) abs_norm_x = 32767;
                            if (abs_norm_y < 0) abs_norm_y = 0; if (abs_norm_y > 32767) abs_norm_y = 32767;
                            g_abs_x = (uint16_t)abs_norm_x;
                            g_abs_y = (uint16_t)abs_norm_y;
                            int sx = (int)(((int64_t)(sl->cur_x - sl->abs_min_x) * (int64_t)(g_inp_w - 1)) / rx);
                            int sy = (int)(((int64_t)(sl->cur_y - sl->abs_min_y) * (int64_t)(g_inp_h - 1)) / ry);
                            if (sl->have_last) {
                                dx += sx - sl->last_sx;
                                dy += sy - sl->last_sy;
                            }
                            sl->last_sx = sx; sl->last_sy = sy; sl->have_last = true;
                        }
                    }
                    if (abs_evt && bm_uhci_configured()) {
                        pending = true;
                    } else if ((dx || dy || wh) && !bm_uhci_configured()) {
                        inp_lock();
                        bm_pc_mouse_push_rel(btns, dx, dy, wh);
                        inp_unlock();
                        inp_notify();
                    }
                }
            }
            if (pending) tablet_push(btns, g_abs_x, g_abs_y, 0);
        }
        if (need_rescan)
            input_rescan_evdev(pfds, slots, slot_ev, &opened_mask, &nfd, &abs_seeded, &g_abs_x, &g_abs_y, false);
    }
    for (int i = 0; i < nfd; i++) {
        (void)ioctl(pfds[i + 1].fd, EVIOCGRAB, 0);
        close(pfds[i + 1].fd);
    }
    return NULL;
}

void linux_input_start(uint32_t scr_w, uint32_t scr_h) {
    g_inp_w = scr_w; g_inp_h = scr_h;
    input_event_fd = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
    if (input_event_fd < 0) { perror("input eventfd"); return; }
    input_started = !pthread_create(&g_inp_th, NULL, input_thread, NULL);
}

void linux_console_stop(void) {
    linux_backends_stop();
    if(input_started) pthread_join(g_inp_th,NULL);
    if (input_event_fd >= 0) close(input_event_fd);
    input_event_fd = -1;
    if(display_started) pthread_join(g_disp_th,NULL);
    input_started=display_started=false;
    g_stop=0;
}

void linux_backends_stop(void) {
    g_stop = 1;
    if (input_event_fd >= 0) eventfd_write(input_event_fd, 1);
    linux_wake_all();
}

/* Stubs for bare-metal hooks referenced by reused bm_* files (bm_hda_* now live in bm_hda_alsa.c) */
bool bm_host_input_psci_hvc(void) { return true; }
void bm_host_input_poll(void) {}
void bm_host_input_dump_stats(void) {}
bool bm_host_vgpu_ready(void) { return false; }
void bm_host_vgpu_poll(void) {}
