/*
 * nullisa_picker.c — Lightweight standalone Apple-style Boot Picker & hardware
 * prober for NuLLiSA (QEMU + ARM64 EL1 /dev/chimeravm backend).
 *
 * Modes:
 *   nullisa-picker --ram-mb
 *       Prints available /dev/chimeravm CMA guest RAM in MiB and exits 0.
 *   nullisa-picker --out /tmp/picker.env [--auto] [--fw ovmf|seabios|ovmf-shell]
 *                  [--disk /dev/sdX] [--timeout 5] [--cpus N]
 *       Scans block/optical/USB devices (excluding host ESP), renders the
 *       Apple-style Boot Picker over DRM/KMS (or /dev/fb0), handles evdev +
 *       serial input and 500ms USB hotplug polling, writes selection env file,
 *       releases DRM/evdev cleanly, and exits:
 *         0  = boot selected entry (see --out file)
 *         80 = Shut Down
 *         81 = Restart
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <limits.h>
#include <linux/cdrom.h>
#include <linux/fb.h>
#include <linux/fs.h>
#include <linux/input.h>
#include <math.h>
#include <poll.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#if __has_include(<drm/drm.h>) && __has_include(<drm/drm_mode.h>)
#include <drm/drm.h>
#include <drm/drm_mode.h>
#elif __has_include(<libdrm/drm.h>) && __has_include(<libdrm/drm_mode.h>)
#include <libdrm/drm.h>
#include <libdrm/drm_mode.h>
#else
#include <drm.h>
#include <drm_mode.h>
#endif

#include "picker_font.h"

/* Minimal /dev/chimeravm info ioctl (matches kmod/chimeravm_el1.h verbatim). */
struct picker_chimera_info {
    uint64_t ram_pa, ram_size, priv_pa, priv_size, priv_upper_pa;
    uint64_t fb_gpa, fb_pa, fb_size;
    uint32_t max_vcpus, has_entso;
};
#define PICKER_CHIMERA_IOC_GET_INFO _IOR('C', 1, struct picker_chimera_info)

#define SCENE_W 1024U
#define SCENE_H 768U
#define MAX_DISKS 24
#define MAX_CARDS 48

typedef enum {
    ACT_BOOT = 0,
    ACT_SHELL,
    ACT_POWEROFF,
    ACT_REBOOT,
} PickerAction;

typedef enum {
    FW_Q_OVMF = 0,
    FW_Q_SEABIOS,
} PickerFw;

typedef struct {
    char dev[64];
    char name[48];
    char label[96];
    uint64_t bytes;
    bool is_usb;
    bool is_cdrom;
    bool has_uefi;
    bool has_win;
    bool has_ventoy;
    bool has_bios;
} DiskEntry;

typedef struct {
    char label[96];
    char sub[132];
    char dev[64];
    PickerFw fw;
    bool is_usb;
    bool is_cdrom;
    bool is_win;
    bool is_bios_card;
    bool bootable;
} BootCard;

static DiskEntry g_disks[MAX_DISKS];
static int g_disk_cnt = 0;
static BootCard g_cards[MAX_CARDS];
static int g_card_cnt = 0;
static int g_ncpus = 4;
static uint64_t g_ram_mb = 0;

/* ---- Timing & helpers ---- */
static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static int clamp_i(int64_t v, int lo, int hi) {
    return v < lo ? lo : v > hi ? hi : (int)v;
}

static bool read_line_trim(const char *path, char *buf, size_t sz) {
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
    while (len > 0 && isspace((unsigned char)buf[len - 1])) buf[--len] = '\0';
    return len > 0;
}

static void trim_spaces(char *s) {
    char *p = s;
    while (*p && isspace((unsigned char)*p)) p++;
    if (p != s) memmove(s, p, strlen(p) + 1);
    size_t n = strlen(s);
    while (n > 0 && isspace((unsigned char)s[n - 1])) s[--n] = '\0';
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

static void fmt_size(uint64_t bytes, char *out, size_t cap) {
    if (bytes >= (1ULL << 30)) {
        snprintf(out, cap, "%lluG", (unsigned long long)((bytes + (1ULL << 29)) >> 30));
    } else {
        unsigned long long mb = (bytes + (1ULL << 19)) >> 20;
        if (!mb) mb = 1;
        snprintf(out, cap, "%lluM", mb);
    }
}

static uint64_t query_chimeravm_ram_mb(void) {
    int fd = open("/dev/chimeravm", O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    struct picker_chimera_info info;
    memset(&info, 0, sizeof(info));
    uint64_t mb = 0;
    if (ioctl(fd, PICKER_CHIMERA_IOC_GET_INFO, &info) == 0) {
        mb = info.ram_size >> 20;
    }
    close(fd);
    return mb;
}

/* ---- Block / USB / CD-ROM probing ---- */
static bool is_host_esp_sector(const uint8_t *sec) {
    return memmem(sec, 512, "CHIMERA_EFI", 11) != NULL ||
           memmem(sec, 512, "LINUXESP   ", 11) != NULL;
}

static bool is_host_esp_disk(int fd, uint64_t bytes) {
    uint8_t m[512], boot[512];
    if (bytes < (1ULL << 20) || pread(fd, m, 512, 0) != 512) return true;
    if (is_host_esp_sector(m)) return true;
    if (m[510] == 0x55 && m[511] == 0xAA) {
        for (int i = 446; i < 510; i += 16) {
            if (m[i + 4] == 0xEE) {
                uint8_t hdr[512], ent[128];
                if (pread(fd, hdr, 512, 512) != 512 || memcmp(hdr, "EFI PART", 8) != 0)
                    continue;
                uint64_t tbl = 0;
                uint32_t cnt = 0, stride = 0;
                memcpy(&tbl, hdr + 72, 8);
                memcpy(&cnt, hdr + 80, 4);
                memcpy(&stride, hdr + 84, 4);
                if (stride < 128 || stride > 512 || tbl >= bytes / 512) continue;
                for (uint32_t j = 0; j < cnt && j < 64; j++) {
                    uint64_t off = tbl * 512ULL + (uint64_t)j * stride;
                    if (off + 128 > bytes || pread(fd, ent, 128, (off_t)off) != 128) break;
                    uint64_t start = 0;
                    memcpy(&start, ent + 32, 8);
                    if (start && start < bytes / 512 &&
                        pread(fd, boot, 512, (off_t)(start * 512ULL)) == 512 &&
                        is_host_esp_sector(boot)) {
                        return true;
                    }
                }
            } else {
                uint32_t lba = 0;
                memcpy(&lba, m + i + 8, 4);
                if (lba && (uint64_t)lba < bytes / 512 &&
                    pread(fd, boot, 512, (off_t)((uint64_t)lba * 512ULL)) == 512 &&
                    is_host_esp_sector(boot)) {
                    return true;
                }
            }
        }
    }
    return false;
}

static bool disk_is_usb(const char *name) {
    char p[128], res[PATH_MAX];
    snprintf(p, sizeof(p), "/sys/block/%.45s/device", name);
    if (!realpath(p, res)) return false;
    return strstr(res, "/usb") != NULL;
}

static void make_part_dev(const char *dev, int pnum, char *out, size_t cap) {
    size_t len = strlen(dev);
    if (len > 0 && isdigit((unsigned char)dev[len - 1]))
        snprintf(out, cap, "%sp%d", dev, pnum);
    else
        snprintf(out, cap, "%s%d", dev, pnum);
}

static bool path_exists_ci(const char *dir, const char *sub1, const char *sub2) {
    char p[256];
    struct stat st;
    if (sub2) {
        snprintf(p, sizeof(p), "%s/%s/%s", dir, sub1, sub2);
        if (stat(p, &st) == 0) return true;
    } else {
        snprintf(p, sizeof(p), "%s/%s", dir, sub1);
        if (stat(p, &st) == 0) return true;
    }
    return false;
}

static void probe_fat_efi(const char *part_dev, DiskEntry *de) {
    mkdir("/tmp/picker_mnt", 0755);
    if (mount(part_dev, "/tmp/picker_mnt", "vfat", MS_RDONLY | MS_NOATIME, NULL) != 0)
        return;
    bool has_efi = path_exists_ci("/tmp/picker_mnt", "EFI", NULL) ||
                   path_exists_ci("/tmp/picker_mnt", "efi", NULL);
    if (has_efi) {
        de->has_uefi = true;
        if (path_exists_ci("/tmp/picker_mnt", "EFI/Microsoft/Boot", "bootmgfw.efi") ||
            path_exists_ci("/tmp/picker_mnt", "efi/microsoft/boot", "bootmgfw.efi") ||
            path_exists_ci("/tmp/picker_mnt", "EFI/Microsoft/Boot", "BOOTMGFW.EFI")) {
            de->has_win = true;
        }
        if (path_exists_ci("/tmp/picker_mnt", "ventoy", NULL) ||
            path_exists_ci("/tmp/picker_mnt", "VENTOY", NULL) ||
            path_exists_ci("/tmp/picker_mnt", "EFI/BOOT", "grubx64_real.efi")) {
            de->has_ventoy = true;
        }
    }
    umount("/tmp/picker_mnt");
}

static void probe_disk_boot_modes(int fd, DiskEntry *de) {
    uint8_t m[512];
    if (pread(fd, m, 512, 0) != 512) return;
    if (m[510] == 0x55 && m[511] == 0xAA) {
        bool code_nz = false;
        for (int i = 0; i < 440; i++) {
            if (m[i]) { code_nz = true; break; }
        }
        bool has_gpt = false;
        for (int i = 446; i < 510; i += 16) {
            if (m[i + 4] == 0xEE) has_gpt = true;
        }
        if (code_nz && !has_gpt) {
            de->has_bios = true;
        }
        if (memcmp(m + 82, "FAT32   ", 8) == 0 || memcmp(m + 54, "FAT16   ", 8) == 0) {
            probe_fat_efi(de->dev, de);
        }
    }
    /* Probe partitions 1..4 for FAT ESP (covers Windows ESP, Linux ESP, Ventoy VTOYEFI part 2) */
    for (int p = 1; p <= 4; p++) {
        char pdev[80];
        make_part_dev(de->dev, p, pdev, sizeof(pdev));
        struct stat st;
        if (stat(pdev, &st) == 0 && S_ISBLK(st.st_mode)) {
            probe_fat_efi(pdev, de);
        }
    }
    /* Ventoy hybrid disks support both UEFI and BIOS */
    if (de->has_ventoy) {
        de->has_uefi = true;
        de->has_bios = true;
    }
    /* If nothing detected on a valid disk, still offer UEFI + BIOS fallback */
    if (!de->has_uefi && !de->has_bios) {
        de->has_uefi = true;
        de->has_bios = true;
    }
}

static void build_disk_label(const char *name, uint64_t bytes, bool usb, char *out, size_t cap) {
    char p[160], vend[48] = "", model[64] = "", szs[16] = "";
    snprintf(p, sizeof(p), "/sys/block/%.45s/device/vendor", name);
    (void)read_line_trim(p, vend, sizeof(vend));
    snprintf(p, sizeof(p), "/sys/block/%.45s/device/model", name);
    (void)read_line_trim(p, model, sizeof(model));
    trim_spaces(vend);
    trim_spaces(model);
    fmt_size(bytes, szs, sizeof(szs));

    char comb[96] = "";
    if (model[0] && vend[0] && strncasecmp(model, vend, strlen(vend)) != 0)
        snprintf(comb, sizeof(comb), "%.24s %.36s", vend, model);
    else if (model[0])
        snprintf(comb, sizeof(comb), "%.48s", model);
    else if (vend[0])
        snprintf(comb, sizeof(comb), "%.48s", vend);

    if (usb) {
        if (comb[0]) snprintf(out, cap, "USB %.34s (%s)", comb, szs);
        else snprintf(out, cap, "USB %.12s (%s)", name, szs);
    } else {
        if (comb[0]) snprintf(out, cap, "%.38s (%s)", comb, szs);
        else snprintf(out, cap, "Disk %.12s (%s)", name, szs);
    }
}

static uint64_t compute_block_sig(void) {
    DIR *dir = opendir("/sys/block");
    if (!dir) return 0;
    uint64_t sig = 14695981039346656037ULL;
    struct dirent *de;
    while ((de = readdir(dir))) {
        const char *name = de->d_name;
        if (strncmp(name, "sd", 2) != 0 && strncmp(name, "nvme", 4) != 0 &&
            strncmp(name, "vd", 2) != 0 && strncmp(name, "sr", 2) != 0)
            continue;
        uint64_t h = 5381;
        for (const char *p = name; *p; p++) h = h * 33 + (uint8_t)*p;
        char buf[128], val[64] = "";
        snprintf(buf, sizeof(buf), "/sys/block/%.45s/size", name);
        if (read_line_trim(buf, val, sizeof(val)))
            h = h * 1000003ULL + strtoull(val, NULL, 10);
        if (strncmp(name, "sr", 2) == 0) {
            snprintf(buf, sizeof(buf), "/dev/%.45s", name);
            int fd = open(buf, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
            if (fd >= 0) {
                h = h * 33 + (uint64_t)ioctl(fd, CDROM_DRIVE_STATUS, CDSL_CURRENT);
                close(fd);
            }
        }
        sig ^= h * 1099511628211ULL;
    }
    closedir(dir);
    return sig;
}

static void scan_all_disks_and_cards(void) {
    g_disk_cnt = 0;
    g_card_cnt = 0;
    DIR *dir = opendir("/sys/block");
    if (dir) {
        struct dirent *ent;
        char names[MAX_DISKS][48];
        int nnames = 0;
        while ((ent = readdir(dir)) && nnames < MAX_DISKS) {
            const char *nm = ent->d_name;
            if (strncmp(nm, "sd", 2) != 0 && strncmp(nm, "nvme", 4) != 0 &&
                strncmp(nm, "vd", 2) != 0 && strncmp(nm, "sr", 2) != 0)
                continue;
            snprintf(names[nnames++], 48, "%.45s", nm);
        }
        closedir(dir);
        /* Deterministic sort */
        for (int i = 0; i < nnames; i++) {
            for (int j = i + 1; j < nnames; j++) {
                if (strcmp(names[i], names[j]) > 0) {
                    char tmp[48];
                    memcpy(tmp, names[i], 48);
                    memcpy(names[i], names[j], 48);
                    memcpy(names[j], tmp, 48);
                }
            }
        }

        for (int i = 0; i < nnames && g_disk_cnt < MAX_DISKS; i++) {
            const char *nm = names[i];
            char dev[64];
            snprintf(dev, sizeof(dev), "/dev/%s", nm);
            bool cd = (strncmp(nm, "sr", 2) == 0);
            int fd = open(dev, (cd ? O_RDONLY : O_RDWR) | O_NONBLOCK | O_CLOEXEC);
            if (fd < 0 && !cd) fd = open(dev, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
            if (fd < 0) continue;

            uint64_t sz = 0;
            if (ioctl(fd, BLKGETSIZE64, &sz) != 0 || sz < (1ULL << 20)) {
                close(fd);
                continue;
            }
            if (cd) {
                int st = ioctl(fd, CDROM_DRIVE_STATUS, CDSL_CURRENT);
                if (st != CDS_DISC_OK && sz == 0) {
                    close(fd);
                    continue;
                }
            } else {
                if (is_host_esp_disk(fd, sz)) {
                    close(fd);
                    continue;
                }
            }

            DiskEntry *de = &g_disks[g_disk_cnt++];
            memset(de, 0, sizeof(*de));
            snprintf(de->dev, sizeof(de->dev), "%s", dev);
            snprintf(de->name, sizeof(de->name), "%s", nm);
            de->bytes = sz;
            de->is_cdrom = cd;
            de->is_usb = !cd && disk_is_usb(nm);
            if (cd) {
                char szs[16];
                fmt_size(sz, szs, sizeof(szs));
                snprintf(de->label, sizeof(de->label), "CD/DVD %s (%s)", nm, szs);
                de->has_uefi = true;
                de->has_bios = true;
            } else {
                build_disk_label(nm, sz, de->is_usb, de->label, sizeof(de->label));
                probe_disk_boot_modes(fd, de);
            }
            close(fd);
        }
    }

    /* Emit boot cards: non-USB disks first, then USB drives, then CD/DVD */
    for (int pass = 0; pass < 3; pass++) {
        for (int i = 0; i < g_disk_cnt; i++) {
            const DiskEntry *de = &g_disks[i];
            if (pass == 0 && (de->is_usb || de->is_cdrom)) continue;
            if (pass == 1 && !de->is_usb) continue;
            if (pass == 2 && !de->is_cdrom) continue;

            if (de->has_uefi && g_card_cnt < MAX_CARDS) {
                BootCard *c = &g_cards[g_card_cnt++];
                memset(c, 0, sizeof(*c));
                if (de->has_win && !de->is_usb)
                    snprintf(c->label, sizeof(c->label), "Windows");
                else if (de->has_ventoy)
                    snprintf(c->label, sizeof(c->label), "Ventoy USB");
                else
                    snprintf(c->label, sizeof(c->label), "%s", de->label);
                snprintf(c->sub, sizeof(c->sub), "%s   /   UEFI (OVMF)", de->dev);
                snprintf(c->dev, sizeof(c->dev), "%s", de->dev);
                c->fw = FW_Q_OVMF;
                c->is_usb = de->is_usb;
                c->is_cdrom = de->is_cdrom;
                c->is_win = de->has_win;
                c->is_bios_card = false;
                c->bootable = true;
            }
            if (de->has_bios && g_card_cnt < MAX_CARDS) {
                BootCard *c = &g_cards[g_card_cnt++];
                memset(c, 0, sizeof(*c));
                if (de->has_ventoy)
                    snprintf(c->label, sizeof(c->label), "Ventoy BIOS");
                else
                    snprintf(c->label, sizeof(c->label), "%s", de->label);
                snprintf(c->sub, sizeof(c->sub), "%s   /   Legacy BIOS (SeaBIOS)", de->dev);
                snprintf(c->dev, sizeof(c->dev), "%s", de->dev);
                c->fw = FW_Q_SEABIOS;
                c->is_usb = de->is_usb;
                c->is_cdrom = de->is_cdrom;
                c->is_win = false;
                c->is_bios_card = true;
                c->bootable = true;
            }
        }
    }

    if (g_card_cnt == 0) {
        BootCard *c = &g_cards[g_card_cnt++];
        memset(c, 0, sizeof(*c));
        snprintf(c->label, sizeof(c->label), "No bootable media");
        snprintf(c->sub, sizeof(c->sub), "Attach a disk/USB/ISO and press R, or open EFI Shell");
        c->fw = FW_Q_OVMF;
        c->bootable = false;
    }
}

/* ---- Apple-style UI rendering (matches NuLLiSA Boot Picker design) ---- */
enum {
    COL_WHITE = 0xf5f7ff,
    COL_MUTED = 0xa4afc3,
    COL_BLUE  = 0x5599ff,
    PAGE_SZ   = 5,
    HIT_NONE  = -1,
    HIT_ARROW = -2,
    HIT_DOCK  = -6,
    HIT_PREV  = -7,
    HIT_NEXT  = -8,
    HIT_RESCAN = -9,
};

static const char *g_dock_labels[3] = {"EFI Shell", "Restart", "Shut Down"};

typedef struct {
    int drm_fd;
    uint32_t drm_fb_id, drm_handle;
    int fb_fd;
    uint8_t *fb_map;
    size_t fb_size;
    uint32_t host_w, host_h, host_pitch;

    uint32_t *back;
    uint32_t *front;

    struct pollfd pfds[33];
    int ev_num[32];
    bool ev_has_abs[32];
    struct input_absinfo ev_ax[32], ev_ay[32];
    uint32_t ev_mask;
    int nfd;
    bool have_stdin;
    struct termios orig_tio;

    int sel, dock, hover;
    int mx, my;
    bool countdown;
    char status[128];
} UiCtx;

static uint32_t blend_rgb(uint32_t a, uint32_t b, unsigned t) {
    unsigned rb = ((a & 0xff00ffU) * (256U - t) + (b & 0xff00ffU) * t) >> 8;
    unsigned g  = ((a & 0x00ff00U) * (256U - t) + (b & 0x00ff00U) * t) >> 8;
    return (rb & 0xff00ffU) | (g & 0x00ff00U);
}

static void put_px(UiCtx *u, int x, int y, uint32_t col, int alpha) {
    if ((unsigned)x >= SCENE_W || (unsigned)y >= SCENE_H || alpha <= 0) return;
    uint32_t *p = u->back + (size_t)y * SCENE_W + x;
    *p = (alpha >= 256) ? col : blend_rgb(*p, col, (unsigned)alpha);
}

static void draw_box(UiCtx *u, int x, int y, int w, int h, int r, uint32_t col) {
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            float dx = fmaxf(0.0f, fabsf(i + 0.5f - w * 0.5f) - w * 0.5f + r);
            float dy = fmaxf(0.0f, fabsf(j + 0.5f - h * 0.5f) - h * 0.5f + r);
            int a = clamp_i((int64_t)((r + 0.5f - sqrtf(dx * dx + dy * dy)) * 256.0f), 0, 256);
            put_px(u, x + i, y + j, col, a);
        }
    }
}

static void draw_circle(UiCtx *u, int x, int y, int r, uint32_t col) {
    draw_box(u, x - r, y - r, 2 * r, 2 * r, r, col);
}

static void draw_line(UiCtx *u, int x0, int y0, int x1, int y1, uint32_t col) {
    int n = abs(x1 - x0) + abs(y1 - y0);
    if (n == 0) { draw_circle(u, x0, y0, 1, col); return; }
    for (int i = 0; i <= n; i++)
        draw_circle(u, x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, 1, col);
}

static const unsigned char *font_glyph(int c, int size) {
    int idx = (c >= 32 && c <= 126) ? (c - 32) : 31;
    return (size == 14) ? glyph14[idx] : glyph22[idx];
}

static int text_width(const char *s, int size) {
    int w = 0;
    while (*s) w += *font_glyph((unsigned char)*s++, size);
    return w;
}

static void draw_text_cx(UiCtx *u, int cx, int y, const char *s, int size, int max_w, uint32_t col) {
    char tmp[256];
    snprintf(tmp, sizeof(tmp), "%s", s);
    int n = (int)strlen(tmp);
    if (text_width(tmp, size) > max_w) {
        while (n > 0 && text_width(tmp, size) > max_w - 3 * size / 2)
            tmp[--n] = '\0';
        if (n < 252) strcat(tmp, "...");
    }
    int x = cx - text_width(tmp, size) / 2;
    for (const char *p = tmp; *p; p++) {
        const unsigned char *g = font_glyph((unsigned char)*p, size);
        for (int j = 0; j < size + 6; j++)
            for (int i = 0; i < size + 4; i++)
                put_px(u, x + i, y + j, col, g[1 + j * (size + 4) + i]);
        x += *g;
    }
}

static void draw_card_icon(UiCtx *u, int x, int y, const BootCard *c) {
    if (c->is_usb) {
        draw_box(u, x - 16, y - 48, 32, 22, 3, 0xd8e1ec);
        draw_box(u, x - 11, y - 42, 7, 8, 1, 0x3b4658);
        draw_box(u, x + 4, y - 42, 7, 8, 1, 0x3b4658);
        draw_box(u, x - 26, y - 28, 52, 62, 10, 0x5c6b80);
        draw_box(u, x - 23, y - 25, 46, 56, 8, 0x2d3748);
        draw_box(u, x - 23, y - 25, 46, 8, 4, 0xff4f00);
        draw_line(u, x, y - 10, x, y + 14, 0xc8d3e2);
        draw_circle(u, x, y + 15, 4, 0x55d8bc);
        draw_line(u, x, y + 6, x - 9, y - 2, 0xc8d3e2);
        draw_circle(u, x - 9, y - 4, 3, 0xc8d3e2);
        draw_line(u, x, y + 2, x + 9, y - 5, 0xc8d3e2);
        draw_box(u, x + 6, y - 9, 6, 6, 1, 0xc8d3e2);
        draw_circle(u, x, y + 25, 2, 0x20a275);
        return;
    }
    if (c->is_cdrom) {
        draw_circle(u, x, y, 37, 0xc8d3e2);
        for (int j = -35; j <= 35; j++)
            for (int i = -35; i <= 35; i++)
                if (i * i + j * j < 1225) {
                    float theta = atan2f((float)j, (float)i);
                    put_px(u, x + i, y + j,
                           blend_rgb(0x8693aa, COL_WHITE, (unsigned)(128 + 122 * cosf(4.0f * theta + 0.4f))), 256);
                }
        draw_circle(u, x, y, 14, 0x768297);
        draw_circle(u, x, y, 12, 0xdce5f0);
        draw_circle(u, x, y, 9, 0x232936);
        return;
    }
    draw_box(u, x - 40, y + 24, 80, 15, 6, 0x68778c);
    draw_box(u, x - 40, y + 22, 80, 12, 6, 0xc2cbd8);
    draw_box(u, x - 34, y + 27, 46, 3, 1, 0x637086);
    draw_circle(u, x + 29, y + 28, 3, 0x20a275);
    if (c->is_bios_card) {
        for (int i = 0; i < 6; i++) draw_box(u, x - 31, y - 37 + 9 * i, 62, 4, 1, 0xc8d3e2);
        draw_box(u, x - 25, y - 44, 50, 58, 5, 0x64748b);
        draw_box(u, x - 21, y - 40, 42, 50, 4, 0x334155);
        draw_circle(u, x - 14, y - 33, 3, 0xf7b955);
    } else if (c->is_win) {
        for (int i = 0; i < 4; i++)
            draw_box(u, x - 29 + 31 * (i % 2), y - 45 + 31 * (i / 2), 27, 27, 3,
                     blend_rgb(0x48caff, 0x0672df, (unsigned)(i * 75)));
    } else {
        draw_box(u, x - 34, y - 39, 68, 52, 8, 0x55d8bc);
        draw_box(u, x - 31, y - 36, 62, 46, 6, 0x122d32);
        draw_line(u, x - 19, y - 23, x - 9, y - 13, COL_WHITE);
        draw_line(u, x - 9, y - 13, x - 19, y - 3, COL_WHITE);
        draw_box(u, x - 3, y - 5, 19, 3, 1, 0x69eac6);
    }
}

static int first_card_idx(const UiCtx *u) { return (u->sel / PAGE_SZ) * PAGE_SZ; }
static int card_center_x(const UiCtx *u, int i) {
    int first = first_card_idx(u);
    int n = clamp_i(g_card_cnt - first, 1, PAGE_SZ);
    return (int)(SCENE_W / 2) + (2 * (i - first) - n + 1) * 90;
}

static int ui_hit(const UiCtx *u) {
    int x = u->mx, y = u->my, cx = (int)(SCENE_W / 2);
    int first = first_card_idx(u);
    if (abs(x - cx) < 76 && abs(y - 155) < 22) return HIT_RESCAN;
    if (y >= 212 && y < 404) {
        for (int i = first; i < g_card_cnt && i < first + PAGE_SZ; i++)
            if (abs(x - card_center_x(u, i)) < 82) return i;
        if (x < cx - 445 && first > 0) return HIT_PREV;
        if (x > cx + 445 && first + PAGE_SZ < g_card_cnt) return HIT_NEXT;
    }
    int dx = x - card_center_x(u, u->sel), dy = y - 444;
    if (dx * dx + dy * dy <= 400) return HIT_ARROW;
    for (int i = 0; i < 3; i++) {
        int bx = cx + (i - 1) * 176;
        if (abs(x - bx) < 76 && abs(y - 662) < 23) return HIT_DOCK + i;
    }
    return HIT_NONE;
}

static void render_scene(UiCtx *u, int sec_left) {
    int cx = (int)(SCENE_W / 2);
    char s[256];
    for (unsigned y = 0; y < SCENE_H; y++) {
        uint32_t col = blend_rgb(0x181c24, 0x101217, (256U * y) / SCENE_H);
        uint32_t *row = u->back + (size_t)y * SCENE_W;
        for (unsigned x = 0; x < SCENE_W; x++) row[x] = col;
    }
    draw_text_cx(u, cx, 58, "NuLLiSA", 22, 320, COL_WHITE);
    snprintf(s, sizeof(s), "QEMU-EL1 HVDBT   /   %d Cores   /   %llu MiB RAM",
             g_ncpus, (unsigned long long)g_ram_mb);
    draw_text_cx(u, cx, 96, s, 14, 520, COL_MUTED);

    draw_box(u, cx - 76, 134, 152, 42, 21, u->hover == HIT_RESCAN ? 0x404b60 : 0x252b35);
    draw_text_cx(u, cx, 146, "Rescan  (R)", 14, 144, COL_WHITE);

    int first = first_card_idx(u);
    for (int i = first; i < g_card_cnt && i < first + PAGE_SZ; i++) {
        int x = card_center_x(u, i);
        bool active = (i == u->sel);
        uint32_t border = (active && u->dock < 0) ? COL_BLUE : (u->hover == i ? 0xa9b9cf : 0x37404f);
        draw_box(u, x - 82, 212, 164, 192, 20, border);
        draw_box(u, x - 79, 215, 158, 186, 17, u->hover == i ? 0x313b4d : 0x232936);
        draw_card_icon(u, x, 292, &g_cards[i]);
        draw_text_cx(u, x, 352, g_cards[i].label, 14, 146, COL_WHITE);
        if (g_cards[i].is_bios_card) {
            draw_box(u, x - 26, 376, 52, 18, 5, 0xf7b955);
            draw_text_cx(u, x, 377, "BIOS", 14, 48, 0x232936);
        } else if (g_cards[i].is_usb) {
            draw_box(u, x - 24, 376, 48, 18, 5, 0xff4f00);
            draw_text_cx(u, x, 377, "USB", 14, 44, COL_WHITE);
        } else if (g_cards[i].bootable) {
            draw_box(u, x - 26, 376, 52, 18, 5, 0x315fa8);
            draw_text_cx(u, x, 377, "UEFI", 14, 48, COL_WHITE);
        }
    }
    if (first > 0)
        draw_text_cx(u, cx - 470, 290, "<", 22, 40, u->hover == HIT_PREV ? COL_BLUE : COL_WHITE);
    if (first + PAGE_SZ < g_card_cnt)
        draw_text_cx(u, cx + 470, 290, ">", 22, 40, u->hover == HIT_NEXT ? COL_BLUE : COL_WHITE);

    int ax = card_center_x(u, u->sel);
    draw_circle(u, ax, 444, 20, u->hover == HIT_ARROW ? COL_BLUE : COL_WHITE);
    draw_line(u, ax, 434, ax, 453, 0x1a2233);
    draw_line(u, ax - 8, 442, ax, 434, 0x1a2233);
    draw_line(u, ax + 8, 442, ax, 434, 0x1a2233);

    const BootCard *c = &g_cards[u->sel];
    draw_text_cx(u, cx, 502, c->label, 22, 940, COL_WHITE);
    draw_text_cx(u, cx, 538, c->sub, 14, 980, COL_MUTED);

    if (u->status[0]) {
        draw_box(u, cx - 230, 584, 460, 36, 18, 0x293348);
        draw_text_cx(u, cx, 593, u->status, 14, 440, COL_WHITE);
    } else if (u->countdown && sec_left > 0) {
        bool preloaded = (access("/tmp/nullisa_preload_ready", F_OK) == 0);
        bool warming = (!preloaded && access("/tmp/nullisa_preload_listen", F_OK) == 0);
        draw_box(u, cx - 260, 582, 520, 40, 20, preloaded ? 0x2ea043 : COL_BLUE);
        draw_box(u, cx - 258, 584, 516, 36, 18, preloaded ? 0x1b3326 : 0x21304a);
        if (preloaded) {
            snprintf(s, sizeof(s), "Auto-booting in %ds   /   OVMF Preloaded   /   Enter to boot", sec_left);
        } else if (warming) {
            snprintf(s, sizeof(s), "Auto-booting in %ds   /   Warming OVMF...   /   Enter to boot", sec_left);
        } else {
            snprintf(s, sizeof(s), "Auto-booting in %ds   /   Press any key to stay   /   Enter to boot", sec_left);
        }
        draw_text_cx(u, cx, 593, s, 14, 496, COL_WHITE);
    }

    for (int i = 0; i < 3; i++) {
        int bx = cx + (i - 1) * 176;
        uint32_t bg = (u->dock == i) ? 0x315fa8 : (u->hover == HIT_DOCK + i ? 0x404b60 : 0x252b35);
        draw_box(u, bx - 76, 639, 152, 46, 23, bg);
        draw_text_cx(u, bx + 12, 653, g_dock_labels[i], 14, 108, COL_WHITE);
        int ix = bx - 51;
        if (i == 0) {
            draw_text_cx(u, ix, 652, ">_", 14, 28, COL_WHITE);
        } else {
            draw_circle(u, ix, 662, 9, COL_WHITE);
            draw_circle(u, ix, 662, 7, bg);
            draw_box(u, ix - 4, 652, 8, 6, 1, bg);
            if (i == 2) draw_box(u, ix - 1, 651, 2, 11, 1, COL_WHITE);
            else {
                draw_line(u, ix + 3, 650, ix + 3, 656, COL_WHITE);
                draw_line(u, ix + 3, 656, ix + 9, 656, COL_WHITE);
            }
        }
    }
    draw_text_cx(u, cx, 722, "Arrows to select   /   Enter to boot   /   R to rescan USB   /   S for EFI Shell   /   Ctrl+Alt+Bksp in VM to return",
                 14, 980, COL_MUTED);
}

static void present_scene(UiCtx *u) {
    memcpy(u->front, u->back, (size_t)SCENE_W * SCENE_H * 4u);
    static const uint16_t mask[22] = {1,3,7,15,31,63,127,255,511,1023,2047,4095,8191,16383,32767,511,927,911,1799,1795,3840,1536};
    for (unsigned y = 0; y < 22 && (unsigned)u->my + y < SCENE_H; y++) {
        for (unsigned x = 0; x < 16 && (unsigned)u->mx + x < SCENE_W; x++) {
            int b = 1 << x;
            if (!(mask[y] & b)) continue;
            bool inner = y && y < 21 && (mask[y - 1] & mask[y + 1] & (mask[y] << 1) & (mask[y] >> 1) & b);
            u->front[((unsigned)u->my + y) * SCENE_W + ((unsigned)u->mx + x)] = inner ? 0U : 0xffffffU;
        }
    }
    if (!u->fb_map) return;

    int ox = (u->host_w > SCENE_W) ? (int)((u->host_w - SCENE_W) / 2) : 0;
    int oy = (u->host_h > SCENE_H) ? (int)((u->host_h - SCENE_H) / 2) : 0;
    uint32_t cw = u->host_w < SCENE_W ? u->host_w : SCENE_W;
    uint32_t ch = u->host_h < SCENE_H ? u->host_h : SCENE_H;
    for (uint32_t y = 0; y < ch; y++) {
        memcpy(u->fb_map + (size_t)(oy + y) * u->host_pitch + (size_t)ox * 4u,
               u->front + (size_t)y * SCENE_W,
               (size_t)cw * 4u);
    }
    if (u->drm_fd >= 0 && u->drm_fb_id) {
        struct drm_clip_rect clip = {0, 0, (unsigned short)u->host_w, (unsigned short)u->host_h};
        struct drm_mode_fb_dirty_cmd dcmd = {
            .fb_id = u->drm_fb_id, .num_clips = 1, .clips_ptr = (uintptr_t)&clip
        };
        (void)ioctl(u->drm_fd, DRM_IOCTL_MODE_DIRTYFB, &dcmd);
    }
}

/* ---- Host DRM/fb0 & evdev open/close ---- */
static bool ui_open_display(UiCtx *u) {
    u->drm_fd = -1;
    u->fb_fd = -1;
    for (int retry = 0; retry < 15; retry++) {
        for (int card = 0; card < 4; card++) {
            char p[32];
            snprintf(p, sizeof(p), "/dev/dri/card%d", card);
            int fd = open(p, O_RDWR | O_CLOEXEC);
            if (fd < 0) continue;
            struct drm_mode_card_res res;
            memset(&res, 0, sizeof(res));
            if (ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) != 0 ||
                !res.count_connectors || !res.count_crtcs) { close(fd); continue; }
            uint32_t conns[16] = {0}, crtcs[16] = {0};
            if (res.count_connectors > 16) res.count_connectors = 16;
            if (res.count_crtcs > 16) res.count_crtcs = 16;
            res.connector_id_ptr = (uintptr_t)conns;
            res.crtc_id_ptr = (uintptr_t)crtcs;
            res.count_fbs = res.count_encoders = 0;
            if (ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) != 0) { close(fd); continue; }

            struct drm_mode_get_connector conn;
            memset(&conn, 0, sizeof(conn));
            uint32_t cid = 0;
            for (int pass = 0; pass < 2 && !cid; pass++) {
                for (uint32_t ci = 0; ci < res.count_connectors; ci++) {
                    struct drm_mode_get_connector pr;
                    memset(&pr, 0, sizeof(pr));
                    pr.connector_id = conns[ci];
                    if (ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &pr) == 0 && pr.count_modes > 0) {
                        if (pass == 0 && pr.connection != 1) continue;
                        conn = pr; cid = conns[ci]; break;
                    }
                }
            }
            if (!cid) { close(fd); continue; }
            struct drm_mode_modeinfo modes[64];
            uint32_t props[32], encs[16]; uint64_t pvals[32];
            memset(modes, 0, sizeof(modes));
            if (conn.count_modes > 64) conn.count_modes = 64;
            conn.modes_ptr = (uintptr_t)modes;
            conn.props_ptr = (uintptr_t)props; conn.prop_values_ptr = (uintptr_t)pvals;
            conn.encoders_ptr = (uintptr_t)encs; conn.count_props = conn.count_encoders = 0;
            if (ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &conn) != 0) { close(fd); continue; }

            struct drm_mode_modeinfo mode = modes[0];
            struct drm_mode_create_dumb creq = {.width = mode.hdisplay, .height = mode.vdisplay, .bpp = 32};
            if (ioctl(fd, DRM_IOCTL_MODE_CREATE_DUMB, &creq) != 0) { close(fd); continue; }
            struct drm_mode_fb_cmd fbcmd = {
                .width = mode.hdisplay, .height = mode.vdisplay,
                .pitch = creq.pitch, .bpp = 32, .depth = 24, .handle = creq.handle
            };
            if (ioctl(fd, DRM_IOCTL_MODE_ADDFB, &fbcmd) != 0) { close(fd); continue; }
            struct drm_mode_map_dumb mreq = {.handle = creq.handle};
            if (ioctl(fd, DRM_IOCTL_MODE_MAP_DUMB, &mreq) != 0) { close(fd); continue; }
            uint8_t *map = mmap(NULL, creq.size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)mreq.offset);
            if (map == MAP_FAILED) { close(fd); continue; }
            struct drm_mode_crtc crtc = {
                .set_connectors_ptr = (uintptr_t)&cid, .count_connectors = 1,
                .crtc_id = crtcs[0], .fb_id = fbcmd.fb_id, .mode_valid = 1, .mode = mode
            };
            if (ioctl(fd, DRM_IOCTL_MODE_SETCRTC, &crtc) != 0) {
                munmap(map, creq.size); close(fd); continue;
            }
            /* Fill dark background around centered 1024x768 canvas */
            for (uint32_t y = 0; y < mode.vdisplay; y++) {
                uint32_t *row = (uint32_t *)(map + (size_t)y * creq.pitch);
                for (uint32_t x = 0; x < mode.hdisplay; x++) row[x] = 0x00101217U;
            }
            u->drm_fd = fd; u->drm_fb_id = fbcmd.fb_id; u->drm_handle = creq.handle;
            u->fb_map = map; u->fb_size = creq.size;
            u->host_w = mode.hdisplay; u->host_h = mode.vdisplay; u->host_pitch = creq.pitch;
            return true;
        }
        int fbfd = open("/dev/fb0", O_RDWR | O_CLOEXEC);
        if (fbfd >= 0) {
            struct fb_var_screeninfo v; struct fb_fix_screeninfo f;
            if (ioctl(fbfd, FBIOGET_VSCREENINFO, &v) == 0 && ioctl(fbfd, FBIOGET_FSCREENINFO, &f) == 0 &&
                v.bits_per_pixel == 32 && f.line_length >= v.xres * 4U) {
                uint8_t *map = mmap(NULL, f.smem_len, PROT_READ | PROT_WRITE, MAP_SHARED, fbfd, 0);
                if (map != MAP_FAILED) {
                    memset(map, 0, f.smem_len);
                    u->fb_fd = fbfd; u->fb_map = map; u->fb_size = f.smem_len;
                    u->host_w = v.xres; u->host_h = v.yres; u->host_pitch = f.line_length;
                    return true;
                }
            }
            close(fbfd);
        }
        usleep(50000);
    }
    return false;
}

static void ui_rescan_evdev(UiCtx *u) {
    int ev_end = u->have_stdin ? u->nfd - 1 : u->nfd;
    for (int i = 0; i < 32 && ev_end < 32; i++) {
        if (u->ev_mask & (1U << i)) continue;
        char path[32];
        snprintf(path, sizeof(path), "/dev/input/event%d", i);
        int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        (void)ioctl(fd, EVIOCGRAB, 1);
        if (u->have_stdin) u->pfds[ev_end + 1] = u->pfds[ev_end];
        u->pfds[ev_end] = (struct pollfd){.fd = fd, .events = POLLIN, .revents = 0};
        u->ev_num[ev_end] = i;
        u->ev_has_abs[ev_end] = (ioctl(fd, EVIOCGABS(ABS_X), &u->ev_ax[ev_end]) == 0 &&
                                 ioctl(fd, EVIOCGABS(ABS_Y), &u->ev_ay[ev_end]) == 0 &&
                                 u->ev_ax[ev_end].maximum > u->ev_ax[ev_end].minimum &&
                                 u->ev_ay[ev_end].maximum > u->ev_ay[ev_end].minimum);
        u->ev_mask |= (1U << i);
        ev_end++;
        u->nfd++;
    }
}

static void ui_open_io(UiCtx *u) {
    memset(u, 0, sizeof(*u));
    u->drm_fd = -1;
    u->fb_fd = -1;
    u->mx = (int)(SCENE_W / 2);
    u->my = (int)(SCENE_H / 2);
    u->dock = -1;
    u->hover = HIT_NONE;
    u->back = calloc(SCENE_W * SCENE_H, 4);
    u->front = calloc(SCENE_W * SCENE_H, 4);
    (void)ui_open_display(u);
    if (tcgetattr(0, &u->orig_tio) == 0) {
        struct termios t = u->orig_tio;
        t.c_lflag &= (tcflag_t)~(ICANON | ECHO | ISIG | IEXTEN);
        t.c_cc[VMIN] = 1;
        t.c_cc[VTIME] = 0;
        if (tcsetattr(0, TCSANOW, &t) == 0) {
            u->have_stdin = true;
            u->pfds[u->nfd++] = (struct pollfd){.fd = 0, .events = POLLIN};
        }
    }
    ui_rescan_evdev(u);
}

static void ui_close_io(UiCtx *u) {
    int ev_end = u->have_stdin ? u->nfd - 1 : u->nfd;
    for (int i = 0; i < ev_end; i++) {
        (void)ioctl(u->pfds[i].fd, EVIOCGRAB, 0);
        close(u->pfds[i].fd);
    }
    if (u->have_stdin) tcsetattr(0, TCSANOW, &u->orig_tio);
    if (u->fb_map) munmap(u->fb_map, u->fb_size);
    if (u->drm_fd >= 0) {
        if (u->drm_fb_id) (void)ioctl(u->drm_fd, DRM_IOCTL_MODE_RMFB, &u->drm_fb_id);
        if (u->drm_handle) {
            struct drm_mode_destroy_dumb dreq = {.handle = u->drm_handle};
            (void)ioctl(u->drm_fd, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
        }
        close(u->drm_fd);
    }
    if (u->fb_fd >= 0) close(u->fb_fd);
    free(u->back);
    free(u->front);
}

static int ui_poll_key(UiCtx *u) {
    int r = poll(u->pfds, (nfds_t)u->nfd, 16);
    if (r <= 0) return 0;
    int ev_end = u->have_stdin ? u->nfd - 1 : u->nfd;
    for (int i = 0; i < ev_end; i++) {
        if (!(u->pfds[i].revents & POLLIN)) continue;
        struct input_event ev;
        while (read(u->pfds[i].fd, &ev, sizeof(ev)) == (ssize_t)sizeof(ev)) {
            if (ev.type == EV_KEY && ev.value == 1) {
                return (int)ev.code;
            }
            if (ev.type == EV_REL) {
                if (ev.code == REL_X) u->mx = clamp_i(u->mx + ev.value, 0, (int)SCENE_W - 1);
                else if (ev.code == REL_Y) u->my = clamp_i(u->my + ev.value, 0, (int)SCENE_H - 1);
            } else if (ev.type == EV_ABS && u->ev_has_abs[i]) {
                int ox = (u->host_w > SCENE_W) ? (int)((u->host_w - SCENE_W) / 2) : 0;
                int oy = (u->host_h > SCENE_H) ? (int)((u->host_h - SCENE_H) / 2) : 0;
                if (ev.code == ABS_X) {
                    int64_t span = (int64_t)u->ev_ax[i].maximum - u->ev_ax[i].minimum;
                    int hx = (int)(((int64_t)(ev.value - u->ev_ax[i].minimum) * (int64_t)(u->host_w ? u->host_w : SCENE_W)) / span);
                    u->mx = clamp_i(hx - ox, 0, (int)SCENE_W - 1);
                } else if (ev.code == ABS_Y) {
                    int64_t span = (int64_t)u->ev_ay[i].maximum - u->ev_ay[i].minimum;
                    int hy = (int)(((int64_t)(ev.value - u->ev_ay[i].minimum) * (int64_t)(u->host_h ? u->host_h : SCENE_H)) / span);
                    u->my = clamp_i(hy - oy, 0, (int)SCENE_H - 1);
                }
            }
        }
    }
    if (u->have_stdin && (u->pfds[u->nfd - 1].revents & POLLIN)) {
        unsigned char ch = 0;
        if (read(0, &ch, 1) == 1) {
            if (ch == '\r' || ch == '\n') return KEY_ENTER;
            if (ch == 'r' || ch == 'R') return KEY_R;
            if (ch == 's' || ch == 'S') return KEY_S;
            if (ch == 0x1b) {
                unsigned char seq[2] = {0};
                if (poll(&u->pfds[u->nfd - 1], 1, 20) > 0 && read(0, &seq[0], 1) == 1 && seq[0] == '[' &&
                    poll(&u->pfds[u->nfd - 1], 1, 20) > 0 && read(0, &seq[1], 1) == 1) {
                    if (seq[1] == 'A') return KEY_UP;
                    if (seq[1] == 'B') return KEY_DOWN;
                    if (seq[1] == 'C') return KEY_RIGHT;
                    if (seq[1] == 'D') return KEY_LEFT;
                }
                return KEY_ESC;
            }
            if (ch >= '1' && ch <= '9') return KEY_1 + (ch - '1');
        }
    }
    return 0;
}

static bool write_selection_file(const char *path, PickerAction act, const BootCard *chosen,
                                 uint32_t disp_w, uint32_t disp_h) {
    FILE *fp = fopen(path, "w");
    if (!fp) return false;
    const char *act_str = (act == ACT_SHELL) ? "shell" :
                          (act == ACT_POWEROFF) ? "poweroff" :
                          (act == ACT_REBOOT) ? "reboot" : "boot";
    fprintf(fp, "PICKER_ACTION=%s\n", act_str);
    fprintf(fp, "PICKER_FW=%s\n", (chosen && chosen->fw == FW_Q_SEABIOS) ? "seabios" : "ovmf");
    fprintf(fp, "PICKER_DISK='%s'\n", (chosen && !chosen->is_cdrom) ? chosen->dev : "");
    fprintf(fp, "PICKER_IS_USB=%d\n", (chosen && chosen->is_usb) ? 1 : 0);
    fprintf(fp, "PICKER_OPTICAL=%d\n", (chosen && chosen->is_cdrom) ? 1 : 0);
    fprintf(fp, "PICKER_DISP_W=%u\n", disp_w);
    fprintf(fp, "PICKER_DISP_H=%u\n", disp_h);

    const char *cd_dev = "";
    for (int i = 0; i < g_disk_cnt; i++) {
        if (g_disks[i].is_cdrom) { cd_dev = g_disks[i].dev; break; }
    }
    fprintf(fp, "PICKER_CDROM='%s'\n", cd_dev);

    fprintf(fp, "PICKER_EXTRA_DISKS='");
    bool first_ex = true;
    for (int i = 0; i < g_disk_cnt; i++) {
        if (g_disks[i].is_cdrom) continue;
        if (chosen && strcmp(g_disks[i].dev, chosen->dev) == 0) continue;
        fprintf(fp, "%s%s:%d", first_ex ? "" : " ", g_disks[i].dev, g_disks[i].is_usb ? 1 : 0);
        first_ex = false;
    }
    fprintf(fp, "'\n");
    fclose(fp);
    return true;
}

static void query_drm_sysfs_res(uint32_t *w_out, uint32_t *h_out) {
    uint32_t rw = 1280, rh = 800;
    DIR *d = opendir("/sys/class/drm");
    if (d) {
        struct dirent *de;
        while ((de = readdir(d)) != NULL) {
            if (strncmp(de->d_name, "card", 4) != 0 || !strchr(de->d_name, '-')) continue;
            char spath[256], mpath[256], sbuf[32], mbuf[64];
            snprintf(spath, sizeof(spath), "/sys/class/drm/%s/status", de->d_name);
            FILE *sf = fopen(spath, "r");
            if (sf) {
                bool conn = (fgets(sbuf, sizeof(sbuf), sf) != NULL && strncmp(sbuf, "connected", 9) == 0);
                fclose(sf);
                if (!conn) continue;
            }
            snprintf(mpath, sizeof(mpath), "/sys/class/drm/%s/modes", de->d_name);
            FILE *mf = fopen(mpath, "r");
            if (mf) {
                if (fgets(mbuf, sizeof(mbuf), mf) != NULL) {
                    unsigned w = 0, h = 0;
                    if (sscanf(mbuf, "%ux%u", &w, &h) == 2 && w >= 640 && h >= 480) {
                        rw = w; rh = h;
                        fclose(mf);
                        break;
                    }
                }
                fclose(mf);
            }
        }
        closedir(d);
    }
    if (w_out) *w_out = rw;
    if (h_out) *h_out = rh;
}

int main(int argc, char **argv) {
    const char *out_path = "/tmp/picker.env";
    const char *dump_default_path = NULL;
    const char *force_fw = NULL;
    const char *force_disk = NULL;
    bool auto_mode = false;
    int timeout_sec = 5;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--ram-mb") == 0) {
            uint64_t mb = query_chimeravm_ram_mb();
            printf("%llu\n", (unsigned long long)mb);
            return mb > 0 ? 0 : 1;
        } else if (strcmp(argv[i], "--dump-default") == 0 && i + 1 < argc) {
            dump_default_path = argv[++i];
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--fw") == 0 && i + 1 < argc) {
            force_fw = argv[++i];
        } else if (strcmp(argv[i], "--disk") == 0 && i + 1 < argc) {
            force_disk = argv[++i];
        } else if (strcmp(argv[i], "--timeout") == 0 && i + 1 < argc) {
            timeout_sec = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--cpus") == 0 && i + 1 < argc) {
            g_ncpus = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--auto") == 0) {
            auto_mode = true;
        }
    }

    if (g_ncpus <= 0) {
        long n = sysconf(_SC_NPROCESSORS_ONLN);
        g_ncpus = n > 0 ? (int)n : 1;
    }
    g_ram_mb = query_chimeravm_ram_mb();
    scan_all_disks_and_cards();

    if (dump_default_path) {
        const BootCard *chosen = (g_card_cnt > 0 && g_cards[0].bootable) ? &g_cards[0] : NULL;
        uint32_t dw = 1280, dh = 800;
        query_drm_sysfs_res(&dw, &dh);
        return write_selection_file(dump_default_path, ACT_BOOT, chosen, dw, dh) ? 0 : 1;
    }

    /* Non-interactive / forced cmdline mode */
    if (force_fw && strcmp(force_fw, "ovmf-shell") == 0) {
        UiCtx tmp_u;
        ui_open_io(&tmp_u);
        uint32_t dw = tmp_u.host_w, dh = tmp_u.host_h;
        ui_close_io(&tmp_u);
        write_selection_file(out_path, ACT_SHELL, NULL, dw, dh);
        return 0;
    }
    if (auto_mode || force_fw || force_disk) {
        UiCtx tmp_u;
        ui_open_io(&tmp_u);
        uint32_t dw = tmp_u.host_w, dh = tmp_u.host_h;
        ui_close_io(&tmp_u);
        int pick = 0;
        for (int i = 0; i < g_card_cnt; i++) {
            if (!g_cards[i].bootable) continue;
            bool ok_disk = (!force_disk || strcmp(g_cards[i].dev, force_disk) == 0);
            bool ok_fw = (!force_fw ||
                          (strcmp(force_fw, "seabios") == 0 && g_cards[i].fw == FW_Q_SEABIOS) ||
                          (strcmp(force_fw, "ovmf") == 0 && g_cards[i].fw == FW_Q_OVMF));
            if (ok_disk && ok_fw) { pick = i; break; }
        }
        BootCard custom = g_cards[pick];
        if (force_disk) {
            snprintf(custom.dev, sizeof(custom.dev), "%s", force_disk);
            custom.bootable = true;
            const char *base = strrchr(force_disk, '/');
            custom.is_usb = base ? disk_is_usb(base + 1) : false;
        }
        if (force_fw) {
            custom.fw = (strcmp(force_fw, "seabios") == 0) ? FW_Q_SEABIOS : FW_Q_OVMF;
        }
        write_selection_file(out_path, ACT_BOOT, &custom, dw, dh);
        return 0;
    }

    UiCtx u;
    ui_open_io(&u);
    u.countdown = (timeout_sec > 0 && g_cards[0].bootable);
    uint64_t start_ns = now_ns();
    uint64_t end_ns = start_ns + (uint64_t)timeout_sec * 1000000000ULL;
    uint64_t next_poll_ns = start_ns + 500000000ULL;
    uint64_t next_ev_ns = start_ns + 300000000ULL;
    uint64_t last_sig = compute_block_sig();

    int last_sel = -1, last_dock = -2, last_sec = -1, last_hover = -99, last_mx = -1, last_my = -1;
    bool last_cd = !u.countdown;
    int last_preloaded = -1;
    PickerAction final_act = ACT_BOOT;

    fprintf(stderr, "[PICKER] NuLLiSA QEMU-EL1 Boot Picker open (cards=%d, countdown=%ds)\n",
            g_card_cnt, u.countdown ? timeout_sec : 0);
    for (int i = 0; i < g_card_cnt; i++) {
        fprintf(stderr, "[PICKER]   %d) %s [%s]\n", i + 1, g_cards[i].label, g_cards[i].sub);
    }

    for (;;) {
        uint64_t t = now_ns();
        if (t >= next_poll_ns) {
            next_poll_ns = t + 500000000ULL;
            uint64_t sig = compute_block_sig();
            if (sig != last_sig) {
                int old_cnt = g_card_cnt;
                BootCard old_cards[MAX_CARDS];
                memcpy(old_cards, g_cards, sizeof(old_cards));
                last_sig = sig;
                scan_all_disks_and_cards();
                bool cards_changed = (old_cnt != g_card_cnt);
                if (!cards_changed) {
                    for (int ci = 0; ci < g_card_cnt; ci++) {
                        if (strcmp(old_cards[ci].dev, g_cards[ci].dev) != 0 ||
                            old_cards[ci].fw != g_cards[ci].fw ||
                            old_cards[ci].bootable != g_cards[ci].bootable) {
                            cards_changed = true;
                            break;
                        }
                    }
                }
                char prev_dev[64];
                PickerFw prev_fw = FW_Q_OVMF;
                prev_dev[0] = '\0';
                if (u.sel >= 0 && u.sel < old_cnt) {
                    snprintf(prev_dev, sizeof(prev_dev), "%s", old_cards[u.sel].dev);
                    prev_fw = old_cards[u.sel].fw;
                }
                if (prev_dev[0]) {
                    int found = -1;
                    for (int ci = 0; ci < g_card_cnt; ci++) {
                        if (strcmp(g_cards[ci].dev, prev_dev) == 0 && g_cards[ci].fw == prev_fw) {
                            found = ci;
                            break;
                        }
                    }
                    u.sel = (found >= 0) ? found : 0;
                } else if (u.sel >= g_card_cnt) {
                    u.sel = 0;
                }
                if (cards_changed) {
                    bool cold_settle = (t - start_ns) < 3000000000ULL;
                    if (cold_settle) {
                        fprintf(stderr, "[PICKER] initial storage settled (%d -> %d cards, keeping countdown)\n",
                                old_cnt, g_card_cnt);
                    } else {
                        if (u.countdown) {
                            fprintf(stderr, "[PICKER] countdown canceled: hotplug (%d -> %d cards)\n",
                                    old_cnt, g_card_cnt);
                        }
                        u.countdown = false;
                        snprintf(u.status, sizeof(u.status), "Storage updated (%d boot option%s)",
                                 g_card_cnt, g_card_cnt == 1 ? "" : "s");
                    }
                    last_sel = -1;
                }
            }
        }
        if (t >= next_ev_ns) {
            next_ev_ns = t + 300000000ULL;
            ui_rescan_evdev(&u);
        }
        if (u.countdown && t >= end_ns) {
            final_act = ACT_BOOT;
            break;
        }
        int sec_left = u.countdown ? (int)((end_ns - t + 999999999ULL) / 1000000000ULL) : 0;
        int preload_state = (access("/tmp/nullisa_preload_ready", F_OK) == 0) ? 2 :
                            (access("/tmp/nullisa_preload_listen", F_OK) == 0 ? 1 : 0);
        u.hover = ui_hit(&u);
        bool dirty = (last_sel != u.sel || last_dock != u.dock || last_sec != sec_left ||
                      last_hover != u.hover || last_cd != u.countdown || last_preloaded != preload_state);
        if (dirty || last_mx != u.mx || last_my != u.my) {
            if (dirty) render_scene(&u, sec_left);
            present_scene(&u);
            last_sel = u.sel; last_dock = u.dock; last_sec = sec_left;
            last_hover = u.hover; last_cd = u.countdown; last_preloaded = preload_state;
            last_mx = u.mx; last_my = u.my;
        }

        int key = ui_poll_key(&u);
        if (!key) continue;

        if (key == KEY_R || key == KEY_F5) {
            u.countdown = false;
            last_sig = compute_block_sig();
            scan_all_disks_and_cards();
            if (u.sel >= g_card_cnt) u.sel = 0;
            snprintf(u.status, sizeof(u.status), "Rescanned (%d boot option%s)",
                     g_card_cnt, g_card_cnt == 1 ? "" : "s");
            last_sel = -1;
            continue;
        }
        if (key == KEY_S) {
            final_act = ACT_SHELL;
            break;
        }
        if (key == KEY_ESC) {
            u.countdown = false;
            u.dock = -1;
            continue;
        }
        if (key >= KEY_1 && key <= KEY_9) {
            int idx = key - KEY_1;
            if (idx < g_card_cnt) {
                u.countdown = false;
                u.dock = -1;
                u.sel = idx;
                if (g_cards[u.sel].bootable) { final_act = ACT_BOOT; break; }
            }
            continue;
        }
        if (key == KEY_LEFT) {
            u.countdown = false;
            if (u.dock >= 0) u.dock = (u.dock + 2) % 3;
            else if (u.sel > 0) u.sel--;
            continue;
        }
        if (key == KEY_RIGHT) {
            u.countdown = false;
            if (u.dock >= 0) u.dock = (u.dock + 1) % 3;
            else if (u.sel + 1 < g_card_cnt) u.sel++;
            continue;
        }
        if (key == KEY_DOWN) {
            u.countdown = false;
            if (u.dock < 0) u.dock = 0;
            continue;
        }
        if (key == KEY_UP) {
            u.countdown = false;
            u.dock = -1;
            continue;
        }
        if (key == KEY_ENTER || key == KEY_KPENTER || key == KEY_SPACE) {
            if (u.dock == 0) { final_act = ACT_SHELL; break; }
            if (u.dock == 1) { final_act = ACT_REBOOT; break; }
            if (u.dock == 2) { final_act = ACT_POWEROFF; break; }
            if (g_cards[u.sel].bootable) { final_act = ACT_BOOT; break; }
            continue;
        }
        if (key == BTN_LEFT) {
            u.countdown = false;
            int h = ui_hit(&u);
            if (h == HIT_RESCAN) {
                last_sig = compute_block_sig();
                scan_all_disks_and_cards();
                if (u.sel >= g_card_cnt) u.sel = 0;
                snprintf(u.status, sizeof(u.status), "Rescanned (%d boot option%s)",
                         g_card_cnt, g_card_cnt == 1 ? "" : "s");
                last_sel = -1;
            } else if (h == HIT_PREV && u.sel >= PAGE_SZ) {
                u.sel -= PAGE_SZ;
            } else if (h == HIT_NEXT && u.sel + PAGE_SZ < g_card_cnt) {
                u.sel += PAGE_SZ;
            } else if (h >= 0 && h < g_card_cnt) {
                if (u.sel == h && u.dock < 0 && g_cards[h].bootable) {
                    final_act = ACT_BOOT;
                    break;
                }
                u.sel = h;
                u.dock = -1;
            } else if (h == HIT_ARROW && g_cards[u.sel].bootable) {
                final_act = ACT_BOOT;
                break;
            } else if (h >= HIT_DOCK && h < HIT_DOCK + 3) {
                int di = h - HIT_DOCK;
                if (di == 0) { final_act = ACT_SHELL; break; }
                if (di == 1) { final_act = ACT_REBOOT; break; }
                if (di == 2) { final_act = ACT_POWEROFF; break; }
            }
            continue;
        }
        /* Only real keyboard keys cancel countdown (ignore spurious non-left mouse buttons) */
        if (key < BTN_MISC) {
            if (u.countdown) {
                fprintf(stderr, "[PICKER] countdown canceled: key=%d\n", key);
            }
            u.countdown = false;
        }
    }

    uint32_t disp_w = u.host_w;
    uint32_t disp_h = u.host_h;
    ui_close_io(&u);

    if (final_act == ACT_POWEROFF) {
        write_selection_file(out_path, ACT_POWEROFF, NULL, disp_w, disp_h);
        return 80;
    }
    if (final_act == ACT_REBOOT) {
        write_selection_file(out_path, ACT_REBOOT, NULL, disp_w, disp_h);
        return 81;
    }
    if (final_act == ACT_SHELL) {
        write_selection_file(out_path, ACT_SHELL, NULL, disp_w, disp_h);
        return 0;
    }
    write_selection_file(out_path, ACT_BOOT, &g_cards[u.sel], disp_w, disp_h);
    {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        fprintf(stderr, "[PICKER] booting '%s' at %ld.%03lds (%s, fw=%s, usb=%d, optical=%d)\n",
                g_cards[u.sel].label, (long)ts.tv_sec, (long)(ts.tv_nsec / 1000000L),
                g_cards[u.sel].dev,
                g_cards[u.sel].fw == FW_Q_SEABIOS ? "seabios" : "ovmf",
                g_cards[u.sel].is_usb ? 1 : 0, g_cards[u.sel].is_cdrom ? 1 : 0);
    }
    return 0;
}
