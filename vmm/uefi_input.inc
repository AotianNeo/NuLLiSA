#include <termios.h>
#include <time.h>
static uint64_t evdev_now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}
typedef struct {
    struct input_absinfo axis[2];
    bool abs, rel, esc, left;
    int ctrl, shift, alt;
} InputState;
typedef struct {
    uint32_t *vfb, *back, *saved, w, h, pitch_px;
    int fb_fd;
    uint8_t *fb_map;
    size_t fb_len;
    uint32_t fb_w, fb_h, fb_pitch_px;
    struct pollfd pfds[33];
    InputState dev[32];
    int ev_num[32];
    uint32_t ev_mask;
    uint64_t ev_rescan_ns;
    struct termios original;
    int nfd, sel, dock, hover, last_card, mx, my;
    bool shell, have_stdin, ctrl, menu;
    bool countdown;
    uint64_t last_click;
    char status[128];
} BootMenuCtx;
#include "uefi_scene.inc"
static bool hot(int code) {
    return code == KEY_LEFTALT || code == KEY_RIGHTALT || code == KEY_LEFTSHIFT ||
           code == KEY_RIGHTSHIFT || code == KEY_DELETE || code == KEY_F2 || code == KEY_F12 ||
           code == KEY_ESC;
}
static bool pressed(uint8_t *bits, int k) { return bits[k / 8] & (1 << (k % 8)); }
static int held(InputState *d, uint8_t *bits) {
    d->shift = pressed(bits, KEY_LEFTSHIFT) + 2 * pressed(bits, KEY_RIGHTSHIFT);
    d->esc = pressed(bits, KEY_ESC);
    d->ctrl = pressed(bits, KEY_LEFTCTRL) + 2 * pressed(bits, KEY_RIGHTCTRL);
    for (int i = 0; i < KEY_CNT; i++)
        if (hot(i) && pressed(bits, i))
            return i;
    return 0;
}
static void rescan_evdev(BootMenuCtx *m, bool initial) {
    int ev_end = m->have_stdin ? m->nfd - 1 : m->nfd;
    for (int i = 0; i < 32 && ev_end < 32; i++) {
        if (m->ev_mask & (1U << i))
            continue;
        char path[64];
        snprintf(path, sizeof path, "/dev/input/event%d", i);
        int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0)
            continue;
        int grabbed = (ioctl(fd, EVIOCGRAB, 1) == 0) ? 1 : 0;
        char name[64] = "?";
        (void)ioctl(fd, EVIOCGNAME(sizeof name), name);
        uint8_t bits[(KEY_CNT + 7) / 8] = {0}, caps[8] = {0};
        if (m->have_stdin)
            m->pfds[ev_end + 1] = m->pfds[ev_end];
        InputState *d = &m->dev[ev_end];
        memset(d, 0, sizeof *d);
        ioctl(fd, EVIOCGBIT(0, sizeof caps), caps);
        d->rel = pressed(caps, EV_REL);
        d->abs = pressed(caps, EV_ABS) && !ioctl(fd, EVIOCGABS(ABS_X), d->axis) &&
                 !ioctl(fd, EVIOCGABS(ABS_Y), d->axis + 1);
        if (ioctl(fd, EVIOCGKEY(sizeof bits), bits) >= 0) {
            int k = held(d, bits);
            m->ctrl |= !!d->ctrl;
            if (initial && k) {
                m->menu = true;
                fprintf(stderr,
                        "[UEFI-BOOT] boot hotkey held at startup (code=%u) -> opening Boot Picker\n", k);
            }
        }
        m->pfds[ev_end] = (struct pollfd){fd, POLLIN, 0};
        m->ev_num[ev_end] = i;
        m->ev_mask |= (1U << i);
        ev_end++;
        m->nfd++;
        fprintf(stderr, "[UEFI-INPUT] %s %s: '%s' grab=%d\n",
                initial ? "opened" : "hot-added", path, name, grabbed);
    }
    m->ev_rescan_ns = evdev_now_ns() + 100000000ULL;
}
static void open_devices(BootMenuCtx *m) {
    m->mx = m->w / 2;
    m->my = m->h / 2;
    m->dock = m->hover = m->last_card = -1;
    m->sel = default_card;
    if (m->vfb && m->w && m->h && m->pitch_px >= m->w) {
        m->back = malloc(4ULL * m->w * m->h);
        m->saved = malloc(4ULL * m->w * m->h);
        if (!m->saved) {
            free(m->back);
            m->back = NULL;
        } else
            for (unsigned i = 0; i < m->h; i++)
                memcpy(m->saved + i * m->w, m->vfb + i * m->pitch_px, m->w * 4);
    }
    rescan_evdev(m, true);
    if (!tcgetattr(0, &m->original)) {
        struct termios t = m->original;
        t.c_lflag &= ~(ICANON | ECHO | ISIG | IEXTEN);
        t.c_cc[VMIN] = 1;
        t.c_cc[VTIME] = 0;
        if (!tcsetattr(0, TCSANOW, &t)) {
            m->have_stdin = true;
            m->pfds[m->nfd++] = (struct pollfd){0, POLLIN, 0};
        }
    }
}
static int input_event_key(BootMenuCtx *m, InputState *d, struct input_event e) {
    int k = e.code, v = e.value;
    if ((e.type == EV_ABS && d->abs && k <= ABS_Y) || (e.type == EV_REL && d->rel && k <= REL_Y)) {
        int *coord = k ? &m->my : &m->mx, hi = (int)(k ? m->h : m->w) - 1;
        if (e.type == EV_REL)
            *coord = clamp((int64_t)*coord + v, hi);
        else {
            int64_t lo = d->axis[k].minimum, range = d->axis[k].maximum - lo;
            if (range > 0)
                *coord = clamp((v - lo) * hi / range, hi);
        }
    }
    if (e.type != EV_KEY)
        return 0;
    if (k == KEY_LEFTALT || k == KEY_RIGHTALT) d->alt = v != 0;
    if (k == KEY_LEFTCTRL || k == KEY_RIGHTCTRL) {
        int mask = k == KEY_LEFTCTRL ? 1 : 2;
        d->ctrl = v ? d->ctrl | mask : d->ctrl & ~mask;
        m->ctrl = false;
        for (int i = 0; i < 32; i++)
            m->ctrl |= !!m->dev[i].ctrl;
    }
    if (k == KEY_LEFTSHIFT || k == KEY_RIGHTSHIFT) {
        int bit = k == KEY_LEFTSHIFT ? 1 : 2;
        d->shift = v ? d->shift | bit : d->shift & ~bit;
    }
    if (k == BTN_LEFT)
        d->left = v != 0;
    if (k == KEY_ESC) {
        bool down = d->esc;
        d->esc = v != 0;
        if (!m->countdown && m->menu && down)
            return 0;
    }
    if (m->countdown && hot(k) && (v == 1 || v == 2))
        return k;
    return v == 1 || (v == 2 && (k == KEY_LEFT || k == KEY_RIGHT || (m->shell && k == KEY_BACKSPACE)))
               ? k
               : 0;
}
static int serial_key(bool shell) {
    unsigned char c;
    if (read(0, &c, 1) != 1)
        return 0;
    if (shell && c != 27)
        return KEY_CNT + c;
    if (c == 's' || c == 'S')
        return KEY_S;
    if (c == 'o' || c == 'O')
        return KEY_O;
    if (c == 'b' || c == 'B')
        return KEY_B;
    if (c >= '1' && c <= '9')
        return KEY_1 + c - '1';
    if (c == 13 || c == 10)
        return KEY_ENTER;
    if (c == 9)
        return KEY_TAB;
    if (c == 32)
        return KEY_SPACE;
    if (c != 27)
        return KEY_UNKNOWN;
    struct pollfd p = {0, POLLIN, 0};
    if (poll(&p, 1, 40) <= 0)
        return KEY_ESC;
    if (read(0, &c, 1) != 1 || c != '[' || poll(&p, 1, 40) <= 0 || read(0, &c, 1) != 1)
        return 0;
    return c == 'A' ? KEY_UP : c == 'B' ? KEY_DOWN : c == 'C' ? KEY_RIGHT : c == 'D' ? KEY_LEFT : 0;
}
static int bmenu_poll_event(BootMenuCtx *m) {
    if (evdev_now_ns() >= m->ev_rescan_ns)
        rescan_evdev(m, false);
    if (poll(m->pfds, m->nfd, 8) <= 0)
        return 0;
    for (int i = 0; i < m->nfd; i++) {
        bool is_stdin = m->have_stdin && i == m->nfd - 1;
        if (!is_stdin && (m->pfds[i].revents & (POLLERR | POLLHUP | POLLNVAL))) {
            close(m->pfds[i].fd);
            m->ev_mask &= ~(1U << m->ev_num[i]);
            int ev_end = m->have_stdin ? m->nfd - 1 : m->nfd;
            for (int j = i; j + 1 < ev_end; j++) {
                m->pfds[j] = m->pfds[j + 1];
                m->dev[j] = m->dev[j + 1];
                m->ev_num[j] = m->ev_num[j + 1];
            }
            if (m->have_stdin)
                m->pfds[ev_end - 1] = m->pfds[ev_end];
            m->nfd--;
            i--;
            m->ev_rescan_ns = 0;
            continue;
        }
        if (!(m->pfds[i].revents & POLLIN))
            continue;
        if (is_stdin)
            return serial_key(m->shell);
        struct input_event e;
        while (read(m->pfds[i].fd, &e, sizeof e) == sizeof e) {
            int k = input_event_key(m, &m->dev[i], e);
            if (k)
                return k;
        }
    }
    return 0;
}
enum { WAIT, BOOT, SET_DEFAULT, BOOT_FIRMWARE, BOOT_OVMF, BOOT_SEABIOS, SHELL, OUTER, RESTART, SHUTDOWN };
static void cancel_countdown(BootMenuCtx *m) {
    if (m->countdown)
        fprintf(stderr, "[UEFI-BOOT] auto-boot countdown cancelled\n");
    m->countdown = false;
}
static int action(BootMenuCtx *m, int k, uint64_t now) {
    bool was_countdown = m->countdown;
    cancel_countdown(m);
    if (was_countdown && hot(k))
        return WAIT;
    if (was_countdown && k == KEY_F8) {
        bm_uefi_x64_push_key(0x12, 0);
        return WAIT;
    }
    if (k == KEY_O || k == KEY_B) {
        FirmwareMode target = k == KEY_O ? FW_OVMF : FW_SEABIOS;
        for (int i = 0; i < card_count; ++i)
            if (cards[i].firmware == target) {
                m->dock = -1;
                m->sel = i;
                return BOOT_FIRMWARE;
            }
        if (fw_image_available(target == FW_OVMF ? "ovmf_code.fd" : "seabios.bin"))
            return target == FW_OVMF ? BOOT_OVMF : BOOT_SEABIOS;
        return WAIT;
    }
    if (k == KEY_S)
        return SHELL;
    if (k == KEY_ESC) {
        m->sel = default_card;
        return BOOT;
    }
    if (k >= KEY_1 && k <= KEY_9 && k - KEY_1 < card_count) {
        m->sel = k - KEY_1;
        if (cards[m->sel].firmware != FW_NATIVE)
            return BOOT_FIRMWARE;
        return BOOT;
    }
    if (k == KEY_UP || k == KEY_DOWN)
        m->dock = m->dock < 0 ? 0 : -1;
    if (k == KEY_LEFT || k == KEY_RIGHT || k == KEY_TAB) {
        int step = k == KEY_LEFT ? -1 : 1;
        if (m->dock < 0)
            m->sel = (m->sel + card_count + step) % card_count;
        else
            m->dock = (m->dock + 4 + step) % 4;
    }
    if (k == BTN_LEFT) {
        int h = hit(m);
        if (h >= DOCK && h < ARROW)
            return SHELL + h - DOCK;
        if (h == PREV || h == NEXT) {
            m->sel = first_card(m) + (h == NEXT ? PAGE : -PAGE);
            m->dock = -1;
            return WAIT;
        }
        if (h == NONE)
            return WAIT;
        m->dock = -1;
        if (h >= 0) {
            m->sel = h;
            bool twice = m->last_card == h && now - m->last_click <= 400000000ULL;
            m->last_card = h;
            m->last_click = now;
            if (!twice && !m->ctrl)
                return WAIT;
        }
    } else if (k == KEY_ENTER || k == KEY_KPENTER || k == KEY_SPACE) {
        if (m->dock >= 0)
            return SHELL + m->dock;
    } else
        return WAIT;
    if (cards[m->sel].firmware != FW_NATIVE)
        return m->ctrl ? WAIT : BOOT_FIRMWARE;
    return m->ctrl ? SET_DEFAULT : BOOT;
}
