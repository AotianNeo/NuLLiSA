#include "picker_font.h"
#include <math.h>
enum {
    WHITE = 0xf5f7ff,
    MUTED = 0xa4afc3,
    BLUE = 0x5599ff,
    PAGE = 5,
    ARROW = -2,
    DOCK = -6,
    NONE = -1,
    PREV = -7,
    NEXT = -8, REFRESH = -9
};
static const char *dock_label[] = {"EFI Shell", "Outer UEFI", "Restart", "Shut Down"};
static int clamp(int64_t n, int hi) { return n < 0 ? 0 : n > hi ? hi : n; }
static uint32_t blend(uint32_t a, uint32_t b, unsigned t) {
    unsigned rb = ((a & 0xff00ff) * (256 - t) + (b & 0xff00ff) * t) >> 8;
    unsigned g = ((a & 0xff00) * (256 - t) + (b & 0xff00) * t) >> 8;
    return (rb & 0xff00ff) | (g & 0xff00);
}
static void pixel(BootMenuCtx *m, int x, int y, unsigned color, int alpha) {
    if ((unsigned)x >= m->w || (unsigned)y >= m->h)
        return;
    uint32_t *p = m->back + y * m->w + x;
    *p = blend(*p, color, alpha);
}
static void box(BootMenuCtx *m, int x, int y, int w, int h, int r, unsigned color) {
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) {
            float dx = fmaxf(0, fabsf(i + .5f - w * .5f) - w * .5f + r);
            float dy = fmaxf(0, fabsf(j + .5f - h * .5f) - h * .5f + r);
            pixel(m, x + i, y + j, color, clamp((r + .5f - sqrtf(dx * dx + dy * dy)) * 256, 256));
        }
}
static void circle(BootMenuCtx *m, int x, int y, int r, unsigned col) {
    box(m, x - r, y - r, 2 * r, 2 * r, r, col);
}
static void line(BootMenuCtx *m, int x, int y, int a, int b, unsigned col) {
    int n = abs(a - x) + abs(b - y);
    for (int i = 0; i <= n; i++)
        circle(m, x + (a - x) * i / n, y + (b - y) * i / n, 1, col);
}
static const unsigned char *glyph(int c, int size) {
    int i = c >= 32 && c <= 126 ? c - 32 : 31;
    return size == 14 ? glyph14[i] : glyph22[i];
}
static int width(const char *s, int size) {
    int w = 0;
    while (*s)
        w += *glyph(*s++, size);
    return w;
}
static void text_at(BootMenuCtx *m, int cx, int y, const char *s, int size, int max, unsigned col) {
    char tmp[256];
    snprintf(tmp, sizeof tmp, "%s", s);
    int n = strlen(tmp);
    if (width(tmp, size) > max) {
        while (n && width(tmp, size) > max - 3 * size / 2)
            tmp[--n] = 0;
        if (n < 252)
            strcat(tmp, "...");
    }
    int x = cx - width(tmp, size) / 2;
    for (s = tmp; *s; s++) {
        const unsigned char *g = glyph(*s, size);
        for (int j = 0; j < size + 6; j++)
            for (int i = 0; i < size + 4; i++)
                pixel(m, x + i, y + j, col, g[1 + j * (size + 4) + i]);
        x += *g;
    }
}
static void volume(BootMenuCtx *m, int x, int y, BootCard *c) {
    const char *p = c->file < 0 ? "" : g_files[c->file].path;
    bool win = strstr(p, "bootmgfw") || strcasestr(c->label, "Windows");
    if (c->usb) {
        /* USB Type-A flash drive icon (metallic plug + rounded body + LED) */
        box(m, x - 16, y - 48, 32, 22, 3, 0xd8e1ec);
        box(m, x - 11, y - 42, 7, 8, 1, 0x3b4658);
        box(m, x + 4, y - 42, 7, 8, 1, 0x3b4658);
        box(m, x - 26, y - 28, 52, 62, 10, 0x5c6b80);
        box(m, x - 23, y - 25, 46, 56, 8, 0x2d3748);
        box(m, x - 23, y - 25, 46, 8, 4, 0xff4f00);
        if (win) {
            for (int i = 0; i < 4; i++)
                box(m, x - 13 + 14 * (i % 2), y - 10 + 14 * (i / 2), 12, 12, 2,
                    blend(0x48caff, 0x0672df, i * 75));
        } else {
            line(m, x, y - 10, x, y + 14, 0xc8d3e2);
            circle(m, x, y + 15, 4, 0x55d8bc);
            line(m, x, y + 6, x - 9, y - 2, 0xc8d3e2);
            circle(m, x - 9, y - 4, 3, 0xc8d3e2);
            line(m, x, y + 2, x + 9, y - 5, 0xc8d3e2);
            box(m, x + 6, y - 9, 6, 6, 1, 0xc8d3e2);
        }
        circle(m, x, y + 25, 2, 0x20a275);
        return;
    }
    if (!win && (!strcmp(p, "efi/boot/bootx64.efi") || strcasestr(c->label, "CD/DVD"))) {
        circle(m, x, y, 37, 0xc8d3e2);
        for (int j = -35; j <= 35; j++)
            for (int i = -35; i <= 35; i++)
                if (i * i + j * j < 1225) {
                    float theta = atan2f(j, i);
                    pixel(m, x + i, y + j, blend(0x8693aa, WHITE, 128 + 122 * cosf(4 * theta + .4)),
                          256);
                }
        circle(m, x, y, 14, 0x768297);
        circle(m, x, y, 12, 0xdce5f0);
        circle(m, x, y, 9, 0x232936);
        return;
    }
    box(m, x - 40, y + 24, 80, 15, 6, 0x68778c);
    box(m, x - 40, y + 22, 80, 12, 6, 0xc2cbd8);
    box(m, x - 34, y + 27, 46, 3, 1, 0x637086);
    circle(m, x + 29, y + 28, 3, 0x20a275);
    if (c->drive) {
        for (int i=0;i<6;i++) box(m,x-31,y-37+9*i,62,4,1,0xc8d3e2);
        box(m,x-25,y-44,50,58,5,0x64748b);
        box(m,x-21,y-40,42,50,4,0x334155);
        circle(m,x-14,y-33,3,0xf7b955);
    } else if (win) {
        for (int i = 0; i < 4; i++)
            box(m, x - 29 + 31 * (i % 2), y - 45 + 31 * (i / 2), 27, 27, 3,
                blend(0x48caff, 0x0672df, i * 75));
    } else {
        box(m, x - 34, y - 39, 68, 52, 8, 0x55d8bc);
        box(m, x - 31, y - 36, 62, 46, 6, 0x122d32);
        line(m, x - 19, y - 23, x - 9, y - 13, WHITE);
        line(m, x - 9, y - 13, x - 19, y - 3, WHITE);
        box(m, x - 3, y - 5, 19, 3, 1, 0x69eac6);
    }
}
static int first_card(BootMenuCtx *m) { return m->sel / PAGE * PAGE; }
static int card_x(BootMenuCtx *m, int i) {
    int first = first_card(m), n = clamp(card_count - first, PAGE);
    return m->w / 2 + (2 * (i - first) - n + 1) * 90;
}
static int hit(BootMenuCtx *m) {
    int x = m->mx, y = m->my, cx = m->w / 2, first = first_card(m);
    if (abs(x-cx)<76 && abs(y-155)<22) return REFRESH;
    if (y >= 212 && y < 404) {
        for (int i = first; i < card_count && i < first + PAGE; i++)
            if (abs(x - card_x(m, i)) < 82)
                return i;
        if (x < cx - 445 && first)
            return PREV;
        if (x > cx + 445 && first + PAGE < card_count)
            return NEXT;
    }
    int dx = x - card_x(m, m->sel), dy = y - 444;
    if (dx * dx + dy * dy <= 400)
        return ARROW;
    for (int i = 0; i < 4; i++)
        if (abs(x - cx - (2 * i - 3) * 84) < 76 && abs(y - 662) < 23)
            return DOCK + i;
    return NONE;
}
static const char countdown_fmt[] = "Auto-booting in %ds   /   Press any key to stay   /   Enter to boot";
static const char picker_hint[] = "Arrows to select   /   Enter to boot   /   Ctrl+Click to set default   /   S for EFI Shell";
static void scene(BootMenuCtx *m, int seconds) {
    int cx = m->w / 2;
    char s[256];
    for (unsigned y = 0; y < m->h; y++) {
        unsigned col = blend(0x181c24, 0x101217, 256 * y / m->h);
        for (unsigned x = 0; x < m->w; x++)
            m->back[y * m->w + x] = col;
    }
    text_at(m, cx, 62, "NuLLiSA", 22, 300, WHITE);
    snprintf(s, sizeof s, "%s   /   %d Cores",
             (!picker_force_native && fw_image_available("ovmf_code.fd"))
                 ? "OVMF + SeaBIOS x86_64"
                 : "UEFI x86_64",
             g_uefi_ncpus);
    text_at(m, cx, 99, s, 14, 340, MUTED);
    int first = first_card(m);
    for (int i = first; i < card_count && i < first + PAGE; i++) {
        int x = card_x(m, i);
        bool active = i == m->sel;
        box(m, x - 82, 212, 164, 192, 20,
            active && m->dock < 0 ? BLUE
            : m->hover == i       ? 0xa9b9cf
                                  : 0x37404f);
        box(m, x - 79, 215, 158, 186, 17, m->hover == i ? 0x313b4d : 0x232936);
        volume(m, x, 292, &cards[i]);
        if (cards[i].firmware != FW_NATIVE) {
            text_at(m, x, 378, cards[i].firmware == FW_OVMF ? "O  /  UEFI" : "B  /  BIOS",
                    14, 150, 0xf7b955);
        } else if (cards[i].drive) {
            box(m,x-24,306,48,20,5,0xf7b955);
            text_at(m,x,316,"BIOS",14,46,0x232936);
            text_at(m,x,378,cards[i].path,14,150,0xf7b955);
        } else if (cards[i].usb) {
            box(m,x-22,377,44,18,5,0xff4f00);
            text_at(m,x,378,"USB",14,42,WHITE);
        }
        text_at(m, x, 356, cards[i].label, 14, 146, WHITE);
    }
    if (first)
        text_at(m, cx - 470, 290, "<", 22, 40, m->hover == PREV ? BLUE : WHITE);
    if (first + PAGE < card_count)
        text_at(m, cx + 470, 290, ">", 22, 40, m->hover == NEXT ? BLUE : WHITE);
    int x = card_x(m, m->sel);
    circle(m, x, 444, 20, m->hover == ARROW ? BLUE : WHITE);
    line(m, x, 434, x, 453, 0x1a2233);
    line(m, x - 8, 442, x, 434, 0x1a2233);
    line(m, x + 8, 442, x, 434, 0x1a2233);
    if (m->ctrl && cards[m->sel].firmware == FW_NATIVE) {
        box(m, x - 9, 454, 18, 2, 1, 0x1a2233);
        text_at(m, x, 470, "Set Default", 14, 160, WHITE);
    }
    box(m,cx-76,134,152,42,21,m->hover==REFRESH?0x404b60:0x252b35);
    text_at(m,cx,146,"Rescan  (R)",14,144,WHITE);
    BootCard *c = &cards[m->sel];
    if (c->id >= 0)
        snprintf(s, sizeof s, "Boot%04X    /    %s", c->id, c->path);
    else
        snprintf(s, sizeof s, "%s", c->path);
    text_at(m, cx, 505, c->label, 22, 940, WHITE);
    text_at(m, cx, 541, s, 14, 1000, MUTED);
    if (m->status[0]) {
        box(m, cx - 220, 586, 440, 36, 18, 0x293348);
        text_at(m, cx, 595, m->status, 14, 420, WHITE);
    } else if (m->countdown && seconds > 0) {
        box(m, cx - 250, 584, 500, 40, 20, BLUE);
        box(m, cx - 248, 586, 496, 36, 18, 0x21304a);
        snprintf(s, sizeof s, countdown_fmt, seconds);
        text_at(m, cx, 595, s, 14, 476, WHITE);
    }
    for (int i = 0; i < 4; i++) {
        x = cx + (2 * i - 3) * 84;
        unsigned fg = i == 1 && !(g_outer_os_ind_supp & 1) ? 0x768090 : WHITE;
        unsigned bg = m->dock == i ? 0x315fa8 : m->hover == DOCK + i ? 0x404b60 : 0x252b35;
        box(m, x - 76, 639, 152, 46, 23, bg);
        text_at(m, x + 12, 653, dock_label[i], 14, 108, fg);
        x -= 51;
        if (!i) {
            text_at(m, x, 652, ">_", 14, 28, fg);
        } else if (i == 1) {
            box(m, x - 8, 654, 16, 16, 4, fg);
            box(m, x - 6, 656, 12, 12, 2, bg);
            box(m, x - 3, 659, 6, 6, 1, fg);
        } else {
            circle(m, x, 662, 9, fg);
            circle(m, x, 662, 7, bg);
            box(m, x - 4, 652, 8, 6, 1, bg);
            if (i == 3)
                box(m, x - 1, 651, 2, 11, 1, fg);
            else {
                line(m, x + 3, 650, x + 3, 656, fg);
                line(m, x + 3, 656, x + 9, 656, fg);
            }
        }
    }
    text_at(m, cx, 724, picker_hint, 14, 980, MUTED);
}
static void compose(BootMenuCtx *m) {
    for (unsigned y = 0; y < m->h; y++)
        memcpy(m->vfb + y * m->pitch_px, m->back + y * m->w, m->w * 4);
    static const uint16_t mask[22] = {1,    3,    7,     15,    31,  63,  127, 255,  511,  1023, 2047,
                                      4095, 8191, 16383, 32767, 511, 927, 911, 1799, 1795, 3840, 1536};
    for (unsigned y = 0; y < 22 && m->my + y < m->h; y++)
        for (unsigned x = 0; x < 16 && m->mx + x < m->w; x++) {
            int b = 1 << x;
            if (!(mask[y] & b))
                continue;
            bool inner =
                y && y < 21 && (mask[y - 1] & mask[y + 1] & (mask[y] << 1) & (mask[y] >> 1) & b);
            m->vfb[(m->my + y) * m->pitch_px + m->mx + x] = inner ? 0 : 0xffffff;
        }
}
