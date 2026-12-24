/*
 * uefi_edk2_protocols.inc — Full UEFI 2.7 Protocol & Boot Services Suite
 * supporting official TianoCore EDK2 Full Profile UEFI Shell (shellx64.efi):
 *  - 16-color GOP-backed ConOut text console (80x25 & 128x48, cursor, scroll)
 *  - EFI_HII_DATABASE_PROTOCOL & EFI_HII_STRING_PROTOCOL (full SIBT parser)
 *  - EFI_UNICODE_COLLATION_PROTOCOL (v1 & v2, wildcard MetaiMatch)
 *  - EFI_DEVICE_PATH_{TO_TEXT,FROM_TEXT,UTILITIES}_PROTOCOL
 *  - EFI_PCI_ROOT_BRIDGE_IO_PROTOCOL (real guest PCI config access)
 *  - Nested BS->LoadImage / BS->StartImage / BS->UnloadImage / BS->Exit
 *  - Directory enumeration (SVC_FILE_READ on dirs) & relative path open
 */

/* ---- Helper: Guest Pool Allocation (reuses alloc_pages_internal) ---- */
static uint64_t uefi_pool_alloc(uint64_t bytes) {
    return uefi_pool_alloc_typed(4 /* EfiBootServicesData */, bytes);
}

static uint64_t uefi_alloc_handle(void) {
    static uint64_t next_h = 0x00180000ULL;
    uint64_t h = next_h;
    next_h += 0x10ULL;
    if (next_h >= 0x001F0000ULL) next_h = 0x00180000ULL;
    return h;
}

static size_t u16_len(const uint16_t *s, size_t max_chars) {
    if (!s) return 0;
    size_t n = 0;
    while (n < max_chars && s[n]) n++;
    return n;
}

static uint16_t u16_tolower(uint16_t c) {
    return (c >= 'A' && c <= 'Z') ? (uint16_t)(c + 32) : c;
}

static uint16_t u16_toupper(uint16_t c) {
    return (c >= 'a' && c <= 'z') ? (uint16_t)(c - 32) : c;
}

static void u16_to_ascii(const uint16_t *in, char *out, size_t cap) {
    if (!cap) return;
    size_t i = 0;
    if (in) {
        while (in[i] && i + 1 < cap) {
            uint16_t c = in[i];
            out[i] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
            i++;
        }
    }
    out[i] = '\0';
}

/* =========================================================================
 * 1. Graphical ConOut Terminal Renderer (16-color EFI Text Mode on g_vfb)
 * ========================================================================= */
#define CON_MAX_COLS 128
#define CON_MAX_ROWS 48

static const uint32_t g_efi_palette[16] = {
    0x000000, /* 0 Black */
    0x0000AA, /* 1 Blue */
    0x00AA00, /* 2 Green */
    0x00AAAA, /* 3 Cyan */
    0xAA0000, /* 4 Red */
    0xAA00AA, /* 5 Magenta */
    0xAA5500, /* 6 Brown */
    0xCCCCCC, /* 7 LightGray */
    0x555555, /* 8 DarkGray */
    0x5555FF, /* 9 LightBlue */
    0x55FF55, /* 10 LightGreen */
    0x55FFFF, /* 11 LightCyan */
    0xFF5555, /* 12 LightRed */
    0xFF55FF, /* 13 LightMagenta */
    0xFFFF55, /* 14 Yellow */
    0xFFFFFF  /* 15 White */
};

typedef struct {
    uint32_t mode;          /* 0 = 80x25, 1 = full (cols x rows) */
    uint32_t cols, rows;
    uint32_t ox, oy;        /* pixel origin on g_vfb */
    uint32_t cx, cy;        /* cursor col, row */
    uint8_t  attr;          /* low 4 = fg, bits 4..6 = bg */
    bool     cursor_vis;
    bool     active;        /* draw to g_vfb when true */
    uint64_t mode_gpa;      /* guest EFI_SIMPLE_TEXT_OUTPUT_MODE addr */
    uint8_t  cells_ch[CON_MAX_ROWS][CON_MAX_COLS];
    uint8_t  cells_at[CON_MAX_ROWS][CON_MAX_COLS];
} ConTerm;

static ConTerm g_con;

static uint32_t *con_fb_ptr(void) {
    if (!g_fb_w || !g_fb_h || !g_fb_pitch) return NULL;
    extern uint64_t g_bm_fb_pa;
    uintptr_t p = (uintptr_t)(g_fb_gpa == 0xFD000000ULL ? g_bm_fb_pa : g_fb_gpa);
    return p ? (uint32_t *)p : NULL;
}

static void con_sync_guest_mode(void) {
    if (!g_con.mode_gpa || !g_ram || !bm_span(g_con.mode_gpa, 24, g_ram_size)) return;
    int32_t *m = (int32_t *)(g_ram + g_con.mode_gpa);
    m[0] = 2; /* MaxMode: 0=80x25, 1=full */
    m[1] = (int32_t)g_con.mode;
    m[2] = (int32_t)g_con.attr;
    m[3] = (int32_t)g_con.cx;
    m[4] = (int32_t)g_con.cy;
    g_ram[g_con.mode_gpa + 20] = g_con.cursor_vis ? 1 : 0;
}

static void con_draw_cell(uint32_t col, uint32_t row, bool with_cursor) {
    if (!g_con.active || col >= g_con.cols || row >= g_con.rows) return;
    uint32_t *fb = con_fb_ptr();
    if (!fb) return;
    uint8_t ch = g_con.cells_ch[row][col];
    uint8_t at = g_con.cells_at[row][col];
    uint32_t fg = g_efi_palette[at & 0x0F];
    uint32_t bg = g_efi_palette[(at >> 4) & 0x07];
    uint32_t px = g_con.ox + col * 8U;
    uint32_t py = g_con.oy + row * 16U;
    if (px + 8U > g_fb_w || py + 16U > g_fb_h) return;
    const uint8_t *glyph = (ch >= 32 && ch < 127) ? mono[ch - 32] : mono[0];
    for (uint32_t r = 0; r < 16U; r++) {
        uint8_t bits = glyph[r];
        uint32_t *dst = fb + (py + r) * g_fb_pitch + px;
        bool cur_bar = with_cursor && (r >= 13U);
        for (uint32_t c = 0; c < 8U; c++) {
            bool on = (bits & (0x80U >> c)) != 0;
            if (cur_bar) dst[c] = fg;
            else dst[c] = on ? fg : bg;
        }
    }
}

static void con_erase_cursor(void) {
    if (g_con.cursor_vis && g_con.cx < g_con.cols && g_con.cy < g_con.rows)
        con_draw_cell(g_con.cx, g_con.cy, false);
}

static void con_draw_cursor(void) {
    if (g_con.cursor_vis && g_con.cx < g_con.cols && g_con.cy < g_con.rows)
        con_draw_cell(g_con.cx, g_con.cy, true);
}

static void con_clear_screen(void) {
    uint32_t bg = g_efi_palette[(g_con.attr >> 4) & 0x07];
    memset(g_con.cells_ch, ' ', sizeof(g_con.cells_ch));
    memset(g_con.cells_at, g_con.attr, sizeof(g_con.cells_at));
    g_con.cx = 0;
    g_con.cy = 0;
    if (g_con.active) {
        uint32_t *fb = con_fb_ptr();
        if (fb) {
            for (uint32_t y = 0; y < g_fb_h; y++) {
                uint32_t *row = fb + y * g_fb_pitch;
                for (uint32_t x = 0; x < g_fb_w; x++) row[x] = bg;
            }
        }
        con_draw_cursor();
    }
    con_sync_guest_mode();
}

static void con_apply_mode(uint32_t mode) {
    uint32_t full_c = g_fb_w ? (g_fb_w / 8U) : 80U;
    uint32_t full_r = g_fb_h ? (g_fb_h / 16U) : 25U;
    if (full_c > CON_MAX_COLS) full_c = CON_MAX_COLS;
    if (full_r > CON_MAX_ROWS) full_r = CON_MAX_ROWS;
    if (full_c < 80U) full_c = 80U;
    if (full_r < 25U) full_r = 25U;
    g_con.mode = (mode == 0) ? 0U : 1U;
    if (g_con.mode == 0) {
        g_con.cols = 80U;
        g_con.rows = 25U;
        g_con.ox = (g_fb_w > 80U * 8U) ? (g_fb_w - 80U * 8U) / 2U : 0U;
        g_con.oy = (g_fb_h > 25U * 16U) ? (g_fb_h - 25U * 16U) / 2U : 0U;
    } else {
        g_con.cols = full_c;
        g_con.rows = full_r;
        g_con.ox = (g_fb_w > full_c * 8U) ? (g_fb_w - full_c * 8U) / 2U : 0U;
        g_con.oy = (g_fb_h > full_r * 16U) ? (g_fb_h - full_r * 16U) / 2U : 0U;
    }
}

static void con_init(uint64_t mode_gpa, bool active, bool clear_now) {
    memset(&g_con, 0, sizeof(g_con));
    g_con.mode_gpa = mode_gpa;
    g_con.attr = 0x07; /* LightGray on Black */
    g_con.cursor_vis = clear_now;
    g_con.active = active;
    con_apply_mode(1); /* default full 128x48 */
    if (active && clear_now) con_clear_screen();
    else con_sync_guest_mode();
}

static void con_scroll_up(void) {
    if (g_con.rows <= 1) return;
    memmove(&g_con.cells_ch[0][0], &g_con.cells_ch[1][0],
            (size_t)(g_con.rows - 1U) * CON_MAX_COLS);
    memmove(&g_con.cells_at[0][0], &g_con.cells_at[1][0],
            (size_t)(g_con.rows - 1U) * CON_MAX_COLS);
    memset(&g_con.cells_ch[g_con.rows - 1U][0], ' ', g_con.cols);
    memset(&g_con.cells_at[g_con.rows - 1U][0], g_con.attr, g_con.cols);
    if (g_con.active) {
        uint32_t *fb = con_fb_ptr();
        if (fb) {
            uint32_t row_px = g_con.cols * 8U;
            uint32_t total_lines = (g_con.rows - 1U) * 16U;
            for (uint32_t y = 0; y < total_lines; y++) {
                memcpy(fb + (g_con.oy + y) * g_fb_pitch + g_con.ox,
                       fb + (g_con.oy + y + 16U) * g_fb_pitch + g_con.ox,
                       (size_t)row_px * 4U);
            }
            uint32_t bg = g_efi_palette[(g_con.attr >> 4) & 0x07];
            uint32_t last_y = g_con.oy + total_lines;
            for (uint32_t y = 0; y < 16U && last_y + y < g_fb_h; y++) {
                uint32_t *dst = fb + (last_y + y) * g_fb_pitch + g_con.ox;
                for (uint32_t x = 0; x < row_px; x++) dst[x] = bg;
            }
        }
    }
}

static char con_map_ucs2(uint16_t ch) {
    if (ch < 0x80) return (char)ch;
    /* Common Unicode box-drawing / block chars used by EDK2 Shell & edit */
    if (ch == 0x2500 || ch == 0x2550) return '-';
    if (ch == 0x2502 || ch == 0x2551) return '|';
    if (ch >= 0x250C && ch <= 0x256C) return '+';
    if (ch == 0x2588 || ch == 0x2592 || ch == 0x2593) return '#';
    if (ch == 0x2018 || ch == 0x2019) return '\'';
    if (ch == 0x201C || ch == 0x201D) return '"';
    if (ch == 0x2022) return '*';
    if (ch == 0x2191 || ch == 0x25B2) return '^';
    if (ch == 0x2193 || ch == 0x25BC) return 'v';
    if (ch == 0x2190 || ch == 0x25C0) return '<';
    if (ch == 0x2192 || ch == 0x25B6) return '>';
    return '?';
}

static void con_putc_u16(uint16_t u) {
    char c = con_map_ucs2(u);
    fb_console_putc(c);
    if (!g_con.active) return;
    con_erase_cursor();
    if (c == '\r') {
        g_con.cx = 0;
    } else if (c == '\n') {
        g_con.cy++;
        if (g_con.cy >= g_con.rows) {
            con_scroll_up();
            g_con.cy = g_con.rows - 1U;
        }
    } else if (c == '\b') {
        if (g_con.cx > 0) g_con.cx--;
    } else if (c == '\t') {
        uint32_t next = (g_con.cx + 8U) & ~7U;
        if (next >= g_con.cols) next = g_con.cols - 1U;
        while (g_con.cx < next) {
            g_con.cells_ch[g_con.cy][g_con.cx] = ' ';
            g_con.cells_at[g_con.cy][g_con.cx] = g_con.attr;
            con_draw_cell(g_con.cx, g_con.cy, false);
            g_con.cx++;
        }
    } else if ((unsigned char)c >= 0x20 && (unsigned char)c < 0x7F) {
        g_con.cells_ch[g_con.cy][g_con.cx] = (uint8_t)c;
        g_con.cells_at[g_con.cy][g_con.cx] = g_con.attr;
        con_draw_cell(g_con.cx, g_con.cy, false);
        g_con.cx++;
        if (g_con.cx >= g_con.cols) {
            g_con.cx = 0;
            g_con.cy++;
            if (g_con.cy >= g_con.rows) {
                con_scroll_up();
                g_con.cy = g_con.rows - 1U;
            }
        }
    }
    con_draw_cursor();
    con_sync_guest_mode();
}

/* =========================================================================
 * 2. EFI_HII_DATABASE_PROTOCOL & EFI_HII_STRING_PROTOCOL
 * ========================================================================= */
#define HII_MAX_LISTS 64

typedef struct {
    uint16_t  id;
    uint16_t *text; /* host malloc UCS-2 null-terminated */
    size_t    chars; /* excluding NUL */
} HiiStrEntry;

typedef struct {
    char         lang[32];
    HiiStrEntry *entries;
    size_t       count;
    size_t       cap;
    uint16_t     next_id;
} HiiLangTable;

typedef struct {
    bool          used;
    uint64_t      handle;        /* EFI_HII_HANDLE */
    uint64_t      driver_handle; /* DriverHandle passed to NewPackageList */
    XGuid         guid;          /* PackageListGuid */
    uint8_t      *raw_copy;      /* raw PackageList bytes for ExportPackageLists */
    uint32_t      raw_len;
    HiiLangTable *langs;
    size_t        lang_count;
} HiiPkgList;

static HiiPkgList g_hii_lists[HII_MAX_LISTS];
static uint64_t   g_hii_next_handle = 0x00190000ULL;

static void hii_free_list(HiiPkgList *pl) {
    if (!pl) return;
    for (size_t i = 0; i < pl->lang_count; i++) {
        for (size_t j = 0; j < pl->langs[i].count; j++)
            free(pl->langs[i].entries[j].text);
        free(pl->langs[i].entries);
    }
    free(pl->langs);
    free(pl->raw_copy);
    memset(pl, 0, sizeof(*pl));
}

static void hii_reset_all(void) {
    for (int i = 0; i < HII_MAX_LISTS; i++) {
        if (g_hii_lists[i].used) hii_free_list(&g_hii_lists[i]);
    }
    g_hii_next_handle = 0x00190000ULL;
}

static HiiPkgList *hii_find_list(uint64_t handle) {
    for (int i = 0; i < HII_MAX_LISTS; i++) {
        if (g_hii_lists[i].used && g_hii_lists[i].handle == handle)
            return &g_hii_lists[i];
    }
    return NULL;
}

static HiiLangTable *hii_find_or_add_lang(HiiPkgList *pl, const char *lang, bool create) {
    for (size_t i = 0; i < pl->lang_count; i++) {
        if (strcasecmp(pl->langs[i].lang, lang) == 0) return &pl->langs[i];
    }
    if (!create) return NULL;
    HiiLangTable *nl = (HiiLangTable *)realloc(pl->langs, (pl->lang_count + 1) * sizeof(HiiLangTable));
    if (!nl) return NULL;
    pl->langs = nl;
    HiiLangTable *lt = &pl->langs[pl->lang_count++];
    memset(lt, 0, sizeof(*lt));
    snprintf(lt->lang, sizeof(lt->lang), "%s", lang && lang[0] ? lang : "en-US");
    lt->next_id = 1;
    return lt;
}

static bool hii_set_str_entry(HiiLangTable *lt, uint16_t id, const uint16_t *u16, size_t chars) {
    if (!lt || !id) return false;
    for (size_t i = 0; i < lt->count; i++) {
        if (lt->entries[i].id == id) {
            uint16_t *buf = (uint16_t *)malloc((chars + 1) * 2);
            if (!buf) return false;
            if (chars) memcpy(buf, u16, chars * 2);
            buf[chars] = 0;
            free(lt->entries[i].text);
            lt->entries[i].text = buf;
            lt->entries[i].chars = chars;
            if (id >= lt->next_id) lt->next_id = (uint16_t)(id + 1);
            return true;
        }
    }
    if (lt->count == lt->cap) {
        size_t ncap = lt->cap ? lt->cap * 2 : 64;
        HiiStrEntry *ne = (HiiStrEntry *)realloc(lt->entries, ncap * sizeof(HiiStrEntry));
        if (!ne) return false;
        lt->entries = ne;
        lt->cap = ncap;
    }
    uint16_t *buf = (uint16_t *)malloc((chars + 1) * 2);
    if (!buf) return false;
    if (chars) memcpy(buf, u16, chars * 2);
    buf[chars] = 0;
    lt->entries[lt->count].id = id;
    lt->entries[lt->count].text = buf;
    lt->entries[lt->count].chars = chars;
    lt->count++;
    if (id >= lt->next_id) lt->next_id = (uint16_t)(id + 1);
    return true;
}

static const HiiStrEntry *hii_lookup_str(const HiiLangTable *lt, uint16_t id) {
    if (!lt || !id) return NULL;
    for (size_t i = 0; i < lt->count; i++) {
        if (lt->entries[i].id == id) return &lt->entries[i];
    }
    return NULL;
}

static void hii_parse_string_pkg(HiiPkgList *pl, const uint8_t *pkg, uint32_t plen) {
    if (plen < 52) return;
    uint32_t hdr_sz = 0, str_off = 0;
    memcpy(&hdr_sz, pkg + 4, 4);
    memcpy(&str_off, pkg + 8, 4);
    if (hdr_sz < 52 || str_off < hdr_sz || str_off >= plen) return;
    char lang[32];
    size_t lmax = hdr_sz - 46;
    if (lmax >= sizeof(lang)) lmax = sizeof(lang) - 1;
    memcpy(lang, pkg + 46, lmax);
    lang[lmax] = '\0';
    HiiLangTable *lt = hii_find_or_add_lang(pl, lang, true);
    if (!lt) return;

    uint32_t cur = str_off;
    uint16_t cur_id = 1;
    while (cur < plen) {
        uint8_t op = pkg[cur++];
        if (op == 0x00 /* SIBT_END */) break;
        if (op == 0x10 || op == 0x11 /* SCSU / SCSU_FONT */) {
            if (op == 0x11) { if (cur >= plen) break; cur++; }
            uint32_t start = cur;
            while (cur < plen && pkg[cur] != 0) cur++;
            size_t len = cur - start;
            uint16_t *tmp = (uint16_t *)malloc((len + 1) * 2);
            if (tmp) {
                for (size_t k = 0; k < len; k++) tmp[k] = pkg[start + k];
                tmp[len] = 0;
                hii_set_str_entry(lt, cur_id, tmp, len);
                free(tmp);
            }
            cur_id++;
            if (cur < plen) cur++;
        } else if (op == 0x12 || op == 0x13 /* STRINGS_SCSU / _FONT */) {
            if (op == 0x13) { if (cur >= plen) break; cur++; }
            if (cur + 2 > plen) break;
            uint16_t cnt = 0; memcpy(&cnt, pkg + cur, 2); cur += 2;
            for (uint16_t s = 0; s < cnt && cur < plen; s++) {
                uint32_t start = cur;
                while (cur < plen && pkg[cur] != 0) cur++;
                size_t len = cur - start;
                uint16_t *tmp = (uint16_t *)malloc((len + 1) * 2);
                if (tmp) {
                    for (size_t k = 0; k < len; k++) tmp[k] = pkg[start + k];
                    tmp[len] = 0;
                    hii_set_str_entry(lt, cur_id, tmp, len);
                    free(tmp);
                }
                cur_id++;
                if (cur < plen) cur++;
            }
        } else if (op == 0x14 || op == 0x15 /* UCS2 / UCS2_FONT */) {
            if (op == 0x15) { if (cur >= plen) break; cur++; }
            uint32_t start = cur;
            while (cur + 1 < plen && (pkg[cur] || pkg[cur + 1])) cur += 2;
            size_t chars = (cur - start) / 2;
            uint16_t *tmp = (uint16_t *)malloc((chars + 1) * 2);
            if (tmp) {
                if (chars) memcpy(tmp, pkg + start, chars * 2);
                tmp[chars] = 0;
                hii_set_str_entry(lt, cur_id, tmp, chars);
                free(tmp);
            }
            cur_id++;
            if (cur + 1 < plen) cur += 2;
        } else if (op == 0x16 || op == 0x17 /* STRINGS_UCS2 / _FONT */) {
            if (op == 0x17) { if (cur >= plen) break; cur++; }
            if (cur + 2 > plen) break;
            uint16_t cnt = 0; memcpy(&cnt, pkg + cur, 2); cur += 2;
            for (uint16_t s = 0; s < cnt && cur + 1 < plen; s++) {
                uint32_t start = cur;
                while (cur + 1 < plen && (pkg[cur] || pkg[cur + 1])) cur += 2;
                size_t chars = (cur - start) / 2;
                uint16_t *tmp = (uint16_t *)malloc((chars + 1) * 2);
                if (tmp) {
                    if (chars) memcpy(tmp, pkg + start, chars * 2);
                    tmp[chars] = 0;
                    hii_set_str_entry(lt, cur_id, tmp, chars);
                    free(tmp);
                }
                cur_id++;
                if (cur + 1 < plen) cur += 2;
            }
        } else if (op == 0x20 /* DUPLICATE */) {
            if (cur + 2 > plen) break;
            uint16_t dup_id = 0; memcpy(&dup_id, pkg + cur, 2); cur += 2;
            const HiiStrEntry *e = hii_lookup_str(lt, dup_id);
            if (e) hii_set_str_entry(lt, cur_id, e->text, e->chars);
            cur_id++;
        } else if (op == 0x21 /* SKIP2 */) {
            if (cur + 2 > plen) break;
            uint16_t sk = 0; memcpy(&sk, pkg + cur, 2); cur += 2;
            cur_id = (uint16_t)(cur_id + sk);
        } else if (op == 0x22 /* SKIP1 */) {
            if (cur >= plen) break;
            cur_id = (uint16_t)(cur_id + pkg[cur++]);
        } else if (op == 0x30 /* EXT1 */) {
            if (cur + 2 > plen) break;
            uint8_t l = pkg[cur + 1];
            cur += (uint32_t)l;
        } else if (op == 0x31 /* EXT2 */) {
            if (cur + 3 > plen) break;
            uint16_t l = 0; memcpy(&l, pkg + cur + 1, 2);
            cur += (uint32_t)l;
        } else if (op == 0x32 /* EXT4 */) {
            if (cur + 5 > plen) break;
            uint32_t l = 0; memcpy(&l, pkg + cur + 1, 4);
            cur += l;
        } else if (op == 0x40 /* FONT */) {
            if (cur + 7 > plen) break;
            cur += 7;
            while (cur + 1 < plen && (pkg[cur] || pkg[cur + 1])) cur += 2;
            if (cur + 1 < plen) cur += 2;
        } else {
            break;
        }
    }
}

static bool hii_parse_pkg_list(HiiPkgList *pl, const uint8_t *buf, uint32_t total_len) {
    if (total_len < 20) return false;
    memcpy(&pl->guid, buf, 16);
    pl->raw_copy = (uint8_t *)malloc(total_len);
    if (pl->raw_copy) {
        memcpy(pl->raw_copy, buf, total_len);
        pl->raw_len = total_len;
    }
    uint32_t off = 20; /* sizeof(EFI_HII_PACKAGE_LIST_HEADER) */
    while (off + 4 <= total_len) {
        uint32_t hdr = 0;
        memcpy(&hdr, buf + off, 4);
        uint32_t plen = hdr & 0x00FFFFFFU;
        uint8_t  ptype = (uint8_t)(hdr >> 24);
        if (ptype == 0xDF /* EFI_HII_PACKAGE_END */ || plen < 4) break;
        if (off + plen > total_len) break;
        if (ptype == 0x04 /* EFI_HII_PACKAGE_STRINGS */) {
            hii_parse_string_pkg(pl, buf + off, plen);
        }
        off += plen;
    }
    return true;
}

/* =========================================================================
 * 3. EFI_UNICODE_COLLATION_PROTOCOL (Wildcard MetaiMatch & Case Ops)
 * ========================================================================= */
static bool u16_metai_match(const uint16_t *str, const uint16_t *pat) {
    while (*pat) {
        uint16_t p = *pat;
        if (p == '*') {
            while (*pat == '*') pat++;
            if (!*pat) return true;
            for (const uint16_t *s = str; ; s++) {
                if (u16_metai_match(s, pat)) return true;
                if (!*s) return false;
            }
        } else if (p == '?') {
            if (!*str) return false;
            str++; pat++;
        } else if (p == '[') {
            if (!*str) return false;
            uint16_t sc = u16_toupper(*str);
            pat++;
            bool matched = false;
            while (*pat && *pat != ']') {
                uint16_t lo = u16_toupper(*pat++);
                if (*pat == '-' && pat[1] && pat[1] != ']') {
                    pat++;
                    uint16_t hi = u16_toupper(*pat++);
                    if (sc >= lo && sc <= hi) matched = true;
                } else {
                    if (sc == lo) matched = true;
                }
            }
            if (*pat == ']') pat++;
            if (!matched) return false;
            str++;
        } else {
            if (!*str || u16_toupper(*str) != u16_toupper(p)) return false;
            str++; pat++;
        }
    }
    return *str == 0;
}

/* =========================================================================
 * 4. EFI_DEVICE_PATH_{UTILITIES,TO_TEXT,FROM_TEXT}_PROTOCOL
 * ========================================================================= */
static uint64_t dp_size_bytes(uint64_t dp_gpa) {
    if (!dp_gpa || !bm_span(dp_gpa, 4, g_ram_size)) return 0;
    uint64_t off = 0;
    while (off < 65536ULL && bm_span(dp_gpa + off, 4, g_ram_size)) {
        uint8_t type = g_ram[dp_gpa + off];
        uint8_t sub  = g_ram[dp_gpa + off + 1];
        uint16_t len = *(const uint16_t *)(g_ram + dp_gpa + off + 2);
        if (len < 4 || !bm_span(dp_gpa + off, len, g_ram_size)) return 0;
        off += len;
        if (type == 0x7F && sub == 0xFF) return off;
    }
    return 0;
}

static uint64_t dp_duplicate(uint64_t dp_gpa) {
    uint64_t sz = dp_size_bytes(dp_gpa);
    if (!sz) return 0;
    uint64_t dst = uefi_pool_alloc(sz);
    if (!dst) return 0;
    memcpy(g_ram + dst, g_ram + dp_gpa, (size_t)sz);
    return dst;
}

static void dp_append_str(char *out, size_t cap, size_t *pos, const char *s) {
    while (*s && *pos + 1 < cap) out[(*pos)++] = *s++;
    out[*pos] = '\0';
}

static void dp_format_node(const uint8_t *n, uint16_t len, char *out, size_t cap, size_t *pos) {
    uint8_t type = n[0], sub = n[1];
    char tmp[160];
    if (type == 0x01 && sub == 0x01 && len >= 6) {
        snprintf(tmp, sizeof(tmp), "Pci(0x%X,0x%X)", n[5], n[4]);
        dp_append_str(out, cap, pos, tmp);
    } else if (type == 0x02 && sub == 0x01 && len >= 12) {
        uint32_t hid = 0, uid = 0;
        memcpy(&hid, n + 4, 4); memcpy(&uid, n + 8, 4);
        if (hid == 0x0A0341D0U) snprintf(tmp, sizeof(tmp), "PciRoot(0x%X)", uid);
        else snprintf(tmp, sizeof(tmp), "Acpi(0x%08X,0x%X)", hid, uid);
        dp_append_str(out, cap, pos, tmp);
    } else if (type == 0x03 && sub == 18 && len >= 10) {
        uint16_t port = 0, pmp = 0, lun = 0;
        memcpy(&port, n + 4, 2); memcpy(&pmp, n + 6, 2); memcpy(&lun, n + 8, 2);
        snprintf(tmp, sizeof(tmp), "Sata(0x%X,0x%X,0x%X)", port, pmp, lun);
        dp_append_str(out, cap, pos, tmp);
    } else if (type == 0x04 && sub == 0x01 && len >= 42) {
        uint32_t pnum = 0; uint64_t lba = 0, sz = 0;
        memcpy(&pnum, n + 4, 4); memcpy(&lba, n + 8, 8); memcpy(&sz, n + 16, 8);
        if (n[41] == 2) {
            uint32_t g1 = 0; uint16_t g2 = 0, g3 = 0;
            memcpy(&g1, n + 24, 4); memcpy(&g2, n + 28, 2); memcpy(&g3, n + 30, 2);
            snprintf(tmp, sizeof(tmp), "HD(%u,GPT,%08X-%04X-%04X-%02X%02X-%02X%02X%02X%02X%02X%02X,0x%llX,0x%llX)",
                     pnum, g1, g2, g3, n[32], n[33], n[34], n[35], n[36], n[37], n[38], n[39],
                     (unsigned long long)lba, (unsigned long long)sz);
        } else {
            uint32_t sig = 0; memcpy(&sig, n + 24, 4);
            snprintf(tmp, sizeof(tmp), "HD(%u,MBR,0x%08X,0x%llX,0x%llX)",
                     pnum, sig, (unsigned long long)lba, (unsigned long long)sz);
        }
        dp_append_str(out, cap, pos, tmp);
    } else if (type == 0x04 && sub == 0x04 && len > 4) {
        for (uint16_t k = 4; k + 1 < len; k += 2) {
            uint16_t ch = (uint16_t)(n[k] | ((uint16_t)n[k + 1] << 8));
            if (!ch) break;
            if (*pos + 1 < cap) out[(*pos)++] = (ch < 0x80) ? (char)ch : '?';
        }
        out[*pos] = '\0';
    } else {
        snprintf(tmp, sizeof(tmp), "Path(%u,%u)", type, sub);
        dp_append_str(out, cap, pos, tmp);
    }
}

static uint64_t dp_to_text_pool(uint64_t dp_gpa, bool single_node) {
    if (!dp_gpa || !bm_span(dp_gpa, 4, g_ram_size)) return 0;
    char text[512];
    size_t pos = 0;
    text[0] = '\0';
    uint64_t off = 0;
    bool first = true;
    while (off < 65536ULL && bm_span(dp_gpa + off, 4, g_ram_size)) {
        const uint8_t *n = g_ram + dp_gpa + off;
        uint8_t type = n[0];
        uint16_t len = *(const uint16_t *)(n + 2);
        if (len < 4 || !bm_span(dp_gpa + off, len, g_ram_size)) break;
        if (type == 0x7F) break;
        if (!first) dp_append_str(text, sizeof(text), &pos, "/");
        first = false;
        dp_format_node(n, len, text, sizeof(text), &pos);
        if (single_node) break;
        off += len;
    }
    uint64_t out = uefi_pool_alloc((pos + 1) * 2);
    if (!out) return 0;
    write_u16_str(out, text);
    return out;
}

static uint64_t dp_from_text_pool(uint64_t text_gpa, bool single_node) {
    if (!text_gpa || !bm_span(text_gpa, 2, g_ram_size)) return 0;
    char asc[256];
    u16_to_ascii((const uint16_t *)(g_ram + text_gpa), asc, sizeof(asc));
    /* Build FilePath media node for simple text paths (or Pci/PciRoot/Sata) */
    uint8_t buf[512];
    size_t blen = 0;
    char *p = asc;
    while (*p) {
        char *slash = single_node ? NULL : strchr(p, '/');
        if (slash) *slash = '\0';
        unsigned a = 0, b = 0, c = 0;
        if (sscanf(p, "PciRoot(%x)", &a) == 1 && blen + 12 <= sizeof(buf) - 4) {
            buf[blen+0] = 2; buf[blen+1] = 1; buf[blen+2] = 12; buf[blen+3] = 0;
            uint32_t hid = 0x0A0341D0U, uid = a;
            memcpy(buf + blen + 4, &hid, 4); memcpy(buf + blen + 8, &uid, 4);
            blen += 12;
        } else if (sscanf(p, "Pci(%x,%x)", &a, &b) == 2 && blen + 6 <= sizeof(buf) - 4) {
            buf[blen+0] = 1; buf[blen+1] = 1; buf[blen+2] = 6; buf[blen+3] = 0;
            buf[blen+4] = (uint8_t)b; buf[blen+5] = (uint8_t)a;
            blen += 6;
        } else if (sscanf(p, "Sata(%x,%x,%x)", &a, &b, &c) == 3 && blen + 10 <= sizeof(buf) - 4) {
            buf[blen+0] = 3; buf[blen+1] = 18; buf[blen+2] = 10; buf[blen+3] = 0;
            uint16_t pa = (uint16_t)a, pb = (uint16_t)b, pc = (uint16_t)c;
            memcpy(buf + blen + 4, &pa, 2); memcpy(buf + blen + 6, &pb, 2); memcpy(buf + blen + 8, &pc, 2);
            blen += 10;
        } else {
            size_t sl = strlen(p);
            uint16_t nlen = (uint16_t)(4 + (sl + 1) * 2);
            if (blen + nlen <= sizeof(buf) - 4) {
                buf[blen+0] = 4; buf[blen+1] = 4;
                memcpy(buf + blen + 2, &nlen, 2);
                for (size_t k = 0; k <= sl; k++) {
                    buf[blen + 4 + k*2] = (uint8_t)p[k];
                    buf[blen + 4 + k*2 + 1] = 0;
                }
                blen += nlen;
            }
        }
        if (!slash) break;
        p = slash + 1;
    }
    if (!single_node) {
        buf[blen+0] = 0x7F; buf[blen+1] = 0xFF; buf[blen+2] = 4; buf[blen+3] = 0;
        blen += 4;
    }
    uint64_t out = uefi_pool_alloc(blen);
    if (!out) return 0;
    memcpy(g_ram + out, buf, blen);
    return out;
}

#include "uefi_dyn_fs.inc"

/* =========================================================================
 * 5. Nested Image Loader & Execution Stack (LoadImage / StartImage / Exit)
 * ========================================================================= */
#define MAX_LOADED_CHILDREN 16
#define MAX_IMG_DEPTH       8

typedef struct {
    bool     used;
    uint64_t handle;
    uint64_t base;
    uint64_t size;
    uint64_t entry;
    uint64_t li_gpa;
} LoadedChild;

typedef struct {
    uint64_t child_handle;
    uint64_t saved_x[16];     /* x[3]=RBX, x[5]=RBP, x[6]=RSI, x[7]=RDI, x[12..15]=R12..R15 */
    uint64_t parent_ret_rip;
    uint64_t parent_rsp;
    uint64_t exit_sz_gpa;
    uint64_t exit_data_gpa;
} ImgCallFrame;

static LoadedChild  g_children[MAX_LOADED_CHILDREN];
static ImgCallFrame g_img_stack[MAX_IMG_DEPTH];
static int          g_img_depth = 0;

static LoadedChild *find_child(uint64_t handle) {
    for (int i = 0; i < MAX_LOADED_CHILDREN; i++) {
        if (g_children[i].used && g_children[i].handle == handle)
            return &g_children[i];
    }
    return NULL;
}

static bool extract_filepath_from_dp(uint64_t dp_gpa, char *out, size_t cap) {
    out[0] = '\0';
    if (!dp_gpa || !bm_span(dp_gpa, 4, g_ram_size)) return false;
    uint64_t off = 0;
    char raw[256];
    size_t rpos = 0;
    raw[0] = '\0';
    while (off < 4096ULL && bm_span(dp_gpa + off, 4, g_ram_size)) {
        const uint8_t *n = g_ram + dp_gpa + off;
        uint8_t type = n[0], sub = n[1];
        uint16_t len = *(const uint16_t *)(n + 2);
        if (len < 4 || !bm_span(dp_gpa + off, len, g_ram_size)) break;
        if (type == 0x7F && sub == 0xFF) break;
        if (type == 0x04 && sub == 0x04 && len > 4) {
            if (rpos && raw[rpos - 1] != '/' && rpos + 1 < sizeof(raw)) raw[rpos++] = '/';
            for (uint16_t k = 4; k + 1 < len && rpos + 1 < sizeof(raw); k += 2) {
                uint16_t ch = (uint16_t)(n[k] | ((uint16_t)n[k + 1] << 8));
                if (!ch) break;
                char c = (ch < 0x80) ? (char)ch : '?';
                if (c == '\\') c = '/';
                if (c >= 'A' && c <= 'Z') c = (char)(c + 32);
                if (rpos == 0 && c == '/') continue;
                raw[rpos++] = c;
            }
            raw[rpos] = '\0';
        }
        off += len;
    }
    while (rpos > 0 && raw[rpos - 1] == '/') raw[--rpos] = '\0';
    snprintf(out, cap, "%s", raw);
    return rpos > 0;
}

static uint64_t uefi_load_child_image(uint64_t parent_h, uint64_t dp_gpa,
                                      uint64_t src_buf, uint64_t src_sz,
                                      uint64_t *handle_out) {
    const uint8_t *data = NULL;
    uint8_t *dyn_owned = NULL;
    uint64_t sz = 0;
    char norm[160] = {0};
    if (src_buf && src_sz >= 0x100 && bm_span(src_buf, src_sz, g_ram_size)) {
        data = g_ram + src_buf;
        sz = src_sz;
    } else if (dp_gpa && extract_filepath_from_dp(dp_gpa, norm, sizeof(norm))) {
        /* First check if dp_gpa targets a mounted DynFs (El Torito / MBR / GPT FAT child) */
        uint64_t req_sz = dp_size_bytes(dp_gpa);
        int matched_dfi = -1;
        uint64_t best_pre = 0;
        for (int i = 0; i < MAX_DYN_FS; i++) {
            if (!g_dyn_fs[i].used || !g_dyn_fs[i].dp_gpa) continue;
            uint64_t hsz = dp_size_bytes(g_dyn_fs[i].dp_gpa);
            if (hsz < 4 || hsz > req_sz) continue;
            uint64_t pre = hsz - 4ULL;
            if (pre >= best_pre && (!pre || memcmp(g_ram + dp_gpa, g_ram + g_dyn_fs[i].dp_gpa, (size_t)pre) == 0)) {
                best_pre = pre;
                matched_dfi = i;
            }
        }
        if (matched_dfi >= 0) {
            if (dyn_fs_read_whole_file(matched_dfi, norm, &dyn_owned, &sz) == XEFI_SUCCESS) {
                data = dyn_owned;
            }
        } else {
            bool is_dir = false;
            int idx = find_ram_file(norm, &is_dir);
            if (idx >= 0 && !is_dir) {
                data = g_files[idx].data;
                sz = g_files[idx].size;
            }
        }
    }
    if (!data || !x64_header(data, sz)) { free(dyn_owned); return XEFI_LOAD_ERROR; }
    uint32_t pe_off = *(const uint32_t *)(data + 0x3C);
    uint32_t img_size = *(const uint32_t *)(data + pe_off + 24 + 56);
    uint64_t pages = ((uint64_t)img_size + 4095ULL) >> 12;
    if (!pages) { free(dyn_owned); return XEFI_LOAD_ERROR; }
    uint64_t base = 0;
    if (alloc_pages_internal(0, 1 /* EfiLoaderCode */, pages, &base) != XEFI_SUCCESS) {
        free(dyn_owned); return XEFI_OUT_OF_RESOURCES;
    }
    uint64_t entry = 0, loaded_sz = 0;
    if (!load_pe32plus_x64(data, sz, base, &entry, &loaded_sz)) {
        free(dyn_owned); return XEFI_LOAD_ERROR;
    }
    free(dyn_owned);

    int slot = -1;
    for (int i = 0; i < MAX_LOADED_CHILDREN; i++) {
        if (!g_children[i].used) { slot = i; break; }
    }
    if (slot < 0) return XEFI_OUT_OF_RESOURCES;

    uint64_t ch = uefi_alloc_handle();
    uint64_t li = uefi_pool_alloc(0x60);
    if (!li) return XEFI_OUT_OF_RESOURCES;
    uint64_t dp_dup = dp_gpa ? dp_duplicate(dp_gpa) : 0;

    /* Match DeviceHandle via longest DevicePath prefix (SimpleFS preferred, then BlockIO) */
    uint64_t dev_h = H_FS;
    uint64_t rel_fp_gpa = dp_dup;
    if (dp_dup) {
        uint64_t req_sz = dp_size_bytes(dp_dup);
        uint64_t best_h = 0, best_len = 0;
        for (int pass = 0; pass < 2 && !best_h; pass++) {
            const XGuid *want = (pass == 0) ? &G_SIMPLE_FS : &G_BLOCK_IO;
            for (int i = 0; i < g_proto_cnt; i++) {
                if (!guid_eq(&g_protos[i].guid, want)) continue;
                uint64_t hdp = find_proto(g_protos[i].handle, &G_DEVICE_PATH);
                if (!hdp) continue;
                uint64_t hsz = dp_size_bytes(hdp);
                if (hsz < 4 || hsz > req_sz) continue;
                uint64_t pre = hsz - 4ULL;
                if (pre >= best_len && (!pre || memcmp(g_ram + dp_dup, g_ram + hdp, (size_t)pre) == 0)) {
                    best_len = pre;
                    best_h = g_protos[i].handle;
                }
            }
        }
        if (best_h) {
            dev_h = best_h;
            if (best_len < req_sz) {
                uint64_t rem = dp_duplicate(dp_dup + best_len);
                if (rem) rel_fp_gpa = rem;
            }
        }
    }

    *(uint32_t *)(g_ram + li + 0x00) = 0x1000;
    *(uint64_t *)(g_ram + li + 0x08) = parent_h;
    *(uint64_t *)(g_ram + li + 0x10) = g_st_gpa;
    *(uint64_t *)(g_ram + li + 0x18) = dev_h;
    *(uint64_t *)(g_ram + li + 0x20) = rel_fp_gpa;
    *(uint64_t *)(g_ram + li + 0x40) = base;
    *(uint64_t *)(g_ram + li + 0x48) = loaded_sz;
    *(uint32_t *)(g_ram + li + 0x50) = 1;
    *(uint32_t *)(g_ram + li + 0x54) = 2;
    *(uint64_t *)(g_ram + li + 0x58) = stub_addr(SVC_IMG_UNLOAD);

    register_proto(ch, &G_LOADED_IMAGE, li);
    if (dp_dup) {
        register_proto(ch, &G_LOADED_IMAGE_DP, dp_dup);
        register_proto(ch, &G_DEVICE_PATH, dp_dup);
    }

    g_children[slot] = (LoadedChild){true, ch, base, loaded_sz, entry, li};
    *handle_out = ch;
    fprintf(stderr, "[UEFI-X64] LoadImage handle=0x%llx base=0x%llx entry=0x%llx sz=%llu (%s)\n",
            (unsigned long long)ch, (unsigned long long)base, (unsigned long long)entry,
            (unsigned long long)loaded_sz, norm[0] ? norm : "buffer");
    return XEFI_SUCCESS;
}

static uint64_t uefi_start_child_image(EngineCtx *ctx, uint64_t child_h,
                                       uint64_t exit_sz_gpa, uint64_t exit_data_gpa) {
    LoadedChild *ch = find_child(child_h);
    if (!ch) return XEFI_INVALID_PARAMETER;
    if (g_img_depth >= MAX_IMG_DEPTH) return XEFI_OUT_OF_RESOURCES;
    if (!bm_span(ctx->x[4], 8, g_ram_size)) return XEFI_DEVICE_ERROR;

    /* Allocate 128 KiB stack for the child image */
    uint64_t stk_base = uefi_pool_alloc(128ULL * 1024ULL);
    if (!stk_base) return XEFI_OUT_OF_RESOURCES;

    ImgCallFrame *fr = &g_img_stack[g_img_depth++];
    fr->child_handle = child_h;
    for (int i = 0; i < 16; i++) fr->saved_x[i] = ctx->x[i];
    fr->parent_ret_rip = *(const uint64_t *)(g_ram + ctx->x[4]);
    fr->parent_rsp = ctx->x[4] + 8ULL;
    fr->exit_sz_gpa = exit_sz_gpa;
    fr->exit_data_gpa = exit_data_gpa;

    /* MS x64 ABI: entry sees RSP % 16 == 8 with return addr at [RSP] */
    uint64_t child_rsp = (stk_base + 128ULL * 1024ULL - 0x40ULL) & ~0xFULL;
    child_rsp -= 8ULL; /* now child_rsp % 16 == 8 */
    *(uint64_t *)(g_ram + child_rsp) = stub_addr(SVC_CHILD_RETURN);
    /* Push child->entry below child_rsp so stub's `ret` pops it into RIP and leaves RSP=child_rsp */
    *(uint64_t *)(g_ram + child_rsp - 8ULL) = ch->entry;
    ctx->x[4] = child_rsp - 8ULL;
    ctx->x[1] = child_h;  /* RCX = ImageHandle */
    ctx->x[2] = g_st_gpa; /* RDX = SystemTable */
    return XEFI_SUCCESS;
}

static bool uefi_return_from_child(EngineCtx *ctx, uint64_t status,
                                   uint64_t exit_data_sz, uint64_t exit_data) {
    if (g_img_depth <= 0) return false;
    ImgCallFrame *fr = &g_img_stack[--g_img_depth];
    /* Restore callee-saved registers */
    ctx->x[3]  = fr->saved_x[3];  /* RBX */
    ctx->x[5]  = fr->saved_x[5];  /* RBP */
    ctx->x[6]  = fr->saved_x[6];  /* RSI */
    ctx->x[7]  = fr->saved_x[7];  /* RDI */
    ctx->x[12] = fr->saved_x[12]; /* R12 */
    ctx->x[13] = fr->saved_x[13]; /* R13 */
    ctx->x[14] = fr->saved_x[14]; /* R14 */
    ctx->x[15] = fr->saved_x[15]; /* R15 */
    if (fr->exit_sz_gpa && bm_span(fr->exit_sz_gpa, 8, g_ram_size))
        *(uint64_t *)(g_ram + fr->exit_sz_gpa) = exit_data_sz;
    if (fr->exit_data_gpa && bm_span(fr->exit_data_gpa, 8, g_ram_size))
        *(uint64_t *)(g_ram + fr->exit_data_gpa) = exit_data;
    /* Place parent return RIP at parent_rsp - 8 so stub's `ret` resumes parent */
    uint64_t rsp_slot = fr->parent_rsp - 8ULL;
    if (bm_span(rsp_slot, 8, g_ram_size)) {
        *(uint64_t *)(g_ram + rsp_slot) = fr->parent_ret_rip;
        ctx->x[4] = rsp_slot;
    }
    ctx->x[0] = status;
    fprintf(stderr, "[UEFI-X64] Child image 0x%llx returned status=0x%llx -> resuming parent\n",
            (unsigned long long)fr->child_handle, (unsigned long long)status);
    return true;
}

/* =========================================================================
 * 6. Relative Path Normalization & Directory Entry Enumeration
 * ========================================================================= */
static void combine_rel_path(const char *base_dir, const char *rel_raw, bool is_abs, char *out, size_t cap) {
    char tmp[256];
    if (is_abs || !base_dir || !base_dir[0])
        snprintf(tmp, sizeof(tmp), "%s", rel_raw);
    else if (!rel_raw[0])
        snprintf(tmp, sizeof(tmp), "%s", base_dir);
    else
        snprintf(tmp, sizeof(tmp), "%s/%s", base_dir, rel_raw);

    /* Resolve '.' and '..' components */
    char *segs[32];
    int nseg = 0;
    char *p = tmp;
    while (*p) {
        while (*p == '/') p++;
        if (!*p) break;
        char *start = p;
        while (*p && *p != '/') p++;
        if (*p) *p++ = '\0';
        if (strcmp(start, ".") == 0) continue;
        if (strcmp(start, "..") == 0) {
            if (nseg > 0) nseg--;
            continue;
        }
        if (nseg < 32) segs[nseg++] = start;
    }
    size_t pos = 0;
    out[0] = '\0';
    for (int i = 0; i < nseg; i++) {
        if (i && pos + 1 < cap) out[pos++] = '/';
        for (const char *s = segs[i]; *s && pos + 1 < cap; s++) out[pos++] = *s;
    }
    out[pos] = '\0';
}

static uint64_t dir_read_next_entry(OpenFile *f, uint64_t *bsz, uint64_t buf_gpa) {
    /* Enumerate unique immediate children of f->dir_path in g_files[] */
    char full_prefix[180];
    if (g_fs_prefix[0]) {
        if (f->dir_path[0]) snprintf(full_prefix, sizeof(full_prefix), "%s%s/", g_fs_prefix, f->dir_path);
        else snprintf(full_prefix, sizeof(full_prefix), "%s", g_fs_prefix);
    } else {
        if (f->dir_path[0]) snprintf(full_prefix, sizeof(full_prefix), "%s/", f->dir_path);
        else full_prefix[0] = '\0';
    }
    size_t plen = strlen(full_prefix);

    /* Collect unique immediate child names up to cursor */
    char seen[128][96];
    bool seen_dir[128];
    uint64_t seen_sz[128];
    int nseen = 0;

    for (int i = 0; i < g_file_count && nseen < 128; i++) {
        const char *p = g_files[i].path;
        if (plen) {
            if (strncmp(p, full_prefix, plen) != 0) continue;
            p += plen;
        } else {
            /* Exclude cdrom/ and disk<k>/ prefixes from root of primary ESP */
            if (!strncmp(p, "cdrom/", 6) ||
                (!strncmp(p, "disk", 4) && p[4] >= '0' && p[4] <= '9' && p[5] == '/'))
                continue;
        }
        if (!*p) continue;
        const char *sl = strchr(p, '/');
        bool is_d = (sl != NULL);
        size_t nlen = is_d ? (size_t)(sl - p) : strlen(p);
        if (nlen == 0 || nlen >= sizeof(seen[0])) continue;
        char name[96];
        memcpy(name, p, nlen);
        name[nlen] = '\0';
        bool dup = false;
        for (int j = 0; j < nseen; j++) {
            if (strcmp(seen[j], name) == 0) { dup = true; break; }
        }
        if (dup) continue;
        memcpy(seen[nseen], name, nlen + 1);
        seen_dir[nseen] = is_d;
        seen_sz[nseen] = is_d ? 0 : g_files[i].size;
        nseen++;
    }

    if (f->pos >= (uint64_t)nseen) {
        *bsz = 0;
        return XEFI_SUCCESS;
    }
    int idx = (int)f->pos;
    uint64_t need = 80ULL + (strlen(seen[idx]) + 1ULL) * 2ULL;
    if (*bsz < need) {
        *bsz = need;
        return XEFI_BUFFER_TOO_SMALL;
    }
    if (!bm_span(buf_gpa, need, g_ram_size)) return XEFI_INVALID_PARAMETER;
    uint8_t *info = g_ram + buf_gpa;
    memset(info, 0, (size_t)need);
    *(uint64_t *)(info + 0) = need;
    *(uint64_t *)(info + 8) = seen_sz[idx];
    *(uint64_t *)(info + 16) = (seen_sz[idx] + 4095ULL) & ~4095ULL;
    *(uint16_t *)(info + 24) = 2026; info[26] = 12; info[27] = 24;
    *(uint16_t *)(info + 40) = 2026; info[42] = 12; info[43] = 24;
    *(uint16_t *)(info + 56) = 2026; info[58] = 12; info[59] = 24;
    *(uint64_t *)(info + 72) = seen_dir[idx] ? 0x10ULL : 0x20ULL;
    write_u16_str(buf_gpa + 80, seen[idx]);
    *bsz = need;
    f->pos++;
    return XEFI_SUCCESS;
}

/* =========================================================================
 * 7. Protocol Registration & Service Dispatch for EDK2 Shell 2.2
 * ========================================================================= */
static uint64_t g_pci_cfg_end_gpa = 0;

static void register_edk2_shell_protocols(void) {
    /* 1. Unicode Collation 2 & 1 */
    uint64_t lang2 = data_alloc(16, 8);
    strcpy((char *)(g_ram + lang2), "en-US;en");
    uint64_t uc2 = data_alloc(56, 8);
    uint64_t *u2 = (uint64_t *)(g_ram + uc2);
    u2[0] = stub_addr(SVC_UC_STRICOLL);
    u2[1] = stub_addr(SVC_UC_METAIMATCH);
    u2[2] = stub_addr(SVC_UC_STRLWR);
    u2[3] = stub_addr(SVC_UC_STRUPR);
    u2[4] = stub_addr(SVC_UC_FAT_TO_STR);
    u2[5] = stub_addr(SVC_UC_STR_TO_FAT);
    u2[6] = lang2;
    register_proto(H_EDK2, &G_UNICODE_COLL2, uc2);

    uint64_t lang1 = data_alloc(16, 8);
    strcpy((char *)(g_ram + lang1), "eng");
    uint64_t uc1 = data_alloc(56, 8);
    uint64_t *u1 = (uint64_t *)(g_ram + uc1);
    for (int i = 0; i < 6; i++) u1[i] = u2[i];
    u1[6] = lang1;
    register_proto(H_EDK2, &G_UNICODE_COLL1, uc1);

    /* 2. HII Database Protocol (11 functions) */
    uint64_t hiidb = data_alloc(88, 8);
    uint64_t *hd = (uint64_t *)(g_ram + hiidb);
    hd[0]  = stub_addr(SVC_HII_NEW_PKG_LIST);
    hd[1]  = stub_addr(SVC_HII_REM_PKG_LIST);
    hd[2]  = stub_addr(SVC_HII_UPD_PKG_LIST);
    hd[3]  = stub_addr(SVC_HII_LIST_PKG_LISTS);
    hd[4]  = stub_addr(SVC_HII_EXP_PKG_LISTS);
    hd[5]  = stub_addr(SVC_HII_REG_NOTIFY);
    hd[6]  = stub_addr(SVC_HII_UNREG_NOTIFY);
    hd[7]  = stub_addr(SVC_HII_FIND_KBD);
    hd[8]  = stub_addr(SVC_HII_GET_KBD);
    hd[9]  = stub_addr(SVC_HII_SET_KBD);
    hd[10] = stub_addr(SVC_HII_GET_PKG_HANDLE);
    register_proto(H_EDK2, &G_HII_DATABASE, hiidb);

    /* 3. HII String Protocol (5 functions) */
    uint64_t hiistr = data_alloc(40, 8);
    uint64_t *hs = (uint64_t *)(g_ram + hiistr);
    hs[0] = stub_addr(SVC_HIIS_NEW_STR);
    hs[1] = stub_addr(SVC_HIIS_GET_STR);
    hs[2] = stub_addr(SVC_HIIS_SET_STR);
    hs[3] = stub_addr(SVC_HIIS_GET_LANGS);
    hs[4] = stub_addr(SVC_HIIS_GET_SEC_LANGS);
    register_proto(H_EDK2, &G_HII_STRING, hiistr);

    /* 4. DevicePathToText / DevicePathFromText / DevicePathUtilities */
    uint64_t d2t = data_alloc(16, 8);
    ((uint64_t *)(g_ram + d2t))[0] = stub_addr(SVC_DP_NODE_TO_TEXT);
    ((uint64_t *)(g_ram + d2t))[1] = stub_addr(SVC_DP_PATH_TO_TEXT);
    register_proto(H_EDK2, &G_DP_TO_TEXT, d2t);

    uint64_t dft = data_alloc(16, 8);
    ((uint64_t *)(g_ram + dft))[0] = stub_addr(SVC_DP_TEXT_TO_NODE);
    ((uint64_t *)(g_ram + dft))[1] = stub_addr(SVC_DP_TEXT_TO_PATH);
    register_proto(H_EDK2, &G_DP_FROM_TEXT, dft);

    uint64_t dpu = data_alloc(64, 8);
    uint64_t *du = (uint64_t *)(g_ram + dpu);
    du[0] = stub_addr(SVC_DPU_GET_SIZE);
    du[1] = stub_addr(SVC_DPU_DUP);
    du[2] = stub_addr(SVC_DPU_APPEND_PATH);
    du[3] = stub_addr(SVC_DPU_APPEND_NODE);
    du[4] = stub_addr(SVC_DPU_APPEND_INST);
    du[5] = stub_addr(SVC_DPU_NEXT_INST);
    du[6] = stub_addr(SVC_DPU_IS_MULTI);
    du[7] = stub_addr(SVC_DPU_CREATE_NODE);
    register_proto(H_EDK2, &G_DP_UTILITIES, dpu);

    /* 5. PCI Root Bridge I/O Protocol (enables EDK2 Shell `pci` command) */
    g_pci_cfg_end_gpa = data_alloc(8, 8);
    g_ram[g_pci_cfg_end_gpa + 0] = 0x79; /* ACPI EndTag */
    g_ram[g_pci_cfg_end_gpa + 1] = 0x00;

    uint64_t prb_dp = data_alloc(24, 8);
    uint8_t *pdp = g_ram + prb_dp;
    pdp[0] = 2; pdp[1] = 1; pdp[2] = 12; pdp[3] = 0;
    *(uint32_t *)(pdp + 4) = 0x0A0341D0U; *(uint32_t *)(pdp + 8) = 0;
    pdp[12] = 0x7F; pdp[13] = 0xFF; pdp[14] = 4; pdp[15] = 0;

    uint64_t prb = data_alloc(152, 8);
    uint64_t *pr = (uint64_t *)(g_ram + prb);
    pr[0]  = H_PCI_ROOT;
    pr[1]  = stub_addr(SVC_PRB_UNSUP); /* PollMem */
    pr[2]  = stub_addr(SVC_PRB_UNSUP); /* PollIo */
    pr[3]  = stub_addr(SVC_PRB_MEM_RD);
    pr[4]  = stub_addr(SVC_PRB_MEM_WR);
    pr[5]  = stub_addr(SVC_PRB_IO_RD);
    pr[6]  = stub_addr(SVC_PRB_IO_WR);
    pr[7]  = stub_addr(SVC_PRB_PCI_RD);
    pr[8]  = stub_addr(SVC_PRB_PCI_WR);
    pr[9]  = stub_addr(SVC_PRB_UNSUP); /* CopyMem */
    pr[10] = stub_addr(SVC_PRB_UNSUP); /* Map */
    pr[11] = stub_addr(SVC_PRB_UNSUP); /* Unmap */
    pr[12] = stub_addr(SVC_PRB_UNSUP); /* AllocateBuffer */
    pr[13] = stub_addr(SVC_PRB_UNSUP); /* FreeBuffer */
    pr[14] = stub_addr(SVC_PRB_FLUSH);
    pr[15] = stub_addr(SVC_PRB_GET_ATTR);
    pr[16] = stub_addr(SVC_PRB_SET_ATTR);
    pr[17] = stub_addr(SVC_PRB_CONFIG);
    *(uint32_t *)(g_ram + prb + 144) = 0; /* SegmentNumber */
    register_proto(H_PCI_ROOT, &G_PCI_ROOT_IO, prb);
    register_proto(H_PCI_ROOT, &G_DEVICE_PATH, prb_dp);
}

/* =========================================================================
 * 7. OpenProtocol Tracking, Auto-DiskIo, and Unified Host-to-Guest Coroutines
 *    (ConnectController, DisconnectController, Dynamic DiskIo, Guest-FS LoadImage)
 * ========================================================================= */
#define MAX_OPEN_PROTOS 128
typedef struct {
    bool     used;
    uint64_t handle;
    XGuid    guid;
    uint64_t agent;
    uint64_t controller;
    uint32_t attrs;
} OpenProtoEntry;

static OpenProtoEntry g_open_protos[MAX_OPEN_PROTOS];

typedef struct {
    uint64_t disk_io_gpa;
    uint64_t block_io_gpa;
} DynDiskIo;
#define MAX_DYN_DISKIO 64
static DynDiskIo g_dyn_diskios[MAX_DYN_DISKIO];
static int       g_dyn_diskio_cnt = 0;

enum {
    CORO_NONE = 0,
    CORO_CONNECT,
    CORO_DISCONNECT,
    CORO_DISK_IO,
    CORO_LOAD_IMG_FS
};

#define MAX_CORO_DEPTH 16
#define CORO_STACK_SZ  (64ULL * 1024ULL)

typedef struct {
    int      kind;
    uint64_t saved_x[16];
    uint64_t parent_ret_rip;
    uint64_t parent_rsp;
    uint64_t stk_top;
    int      stage;
    /* CORO_CONNECT / CORO_DISCONNECT */
    uint64_t ctrl_q[16];
    int      ctrl_q_head, ctrl_q_tail;
    uint64_t drvs[32];
    int      drv_cnt, drv_idx;
    uint64_t rem_dp;
    bool     recursive;
    bool     any_ok;
    int      proto_before;
    uint64_t cur_ctrl;
    uint64_t cur_drv_h;
    /* CORO_DISK_IO */
    bool     dio_write;
    bool     dio_in_bounce;
    bool     dio_rmw_read;
    uint64_t dio_bio;
    uint32_t dio_media_id;
    uint32_t dio_blk_sz;
    uint64_t dio_rd_fn, dio_wr_fn;
    uint64_t dio_off, dio_dst, dio_rem;
    uint64_t dio_skip, dio_take, dio_lba;
    /* CORO_LOAD_IMG_FS */
    uint64_t ld_parent_h, ld_dp_gpa, ld_ih_gpa, ld_fs_gpa;
    uint64_t ld_scratch, ld_root, ld_file;
    uint64_t ld_img_buf, ld_img_pages, ld_got_sz;
    uint64_t ld_err;
    bool     ld_retried_rel;
    /* Built-in PartitionDxe + FAT probe inside CORO_CONNECT */
    bool     pp_done;
    bool     pp_is_cdrom, pp_is_gpt;
    uint32_t pp_part_num;
    uint8_t  pp_part_sig[16];
    uint64_t pp_bio, pp_rd_fn;
    uint32_t pp_media_id, pp_blk_sz;
    uint64_t pp_disk_bytes;
    uint64_t pp_part_off, pp_part_sz, pp_part_lba, pp_part_blks;
    uint64_t pp_read_cur, pp_chunk_off, pp_chunk_take;
    uint8_t *pp_buf;
} UefiCoro;

static UefiCoro g_coros[MAX_CORO_DEPTH];
static uint64_t g_coro_stacks[MAX_CORO_DEPTH];
static uint64_t g_coro_bounce_gpa = 0;
static int      g_coro_depth = 0;

static void coro_reset_all(void) {
    memset(g_open_protos, 0, sizeof(g_open_protos));
    memset(g_dyn_diskios, 0, sizeof(g_dyn_diskios));
    g_dyn_diskio_cnt = 0;
    memset(g_coros, 0, sizeof(g_coros));
    memset(g_coro_stacks, 0, sizeof(g_coro_stacks));
    g_coro_bounce_gpa = 0;
    g_coro_depth = 0;
}

static uint64_t uefi_open_protocol(uint64_t handle, uint64_t guid_gpa, uint64_t iface_out_gpa,
                                   uint64_t agent, uint64_t ctrl, uint32_t attrs) {
    const XGuid *g = guid_gpa && bm_span(guid_gpa, 16, g_ram_size) ? (const XGuid *)(g_ram + guid_gpa) : NULL;
    if (!handle || !g) return XEFI_INVALID_PARAMETER;
    uint64_t found = find_proto(handle, g);
    if (!found) return XEFI_UNSUPPORTED;
    if (attrs == 0x04U /* TEST_PROTOCOL */) return XEFI_SUCCESS;
    if (!iface_out_gpa || !bm_span(iface_out_gpa, 8, g_ram_size)) return XEFI_INVALID_PARAMETER;

    if (attrs & 0x10U /* BY_DRIVER */) {
        for (int i = 0; i < MAX_OPEN_PROTOS; i++) {
            if (!g_open_protos[i].used) continue;
            if (g_open_protos[i].handle == handle && guid_eq(&g_open_protos[i].guid, g) &&
                (g_open_protos[i].attrs & 0x10U)) {
                if (g_open_protos[i].agent == agent) return XEFI_ALREADY_STARTED;
                if (!(attrs & 0x20U /* EXCLUSIVE */)) return XEFI_ACCESS_DENIED;
            }
        }
        for (int i = 0; i < MAX_OPEN_PROTOS; i++) {
            if (!g_open_protos[i].used) {
                g_open_protos[i] = (OpenProtoEntry){true, handle, *g, agent, ctrl, attrs};
                break;
            }
        }
    }
    *(uint64_t *)(g_ram + iface_out_gpa) = found;
    return XEFI_SUCCESS;
}

static uint64_t uefi_close_protocol(uint64_t handle, uint64_t guid_gpa, uint64_t agent, uint64_t ctrl) {
    const XGuid *g = guid_gpa && bm_span(guid_gpa, 16, g_ram_size) ? (const XGuid *)(g_ram + guid_gpa) : NULL;
    if (!handle || !g) return XEFI_INVALID_PARAMETER;
    for (int i = 0; i < MAX_OPEN_PROTOS; i++) {
        if (!g_open_protos[i].used) continue;
        if (g_open_protos[i].handle == handle && guid_eq(&g_open_protos[i].guid, g) &&
            g_open_protos[i].agent == agent &&
            (!ctrl || g_open_protos[i].controller == ctrl)) {
            g_open_protos[i].used = false;
        }
    }
    return XEFI_SUCCESS;
}

static uint64_t uefi_open_protocol_info(uint64_t handle, uint64_t guid_gpa,
                                        uint64_t buf_out_gpa, uint64_t cnt_out_gpa) {
    const XGuid *g = guid_gpa && bm_span(guid_gpa, 16, g_ram_size) ? (const XGuid *)(g_ram + guid_gpa) : NULL;
    uint64_t *bo = buf_out_gpa && bm_span(buf_out_gpa, 8, g_ram_size) ? (uint64_t *)(g_ram + buf_out_gpa) : NULL;
    uint64_t *co = cnt_out_gpa && bm_span(cnt_out_gpa, 8, g_ram_size) ? (uint64_t *)(g_ram + cnt_out_gpa) : NULL;
    if (!handle || !g || !bo || !co) return XEFI_INVALID_PARAMETER;
    int n = 0;
    for (int i = 0; i < MAX_OPEN_PROTOS; i++) {
        if (g_open_protos[i].used && g_open_protos[i].handle == handle && guid_eq(&g_open_protos[i].guid, g))
            n++;
    }
    if (!n) { *bo = 0; *co = 0; return XEFI_SUCCESS; }
    uint64_t mem = uefi_pool_alloc((uint64_t)n * 24ULL);
    if (!mem) return XEFI_OUT_OF_RESOURCES;
    int k = 0;
    for (int i = 0; i < MAX_OPEN_PROTOS && k < n; i++) {
        if (g_open_protos[i].used && g_open_protos[i].handle == handle && guid_eq(&g_open_protos[i].guid, g)) {
            uint8_t *p = g_ram + mem + (uint64_t)k * 24ULL;
            *(uint64_t *)(p + 0)  = g_open_protos[i].agent;
            *(uint64_t *)(p + 8)  = g_open_protos[i].controller;
            *(uint32_t *)(p + 16) = g_open_protos[i].attrs;
            *(uint32_t *)(p + 20) = 1;
            k++;
        }
    }
    *bo = mem;
    *co = (uint64_t)k;
    return XEFI_SUCCESS;
}

static void ensure_disk_io_for_handle(uint64_t h) {
    if (!h || h == H_DISK || h == H_FS) return;
    uint64_t bio = find_proto(h, &G_BLOCK_IO);
    if (!bio || !bm_span(bio, 48, g_ram_size)) return;
    uint64_t existing = find_proto(h, &G_DISK_IO);
    if (existing) {
        /* Keep dynamic wrapper's BlockIo pointer updated on ReinstallProtocol */
        for (int i = 0; i < g_dyn_diskio_cnt; i++) {
            if (g_dyn_diskios[i].disk_io_gpa == existing) {
                g_dyn_diskios[i].block_io_gpa = bio;
                *(uint64_t *)(g_ram + existing + 24) = bio;
                return;
            }
        }
        return;
    }
    if (g_dyn_diskio_cnt >= MAX_DYN_DISKIO) return;
    uint64_t dio = uefi_pool_alloc(32);
    if (!dio) return;
    uint64_t *p = (uint64_t *)(g_ram + dio);
    p[0] = 0x00010000ULL;
    p[1] = stub_addr(SVC_DISK_READ);
    p[2] = stub_addr(SVC_DISK_WRITE);
    p[3] = bio;
    g_dyn_diskios[g_dyn_diskio_cnt++] = (DynDiskIo){dio, bio};
    register_proto(h, &G_DISK_IO, dio);
    fprintf(stderr, "[UEFI-DRV] Auto-attached DiskIo 0x%llx -> BlockIo 0x%llx on handle 0x%llx\n",
            (unsigned long long)dio, (unsigned long long)bio, (unsigned long long)h);
}

static UefiCoro *coro_push(EngineCtx *ctx, int kind) {
    if (g_coro_depth >= MAX_CORO_DEPTH) return NULL;
    if (!bm_span(ctx->x[4], 8, g_ram_size)) return NULL;
    int d = g_coro_depth;
    if (!g_coro_stacks[d]) {
        uint64_t sb = uefi_pool_alloc(CORO_STACK_SZ);
        if (!sb) return NULL;
        g_coro_stacks[d] = sb;
    }
    UefiCoro *c = &g_coros[g_coro_depth++];
    memset(c, 0, sizeof(*c));
    c->kind = kind;
    for (int i = 0; i < 16; i++) c->saved_x[i] = ctx->x[i];
    c->parent_ret_rip = *(const uint64_t *)(g_ram + ctx->x[4]);
    c->parent_rsp = ctx->x[4] + 8ULL;
    c->stk_top = g_coro_stacks[d] + CORO_STACK_SZ;
    return c;
}

static void coro_invoke(EngineCtx *ctx, UefiCoro *c, uint64_t fn_gpa,
                        uint64_t p0, uint64_t p1, uint64_t p2, uint64_t p3,
                        uint64_t p4, uint64_t p5) {
    uint64_t sp = (c->stk_top - 0x60ULL) & ~0xFULL;
    sp -= 8ULL; /* MS x64 ABI: RSP % 16 == 8 at callee entry */
    *(uint64_t *)(g_ram + sp + 0x00) = stub_addr(SVC_CORO_RET);
    *(uint64_t *)(g_ram + sp + 0x28) = p4;
    *(uint64_t *)(g_ram + sp + 0x30) = p5;
    *(uint64_t *)(g_ram + sp - 8ULL) = fn_gpa;
    ctx->x[4] = sp - 8ULL;
    ctx->x[1] = p0; /* RCX */
    ctx->x[2] = p1; /* RDX */
    ctx->x[8] = p2; /* R8  */
    ctx->x[9] = p3; /* R9  */
}

static uint64_t coro_finish(EngineCtx *ctx, uint64_t status) {
    UefiCoro *c = &g_coros[--g_coro_depth];
    ctx->x[3]  = c->saved_x[3];
    ctx->x[5]  = c->saved_x[5];
    ctx->x[6]  = c->saved_x[6];
    ctx->x[7]  = c->saved_x[7];
    ctx->x[12] = c->saved_x[12];
    ctx->x[13] = c->saved_x[13];
    ctx->x[14] = c->saved_x[14];
    ctx->x[15] = c->saved_x[15];
    uint64_t rsp_slot = c->parent_rsp - 8ULL;
    if (bm_span(rsp_slot, 8, g_ram_size)) {
        *(uint64_t *)(g_ram + rsp_slot) = c->parent_ret_rip;
        ctx->x[4] = rsp_slot;
    }
    ctx->x[0] = status;
    return status;
}

static void connect_collect_drivers(UefiCoro *c, uint64_t drv_list_gpa) {
    c->drv_cnt = 0;
    c->drv_idx = 0;
    if (drv_list_gpa && bm_span(drv_list_gpa, 8, g_ram_size)) {
        for (int k = 0; k < 32 && bm_span(drv_list_gpa + (uint64_t)k * 8ULL, 8, g_ram_size); k++) {
            uint64_t dh = *(const uint64_t *)(g_ram + drv_list_gpa + (uint64_t)k * 8ULL);
            if (!dh) break;
            uint64_t db = find_proto(dh, &G_DRIVER_BINDING);
            if (db && bm_span(db, 40, g_ram_size) && c->drv_cnt < 32)
                c->drvs[c->drv_cnt++] = db;
        }
    }
    /* Append all other registered EFI_DRIVER_BINDING_PROTOCOL instances sorted by Version desc */
    uint64_t extra[32];
    uint32_t vers[32];
    int ne = 0;
    for (int i = 0; i < g_proto_cnt && ne < 32; i++) {
        if (!guid_eq(&g_protos[i].guid, &G_DRIVER_BINDING)) continue;
        uint64_t db = g_protos[i].iface;
        if (!db || !bm_span(db, 40, g_ram_size)) continue;
        bool dup = false;
        for (int j = 0; j < c->drv_cnt; j++) if (c->drvs[j] == db) { dup = true; break; }
        for (int j = 0; j < ne && !dup; j++) if (extra[j] == db) { dup = true; break; }
        if (!dup) {
            extra[ne] = db;
            vers[ne] = *(const uint32_t *)(g_ram + db + 0x18);
            ne++;
        }
    }
    for (int i = 0; i < ne; i++) {
        for (int j = i + 1; j < ne; j++) {
            if (vers[j] > vers[i]) {
                uint32_t tv = vers[i]; vers[i] = vers[j]; vers[j] = tv;
                uint64_t td = extra[i]; extra[i] = extra[j]; extra[j] = td;
            }
        }
    }
    for (int i = 0; i < ne && c->drv_cnt < 32; i++) c->drvs[c->drv_cnt++] = extra[i];
}

static bool part_probe_read_chunk(EngineCtx *ctx, UefiCoro *c, uint64_t byte_off, uint64_t want_bytes, int next_stage) {
    uint64_t bs = c->pp_blk_sz;
    uint64_t lba = byte_off / bs;
    uint64_t skip = byte_off % bs;
    uint64_t max_blk_bytes = (65536ULL / bs) * bs;
    if (!max_blk_bytes) max_blk_bytes = bs;
    uint64_t read_bytes = ((skip + want_bytes + bs - 1ULL) / bs) * bs;
    if (read_bytes > max_blk_bytes) read_bytes = max_blk_bytes;
    if (lba * bs + read_bytes > c->pp_disk_bytes) {
        uint64_t avail = (c->pp_disk_bytes > lba * bs) ? ((c->pp_disk_bytes - lba * bs) / bs) * bs : 0;
        if (!avail) return false;
        read_bytes = avail;
    }
    uint64_t take = (read_bytes > skip) ? (read_bytes - skip) : 0;
    if (take > want_bytes) take = want_bytes;
    if (!take) return false;
    c->pp_chunk_off = skip;
    c->pp_chunk_take = take;
    c->stage = next_stage;
    coro_invoke(ctx, c, c->pp_rd_fn, c->pp_bio, c->pp_media_id, lba, read_bytes, g_coro_bounce_gpa, 0);
    return true;
}

static bool part_probe_try_start(EngineCtx *ctx, UefiCoro *c) {
    if (c->pp_done) return false;
    c->pp_done = true;
    uint64_t h = c->cur_ctrl;
    if (!h || h == H_DISK || h == H_FS || dyn_fs_find_by_handle(h) >= 0) return false;
    if (find_proto(h, &G_SIMPLE_FS) != 0 || dyn_fs_has_child_for_parent(h)) return false;
    uint64_t bio = find_proto(h, &G_BLOCK_IO);
    if (!bio || !bm_span(bio, 48, g_ram_size)) return false;
    uint64_t media = *(const uint64_t *)(g_ram + bio + 0x08);
    if (!media || !bm_span(media, 32, g_ram_size)) return false;
    uint32_t bs = *(const uint32_t *)(g_ram + media + 0x0C);
    uint64_t last_lba = *(const uint64_t *)(g_ram + media + 0x18);
    uint64_t rd_fn = *(const uint64_t *)(g_ram + bio + 0x18);
    if (!bs || bs > 65536U || (bs & (bs - 1U)) != 0 || !rd_fn) return false;
    if (!g_coro_bounce_gpa) {
        g_coro_bounce_gpa = uefi_pool_alloc(65536ULL);
        if (!g_coro_bounce_gpa) return false;
    }
    c->pp_bio = bio;
    c->pp_rd_fn = rd_fn;
    c->pp_media_id = *(const uint32_t *)(g_ram + media + 0x00);
    c->pp_blk_sz = bs;
    c->pp_disk_bytes = (last_lba + 1ULL) * (uint64_t)bs;
    c->pp_buf = NULL;
    uint64_t head = (c->pp_disk_bytes < 65536ULL) ? c->pp_disk_bytes : 65536ULL;
    return part_probe_read_chunk(ctx, c, 0, head, 10);
}

static bool part_probe_handle_stage(EngineCtx *ctx, UefiCoro *c, uint64_t last_status) {
    const uint8_t *b = g_ram + g_coro_bounce_gpa + c->pp_chunk_off;
    uint64_t avail = c->pp_chunk_take;

    if (last_status != XEFI_SUCCESS) {
        if (c->pp_buf) { free(c->pp_buf); c->pp_buf = NULL; }
        c->stage = 0;
        return false;
    }

    if (c->stage == 10) {
        /* 1. Whole-disk FAT superfloppy (e.g. raw .img) */
        if (avail >= 512 && fat_parse_bpb(b, 512, NULL)) {
            uint64_t fsz = fat_bpb_byte_size(b);
            if (fsz >= 512 && fsz <= (32ULL << 20)) {
                c->pp_is_cdrom = false; c->pp_is_gpt = false; c->pp_part_num = 1;
                memset(c->pp_part_sig, 0, 16);
                c->pp_part_off = 0; c->pp_part_sz = fsz;
                c->pp_part_lba = 0; c->pp_part_blks = fsz / 512ULL;
                c->pp_buf = (uint8_t *)malloc((size_t)fsz);
                c->pp_read_cur = 0;
                if (c->pp_buf && part_probe_read_chunk(ctx, c, 0, fsz, 13)) return true;
                free(c->pp_buf); c->pp_buf = NULL;
            }
        }
        /* 2. El Torito CD-ROM (ISO 9660 sector 16 PVD + sector 17 BRVD) */
        if (avail >= 0x9000 && b[0x8000] == 0x01 && memcmp(b + 0x8001, "CD001", 5) == 0 &&
            b[0x8800] == 0x00 && memcmp(b + 0x8801, "CD001", 5) == 0 &&
            memcmp(b + 0x8807, "EL TORITO SPECIFICATION", 23) == 0) {
            uint32_t cat_lba = *(const uint32_t *)(b + 0x8847);
            if (cat_lba > 0 && (uint64_t)cat_lba * 2048ULL + 2048ULL <= c->pp_disk_bytes) {
                if (part_probe_read_chunk(ctx, c, (uint64_t)cat_lba * 2048ULL, 2048ULL, 11))
                    return true;
            }
        }
        /* 3. GPT partition table (LBA 1 "EFI PART") */
        if (avail >= 16896 && memcmp(b + 512, "EFI PART", 8) == 0) {
            static const uint8_t esp_guid[16] = {
                0x28,0x73,0x2a,0xc1, 0x1f,0xf8, 0xd2,0x11, 0xba,0x4b, 0x00,0xa0,0xc9,0x3e,0xc9,0x3b
            };
            uint32_t nent = *(const uint32_t *)(b + 512 + 80);
            uint32_t esz  = *(const uint32_t *)(b + 512 + 84);
            if (esz >= 128 && esz <= 512 && nent > 0) {
                if (nent > 120) nent = 120;
                int chosen = -1;
                for (int pass = 0; pass < 2 && chosen < 0; pass++) {
                    for (uint32_t i = 0; i < nent; i++) {
                        uint64_t eo = 1024ULL + (uint64_t)i * esz;
                        if (eo + 128 > avail) break;
                        const uint8_t *e = b + eo;
                        uint64_t flba = *(const uint64_t *)(e + 32);
                        uint64_t llba = *(const uint64_t *)(e + 40);
                        if (!flba || llba < flba) continue;
                        uint64_t bytes = (llba - flba + 1ULL) * 512ULL;
                        if (bytes > (32ULL << 20)) continue;
                        if (pass == 0 && memcmp(e, esp_guid, 16) != 0) continue;
                        chosen = (int)i;
                        c->pp_is_cdrom = false; c->pp_is_gpt = true;
                        c->pp_part_num = i + 1U;
                        memcpy(c->pp_part_sig, e + 16, 16);
                        c->pp_part_off = flba * 512ULL;
                        c->pp_part_sz  = bytes;
                        c->pp_part_lba = flba;
                        c->pp_part_blks = llba - flba + 1ULL;
                        break;
                    }
                }
                if (chosen >= 0 && part_probe_read_chunk(ctx, c, c->pp_part_off, 512ULL, 12))
                    return true;
            }
        }
        /* 4. MBR partition table (type 0xEF EFI first, then FAT types) */
        if (avail >= 512 && b[510] == 0x55 && b[511] == 0xAA) {
            int chosen = -1;
            for (int pass = 0; pass < 2 && chosen < 0; pass++) {
                for (int i = 0; i < 4; i++) {
                    const uint8_t *e = b + 446 + i * 16;
                    uint8_t pt = e[4];
                    uint32_t slba = *(const uint32_t *)(e + 8);
                    uint32_t cnt  = *(const uint32_t *)(e + 12);
                    if (!pt || !slba || !cnt) continue;
                    bool is_efi = (pt == 0xEF);
                    bool is_fat = (pt == 0x01 || pt == 0x04 || pt == 0x06 || pt == 0x0B || pt == 0x0C || pt == 0x0E);
                    if (pass == 0 ? !is_efi : !is_fat) continue;
                    uint64_t bytes = (uint64_t)cnt * 512ULL;
                    if (bytes > (32ULL << 20)) continue;
                    chosen = i;
                    c->pp_is_cdrom = false; c->pp_is_gpt = false;
                    c->pp_part_num = (uint32_t)(i + 1);
                    memset(c->pp_part_sig, 0, 16);
                    memcpy(c->pp_part_sig, b + 440, 4);
                    c->pp_part_off = (uint64_t)slba * 512ULL;
                    c->pp_part_sz  = bytes;
                    c->pp_part_lba = slba;
                    c->pp_part_blks = cnt;
                    break;
                }
            }
            if (chosen >= 0 && part_probe_read_chunk(ctx, c, c->pp_part_off, 512ULL, 12))
                return true;
        }
        c->stage = 0;
        return false;
    }

    if (c->stage == 11) {
        /* Parse El Torito Boot Catalog (2048 B) for Platform ID 0xEF */
        uint32_t efi_lba = 0;
        uint32_t efi_512 = 0;
        uint32_t entry_idx = 0;
        if (avail >= 64 && b[0] == 0x01 && b[30] == 0x55 && b[31] == 0xAA) {
            uint8_t cur_plat = b[1];
            /* Initial/Default entry at offset 32 */
            if (cur_plat == 0xEF && b[32] == 0x88) {
                efi_512 = *(const uint16_t *)(b + 32 + 6);
                efi_lba = *(const uint32_t *)(b + 32 + 8);
                entry_idx = 0;
            }
            /* Scan Section Headers (0x90 / 0x91) & Section Entries */
            uint32_t sec_idx = 1;
            for (uint64_t off = 64; !efi_lba && off + 32 <= avail; off += 32) {
                const uint8_t *e = b + off;
                if (e[0] == 0x90 || e[0] == 0x91) {
                    cur_plat = e[1];
                    uint16_t nent = *(const uint16_t *)(e + 2);
                    for (uint16_t k = 0; k < nent && off + 32 * (uint64_t)(k + 1) + 32 <= avail; k++) {
                        const uint8_t *se = b + off + 32 * (uint64_t)(k + 1);
                        if (cur_plat == 0xEF && se[0] == 0x88) {
                            efi_512 = *(const uint16_t *)(se + 6);
                            efi_lba = *(const uint32_t *)(se + 8);
                            entry_idx = sec_idx;
                            break;
                        }
                        sec_idx++;
                    }
                    off += (uint64_t)nent * 32ULL;
                }
            }
        }
        if (efi_lba > 0 && (uint64_t)efi_lba * 2048ULL + 512ULL <= c->pp_disk_bytes) {
            c->pp_is_cdrom = true; c->pp_is_gpt = false;
            c->pp_part_num = entry_idx;
            c->pp_part_off = (uint64_t)efi_lba * 2048ULL;
            c->pp_part_sz  = (uint64_t)efi_512 * 512ULL;
            c->pp_part_lba = efi_lba;
            if (part_probe_read_chunk(ctx, c, c->pp_part_off, 512ULL, 12))
                return true;
        }
        c->stage = 0;
        return false;
    }

    if (c->stage == 12) {
        /* Verify FAT BPB at candidate partition start and determine exact image byte size */
        if (avail >= 512 && fat_parse_bpb(b, 512, NULL)) {
            uint64_t bpb_sz = fat_bpb_byte_size(b);
            uint64_t fsz = (bpb_sz >= 512) ? bpb_sz : c->pp_part_sz;
            if (c->pp_part_off + fsz > c->pp_disk_bytes)
                fsz = c->pp_disk_bytes - c->pp_part_off;
            if (fsz >= 512 && fsz <= (32ULL << 20)) {
                c->pp_part_sz = fsz;
                c->pp_part_blks = c->pp_is_cdrom ? ((fsz + 2047ULL) / 2048ULL) : (fsz / 512ULL);
                c->pp_buf = (uint8_t *)malloc((size_t)fsz);
                c->pp_read_cur = 0;
                if (c->pp_buf && part_probe_read_chunk(ctx, c, c->pp_part_off, fsz, 13))
                    return true;
                free(c->pp_buf); c->pp_buf = NULL;
            }
        }
        c->stage = 0;
        return false;
    }

    if (c->stage == 13) {
        if (c->pp_buf && c->pp_read_cur + avail <= c->pp_part_sz) {
            memcpy(c->pp_buf + c->pp_read_cur, b, (size_t)avail);
            c->pp_read_cur += avail;
        }
        if (c->pp_buf && c->pp_read_cur < c->pp_part_sz) {
            uint64_t rem = c->pp_part_sz - c->pp_read_cur;
            if (part_probe_read_chunk(ctx, c, c->pp_part_off + c->pp_read_cur, rem, 13))
                return true;
        }
        if (c->pp_buf && c->pp_read_cur >= 512) {
            uint64_t ch = dyn_fs_mount_fat_child(c->cur_ctrl, c->pp_buf, c->pp_part_sz,
                                                 c->pp_is_cdrom, c->pp_part_num,
                                                 c->pp_part_lba, c->pp_part_blks,
                                                 c->pp_is_gpt, c->pp_part_sig);
            if (ch) {
                c->any_ok = true;
                c->pp_buf = NULL; /* ownership transferred to g_dyn_fs[] */
            } else {
                free(c->pp_buf);
                c->pp_buf = NULL;
            }
        } else if (c->pp_buf) {
            free(c->pp_buf);
            c->pp_buf = NULL;
        }
        c->stage = 0;
        return false;
    }
    return false;
}

static bool connect_step(EngineCtx *ctx, UefiCoro *c, uint64_t last_status, bool resuming, uint64_t *ret_out) {
    if (resuming) {
        if (c->stage >= 10) {
            if (part_probe_handle_stage(ctx, c, last_status)) {
                *ret_out = 0;
                return true;
            }
        } else if (c->stage == 1 /* Supported returned */) {
            if (last_status == XEFI_SUCCESS) {
                uint64_t db = c->drvs[c->drv_idx];
                uint64_t start_fn = *(const uint64_t *)(g_ram + db + 0x08);
                if (start_fn) {
                    c->stage = 2;
                    c->proto_before = g_proto_cnt;
                    coro_invoke(ctx, c, start_fn, db, c->cur_ctrl, c->rem_dp, 0, 0, 0);
                    *ret_out = 0;
                    return true;
                }
            }
            c->drv_idx++;
            c->stage = 0;
        } else if (c->stage == 2 /* Start returned */) {
            if (last_status == XEFI_SUCCESS) {
                c->any_ok = true;
                fprintf(stderr, "[UEFI-DRV] Driver 0x%llx Started on handle 0x%llx\n",
                        (unsigned long long)c->drvs[c->drv_idx], (unsigned long long)c->cur_ctrl);
                if (c->recursive) {
                    for (int i = c->proto_before; i < g_proto_cnt && c->ctrl_q_tail < 16; i++) {
                        uint64_t nh = g_protos[i].handle;
                        if (!nh || nh == c->cur_ctrl) continue;
                        bool seen = false;
                        for (int j = 0; j < c->ctrl_q_tail; j++) {
                            if (c->ctrl_q[j] == nh) { seen = true; break; }
                        }
                        if (!seen) c->ctrl_q[c->ctrl_q_tail++] = nh;
                    }
                }
            }
            c->drv_idx++;
            c->stage = 0;
        }
    }

    for (;;) {
        while (c->drv_idx < c->drv_cnt) {
            uint64_t db = c->drvs[c->drv_idx];
            uint64_t supp_fn = *(const uint64_t *)(g_ram + db + 0x00);
            if (!supp_fn) { c->drv_idx++; continue; }
            c->stage = 1;
            coro_invoke(ctx, c, supp_fn, db, c->cur_ctrl, c->rem_dp, 0, 0, 0);
            *ret_out = 0;
            return true;
        }
        /* Run built-in firmware PartitionDxe + FAT12/16/32 probe on virtual BlockIo */
        if (part_probe_try_start(ctx, c)) {
            *ret_out = 0;
            return true;
        }
        /* Advance to next queued handle if any */
        if (c->ctrl_q_head < c->ctrl_q_tail) {
            uint64_t next_h = c->ctrl_q[c->ctrl_q_head++];
            if (next_h == H_FS) { c->any_ok = true; continue; }
            ensure_disk_io_for_handle(next_h);
            c->cur_ctrl = next_h;
            c->rem_dp = 0;
            c->pp_done = false;
            connect_collect_drivers(c, 0);
            continue;
        }
        break;
    }

    uint64_t final_st = c->any_ok ? XEFI_SUCCESS : XEFI_NOT_FOUND;
    *ret_out = coro_finish(ctx, final_st);
    return true;
}

static bool uefi_connect_controller(EngineCtx *ctx, uint64_t ctrl_h, uint64_t drv_list_gpa,
                                    uint64_t rem_dp, bool recursive, uint64_t *ret_out) {
    if (!ctrl_h) { *ret_out = XEFI_INVALID_PARAMETER; return false; }
    if (ctrl_h == H_FS) { *ret_out = XEFI_SUCCESS; return false; }
    ensure_disk_io_for_handle(ctrl_h);
    UefiCoro *c = coro_push(ctx, CORO_CONNECT);
    if (!c) { *ret_out = XEFI_OUT_OF_RESOURCES; return false; }
    c->cur_ctrl = ctrl_h;
    c->rem_dp = rem_dp;
    c->recursive = recursive;
    c->any_ok = (find_proto(ctrl_h, &G_SIMPLE_FS) != 0);
    c->ctrl_q_head = c->ctrl_q_tail = 0;
    c->pp_done = false;
    connect_collect_drivers(c, drv_list_gpa);
    bool can_probe = (ctrl_h != H_DISK && dyn_fs_find_by_handle(ctrl_h) < 0 &&
                      find_proto(ctrl_h, &G_BLOCK_IO) != 0 &&
                      find_proto(ctrl_h, &G_SIMPLE_FS) == 0 &&
                      !dyn_fs_has_child_for_parent(ctrl_h));
    if (c->drv_cnt == 0 && !can_probe) {
        g_coro_depth--;
        *ret_out = c->any_ok ? XEFI_SUCCESS : XEFI_NOT_FOUND;
        return false;
    }
    connect_step(ctx, c, 0, false, ret_out);
    return true;
}

static bool disconnect_step(EngineCtx *ctx, UefiCoro *c, uint64_t last_status, bool resuming, uint64_t *ret_out) {
    (void)last_status;
    if (resuming) {
        /* Clear BY_DRIVER tracking for the driver we just stopped */
        for (int i = 0; i < MAX_OPEN_PROTOS; i++) {
            if (g_open_protos[i].used && g_open_protos[i].handle == c->cur_ctrl &&
                g_open_protos[i].agent == c->cur_drv_h)
                g_open_protos[i].used = false;
        }
        c->drv_idx++;
    }
    while (c->drv_idx < c->drv_cnt) {
        uint64_t db = c->drvs[c->drv_idx];
        uint64_t stop_fn = *(const uint64_t *)(g_ram + db + 0x10);
        c->cur_drv_h = *(const uint64_t *)(g_ram + db + 0x20);
        if (!stop_fn) { c->drv_idx++; continue; }
        coro_invoke(ctx, c, stop_fn, db, c->cur_ctrl, 0, 0, 0, 0);
        *ret_out = 0;
        return true;
    }
    *ret_out = coro_finish(ctx, XEFI_SUCCESS);
    return true;
}

static bool uefi_disconnect_controller(EngineCtx *ctx, uint64_t ctrl_h, uint64_t drv_img_h,
                                       uint64_t child_h, uint64_t *ret_out) {
    (void)child_h;
    if (!ctrl_h) { *ret_out = XEFI_INVALID_PARAMETER; return false; }
    uint64_t dbs[16];
    int nd = 0;
    for (int i = 0; i < MAX_OPEN_PROTOS && nd < 16; i++) {
        if (!g_open_protos[i].used || g_open_protos[i].handle != ctrl_h || !(g_open_protos[i].attrs & 0x10U))
            continue;
        if (drv_img_h && g_open_protos[i].agent != drv_img_h) continue;
        uint64_t db = find_proto(g_open_protos[i].agent, &G_DRIVER_BINDING);
        if (!db || !bm_span(db, 40, g_ram_size)) continue;
        bool dup = false;
        for (int j = 0; j < nd; j++) if (dbs[j] == db) { dup = true; break; }
        if (!dup) dbs[nd++] = db;
    }
    if (!nd) { *ret_out = XEFI_SUCCESS; return false; }
    UefiCoro *c = coro_push(ctx, CORO_DISCONNECT);
    if (!c) { *ret_out = XEFI_OUT_OF_RESOURCES; return false; }
    c->cur_ctrl = ctrl_h;
    c->drv_cnt = nd;
    for (int i = 0; i < nd; i++) c->drvs[i] = dbs[i];
    disconnect_step(ctx, c, 0, false, ret_out);
    return true;
}

static bool disk_io_step(EngineCtx *ctx, UefiCoro *c, uint64_t last_status, bool resuming, uint64_t *ret_out) {
    if (resuming) {
        if (last_status != XEFI_SUCCESS) {
            *ret_out = coro_finish(ctx, last_status);
            return true;
        }
        if (c->dio_write && c->dio_rmw_read) {
            /* RMW phase 1 finished: patch bounce block and issue WriteBlocks */
            c->dio_rmw_read = false;
            memcpy(g_ram + g_coro_bounce_gpa + c->dio_skip, g_ram + c->dio_dst, (size_t)c->dio_take);
            coro_invoke(ctx, c, c->dio_wr_fn, c->dio_bio, c->dio_media_id, c->dio_lba,
                        c->dio_blk_sz, g_coro_bounce_gpa, 0);
            *ret_out = 0;
            return true;
        }
        if (!c->dio_write && c->dio_in_bounce) {
            memcpy(g_ram + c->dio_dst, g_ram + g_coro_bounce_gpa + c->dio_skip, (size_t)c->dio_take);
        }
        c->dio_off += c->dio_take;
        c->dio_dst += c->dio_take;
        c->dio_rem -= c->dio_take;
    }

    if (c->dio_rem == 0) {
        *ret_out = coro_finish(ctx, XEFI_SUCCESS);
        return true;
    }

    uint64_t bs = c->dio_blk_sz;
    uint64_t lba = c->dio_off / bs;
    uint64_t soff = c->dio_off % bs;
    c->dio_lba = lba;
    if (soff == 0 && c->dio_rem >= bs) {
        uint64_t n = (c->dio_rem / bs) * bs;
        if (n > (512ULL << 10)) n = (512ULL << 10);
        c->dio_in_bounce = false;
        c->dio_rmw_read = false;
        c->dio_skip = 0;
        c->dio_take = n;
        coro_invoke(ctx, c, c->dio_write ? c->dio_wr_fn : c->dio_rd_fn,
                    c->dio_bio, c->dio_media_id, lba, n, c->dio_dst, 0);
    } else {
        uint64_t take = bs - soff;
        if (take > c->dio_rem) take = c->dio_rem;
        c->dio_in_bounce = true;
        c->dio_skip = soff;
        c->dio_take = take;
        c->dio_rmw_read = c->dio_write;
        coro_invoke(ctx, c, c->dio_rd_fn, c->dio_bio, c->dio_media_id, lba, bs, g_coro_bounce_gpa, 0);
    }
    *ret_out = 0;
    return true;
}

static bool uefi_dyn_disk_io(EngineCtx *ctx, bool is_write, uint64_t dio_gpa, uint32_t media_id,
                             uint64_t offset, uint64_t bsz, uint64_t buf_gpa, uint64_t *ret_out) {
    uint64_t bio = 0;
    for (int i = 0; i < g_dyn_diskio_cnt; i++) {
        if (g_dyn_diskios[i].disk_io_gpa == dio_gpa) { bio = g_dyn_diskios[i].block_io_gpa; break; }
    }
    if (!bio || !bm_span(bio, 48, g_ram_size)) { *ret_out = XEFI_INVALID_PARAMETER; return false; }
    if (bsz == 0) { *ret_out = XEFI_SUCCESS; return false; }
    if (!buf_gpa || !bm_span(buf_gpa, bsz, g_ram_size)) { *ret_out = XEFI_INVALID_PARAMETER; return false; }
    uint64_t media = *(const uint64_t *)(g_ram + bio + 0x08);
    if (!media || !bm_span(media, 32, g_ram_size)) { *ret_out = XEFI_DEVICE_ERROR; return false; }
    uint32_t blk_sz = *(const uint32_t *)(g_ram + media + 0x0C);
    if (!blk_sz || blk_sz > 65536U || (blk_sz & (blk_sz - 1U)) != 0) {
        *ret_out = XEFI_DEVICE_ERROR; return false;
    }
    uint64_t rd_fn = *(const uint64_t *)(g_ram + bio + 0x18);
    uint64_t wr_fn = *(const uint64_t *)(g_ram + bio + 0x20);
    if (!rd_fn || (is_write && !wr_fn)) { *ret_out = XEFI_UNSUPPORTED; return false; }
    if (!g_coro_bounce_gpa) {
        g_coro_bounce_gpa = uefi_pool_alloc(65536ULL);
        if (!g_coro_bounce_gpa) { *ret_out = XEFI_OUT_OF_RESOURCES; return false; }
    }
    UefiCoro *c = coro_push(ctx, CORO_DISK_IO);
    if (!c) { *ret_out = XEFI_OUT_OF_RESOURCES; return false; }
    c->dio_write = is_write;
    c->dio_bio = bio;
    c->dio_media_id = media_id;
    c->dio_blk_sz = blk_sz;
    c->dio_rd_fn = rd_fn;
    c->dio_wr_fn = wr_fn;
    c->dio_off = offset;
    c->dio_dst = buf_gpa;
    c->dio_rem = bsz;
    disk_io_step(ctx, c, 0, false, ret_out);
    return true;
}

static size_t extract_u16_filepath_from_dp(uint64_t dp_gpa, uint64_t start_off, uint16_t *out, size_t max_chars) {
    size_t pos = 0;
    uint64_t off = start_off;
    while (off < 4096ULL && bm_span(dp_gpa + off, 4, g_ram_size)) {
        const uint8_t *n = g_ram + dp_gpa + off;
        uint8_t type = n[0], sub = n[1];
        uint16_t len = *(const uint16_t *)(n + 2);
        if (len < 4 || !bm_span(dp_gpa + off, len, g_ram_size)) break;
        if (type == 0x7F && sub == 0xFF) break;
        if (type == 0x04 && sub == 0x04 && len > 4) {
            if (pos > 0 && out[pos - 1] != '\\' && pos + 1 < max_chars) out[pos++] = '\\';
            for (uint16_t k = 4; k + 1 < len && pos + 1 < max_chars; k += 2) {
                uint16_t ch = (uint16_t)(n[k] | ((uint16_t)n[k + 1] << 8));
                if (!ch) break;
                if (ch == '/') ch = '\\';
                if (pos > 0 && ch == '\\' && out[pos - 1] == '\\') continue;
                out[pos++] = ch;
            }
        }
        off += len;
    }
    out[pos] = 0;
    return pos;
}

static bool load_img_fs_step(EngineCtx *ctx, UefiCoro *c, uint64_t last_status, bool resuming, uint64_t *ret_out) {
    uint64_t sc = c->ld_scratch;
    if (!resuming) {
        /* Stage 0: fs->OpenVolume(fs, &root) */
        uint64_t open_vol = *(const uint64_t *)(g_ram + c->ld_fs_gpa + 0x08);
        if (!open_vol) { *ret_out = coro_finish(ctx, XEFI_UNSUPPORTED); return true; }
        c->stage = 1;
        coro_invoke(ctx, c, open_vol, c->ld_fs_gpa, sc + 0x000, 0, 0, 0, 0);
        *ret_out = 0;
        return true;
    }

    switch (c->stage) {
    case 1: { /* OpenVolume done -> root->Open */
        if (last_status != XEFI_SUCCESS) { *ret_out = coro_finish(ctx, last_status); return true; }
        c->ld_root = *(const uint64_t *)(g_ram + sc + 0x000);
        if (!c->ld_root || !bm_span(c->ld_root, 0x50, g_ram_size)) {
            *ret_out = coro_finish(ctx, XEFI_DEVICE_ERROR); return true;
        }
        uint64_t open_fn = *(const uint64_t *)(g_ram + c->ld_root + 0x08);
        c->stage = 2;
        coro_invoke(ctx, c, open_fn, c->ld_root, sc + 0x008, sc + 0x040, 1ULL /* READ */, 0, 0);
        *ret_out = 0;
        return true;
    }
    case 2: { /* root->Open done -> retry without leading '\\' or GetInfo */
        if (last_status != XEFI_SUCCESS) {
            uint16_t first_ch = *(const uint16_t *)(g_ram + sc + 0x040);
            if (!c->ld_retried_rel && first_ch == '\\') {
                c->ld_retried_rel = true;
                uint64_t open_fn = *(const uint64_t *)(g_ram + c->ld_root + 0x08);
                coro_invoke(ctx, c, open_fn, c->ld_root, sc + 0x008, sc + 0x042, 1ULL, 0, 0);
                *ret_out = 0;
                return true;
            }
            c->ld_err = last_status;
            c->stage = 6; /* Close root and fail */
            uint64_t close_fn = *(const uint64_t *)(g_ram + c->ld_root + 0x10);
            coro_invoke(ctx, c, close_fn, c->ld_root, 0, 0, 0, 0, 0);
            *ret_out = 0;
            return true;
        }
        c->ld_file = *(const uint64_t *)(g_ram + sc + 0x008);
        if (!c->ld_file || !bm_span(c->ld_file, 0x50, g_ram_size)) {
            c->ld_err = XEFI_DEVICE_ERROR;
            c->stage = 6;
            uint64_t close_fn = *(const uint64_t *)(g_ram + c->ld_root + 0x10);
            coro_invoke(ctx, c, close_fn, c->ld_root, 0, 0, 0, 0, 0);
            *ret_out = 0;
            return true;
        }
        *(uint64_t *)(g_ram + sc + 0x010) = 3008ULL;
        uint64_t get_info_fn = *(const uint64_t *)(g_ram + c->ld_file + 0x40);
        c->stage = 3;
        coro_invoke(ctx, c, get_info_fn, c->ld_file, sc + 0x020, sc + 0x010, sc + 0x440, 0, 0);
        *ret_out = 0;
        return true;
    }
    case 3: { /* GetInfo done -> alloc buffer & file->Read */
        uint64_t fsz = (last_status == XEFI_SUCCESS) ? *(const uint64_t *)(g_ram + sc + 0x440 + 8) : 0;
        if (last_status != XEFI_SUCCESS || fsz < 0x100 || fsz > (64ULL << 20)) {
            c->ld_err = (last_status != XEFI_SUCCESS) ? last_status : XEFI_LOAD_ERROR;
            c->stage = 5; /* Close file, then root */
            uint64_t close_fn = *(const uint64_t *)(g_ram + c->ld_file + 0x10);
            coro_invoke(ctx, c, close_fn, c->ld_file, 0, 0, 0, 0, 0);
            *ret_out = 0;
            return true;
        }
        uint64_t pages = (fsz + 4095ULL) >> 12;
        uint64_t buf = 0;
        if (alloc_pages_internal(0, 2 /* EfiLoaderData */, pages, &buf) != XEFI_SUCCESS) {
            c->ld_err = XEFI_OUT_OF_RESOURCES;
            c->stage = 5;
            uint64_t close_fn = *(const uint64_t *)(g_ram + c->ld_file + 0x10);
            coro_invoke(ctx, c, close_fn, c->ld_file, 0, 0, 0, 0, 0);
            *ret_out = 0;
            return true;
        }
        c->ld_img_buf = buf;
        c->ld_img_pages = pages;
        *(uint64_t *)(g_ram + sc + 0x018) = fsz;
        uint64_t read_fn = *(const uint64_t *)(g_ram + c->ld_file + 0x20);
        c->stage = 4;
        coro_invoke(ctx, c, read_fn, c->ld_file, sc + 0x018, buf, 0, 0, 0);
        *ret_out = 0;
        return true;
    }
    case 4: { /* file->Read done -> file->Close */
        if (last_status != XEFI_SUCCESS) c->ld_err = last_status;
        else c->ld_got_sz = *(const uint64_t *)(g_ram + sc + 0x018);
        c->stage = 5;
        uint64_t close_fn = *(const uint64_t *)(g_ram + c->ld_file + 0x10);
        coro_invoke(ctx, c, close_fn, c->ld_file, 0, 0, 0, 0, 0);
        *ret_out = 0;
        return true;
    }
    case 5: { /* file->Close done -> root->Close */
        c->stage = 6;
        uint64_t close_fn = *(const uint64_t *)(g_ram + c->ld_root + 0x10);
        coro_invoke(ctx, c, close_fn, c->ld_root, 0, 0, 0, 0, 0);
        *ret_out = 0;
        return true;
    }
    case 6: { /* root->Close done -> parse PE32+ and return! */
        uint64_t final_st = c->ld_err;
        if (final_st == XEFI_SUCCESS && c->ld_img_buf && c->ld_got_sz >= 0x100) {
            uint64_t new_h = 0;
            final_st = uefi_load_child_image(c->ld_parent_h, c->ld_dp_gpa, c->ld_img_buf, c->ld_got_sz, &new_h);
            if (final_st == XEFI_SUCCESS && bm_span(c->ld_ih_gpa, 8, g_ram_size))
                *(uint64_t *)(g_ram + c->ld_ih_gpa) = new_h;
        }
        if (c->ld_img_buf && c->ld_img_pages)
            (void)optical_release(c->ld_img_buf, c->ld_img_pages);
        *ret_out = coro_finish(ctx, final_st);
        return true;
    }
    default:
        *ret_out = coro_finish(ctx, XEFI_DEVICE_ERROR);
        return true;
    }
}

static bool uefi_load_image_from_guest_fs(EngineCtx *ctx, uint64_t parent_h, uint64_t dp_gpa,
                                          uint64_t ih_gpa, uint64_t *ret_out) {
    if (!dp_gpa || !bm_span(dp_gpa, 4, g_ram_size)) return false;
    uint64_t req_sz = dp_size_bytes(dp_gpa);
    uint64_t best_h = 0, best_len = 0, best_fs = 0;
    for (int i = 0; i < g_proto_cnt; i++) {
        if (!guid_eq(&g_protos[i].guid, &G_SIMPLE_FS)) continue;
        uint64_t hdp = find_proto(g_protos[i].handle, &G_DEVICE_PATH);
        if (!hdp) continue;
        uint64_t hsz = dp_size_bytes(hdp);
        if (hsz < 4 || hsz > req_sz) continue;
        uint64_t pre = hsz - 4ULL;
        if (pre >= best_len && (!pre || memcmp(g_ram + dp_gpa, g_ram + hdp, (size_t)pre) == 0)) {
            best_len = pre;
            best_h = g_protos[i].handle;
            best_fs = g_protos[i].iface;
        }
    }
    /* Fallback: relative FilePath DP without device prefix -> try parent's DeviceHandle */
    if (!best_h && parent_h) {
        uint64_t pli = find_proto(parent_h, &G_LOADED_IMAGE);
        if (pli && bm_span(pli, 0x60, g_ram_size)) {
            uint64_t pdev = *(const uint64_t *)(g_ram + pli + 0x18);
            uint64_t pfs = pdev ? find_proto(pdev, &G_SIMPLE_FS) : 0;
            if (pfs && pdev != H_FS) {
                best_h = pdev;
                best_fs = pfs;
                best_len = 0;
            }
        }
    }
    if (!best_h || best_h == H_FS || dyn_fs_find_by_handle(best_h) >= 0 ||
        !best_fs || best_fs == g_fs_gpa || !bm_span(best_fs, 16, g_ram_size))
        return false;

    uint16_t path_u16[512];
    if (extract_u16_filepath_from_dp(dp_gpa, best_len, path_u16, 512) == 0)
        return false;
    uint64_t scratch = uefi_pool_alloc(4096);
    if (!scratch) { *ret_out = XEFI_OUT_OF_RESOURCES; return false; }
    memcpy(g_ram + scratch + 0x020, &G_FILE_INFO, 16);
    memcpy(g_ram + scratch + 0x040, path_u16, sizeof(path_u16));

    UefiCoro *c = coro_push(ctx, CORO_LOAD_IMG_FS);
    if (!c) { *ret_out = XEFI_OUT_OF_RESOURCES; return false; }
    c->ld_parent_h = parent_h;
    c->ld_dp_gpa = dp_gpa;
    c->ld_ih_gpa = ih_gpa;
    c->ld_fs_gpa = best_fs;
    c->ld_scratch = scratch;
    load_img_fs_step(ctx, c, 0, false, ret_out);
    return true;
}

static bool dispatch_coro_ret(EngineCtx *ctx, uint64_t status, uint64_t *ret_out) {
    if (g_coro_depth <= 0) return false;
    UefiCoro *c = &g_coros[g_coro_depth - 1];
    switch (c->kind) {
    case CORO_CONNECT:     return connect_step(ctx, c, status, true, ret_out);
    case CORO_DISCONNECT:  return disconnect_step(ctx, c, status, true, ret_out);
    case CORO_DISK_IO:     return disk_io_step(ctx, c, status, true, ret_out);
    case CORO_LOAD_IMG_FS: return load_img_fs_step(ctx, c, status, true, ret_out);
    default:               *ret_out = coro_finish(ctx, XEFI_DEVICE_ERROR); return true;
    }
}

static bool dispatch_edk2_svc(EngineCtx *ctx, uint32_t id, uint64_t a0, uint64_t a1,
                              uint64_t a2, uint64_t a3, uint64_t *ret_out) {
    uint64_t ret = XEFI_UNSUPPORTED;
    switch (id) {
    /* ---- Unicode Collation ---- */
    case SVC_UC_STRICOLL: {
        const uint16_t *s1 = a1 && bm_span(a1, 2, g_ram_size) ? (const uint16_t *)(g_ram + a1) : NULL;
        const uint16_t *s2 = a2 && bm_span(a2, 2, g_ram_size) ? (const uint16_t *)(g_ram + a2) : NULL;
        int64_t diff = 0;
        if (s1 && s2) {
            while (*s1 && *s2) {
                uint16_t c1 = u16_toupper(*s1), c2 = u16_toupper(*s2);
                if (c1 != c2) { diff = (int64_t)c1 - (int64_t)c2; break; }
                s1++; s2++;
            }
            if (!diff) diff = (int64_t)u16_toupper(*s1) - (int64_t)u16_toupper(*s2);
        }
        ret = (uint64_t)diff;
        break;
    }
    case SVC_UC_METAIMATCH: {
        const uint16_t *s = a1 && bm_span(a1, 2, g_ram_size) ? (const uint16_t *)(g_ram + a1) : NULL;
        const uint16_t *p = a2 && bm_span(a2, 2, g_ram_size) ? (const uint16_t *)(g_ram + a2) : NULL;
        ret = (s && p && u16_metai_match(s, p)) ? 1ULL : 0ULL;
        break;
    }
    case SVC_UC_STRLWR:
        if (a1 && bm_span(a1, 2, g_ram_size)) {
            uint16_t *s = (uint16_t *)(g_ram + a1);
            for (size_t i = 0; i < 4096 && s[i]; i++) s[i] = u16_tolower(s[i]);
        }
        ret = 0; break;
    case SVC_UC_STRUPR:
        if (a1 && bm_span(a1, 2, g_ram_size)) {
            uint16_t *s = (uint16_t *)(g_ram + a1);
            for (size_t i = 0; i < 4096 && s[i]; i++) s[i] = u16_toupper(s[i]);
        }
        ret = 0; break;
    case SVC_UC_FAT_TO_STR:
        if (a2 && a3 && bm_span(a2, a1, g_ram_size) && bm_span(a3, (a1 + 1) * 2, g_ram_size)) {
            const uint8_t *fat = g_ram + a2;
            uint16_t *out = (uint16_t *)(g_ram + a3);
            uint64_t i = 0;
            for (; i < a1 && fat[i]; i++) out[i] = fat[i];
            out[i] = 0;
        }
        ret = 0; break;
    case SVC_UC_STR_TO_FAT: {
        uint64_t fat_gpa = a3;
        bool ok = true;
        if (a1 && fat_gpa && bm_span(a1, 2, g_ram_size) && bm_span(fat_gpa, a2, g_ram_size)) {
            const uint16_t *in = (const uint16_t *)(g_ram + a1);
            uint8_t *fat = g_ram + fat_gpa;
            uint64_t i = 0;
            for (; i < a2 && in[i]; i++) {
                uint16_t c = u16_toupper(in[i]);
                if (c >= 0x80) { c = '_'; ok = false; }
                fat[i] = (uint8_t)c;
            }
            if (i < a2) fat[i] = 0;
        }
        ret = ok ? 0ULL : 1ULL; /* UEFI StrToFat returns TRUE if lossy/failed, FALSE if exact */
        break;
    }

    /* ---- HII Database ---- */
    case SVC_HII_NEW_PKG_LIST: {
        /* (This, PackageList, DriverHandle, HandleOut) */
        if (!a1 || !a3 || !bm_span(a1, 20, g_ram_size) || !bm_span(a3, 8, g_ram_size)) {
            ret = XEFI_INVALID_PARAMETER; break;
        }
        uint32_t total_len = 0;
        memcpy(&total_len, g_ram + a1 + 16, 4);
        if (total_len < 20 || !bm_span(a1, total_len, g_ram_size)) {
            ret = XEFI_INVALID_PARAMETER; break;
        }
        int slot = -1;
        for (int i = 0; i < HII_MAX_LISTS; i++) {
            if (!g_hii_lists[i].used) { slot = i; break; }
        }
        if (slot < 0) { ret = XEFI_OUT_OF_RESOURCES; break; }
        HiiPkgList *pl = &g_hii_lists[slot];
        memset(pl, 0, sizeof(*pl));
        pl->used = true;
        pl->handle = g_hii_next_handle;
        g_hii_next_handle += 0x10ULL;
        pl->driver_handle = a2;
        hii_parse_pkg_list(pl, g_ram + a1, total_len);
        *(uint64_t *)(g_ram + a3) = pl->handle;
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_HII_REM_PKG_LIST: {
        HiiPkgList *pl = hii_find_list(a1);
        if (!pl) { ret = XEFI_NOT_FOUND; break; }
        hii_free_list(pl);
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_HII_UPD_PKG_LIST: {
        HiiPkgList *pl = hii_find_list(a1);
        if (!pl || !a2 || !bm_span(a2, 20, g_ram_size)) { ret = XEFI_INVALID_PARAMETER; break; }
        uint32_t total_len = 0;
        memcpy(&total_len, g_ram + a2 + 16, 4);
        if (total_len < 20 || !bm_span(a2, total_len, g_ram_size)) { ret = XEFI_INVALID_PARAMETER; break; }
        uint64_t h = pl->handle, dh = pl->driver_handle;
        hii_free_list(pl);
        pl->used = true; pl->handle = h; pl->driver_handle = dh;
        hii_parse_pkg_list(pl, g_ram + a2, total_len);
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_HII_LIST_PKG_LISTS: {
        /* (This, PackageType, PackageGuid, HandleBufferLength, Handle) */
        uint64_t ptype = a1;
        const XGuid *pg = (a2 && bm_span(a2, 16, g_ram_size)) ? (const XGuid *)(g_ram + a2) : NULL;
        uint64_t *blen = (a3 && bm_span(a3, 8, g_ram_size)) ? (uint64_t *)(g_ram + a3) : NULL;
        uint64_t hbuf = arg_n(ctx, 4);
        if (!blen) { ret = XEFI_INVALID_PARAMETER; break; }
        uint64_t hits[HII_MAX_LISTS];
        size_t nh = 0;
        for (int i = 0; i < HII_MAX_LISTS; i++) {
            if (!g_hii_lists[i].used) continue;
            if (ptype == 0x00 || ptype == 0x04 /* ALL or STRINGS */) {
                if (pg && !guid_eq(&g_hii_lists[i].guid, pg)) continue;
                hits[nh++] = g_hii_lists[i].handle;
            }
        }
        uint64_t need = (uint64_t)nh * 8ULL;
        if (!nh) { *blen = 0; ret = XEFI_NOT_FOUND; break; }
        if (*blen < need || !hbuf || !bm_span(hbuf, need, g_ram_size)) {
            *blen = need;
            ret = XEFI_BUFFER_TOO_SMALL;
            break;
        }
        memcpy(g_ram + hbuf, hits, (size_t)need);
        *blen = need;
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_HII_EXP_PKG_LISTS: {
        uint64_t *bsz = (a2 && bm_span(a2, 8, g_ram_size)) ? (uint64_t *)(g_ram + a2) : NULL;
        if (!bsz) { ret = XEFI_INVALID_PARAMETER; break; }
        if (a1) {
            HiiPkgList *pl = hii_find_list(a1);
            if (!pl || !pl->raw_copy) { ret = XEFI_NOT_FOUND; break; }
            if (*bsz < pl->raw_len || !a3 || !bm_span(a3, pl->raw_len, g_ram_size)) {
                *bsz = pl->raw_len; ret = XEFI_BUFFER_TOO_SMALL; break;
            }
            memcpy(g_ram + a3, pl->raw_copy, pl->raw_len);
            *bsz = pl->raw_len;
            ret = XEFI_SUCCESS;
        } else {
            uint64_t tot = 0;
            for (int i = 0; i < HII_MAX_LISTS; i++)
                if (g_hii_lists[i].used && g_hii_lists[i].raw_copy) tot += g_hii_lists[i].raw_len;
            if (*bsz < tot || !a3 || !bm_span(a3, tot, g_ram_size)) {
                *bsz = tot; ret = XEFI_BUFFER_TOO_SMALL; break;
            }
            uint64_t off = 0;
            for (int i = 0; i < HII_MAX_LISTS; i++) {
                if (g_hii_lists[i].used && g_hii_lists[i].raw_copy) {
                    memcpy(g_ram + a3 + off, g_hii_lists[i].raw_copy, g_hii_lists[i].raw_len);
                    off += g_hii_lists[i].raw_len;
                }
            }
            *bsz = tot;
            ret = XEFI_SUCCESS;
        }
        break;
    }
    case SVC_HII_REG_NOTIFY:
    case SVC_HII_UNREG_NOTIFY:
        ret = XEFI_SUCCESS; break;
    case SVC_HII_FIND_KBD:
    case SVC_HII_GET_KBD:
        ret = XEFI_NOT_FOUND; break;
    case SVC_HII_SET_KBD:
        ret = XEFI_UNSUPPORTED; break;
    case SVC_HII_GET_PKG_HANDLE: {
        HiiPkgList *pl = hii_find_list(a1);
        if (!pl || !a2 || !bm_span(a2, 8, g_ram_size)) { ret = XEFI_NOT_FOUND; break; }
        *(uint64_t *)(g_ram + a2) = pl->driver_handle;
        ret = XEFI_SUCCESS;
        break;
    }

    /* ---- HII String ---- */
    case SVC_HIIS_NEW_STR: {
        /* (This, PackageList, StringIdOut, Language, LanguageName, String, StringFontInfo) */
        HiiPkgList *pl = hii_find_list(a1);
        uint16_t *id_out = (a2 && bm_span(a2, 2, g_ram_size)) ? (uint16_t *)(g_ram + a2) : NULL;
        const char *lang = (a3 && bm_span(a3, 1, g_ram_size)) ? (const char *)(g_ram + a3) : "en-US";
        uint64_t str_gpa = arg_n(ctx, 5);
        if (!pl || !id_out || !str_gpa || !bm_span(str_gpa, 2, g_ram_size)) {
            ret = XEFI_INVALID_PARAMETER; break;
        }
        HiiLangTable *lt = hii_find_or_add_lang(pl, lang, true);
        if (!lt) { ret = XEFI_OUT_OF_RESOURCES; break; }
        const uint16_t *u16 = (const uint16_t *)(g_ram + str_gpa);
        size_t chars = u16_len(u16, 16384);
        uint16_t nid = lt->next_id ? lt->next_id : 1;
        if (!hii_set_str_entry(lt, nid, u16, chars)) { ret = XEFI_OUT_OF_RESOURCES; break; }
        *id_out = nid;
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_HIIS_GET_STR: {
        /* (This, Language, PackageList, StringId, String, StringSize, StringFontInfo) */
        const char *lang = (a1 && bm_span(a1, 1, g_ram_size)) ? (const char *)(g_ram + a1) : "en-US";
        HiiPkgList *pl = hii_find_list(a2);
        uint16_t sid = (uint16_t)a3;
        uint64_t str_gpa = arg_n(ctx, 4);
        uint64_t sz_gpa  = arg_n(ctx, 5);
        if (!pl || !sid || !sz_gpa || !bm_span(sz_gpa, 8, g_ram_size)) {
            ret = XEFI_INVALID_PARAMETER; break;
        }
        HiiLangTable *lt = hii_find_or_add_lang(pl, lang, false);
        if (!lt && pl->lang_count > 0) lt = hii_find_or_add_lang(pl, "en-US", false);
        if (!lt && pl->lang_count > 0) lt = &pl->langs[0];
        const HiiStrEntry *e = hii_lookup_str(lt, sid);
        if (!e && pl->lang_count > 0) {
            for (size_t i = 0; i < pl->lang_count && !e; i++)
                e = hii_lookup_str(&pl->langs[i], sid);
        }
        if (!e) { ret = XEFI_NOT_FOUND; break; }
        uint64_t need = (uint64_t)(e->chars + 1) * 2ULL;
        uint64_t *szp = (uint64_t *)(g_ram + sz_gpa);
        if (*szp < need || !str_gpa || !bm_span(str_gpa, need, g_ram_size)) {
            *szp = need;
            ret = XEFI_BUFFER_TOO_SMALL;
            break;
        }
        memcpy(g_ram + str_gpa, e->text, (size_t)need);
        *szp = need;
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_HIIS_SET_STR: {
        /* (This, PackageList, StringId, Language, String, StringFontInfo) */
        HiiPkgList *pl = hii_find_list(a1);
        uint16_t sid = (uint16_t)a2;
        const char *lang = (a3 && bm_span(a3, 1, g_ram_size)) ? (const char *)(g_ram + a3) : "en-US";
        uint64_t str_gpa = arg_n(ctx, 4);
        if (!pl || !sid || !str_gpa || !bm_span(str_gpa, 2, g_ram_size)) {
            ret = XEFI_INVALID_PARAMETER; break;
        }
        HiiLangTable *lt = hii_find_or_add_lang(pl, lang, true);
        if (!lt) { ret = XEFI_OUT_OF_RESOURCES; break; }
        const uint16_t *u16 = (const uint16_t *)(g_ram + str_gpa);
        size_t chars = u16_len(u16, 16384);
        ret = hii_set_str_entry(lt, sid, u16, chars) ? XEFI_SUCCESS : XEFI_OUT_OF_RESOURCES;
        break;
    }
    case SVC_HIIS_GET_LANGS: {
        /* (This, PackageList, Languages, LanguagesSize) */
        HiiPkgList *pl = hii_find_list(a1);
        uint64_t *szp = (a3 && bm_span(a3, 8, g_ram_size)) ? (uint64_t *)(g_ram + a3) : NULL;
        if (!pl || !szp) { ret = XEFI_INVALID_PARAMETER; break; }
        char joined[256];
        size_t pos = 0;
        joined[0] = '\0';
        for (size_t i = 0; i < pl->lang_count; i++) {
            if (i) dp_append_str(joined, sizeof(joined), &pos, ";");
            dp_append_str(joined, sizeof(joined), &pos, pl->langs[i].lang);
        }
        if (!pos) dp_append_str(joined, sizeof(joined), &pos, "en-US");
        uint64_t need = pos + 1;
        if (*szp < need || !a2 || !bm_span(a2, need, g_ram_size)) {
            *szp = need; ret = XEFI_BUFFER_TOO_SMALL; break;
        }
        memcpy(g_ram + a2, joined, (size_t)need);
        *szp = need;
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_HIIS_GET_SEC_LANGS:
        ret = XEFI_NOT_FOUND; break;

    /* ---- DevicePathToText / FromText / Utilities (NOTE: NO `This` pointer!) ---- */
    case SVC_DP_NODE_TO_TEXT: ret = dp_to_text_pool(a0, true); break;
    case SVC_DP_PATH_TO_TEXT: ret = dp_to_text_pool(a0, false); break;
    case SVC_DP_TEXT_TO_NODE: ret = dp_from_text_pool(a0, true); break;
    case SVC_DP_TEXT_TO_PATH: ret = dp_from_text_pool(a0, false); break;
    case SVC_DPU_GET_SIZE:    ret = dp_size_bytes(a0); break;
    case SVC_DPU_DUP:         ret = dp_duplicate(a0); break;
    case SVC_DPU_APPEND_PATH: {
        uint64_t s1 = dp_size_bytes(a0), s2 = dp_size_bytes(a1);
        if (!s1 && !s2) {
            uint64_t e = uefi_pool_alloc(4);
            if (e) { g_ram[e]=0x7F; g_ram[e+1]=0xFF; g_ram[e+2]=4; g_ram[e+3]=0; }
            ret = e; break;
        }
        if (!s1) { ret = dp_duplicate(a1); break; }
        if (!s2) { ret = dp_duplicate(a0); break; }
        uint64_t tot = (s1 - 4ULL) + s2;
        uint64_t dst = uefi_pool_alloc(tot);
        if (dst) {
            memcpy(g_ram + dst, g_ram + a0, (size_t)(s1 - 4ULL));
            memcpy(g_ram + dst + (s1 - 4ULL), g_ram + a1, (size_t)s2);
        }
        ret = dst;
        break;
    }
    case SVC_DPU_APPEND_NODE: {
        if (!a1 || !bm_span(a1, 4, g_ram_size)) { ret = dp_duplicate(a0); break; }
        uint16_t nlen = *(const uint16_t *)(g_ram + a1 + 2);
        if (nlen < 4 || !bm_span(a1, nlen, g_ram_size)) { ret = 0; break; }
        uint64_t s1 = a0 ? dp_size_bytes(a0) : 0;
        uint64_t pre = (s1 >= 4) ? (s1 - 4ULL) : 0ULL;
        uint64_t dst = uefi_pool_alloc(pre + nlen + 4ULL);
        if (dst) {
            if (pre) memcpy(g_ram + dst, g_ram + a0, (size_t)pre);
            memcpy(g_ram + dst + pre, g_ram + a1, nlen);
            uint8_t *end = g_ram + dst + pre + nlen;
            end[0] = 0x7F; end[1] = 0xFF; end[2] = 4; end[3] = 0;
        }
        ret = dst;
        break;
    }
    case SVC_DPU_APPEND_INST: {
        uint64_t s1 = dp_size_bytes(a0), s2 = dp_size_bytes(a1);
        if (!s1) { ret = dp_duplicate(a1); break; }
        if (!s2) { ret = dp_duplicate(a0); break; }
        uint64_t dst = uefi_pool_alloc(s1 + s2);
        if (dst) {
            memcpy(g_ram + dst, g_ram + a0, (size_t)s1);
            g_ram[dst + s1 - 3] = 0x01; /* END_INSTANCE_DEVICE_PATH_SUBTYPE */
            memcpy(g_ram + dst + s1, g_ram + a1, (size_t)s2);
        }
        ret = dst;
        break;
    }
    case SVC_DPU_NEXT_INST: {
        if (!a0 || !bm_span(a0, 8, g_ram_size)) { ret = 0; break; }
        uint64_t cur = *(uint64_t *)(g_ram + a0);
        if (!cur || !bm_span(cur, 4, g_ram_size)) { ret = 0; break; }
        uint64_t off = 0;
        bool multi = false;
        while (off < 65536ULL && bm_span(cur + off, 4, g_ram_size)) {
            uint8_t t = g_ram[cur + off], sub = g_ram[cur + off + 1];
            uint16_t l = *(const uint16_t *)(g_ram + cur + off + 2);
            if (l < 4 || !bm_span(cur + off, l, g_ram_size)) break;
            if (t == 0x7F) {
                multi = (sub == 0x01);
                off += l;
                break;
            }
            off += l;
        }
        uint64_t inst = uefi_pool_alloc(off);
        if (inst) {
            memcpy(g_ram + inst, g_ram + cur, (size_t)off);
            if (off >= 4) g_ram[inst + off - 3] = 0xFF;
        }
        *(uint64_t *)(g_ram + a0) = multi ? (cur + off) : 0ULL;
        if (a1 && bm_span(a1, 8, g_ram_size)) *(uint64_t *)(g_ram + a1) = off;
        ret = inst;
        break;
    }
    case SVC_DPU_IS_MULTI: {
        bool multi = false;
        if (a0 && bm_span(a0, 4, g_ram_size)) {
            uint64_t off = 0;
            while (off < 65536ULL && bm_span(a0 + off, 4, g_ram_size)) {
                uint8_t t = g_ram[a0 + off], sub = g_ram[a0 + off + 1];
                uint16_t l = *(const uint16_t *)(g_ram + a0 + off + 2);
                if (l < 4 || !bm_span(a0 + off, l, g_ram_size)) break;
                if (t == 0x7F) { multi = (sub == 0x01); break; }
                off += l;
            }
        }
        ret = multi ? 1ULL : 0ULL;
        break;
    }
    case SVC_DPU_CREATE_NODE: {
        uint16_t len = (uint16_t)a2;
        if (len < 4) { ret = 0; break; }
        uint64_t n = uefi_pool_alloc(len);
        if (n) {
            g_ram[n] = (uint8_t)a0;
            g_ram[n + 1] = (uint8_t)a1;
            *(uint16_t *)(g_ram + n + 2) = len;
        }
        ret = n;
        break;
    }

    /* ---- PCI Root Bridge I/O ---- */
    case SVC_PRB_PCI_RD:
    case SVC_PRB_PCI_WR: {
        /* (This, Width, Address, Count, Buffer) */
        uint32_t width = (uint32_t)a1;
        uint64_t addr  = a2;
        uint64_t cnt   = a3;
        uint64_t buf   = arg_n(ctx, 4);
        uint32_t step  = (width <= 3) ? (1U << width) : 4U;
        if (step > 4U) step = 4U;
        if (!buf || !cnt || !bm_span(buf, cnt * step, g_ram_size)) {
            ret = XEFI_INVALID_PARAMETER; break;
        }
        uint32_t bus  = (uint32_t)((addr >> 24) & 0xFFU);
        uint32_t dev  = (uint32_t)((addr >> 16) & 0x1FU);
        uint32_t func = (uint32_t)((addr >> 8)  & 0x07U);
        uint32_t reg  = (uint32_t)(addr & 0xFFU);
        bool is_w = (id == SVC_PRB_PCI_WR);
        for (uint64_t i = 0; i < cnt; i++) {
            uint32_t r = reg + (uint32_t)(i * step);
            uint32_t cf8 = 0x80000000U | (bus << 16) | (dev << 11) | (func << 8) | (r & 0xFCU);
            uint16_t port = (uint16_t)(0xCFCU + (r & 3U));
            if (is_w) {
                uint32_t val = 0;
                memcpy(&val, g_ram + buf + i * step, step);
                (void)bm_pc_pci_cfg_io_at(cf8, port, (int)step, true, val);
            } else {
                uint32_t val = 0xFFFFFFFFU;
                if (bus == 0) {
                    if (dev == 0 || dev == 1) val = bm_pc_pci_cfg_io_at(cf8, port, (int)step, false, 0);
                    else if (dev == 2 && !func) val = bm_ahci_pci_read(r, (int)step);
                    else if (dev == 3 && !func) val = bm_e1000_pci_read(r, (int)step);
                    else if (dev == 4 && !func && bm_uhci_ready()) val = bm_uhci_pci_read(r, (int)step);
                    else if (dev == 4 && func == 1 && bm_hda_ready()) val = bm_hda_pci_read(r, (int)step);
                    else if (dev == 5 && !func && bm_svga3_pt_active())
                        val = bm_svga3_pt_pci_read(0, 5, 0, r, (int)step);
                }
                memcpy(g_ram + buf + i * step, &val, step);
            }
        }
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_PRB_MEM_RD:
    case SVC_PRB_MEM_WR:
    case SVC_PRB_IO_RD:
    case SVC_PRB_IO_WR:
    case SVC_PRB_UNSUP:
        ret = XEFI_UNSUPPORTED; break;
    case SVC_PRB_FLUSH:
    case SVC_PRB_SET_ATTR:
        ret = XEFI_SUCCESS; break;
    case SVC_PRB_GET_ATTR:
        if (a1 && bm_span(a1, 8, g_ram_size)) *(uint64_t *)(g_ram + a1) = 0;
        if (a2 && bm_span(a2, 8, g_ram_size)) *(uint64_t *)(g_ram + a2) = 0;
        ret = XEFI_SUCCESS; break;
    case SVC_PRB_CONFIG:
        if (a1 && bm_span(a1, 8, g_ram_size)) *(uint64_t *)(g_ram + a1) = g_pci_cfg_end_gpa;
        ret = XEFI_SUCCESS; break;

    /* ---- Child Image Direct `ret` Trampoline ---- */
    case SVC_CHILD_RETURN:
        /* Custom stub saved child's RAX into RCX (a0) before invoking out 0xE9 */
        if (uefi_return_from_child(ctx, a0, 0, 0)) {
            *ret_out = ctx->x[0];
            return true;
        }
        g_image_exit_status = a0;
        g_image_exited = true;
        *ret_out = a0;
        return true;

    /* ---- Host-to-Guest Coroutine `ret` Trampoline ---- */
    case SVC_CORO_RET:
        return dispatch_coro_ret(ctx, a0, ret_out);

    default:
        return false;
    }
    *ret_out = ret;
    return true;
}
