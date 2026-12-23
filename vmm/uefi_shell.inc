// Runs synchronously while the picker owns input and the framebuffer.
#include "bm_ahci.h"
#include "bm_e1000.h"
#include "bm_hda.h"
#include "bm_uhci.h"
#include "shell_font.h"
#include <ctype.h>
#include <stdarg.h>

enum {
    SHELL_RET_MENU = -2,
    SHELL_RET_BOOT = -1,
    CYAN = 0x62dfff,
    YELLOW = 0xffdc65,
    RED = 0xff6767,
    COLS = 128,
    ROWS = 44
};
typedef struct {
    char log[ROWS][COLS + 1], cwd[128];
    unsigned color[ROWS];
    int rows;
    bool fs;
} Terminal;
static void output(Terminal *t, unsigned color, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));
static void output(Terminal *t, unsigned color, const char *fmt, ...) {
    char buf[768];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    for (char *p = buf; *p; p++)
        if ((unsigned char)*p < 32)
            *p = ' ';
    fprintf(stderr, "%s\n", buf);
    const char *p = buf;
    do {
        if (t->rows == ROWS - 1) {
            memmove(t->log, t->log + 1, (ROWS - 2) * sizeof t->log[0]);
            memmove(t->color, t->color + 1, (ROWS - 2) * sizeof(unsigned));
            t->rows--;
        }
        size_t n = strnlen(p, COLS);
        memcpy(t->log[t->rows], p, n);
        t->log[t->rows][n] = 0;
        t->color[t->rows++] = color;
        p += n;
    } while (*p);
}
#define say(...) output(t, WHITE, __VA_ARGS__)
static void draw_line(BootMenuCtx *m, int row, const char *s, unsigned color, int cursor) {
    for (int x = 0; x < COLS; x++) {
        int c = *s ? (unsigned char)*s++ : 32;
        for (int j = 0; j < 16; j++) {
            uint32_t *dst = m->vfb + (32 + row * 16 + j) * m->pitch_px + 8 * x;
            unsigned mask = mono[c >= 32 && c <= 126 ? c - 32 : 31][j];
            for (int b = 0; b < 8; b++)
                dst[b] = (!!(mask & (128 >> b)) ^ (cursor == x)) ? color : 0x080d16;
        }
    }
}
static void render_shell(BootMenuCtx *m, Terminal *t, const char *input, int pos, bool full) {
    if (!m->vfb || m->w < 1024 || m->h < 768 || m->pitch_px < m->w)
        return;
    if (full) {
        memset(m->vfb, 0, m->pitch_px * m->h * 4);
        for (int i = 0; i < ROWS; i++)
            draw_line(m, i, i < t->rows ? t->log[i] : "", t->color[i], -1);
    }
    int skip = pos < COLS ? 0 : pos - COLS + 1;
    draw_line(m, t->rows, input + skip, YELLOW, pos - skip);
    bmenu_mirror_fb(m, 0, m->h);
}
static void windows_path(char *p) {
    for (; *p; p++)
        if (*p == '/')
            *p = '\\';
}
static bool resolve(const char *cwd, const char *s, char *out) {
    char buf[512];
    if (!strncasecmp(s, "fs0:", 4))
        s += 4;
    if (strlen(s) >= sizeof buf)
        return false;
    strcpy(buf, s);
    strcpy(out, *s == '/' || *s == '\\' ? "" : cwd);
    for (char *p = buf; *p; p++)
        *p = tolower((unsigned char)*p);
    char *save = NULL;
    for (char *p = strtok_r(buf, "/\\", &save); p; p = strtok_r(NULL, "/\\", &save)) {
        if (!strcmp(p, "."))
            continue;
        if (!strcmp(p, "..")) {
            char *q = strrchr(out, '/');
            if (q)
                *q = 0;
            else
                *out = 0;
            continue;
        }
        if (strlen(out) + strlen(p) + !!*out >= 128)
            return false;
        if (*out)
            strcat(out, "/");
        strcat(out, p);
    }
    return true;
}
static void guid_text(char *out, const void *data) {
    const unsigned char *b = data;
    for (int i = 0; i < 16; i++) {
        if (i == 4 || i == 6 || i == 8 || i == 10)
            *out++ = '-';
        sprintf(out, "%02x", b[i < 4 ? 3 - i : i < 8 ? i ^ 1 : i]);
        out += 2;
    }
}
static void hex_row(Terminal *t, const uint8_t *b, int n) {
    char hex[49] = {0}, ascii[17] = {0};
    for (int j = 0; j < n; j++) {
        sprintf(hex + 3 * j, "%02x ", b[j]);
        ascii[j] = isprint(b[j]) ? b[j] : '.';
    }
    say("  %-48s |%s|", hex, ascii);
}
static EfiVar *by_id(int id) {
    for (int i = 0; i < SLOTS; i++)
        if (boot_id(g_vars + i) == id)
            return g_vars + i;
    return NULL;
}
static bool number(const char *s, unsigned *val) {
    char *end;
    unsigned long n = strtoul(s, &end, 10);
    if (!*s || *end || n > 65535)
        return false;
    *val = n;
    return true;
}
static bool executable(int idx) {
    if (idx < 0)
        return false;
    const char *p = strrchr(g_files[idx].path, '.');
    return p && !strcasecmp(p, ".efi");
}
static bool config_boot(Terminal *t, int ac, char **v) {
    EfiVar *o = global_var(u"BootOrder");
    uint16_t ids[MAX_DATA / 2];
    if (o && o->size % 2)
        return false;
    unsigned n = o ? o->size / 2 : 0;
    if (n)
        memcpy(ids, o->data, 2 * n);
    if (ac < 3 || strcasecmp(v[1], "boot"))
        return false;
    const char *op = v[2];
    if (!strcasecmp(op, "dump")) {
        EfiVar *next = global_var(u"BootNext");
        char once[24] = "none";
        if (next && next->size == 2)
            sprintf(once, "Boot%04X", read16(next->data));
        output(t, CYAN, "BootOrder   BootNext=%s   Timeout=%us", once,
               boot_timeout());
        for (unsigned i = 0; i < n + SLOTS; i++) {
            EfiVar *e = i < n ? by_id(ids[i]) : g_vars + (i - n);
            int id = i < n ? ids[i] : boot_id(e);
            if (i >= n) {
                unsigned j = 0;
                while (j < n && ids[j] != id)
                    j++;
                if (id < 0 || j < n)
                    continue;
            }
            BootCard c = {0};
            if (e) {
                EfiVar copy = *e;
                copy.data[0] |= 1;
                parse_option(&copy, &c, false);
            }
            char index[16] = "--";
            if (i < n)
                sprintf(index, "%02u", i);
            say("%s Boot%04X  %-8s  %-24s  %s", index, id,
                !e               ? "Missing"
                : e->data[0] & 1 ? "Active"
                                 : "Inactive",
                c.label, c.path);
        }
        return true;
    }
    unsigned i, j;
    if (ac < 4 || !number(v[3], &i) || i > n)
        return false;
    if (!strcasecmp(op, "add")) {
        bool dir;
        char path[132] = "\\";
        if (ac != 6 || n == MAX_DATA / 2 || !resolve(t->cwd, v[4], path + 1) || strlen(path) > 127 ||
            !executable(find_ram_file(path + 1, &dir)))
            return false;
        windows_path(path);
        int id = 0;
        while (by_id(id))
            id++;
        if (create_option(id, v[5], path))
            return false;
        memmove(ids + i + 1, ids + i, 2 * (n - i));
        ids[i] = id;
        n++;
    } else {
        if (i == n)
            return false;
        uint16_t id = ids[i];
        if (!strcasecmp(op, "next") && ac == 4)
            return !put_global(u"BootNext", &id, 2, 7);
        if (!strcasecmp(op, "mv") && ac == 5 && number(v[4], &j) && j < n) {
            while (i != j) {
                unsigned k = i < j ? i + 1 : i - 1;
                ids[i] = ids[k];
                i = k;
            }
            ids[j] = id;
        } else if (!strcasecmp(op, "rm") && ac == 4) {
            EfiVar *e = by_id(id);
            if (e)
                memset(e, 0, sizeof *e);
            EfiVar *next = global_var(u"BootNext");
            if (next && next->size == 2 && read16(next->data) == id)
                memset(next, 0, sizeof *next);
            unsigned k = 0;
            for (j = 0; j < n; j++)
                if (ids[j] != id)
                    ids[k++] = ids[j];
            n = k;
        } else
            return false;
    }
    return !put_global(u"BootOrder", ids, 2 * n, 7);
}
// Stage multi-variable changes and commit one private NVRAM generation.
static bool bcfg(Terminal *t, int ac, char **v) {
    if (ac == 3 && !strcasecmp(v[2], "dump"))
        return config_boot(t, ac, v);
    EfiVar *backup = malloc(sizeof g_vars);
    if (!backup)
        return false;
    memcpy(backup, g_vars, sizeof g_vars);
    nv_staging = true;
    bool ok = config_boot(t, ac, v);
    nv_staging = false;
    if (ok)
        ok = !nv_readonly && !nv_save();
    if (!ok)
        memcpy(g_vars, backup, sizeof g_vars);
    free(backup);
    return ok;
}
static void show_pci(Terminal *t) {
    const char *labels[] = {"Host bridge", "ISA", "AHCI", "E1000", "UHCI", "HDA", "SVGA3"};
    for (int i = 0; i < 7; i++) {
        int d = i < 5 ? i : i - 1, f = i == 5;
        unsigned val = i < 2    ? bm_pc_pci_cfg_io_at(0x80000000u | (d << 11), 0xcfc, 4, false, 0)
                       : i == 2 ? bm_ahci_pci_read(0, 4)
                       : i == 3 ? bm_e1000_pci_read(0, 4)
                       : i == 4 ? (bm_uhci_ready() ? bm_uhci_pci_read(0, 4) : UINT32_MAX)
                       : i == 5 ? (bm_hda_ready() ? bm_hda_pci_read(0, 4) : UINT32_MAX)
                                : bm_svga3_pt_pci_read(0, d, f, 0, 4);
        if (val != UINT32_MAX)
            say("0:%d.%d   %04x:%04x   %s", d, f, val & 65535, val >> 16, labels[i]);
    }
}
static const char commands[] = "bios help ? exit cls clear ver map fs0: ls dir cd pwd cat type hexdump bcfg "
                               "dmpstore setvar rmvar pci memmap date time reset";
#define cmd(s) (!strcasecmp(v[0], s))
static int execute_line(BootMenuCtx *m, Terminal *t, char *line) {
    char *v[10] = {0};
    int ac = 0;
    while (*line) {
        while (*line == ' ')
            line++;
        if (!*line)
            break;
        if (ac == 10)
            goto error;
        bool quoted = *line == '"';
        if (quoted)
            line++;
        v[ac++] = line;
        while (*line && *line != (quoted ? '"' : ' '))
            line++;
        if (quoted && !*line)
            goto error;
        if (*line)
            *line++ = 0;
    }
    if (!ac)
        return WAIT;
    const char *arg = ac > 1 ? v[1] : "";
    if (cmd("bios")) {
        if (ac>2) goto error;
        for (int i=0;i<card_count;i++)
            if (cards[i].drive && (!*arg || !strcasecmp(arg,cards[i].drive==128?"hdd":"cd"))) {
                m->sel=i;
                return SHELL_RET_BOOT;
            }
        goto error;
    }
    if (cmd("exit"))
        return SHELL_RET_MENU;
    if (cmd("reset")) {
        if (ac > 2)
            goto error;
        if (ac == 1 || !strcasecmp(arg, "-c"))
            return RESTART;
        if (!strcasecmp(arg, "-s"))
            return SHUTDOWN;
        if (!strcasecmp(arg, "-fwui"))
            return OUTER;
        goto error;
    }
    if (cmd("cls") || cmd("clear")) {
        t->rows = 0;
        fprintf(stderr, "\033[2J\033[H");
    } else if (cmd("help") || cmd("?")) {
        output(t, CYAN, "Commands   /   Tab completes names and paths   /   Up and Down recall history");
        say("bios [hdd|cd]    Boot a detected legacy disk");
        say("help | ?    ver    cls | clear    date    time    pci    memmap    map [-r]");
        say("fs0:    ls | dir [path]    cd [path]    pwd    cat | type file    hexdump file [length]");
        say("bcfg boot dump | add pos path \"description\" | rm pos | mv from to | next pos    (zero "
            "based)");
        say("dmpstore [name]    setvar name [value]    rmvar name    path.efi [arguments]");
        say("reset [-c | -s | -fwui]    exit [status] returns to Boot Picker");
    } else if (cmd("ver")) {
        output(t, CYAN, "UEFI Interactive Shell v2.2 (ChimeraVM-Linux x86_64 UEFI 2.70)");
        say("%d CPUs   %llu MiB RAM   %s   AHCI port %d", g_uefi_ncpus,
            (unsigned long long)((bm_low(g_ram_size) + bm_high(g_ram_size)) >> 20), bm_svga3_pt_active() ? "SVGA3-PT" : "GOP",
            g_ahci_boot_port);
        if (g_ram_size > X64_RSDP_GPA + 36 && g_ram) {
            uint64_t xsdt;
            memcpy(&xsdt, g_ram + X64_RSDP_GPA + 24, 8);
            say("ACPI RSDP %08llx   XSDT %08llx", X64_RSDP_GPA, (unsigned long long)xsdt);
        }
    } else if (cmd("map")) {
        if (ac > 2 || (ac == 2 && strcasecmp(arg, "-r")))
            goto error;
        char guid[37];
        guid_text(guid, esp_hd + 24);
        output(t, CYAN, "Mapping table");
        say("FS0:  ESP FAT32  GPT %s   LBA %llu..%llu", guid, (unsigned long long)g_part_lba_start,
            (unsigned long long)(g_part_lba_start + g_part_lba_count - 1));
        say("BLK0: AHCI HDD   %llu MiB", (unsigned long long)(g_raw_disk_size >> 20));
        uint64_t cd = bm_host_ahci_port_sectors(2);
        if (cd)
            say("BLK1: ATAPI CD-ROM   %llu blocks", (unsigned long long)cd);
    } else if (cmd("fs0:"))
        t->fs = true;
    else if (cmd("time") || cmd("date")) {
        time_t now = time(NULL);
        struct tm tm;
        gmtime_r(&now, &tm);
        char buf[64];
        strftime(buf, sizeof buf, cmd("date") ? "%Y-%m-%d" : "%H:%M:%S UTC", &tm);
        say("%s", buf);
    } else if (cmd("pci"))
        show_pci(t);
    else if (cmd("memmap")) {
        XMemDesc d[32];
        int n = describe_memory(d);
        output(t, CYAN, "Type    Physical start      Pages      Attributes");
        for (int i = 0; i < n; i++)
            say("%4u    %014llx  %10llu      %016llx", d[i].type, (unsigned long long)d[i].phys,
                (unsigned long long)d[i].pages, (unsigned long long)d[i].attr);
    } else if (cmd("bcfg")) {
        if (!bcfg(t, ac, v))
            goto error;
    } else if (cmd("setvar") || cmd("rmvar") || cmd("dmpstore")) {
        if ((cmd("setvar") && (ac < 2 || ac > 3)) || (cmd("dmpstore") && ac > 2))
            goto error;
        if (cmd("rmvar") || (cmd("setvar") && ac == 3)) {
            if (!*arg || strlen(arg) >= NAME_UNITS || ac != (cmd("rmvar") ? 2 : 3))
                goto error;
            char16_t name[NAME_UNITS];
            wide_bytes((uint8_t *)name, arg);
            if (set_var(name, &G_GLOBAL_VAR, ac == 3 ? 7 : 0, v[2], ac == 3 ? strlen(v[2]) : 0, false))
                goto error;
            if (nv_error)
                output(t, RED, "Change is volatile (NVRAM unavailable)");
        } else {
            bool found = false;
            for (int i = 0; i < SLOTS; i++) {
                EfiVar *e = g_vars + i;
                if (!e->attr)
                    continue;
                char name[NAME_UNITS], guid[37];
                printable(name, sizeof name, e->name);
                if (*arg && strcasecmp(name, arg))
                    continue;
                guid_text(guid, &e->guid);
                found = true;
                say("%s  %s  %s%s%s  %u bytes", name, guid, e->attr & 1 ? "NV+" : "",
                    e->attr & 2 ? "BS" : "", e->attr & 4 ? "+RT" : "", e->size);
                hex_row(t, e->data, e->size < 16 ? e->size : 16);
            }
            if (!found)
                goto error;
        }
    } else {
        bool list = cmd("ls") || cmd("dir"), cd = cmd("cd") || cmd("pwd"), hex = cmd("hexdump"),
             cat = cmd("cat") || cmd("type");
        char path[128];
        bool dir;
        if (!resolve(t->cwd, list || cd || hex || cat ? arg : v[0], path))
            goto error;
        int idx = find_ram_file(path, &dir);
        if (cd) {
            if (!dir)
                goto error;
            if (cmd("cd")) {
                strcpy(t->cwd, path);
                t->fs = true;
            }
            strcpy(path, t->cwd);
            windows_path(path);
            say("fs0:\\%s", path);
        } else if (list) {
            if (!dir && idx < 0)
                goto error;
            size_t n = strlen(path);
            for (int i = 0; i < g_file_count; i++) {
                const char *s = g_files[i].path;
                if (!dir && i != idx)
                    continue;
                if (dir && n) {
                    if (strncmp(s, path, n) || s[n] != '/')
                        continue;
                    s += n + 1;
                }
                const char *q = strchr(s, '/');
                if (dir && q) {
                    size_t len = q - g_files[i].path + 1;
                    int j = 0;
                    while (j < i && strncmp(g_files[i].path, g_files[j].path, len))
                        j++;
                    if (j == i)
                        say("    <DIR>   %.*s", (int)(q - s), s);
                } else
                    say("%9llu   %s", (unsigned long long)g_files[i].size, s);
            }
        } else if (idx < 0)
            goto error;
        else if (hex || cat) {
            const uint8_t *b = g_files[idx].data;
            size_t size = g_files[idx].size;
            if (hex) {
                if (ac > 2) {
                    char *end;
                    unsigned long len = strtoul(v[2], &end, 0);
                    if (*end)
                        goto error;
                    if (len < size)
                        size = len;
                }
                for (size_t i = 0; i < size; i += 16)
                    hex_row(t, b + i, size - i < 16 ? size - i : 16);
            } else {
                char buf[129];
                int n = 0;
                for (size_t i = 0; i < size; i++) {
                    if (b[i] == '\r')
                        continue;
                    if (b[i] != '\n')
                        buf[n++] = isprint(b[i]) ? b[i] : ' ';
                    if (n == 128 || b[i] == '\n') {
                        buf[n] = 0;
                        say("%s", buf);
                        n = 0;
                    }
                }
                if (n)
                    say("%.*s", n, buf);
            }
        } else if (executable(idx)) {
            if (!x64_header(g_files[idx].data, g_files[idx].size))
                goto error;
            static uint16_t opts[512];
            BootCard *c = &cards[card_count];
            *c = (BootCard){.id = -1, .file = idx};
            snprintf(c->path, sizeof c->path, "\\%s", path);
            windows_path(c->path);
            if (ac > 1) {
                char args[512] = "";
                for (int i = 1; i < ac; i++) {
                    if (i > 1)
                        strcat(args, " ");
                    strcat(args, v[i]);
                }
                c->opts = (uint8_t *)opts;
                c->len = wide_bytes((uint8_t *)opts, args);
            }
            m->sel = card_count;
            return SHELL_RET_BOOT;
        } else
            goto error;
    }
    return WAIT;
error:
    output(t, RED, "Command failed: %.100s   (type help for usage)", v[0]);
    return WAIT;
}
#undef cmd
#undef say
static int ascii_key(BootMenuCtx *m, int k) {
    if (k >= KEY_CNT && k < KEY_CNT + 128)
        return k - KEY_CNT;
    if (k == KEY_ENTER || k == KEY_KPENTER)
        return 13;
    if (k == KEY_TAB)
        return 9;
    if (k == KEY_BACKSPACE)
        return 8;
    if (k == KEY_SPACE)
        return 32;
    bool shift = false;
    for (int i = 0; i < 32; i++)
        shift |= m->dev[i].shift != 0;
    static const char normal[] = "  1234567890-=  qwertyuiop[]  asdfghjkl;'\x60 \\zxcvbnm,./";
    static const char upper[] = "  !@#$%^&*()_+  QWERTYUIOP{}  ASDFGHJKL:\"~ |ZXCVBNM<>?";
    if (k < 2 || k > KEY_SLASH || normal[k] == ' ')
        return 0;
    if (m->ctrl)
        return upper[k] & 31;
    return shift ? upper[k] : normal[k];
}
static void complete_line(Terminal *t, char *line) {
    char *word = strrchr(line, ' ');
    word = word ? word + 1 : line;
    char names[sizeof commands];
    strcpy(names, commands);
    char *save = NULL;
    if (word == line && *word)
        for (char *s = strtok_r(names, " ", &save); s; s = strtok_r(NULL, " ", &save))
            if (!strncasecmp(word, s, strlen(word)) && strlen(s) < 512) {
                strcpy(word, s);
                return;
            }
    char path[128], prefix[512];
    strcpy(prefix, word);
    char *base = word;
    for (char *p = word; *p; p++)
        if (*p == '/' || *p == '\\' || *p == ':')
            base = p + 1;
    prefix[base - word] = 0;
    if (!resolve(t->cwd, prefix, path))
        return;
    size_t n = strlen(path);
    char best[130] = "";
    for (int i = 0; i < g_file_count; i++) {
        const char *s = g_files[i].path;
        if (n) {
            if (strncmp(s, path, n) || s[n] != '/')
                continue;
            s += n + 1;
        }
        if (strncasecmp(s, base, strlen(base)))
            continue;
        const char *q = strchr(s, '/');
        size_t len = q ? (size_t)(q - s + 1) : strlen(s);
        if (!*best) {
            memcpy(best, s, len);
            best[len] = 0;
        } else {
            size_t j = 0;
            while (j < len && best[j] == s[j])
                j++;
            best[j] = 0;
        }
    }
    windows_path(best);
    if (*best && base - line + strlen(best) < 512)
        strcpy(base, best);
}
static int run_uefi_shell(BootMenuCtx *m) {
    Terminal term = {0}, *t = &term;
    char history[16][512] = {0}, line[512] = "", prompt[144], input[672];
    int count = 0, h = 0, pos = 0;
    bool full = true;
    m->shell = true;
    fprintf(stderr, "[UEFI-BOOT] entering EFI Shell\n");
    char ver[] = "ver";
    execute_line(m, t, ver);
    output(t, WHITE, "Type help for commands or exit to return to the Boot Picker.");
    for (;;) {
        if (t->fs)
            snprintf(prompt, sizeof prompt, "fs0:\\%s> ", t->cwd);
        else
            strcpy(prompt, "Shell> ");
        windows_path(prompt);
        snprintf(input, sizeof input, "%s%s", prompt, line);
        render_shell(m, t, input, strlen(prompt) + pos, full);
        int n = strlen(line);
        if (full)
            fprintf(stderr, "%s", prompt);
        full = false;
        int k;
        do {
            k = bmenu_poll_event(m);
        } while (!k);
        int c = ascii_key(m, k);
        if (k == KEY_LEFT && pos)
            pos--;
        else if (k == KEY_RIGHT && pos < n)
            pos++;
        else if (k == KEY_UP || k == KEY_DOWN) {
            if (k == KEY_UP && h > 0 && h > count - 16)
                h--;
            if (k == KEY_DOWN && h < count)
                h++;
            strcpy(line, h == count ? "" : history[h % 16]);
            pos = strlen(line);
        } else if (c == 9) {
            complete_line(t, line);
            pos = strlen(line);
        } else if (c == 3 || c == 12) {
            if (c == 12) {
                t->rows = 0;
                fprintf(stderr, "\033[2J\033[H");
            } else
                fprintf(stderr, "^C\n");
            line[0] = 0;
            pos = 0;
            full = true;
            h = count;
            continue;
        } else if ((c == 8 || c == 127) && pos) {
            memmove(line + pos - 1, line + pos, n - pos + 1);
            pos--;
        } else if (c == 10 || c == 13 || (c == 4 && !n)) {
            if (c == 4)
                strcpy(line, "exit");
            fprintf(stderr, "\n");
            // The serial editor already echoed the command.
            if (t->rows == ROWS - 1) {
                memmove(t->log, t->log + 1, (ROWS - 2) * sizeof t->log[0]);
                memmove(t->color, t->color + 1, (ROWS - 2) * sizeof(unsigned));
                t->rows--;
            }
            snprintf(t->log[t->rows], COLS + 1, "%.128s", input);
            t->color[t->rows++] = YELLOW;
            if (*line)
                strcpy(history[count++ % 16], line);
            int r = execute_line(m, t, line);
            if (r != WAIT) {
                m->shell = false;
                return r;
            }
            *line = 0;
            pos = 0;
            full = true;
            h = count;
            continue;
        } else if (c >= 32 && c <= 126 && n < 511) {
            memmove(line + pos + 1, line + pos, n - pos + 1);
            line[pos++] = c;
            if (pos == n + 1) {
                fputc(c, stderr);
                continue;
            }
        } else
            continue;
        fprintf(stderr, "\r\033[K%s%s", prompt, line);
        if (pos < (int)strlen(line))
            fprintf(stderr, "\033[%dD", (int)strlen(line) - pos);
    }
}
