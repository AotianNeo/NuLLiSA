static int find_ram_file(const char *, bool *);
static void normalize_u16_path(const uint16_t *, char *, size_t);
typedef struct {
    int id, file, drive, extra_disk; /* extra_disk: 0=primary/cdrom, >0 = extra disk index (extra_disk-1) */
    FirmwareMode firmware;
    bool usb;
    char label[96], path[132];
    const uint8_t *opts;
    unsigned len;
} BootCard;
static BootCard cards[BM_MAX_RAM_FILES + SLOTS + LINUX_MAX_EXTRA_DISKS + 6];
static int card_count, default_card, timeout_sec;
static uint8_t esp_hd[42];
static uint16_t read16(const void *p) {
    uint16_t n;
    memcpy(&n, p, 2);
    return n;
}
static int boot_timeout(void) {
    EfiVar *timeout = global_var(u"Timeout");
    int seconds = timeout && timeout->size == 2 ? read16(timeout->data) : 5;
    return seconds < 1 ? 1 : seconds > 15 ? 15 : seconds;
}
static int boot_id(EfiVar *v) {
    if (!v->attr || !guid_eq(&v->guid, &G_GLOBAL_VAR) || ulen(v->name) != 8 ||
        memcmp(v->name, u"Boot", 8))
        return -1;
    int id = 0;
    for (int i = 4; i < 8; i++) {
        int c = v->name[i];
        if (c >= '0' && c <= '9')
            id = id * 16 + c - '0';
        else if (c >= 'A' && c <= 'F')
            id = id * 16 + c - 'A' + 10;
        else
            return -1;
    }
    return id;
}
static int wide_bytes(uint8_t *dst, const char *s) {
    int i = 0;
    do {
        dst[i++] = *s;
        dst[i++] = 0;
    } while (*s++);
    return i;
}
static uint64_t create_option(int id, const char *label, const char *path) {
    uint8_t buf[MAX_DATA] = {1};
    int p = 6 + wide_bytes(buf + 6, label), start = p;
    if (esp_hd[0]) {
        memcpy(buf + p, esp_hd, 42);
        p += 42;
    }
    int len = 4 + wide_bytes(buf + p + 4, path);
    buf[p] = 4;
    buf[p + 1] = 4;
    buf[p + 2] = len;
    buf[p + 3] = len >> 8;
    p += len;
    memcpy(buf + p, "\x7f\xff\x04\x00", 4);
    p += 4;
    buf[4] = p - start;
    buf[5] = (p - start) >> 8;
    char16_t name[] = u"Boot0000";
    for (int j = 7; j >= 4; j--) {
        name[j] = "0123456789ABCDEF"[id & 15];
        id >>= 4;
    }
    return put_global(name, buf, p, 7);
}
static bool parse_option(EfiVar *v, BootCard *c, bool local) {
    uint8_t *b = v->data;
    if (v->size < 12 || !(b[0] & 1))
        return false;
    unsigned p = 6;
    while (p + 2 <= v->size && read16(b + p))
        p += 2;
    p += 2;
    unsigned end = p + read16(b + 4);
    if (end > v->size)
        return false;
    printable(c->label, sizeof c->label, (char16_t *)(b + 6));
    char norm[128] = {0};
    bool ended = false;
    while (p + 4 <= end) {
        unsigned n = read16(b + p + 2);
        if (n < 4 || p + n > end)
            return false;
        if (local && b[p] == 4 && b[p + 1] == 1 && esp_hd[41] == 2 &&
            (n != 42 || memcmp(b + p + 24, esp_hd + 24, 16)))
            return false;
        if (b[p] == 4 && b[p + 1] == 4) {
            if (n < 6 || (n & 1) || read16(b + p + n - 2) || n > 260)
                return false;
            uint16_t path[128];
            memcpy(path, b + p + 4, n - 4);
            normalize_u16_path(path, norm, sizeof norm);
            printable(c->path, sizeof c->path, path);
        }
        if (b[p] == 127 && b[p + 1] == 255) {
            ended = n == 4 && p + n == end;
            break;
        }
        p += n;
    }
    bool dir;
    if (!ended || !*norm || (c->file = find_ram_file(norm, &dir)) < 0)
        return false;
    c->drive = 0;
    c->opts = b + end;
    c->len = v->size - end;
    c->id = boot_id(v);
    if (!*c->label)
        snprintf(c->label, sizeof c->label, "Boot%04X", c->id);
    return true;
}
static bool fw_image_available(const char *name) {
#ifdef __linux__
    const char *dir = getenv("CHIMERA_FW_DIR");
    if (!dir || !*dir)
        dir = "/usr/share/nullisa";
    char full[PATH_MAX];
    int n = snprintf(full, sizeof full, "%s/%s", dir, name);
    if (n > 0 && (size_t)n < sizeof full && access(full, R_OK) == 0)
        return true;
    n = snprintf(full, sizeof full, "%s/%s.gz", dir, name);
    return n > 0 && (size_t)n < sizeof full && access(full, R_OK) == 0;
#else
    (void)name;
    return false;
#endif
}
static void boot_list(uint32_t part, const uint8_t *guid, bool gpt) {
    memset(esp_hd, 0, 42);
    if (gpt) {
        esp_hd[0] = 4;
        esp_hd[1] = 1;
        esp_hd[2] = 42;
        memcpy(esp_hd + 4, &part, 4);
        memcpy(esp_hd + 8, &g_part_lba_start, 8);
        memcpy(esp_hd + 16, &g_part_lba_count, 8);
        memcpy(esp_hd + 24, guid, 16);
        esp_hd[40] = esp_hd[41] = 2;
    }
    EfiVar *order = global_var(u"BootOrder"), *next = global_var(u"BootNext");
    int once = next && next->size == 2 ? read16(next->data) : -1;
    timeout_sec = boot_timeout();
    bool any = false, dir;
    for (int i = 0; i < SLOTS; i++)
        any |= boot_id(&g_vars[i]) >= 0;
    if (!order && !any) {
        uint16_t ids[2];
        int count = 0;
        if (find_ram_file("efi/microsoft/boot/bootmgfw.efi", &dir) >= 0 &&
            !create_option(1, "Windows Boot Manager", "\\EFI\\Microsoft\\Boot\\bootmgfw.efi"))
            ids[count++] = 1;
        if (find_ram_file("efi/boot/bootx64.efi", &dir) >= 0 &&
            !create_option(2, "EFI Fallback / CD", "\\EFI\\BOOT\\bootx64.efi"))
            ids[count++] = 2;
        if (count)
            put_global(u"BootOrder", ids, count * 2, 7);
        order = global_var(u"BootOrder");
    }
    memset(cards, 0, sizeof cards);
    card_count = default_card = 0;
    bool seen[SLOTS] = {0};
    int count = order ? order->size / 2 : 0;
    for (int j = 0; j <= count; j++)
        for (int i = 0; i < SLOTS; i++) {
            int id = boot_id(&g_vars[i]);
            if (id < 0 || seen[i] || (j < count && id != read16(order->data + 2 * j)))
                continue;
            seen[i] = true;
            if (parse_option(&g_vars[i], &cards[card_count], true)) {
                if (id == once)
                    default_card = card_count;
                card_count++;
            }
        }
    if (next && put_global(u"BootNext", NULL, 0, 0)) {
        fprintf(stderr, "[UEFI-BOOT] failed to consume BootNext, reverting to BootOrder\n");
        default_card = 0;
    }
    for (int i = 0; i < g_file_count; i++) {
        const char *s = g_files[i].path;
        if (!strcmp(s, "cdrom/efi/boot/grubx64.efi")) continue; /* shim companion */
        {
            const char *rel = s;
            if (!strncmp(rel, "disk", 4) && rel[4] >= '0' && rel[4] <= '9' && rel[5] == '/')
                rel += 6;
            else if (!strncmp(rel, "cdrom/", 6))
                rel += 6;
            if (!strncmp(rel, "ventoy/", 7)) continue; /* Ventoy internal helper/driver EFI */
        }
        int len = strlen(s);
        if (len < 5 || strcmp(s + len - 4, ".efi"))
            continue;
        /* Skip real PE images built for non-x86_64 architectures (e.g. bootia32/bootaa64/bootmips on Ventoy) */
        if (g_files[i].data && g_files[i].size >= 64 &&
            g_files[i].data[0] == 'M' && g_files[i].data[1] == 'Z') {
            uint32_t pe_off = 0;
            memcpy(&pe_off, g_files[i].data + 60, 4);
            if ((uint64_t)pe_off + 24ULL <= g_files[i].size &&
                !memcmp(g_files[i].data + pe_off, "PE\0\0", 4)) {
                uint16_t mach = 0;
                memcpy(&mach, g_files[i].data + pe_off + 4, 2);
                if (mach != 0x8664U)
                    continue;
            }
        }
        int j = 0;
        while (j < card_count && cards[j].file != i)
            j++;
        if (j < card_count)
            continue;
        /* Extra disk (USB / secondary HDD) files use "disk<k>/" prefix */
        if (!strncmp(s, "disk", 4) && s[4] >= '0' && s[4] <= '9' && s[5] == '/') {
            int didx = s[4] - '0';
            const char *sub = s + 6;
            if (!strcmp(sub, "efi/boot/grubx64.efi")) {
                char peer[48];
                bool peer_dir = false;
                snprintf(peer, sizeof peer, "disk%d/efi/boot/bootx64.efi", didx);
                if (find_ram_file(peer, &peer_dir) >= 0) continue; /* shim companion */
            }
            const LinuxExtraDisk *ed = linux_extra_disk_get(didx);
            BootCard *c = &cards[card_count++];
            *c = (BootCard){.id = -1, .file = i, .extra_disk = didx + 1, .usb = ed ? ed->is_usb : false};
            snprintf(c->path, sizeof c->path, "\\%s", sub);
            for (char *p = c->path; *p; p++)
                if (*p == '/')
                    *p = '\\';
            const char *base = strrchr(c->path, '\\');
            base = base ? base + 1 : c->path;
            const char *dlabel = (ed && ed->label[0]) ? ed->label : "Extra Disk";
            if (strstr(sub, "bootmgfw.efi"))
                snprintf(c->label, sizeof c->label, "Windows (%s)", dlabel);
            else if (!strcmp(sub, "efi/boot/bootx64.efi"))
                snprintf(c->label, sizeof c->label, "%s", dlabel);
            else
                snprintf(c->label, sizeof c->label, "%s (%s)", base, dlabel);
            continue;
        }
        BootCard *c = &cards[card_count++];
        *c = (BootCard){.id = -1, .file = i};
        snprintf(c->path, sizeof c->path, "\\%s", s);
        for (char *p = c->path; *p; p++)
            if (*p == '/')
                *p = '\\';
        snprintf(c->label, sizeof c->label, "%.95s", strrchr(c->path, '\\') + 1);
        if(!strcmp(s,"cdrom/efi/boot/bootx64.efi")) strcpy(c->label,"UEFI x64 (CD/DVD)");
    }
    for (int d=128; d<=224; d+=96) {
        if (!bm_bios_probe(d)) continue;
        BootCard *item=&cards[card_count++];
        *item=(BootCard){.file=-1,.id=-1,.drive=d};
        strcpy(item->label,d==128?"Legacy BIOS (HDD)":"Legacy BIOS (CD/DVD)");
        strcpy(item->path,d==128?"Legacy MBR / Drive 0x80":"El Torito BIOS / Drive 0xE0");
        fprintf(stderr,"[UEFI-BOOT] %s %s\n",item->label,item->path);
    }
    int ed_cnt = linux_extra_disk_count();
    for (int k = 0; k < ed_cnt; k++) {
        const LinuxExtraDisk *ed = linux_extra_disk_get(k);
        if (!ed || !ed->has_bios_mbr) continue;
        BootCard *item = &cards[card_count++];
        *item = (BootCard){.file = -1, .id = -1, .drive = 128, .extra_disk = k + 1, .usb = ed->is_usb};
        snprintf(item->label, sizeof item->label, "Legacy %s", ed->label[0] ? ed->label : ed->dev_path);
        snprintf(item->path, sizeof item->path, "Legacy MBR / %s", ed->dev_path);
        fprintf(stderr, "[UEFI-BOOT] %s %s\n", item->label, item->path);
    }
    bool have_uefi_card = false, have_bios_card = false;
    for (int i = 0; i < card_count; i++) {
        if (cards[i].drive) have_bios_card = true;
        else if (cards[i].file >= 0) have_uefi_card = true;
    }
    if (fw_image_available("ovmf_code.fd") && (picker_force_native || !have_uefi_card))
        cards[card_count++] = (BootCard){.id = -1, .file = -1, .firmware = FW_OVMF,
            .label = "EDK2 OVMF (UEFI)", .path = "O  /  Start OVMF from reset"};
    if (fw_image_available("seabios.bin") && (picker_force_native || !have_bios_card))
        cards[card_count++] = (BootCard){.id = -1, .file = -1, .firmware = FW_SEABIOS,
            .label = "SeaBIOS (Legacy BIOS)", .path = "B  /  Start SeaBIOS from reset"};
    fprintf(stderr, "[UEFI-BOOT] cards=%d BootOrder=%u BootNext=%d default=%d timeout=%d\n", card_count,
            count, once, default_card, timeout_sec);
}
static bool promote(BootCard *c) {
    if (c->drive || c->extra_disk || c->firmware != FW_NATIVE) return false;
    if (c->id < 0) {
        int id = 0;
        for (;; id++) {
            int i = 0;
            while (i < SLOTS && boot_id(&g_vars[i]) != id)
                i++;
            if (i == SLOTS)
                break;
        }
        if (create_option(id, c->label, c->path))
            return false;
        c->id = id;
    }
    uint16_t ids[MAX_DATA / 2] = {c->id};
    int n = 1;
    EfiVar *order = global_var(u"BootOrder");
    if (order)
        for (unsigned i = 0; i + 2 <= order->size; i += 2) {
            uint16_t id = read16(order->data + i);
            if (id != c->id) {
                if (n == MAX_DATA / 2)
                    return false;
                ids[n++] = id;
            }
        }
    return !put_global(u"BootOrder", ids, n * 2, 7) && !nv_error;
}
