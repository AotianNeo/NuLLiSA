/* =========================================================================
 * Built-in Firmware PartitionDxe + FAT12/16/32 SimpleFileSystem Driver
 *
 * When a UEFI application (such as Ventoy's ventoy_x64.efi in Normal/Memdisk/
 * WIM/VHD mode, GRUB, or EDK2 Shell) installs a virtual EFI_BLOCK_IO_PROTOCOL
 * and calls BS->ConnectController(), real EDK2 firmware runs PartitionDxe +
 * FatDxe to discover El Torito EFI System Partitions, MBR/GPT FAT partitions,
 * or whole-disk FAT superfloppies and mount EFI_SIMPLE_FILE_SYSTEM_PROTOCOL
 * on child handles whose DevicePath extends the parent virtual BlockIo's
 * DevicePath (required by Ventoy's CompareMem prefix check).
 * ========================================================================= */

#define MAX_DYN_FS 16

typedef struct {
    bool     used;
    uint64_t handle;
    uint64_t fs_gpa;
    uint64_t blk_gpa;
    uint64_t media_gpa;
    uint64_t dp_gpa;
    uint8_t *img;
    uint64_t img_size;
    /* Parsed FAT12/16/32 geometry */
    int      fat_bits; /* 12, 16, or 32 */
    uint32_t bps;
    uint32_t spc;
    uint32_t rsvd;
    uint32_t num_fats;
    uint32_t root_ents;
    uint32_t fat_secs;
    uint32_t root_clus;
    uint64_t fat_off;
    uint64_t root_off;
    uint64_t data_off;
    uint32_t total_clus;
    char     vol_label[16];
} DynFs;

static DynFs g_dyn_fs[MAX_DYN_FS];

static void dyn_fs_reset_all(void) {
    for (int i = 0; i < MAX_DYN_FS; i++) {
        if (g_dyn_fs[i].img) free(g_dyn_fs[i].img);
    }
    memset(g_dyn_fs, 0, sizeof(g_dyn_fs));
}

static int dyn_fs_find_by_fs_gpa(uint64_t fs_gpa) {
    if (!fs_gpa || fs_gpa == g_fs_gpa) return -1;
    for (int i = 0; i < MAX_DYN_FS; i++) {
        if (g_dyn_fs[i].used && g_dyn_fs[i].fs_gpa == fs_gpa) return i;
    }
    return -1;
}

static int dyn_fs_find_by_blk_gpa(uint64_t blk_gpa) {
    if (!blk_gpa || blk_gpa == g_blk_disk_gpa || blk_gpa == g_blk_part_gpa) return -1;
    for (int i = 0; i < MAX_DYN_FS; i++) {
        if (g_dyn_fs[i].used && g_dyn_fs[i].blk_gpa == blk_gpa) return i;
    }
    return -1;
}

static int dyn_fs_find_by_handle(uint64_t handle) {
    for (int i = 0; i < MAX_DYN_FS; i++) {
        if (g_dyn_fs[i].used && g_dyn_fs[i].handle == handle) return i;
    }
    return -1;
}

/* ---- FAT12 / FAT16 / FAT32 Read-Only Engine (with VFAT LFN) ---- */
static bool fat_parse_bpb(const uint8_t *bpb, uint64_t img_sz, DynFs *out) {
    if (img_sz < 512) return false;
    if (bpb[510] != 0x55 || bpb[511] != 0xAA) return false;
    uint16_t bps = *(const uint16_t *)(bpb + 11);
    uint8_t  spc = bpb[13];
    uint16_t rsvd = *(const uint16_t *)(bpb + 14);
    uint8_t  nfats = bpb[16];
    uint16_t root_ents = *(const uint16_t *)(bpb + 17);
    uint16_t tot16 = *(const uint16_t *)(bpb + 19);
    uint16_t fsz16 = *(const uint16_t *)(bpb + 22);
    uint32_t tot32 = *(const uint32_t *)(bpb + 32);
    uint32_t fsz32 = *(const uint32_t *)(bpb + 36);
    if (bps != 512 && bps != 1024 && bps != 2048 && bps != 4096) return false;
    if (!spc || (spc & (spc - 1)) != 0) return false;
    if (!rsvd || !nfats || nfats > 4) return false;
    uint32_t tot_sec = tot16 ? tot16 : tot32;
    uint32_t fat_sec = fsz16 ? fsz16 : fsz32;
    if (!tot_sec || !fat_sec) return false;
    uint32_t root_dir_secs = ((uint32_t)root_ents * 32U + bps - 1U) / bps;
    uint64_t data_sec_start = (uint64_t)rsvd + (uint64_t)nfats * fat_sec + root_dir_secs;
    if (data_sec_start >= tot_sec) return false;
    uint32_t data_secs = (uint32_t)(tot_sec - data_sec_start);
    uint32_t nclus = data_secs / spc;
    if (nclus < 16) return false;

    int bits = (nclus < 4085U) ? 12 : (nclus < 65525U ? 16 : 32);
    if (bits == 32 && root_ents != 0) return false;
    if (out) {
        out->fat_bits = bits;
        out->bps = bps;
        out->spc = spc;
        out->rsvd = rsvd;
        out->num_fats = nfats;
        out->root_ents = root_ents;
        out->fat_secs = fat_sec;
        out->root_clus = (bits == 32) ? *(const uint32_t *)(bpb + 44) : 0;
        out->fat_off = (uint64_t)rsvd * bps;
        out->root_off = ((uint64_t)rsvd + (uint64_t)nfats * fat_sec) * bps;
        out->data_off = data_sec_start * bps;
        out->total_clus = nclus;
        const uint8_t *lbl = (bits == 32) ? (bpb + 71) : (bpb + 43);
        int len = 11;
        while (len > 0 && (lbl[len - 1] == ' ' || lbl[len - 1] == 0)) len--;
        if (len > 0 && lbl[0] >= 0x20 && lbl[0] < 0x7F) {
            memcpy(out->vol_label, lbl, (size_t)len);
            out->vol_label[len] = 0;
        } else {
            snprintf(out->vol_label, sizeof(out->vol_label), "EFI_PART");
        }
    }
    return true;
}

static uint64_t fat_bpb_byte_size(const uint8_t *bpb) {
    if (bpb[510] != 0x55 || bpb[511] != 0xAA) return 0;
    uint16_t bps = *(const uint16_t *)(bpb + 11);
    uint16_t tot16 = *(const uint16_t *)(bpb + 19);
    uint32_t tot32 = *(const uint32_t *)(bpb + 32);
    uint32_t tot = tot16 ? tot16 : tot32;
    if ((bps != 512 && bps != 1024 && bps != 2048 && bps != 4096) || !tot) return 0;
    return (uint64_t)tot * bps;
}

static uint32_t fat_next_clus(const DynFs *fs, uint32_t cl) {
    if (cl < 2 || cl >= fs->total_clus + 2) return 0x0FFFFFFFU;
    if (fs->fat_bits == 12) {
        uint64_t off = fs->fat_off + (uint64_t)cl + ((uint64_t)cl >> 1);
        if (off + 2 > fs->img_size) return 0x0FFFFFFFU;
        uint16_t v = *(const uint16_t *)(fs->img + off);
        v = (cl & 1U) ? (uint16_t)(v >> 4) : (uint16_t)(v & 0x0FFFU);
        return (v >= 0x0FF8U) ? 0x0FFFFFFFU : v;
    } else if (fs->fat_bits == 16) {
        uint64_t off = fs->fat_off + (uint64_t)cl * 2ULL;
        if (off + 2 > fs->img_size) return 0x0FFFFFFFU;
        uint16_t v = *(const uint16_t *)(fs->img + off);
        return (v >= 0xFFF8U) ? 0x0FFFFFFFU : v;
    } else {
        uint64_t off = fs->fat_off + (uint64_t)cl * 4ULL;
        if (off + 4 > fs->img_size) return 0x0FFFFFFFU;
        uint32_t v = *(const uint32_t *)(fs->img + off) & 0x0FFFFFFFU;
        return (v >= 0x0FFFFFF8U) ? 0x0FFFFFFFU : v;
    }
}

static uint64_t fat_read_chain(const DynFs *fs, uint32_t start_cl, uint64_t pos,
                               uint64_t max_size, uint8_t *dst, uint64_t len) {
    if (pos >= max_size || !len) return 0;
    if (len > max_size - pos) len = max_size - pos;
    uint64_t cl_sz = (uint64_t)fs->bps * fs->spc;
    uint32_t cl = start_cl;
    uint64_t skip = pos / cl_sz;
    uint64_t off_in_cl = pos % cl_sz;
    for (uint64_t s = 0; s < skip && cl >= 2 && cl < fs->total_clus + 2; s++)
        cl = fat_next_clus(fs, cl);
    uint64_t done = 0;
    uint32_t guard = 0;
    while (done < len && cl >= 2 && cl < fs->total_clus + 2 && guard++ < 65536U) {
        uint64_t foff = fs->data_off + (uint64_t)(cl - 2U) * cl_sz + off_in_cl;
        uint64_t avail = cl_sz - off_in_cl;
        if (avail > len - done) avail = len - done;
        if (foff + avail > fs->img_size) break;
        memcpy(dst + done, fs->img + foff, (size_t)avail);
        done += avail;
        off_in_cl = 0;
        cl = fat_next_clus(fs, cl);
    }
    return done;
}

typedef struct {
    char     name[128];
    bool     is_dir;
    uint32_t start_clus;
    uint32_t size;
} FatDirEnt;

static bool fat_ci_eq(const char *a, const char *b) {
    while (*a && *b) {
        char ca = (*a >= 'A' && *a <= 'Z') ? (char)(*a + 32) : *a;
        char cb = (*b >= 'A' && *b <= 'Z') ? (char)(*b + 32) : *b;
        if (ca != cb) return false;
        a++; b++;
    }
    return *a == 0 && *b == 0;
}

static void fat_format_83(const uint8_t *e, char *out, size_t cap) {
    size_t p = 0;
    int nlen = 8;
    while (nlen > 0 && e[nlen - 1] == ' ') nlen--;
    for (int i = 0; i < nlen && p + 1 < cap; i++) out[p++] = (char)e[i];
    int elen = 3;
    while (elen > 0 && e[8 + elen - 1] == ' ') elen--;
    if (elen > 0 && p + 1 < cap) {
        out[p++] = '.';
        for (int i = 0; i < elen && p + 1 < cap; i++) out[p++] = (char)e[8 + i];
    }
    out[p] = 0;
}

static bool fat_read_dir_at(const DynFs *fs, uint32_t dir_clus, bool is_root,
                            const char *want_name, uint32_t want_idx, FatDirEnt *out) {
    /* Load directory bytes (root fixed area for FAT12/16, or cluster chain for subdirs/FAT32) */
    uint8_t *dir_buf = NULL;
    uint64_t dir_sz = 0;
    if (is_root && fs->fat_bits != 32) {
        dir_sz = (uint64_t)fs->root_ents * 32ULL;
        if (fs->root_off + dir_sz > fs->img_size) return false;
        dir_buf = fs->img + fs->root_off;
    } else {
        uint32_t cl = is_root ? fs->root_clus : dir_clus;
        uint64_t cl_sz = (uint64_t)fs->bps * fs->spc;
        uint32_t cnt = 0;
        for (uint32_t c = cl; c >= 2 && c < fs->total_clus + 2 && cnt < 256; c = fat_next_clus(fs, c)) cnt++;
        if (!cnt) return false;
        dir_sz = (uint64_t)cnt * cl_sz;
        dir_buf = (uint8_t *)malloc((size_t)dir_sz);
        if (!dir_buf) return false;
        dir_sz = fat_read_chain(fs, cl, 0, dir_sz, dir_buf, dir_sz);
    }

    char lfn[260];
    bool has_lfn = false;
    uint32_t seen_idx = 0;
    bool found = false;
    uint64_t nent = dir_sz / 32ULL;
    for (uint64_t i = 0; i < nent; i++) {
        const uint8_t *e = dir_buf + i * 32ULL;
        if (e[0] == 0x00) break;
        if (e[0] == 0xE5) { has_lfn = false; continue; }
        uint8_t attr = e[11];
        if (attr == 0x0F) {
            uint8_t seq = e[0];
            if (seq & 0x40U) { memset(lfn, 0, sizeof(lfn)); has_lfn = true; }
            int idx = ((int)(seq & 0x1FU) - 1) * 13;
            if (idx >= 0 && idx + 13 < (int)sizeof(lfn)) {
                const int offs[13] = {1,3,5,7,9,14,16,18,20,22,24,28,30};
                for (int k = 0; k < 13; k++) {
                    uint16_t ch = *(const uint16_t *)(e + offs[k]);
                    if (ch == 0x0000 || ch == 0xFFFF) { lfn[idx + k] = 0; break; }
                    lfn[idx + k] = (ch < 0x80) ? (char)ch : '_';
                }
            }
            continue;
        }
        if (attr & 0x08U) { has_lfn = false; continue; } /* Volume ID */
        char sname[16];
        fat_format_83(e, sname, sizeof(sname));
        if (strcmp(sname, ".") == 0 || strcmp(sname, "..") == 0) { has_lfn = false; continue; }
        const char *ename = (has_lfn && lfn[0]) ? lfn : sname;
        uint32_t cl = (uint32_t)(*(const uint16_t *)(e + 26)) |
                      ((uint32_t)(*(const uint16_t *)(e + 20)) << 16);
        uint32_t sz = *(const uint32_t *)(e + 28);
        bool match = want_name ? (fat_ci_eq(ename, want_name) || fat_ci_eq(sname, want_name))
                               : (seen_idx == want_idx);
        if (match) {
            snprintf(out->name, sizeof(out->name), "%s", ename);
            out->is_dir = (attr & 0x10U) != 0;
            out->start_clus = cl;
            out->size = sz;
            found = true;
            break;
        }
        seen_idx++;
        has_lfn = false;
    }

    if (!(is_root && fs->fat_bits != 32)) free(dir_buf);
    return found;
}

static bool fat_resolve_path(const DynFs *fs, const char *norm_path, FatDirEnt *out) {
    if (!norm_path || !norm_path[0]) {
        snprintf(out->name, sizeof(out->name), "");
        out->is_dir = true;
        out->start_clus = (fs->fat_bits == 32) ? fs->root_clus : 0;
        out->size = 0;
        return true;
    }
    char tmp[256];
    snprintf(tmp, sizeof(tmp), "%s", norm_path);
    uint32_t cur_clus = (fs->fat_bits == 32) ? fs->root_clus : 0;
    bool cur_is_root = true;
    char *p = tmp;
    FatDirEnt ent;
    memset(&ent, 0, sizeof(ent));
    while (*p) {
        while (*p == '/' || *p == '\\') p++;
        if (!*p) break;
        char *seg = p;
        while (*p && *p != '/' && *p != '\\') p++;
        if (*p) *p++ = 0;
        if (!fat_read_dir_at(fs, cur_clus, cur_is_root, seg, 0, &ent)) return false;
        cur_clus = ent.start_clus;
        cur_is_root = false;
        if (*p && !ent.is_dir) return false;
    }
    *out = ent;
    return true;
}

static uint64_t dyn_fs_read_whole_file(int fs_idx, const char *norm_path, uint8_t **buf_out, uint64_t *sz_out) {
    if (fs_idx < 0 || fs_idx >= MAX_DYN_FS || !g_dyn_fs[fs_idx].used) return XEFI_NOT_FOUND;
    const DynFs *fs = &g_dyn_fs[fs_idx];
    FatDirEnt ent;
    if (!fat_resolve_path(fs, norm_path, &ent) || ent.is_dir || !ent.size) return XEFI_NOT_FOUND;
    uint8_t *buf = (uint8_t *)malloc(ent.size);
    if (!buf) return XEFI_OUT_OF_RESOURCES;
    uint64_t got = fat_read_chain(fs, ent.start_clus, 0, ent.size, buf, ent.size);
    if (got < ent.size) { free(buf); return XEFI_DEVICE_ERROR; }
    *buf_out = buf;
    *sz_out = ent.size;
    return XEFI_SUCCESS;
}

static uint64_t dyn_fs_mount_fat_child(uint64_t parent_h, uint8_t *img, uint64_t img_sz,
                                       bool is_cdrom, uint32_t part_num,
                                       uint64_t part_lba, uint64_t part_blocks,
                                       bool is_gpt, const uint8_t *part_sig) {
    DynFs parsed;
    memset(&parsed, 0, sizeof(parsed));
    if (!fat_parse_bpb(img, img_sz, &parsed)) return 0;

    int slot = -1;
    for (int i = 0; i < MAX_DYN_FS; i++) {
        if (!g_dyn_fs[i].used) { slot = i; break; }
    }
    if (slot < 0) return 0;

    /* Build child DevicePath = ParentDP + (CDROM or HD node) + End */
    uint64_t parent_dp = find_proto(parent_h, &G_DEVICE_PATH);
    uint64_t pre = 0;
    if (parent_dp) {
        uint64_t psz = dp_size_bytes(parent_dp);
        if (psz >= 4) pre = psz - 4ULL;
    }
    uint16_t node_len = is_cdrom ? 24 : 42;
    uint64_t child_dp = uefi_pool_alloc(pre + node_len + 4ULL);
    if (!child_dp) return 0;
    if (pre) memcpy(g_ram + child_dp, g_ram + parent_dp, (size_t)pre);
    uint8_t *n = g_ram + child_dp + pre;
    if (is_cdrom) {
        /* Media CD-ROM Device Path: Type=4, SubType=2, Len=24 */
        n[0] = 4; n[1] = 2; *(uint16_t *)(n + 2) = 24;
        *(uint32_t *)(n + 4)  = part_num;
        *(uint64_t *)(n + 8)  = part_lba;
        *(uint64_t *)(n + 16) = part_blocks;
    } else {
        /* Media Hard Drive Device Path: Type=4, SubType=1, Len=42 */
        n[0] = 4; n[1] = 1; *(uint16_t *)(n + 2) = 42;
        *(uint32_t *)(n + 4)  = part_num;
        *(uint64_t *)(n + 8)  = part_lba;
        *(uint64_t *)(n + 16) = part_blocks;
        if (is_gpt && part_sig) {
            memcpy(n + 24, part_sig, 16);
            n[40] = 2; n[41] = 2;
        } else {
            if (part_sig) memcpy(n + 24, part_sig, 4);
            n[40] = 1; n[41] = 1;
        }
    }
    uint8_t *end = n + node_len;
    end[0] = 0x7F; end[1] = 0xFF; end[2] = 4; end[3] = 0;

    /* Allocate child BlockIo + Media + SimpleFS */
    uint64_t media_gpa = uefi_pool_alloc(32);
    uint64_t blk_gpa = uefi_pool_alloc(48);
    uint64_t fs_gpa = uefi_pool_alloc(16);
    if (!media_gpa || !blk_gpa || !fs_gpa) return 0;

    *(uint32_t *)(g_ram + media_gpa + 0x00) = 1;
    g_ram[media_gpa + 0x04] = 1; /* RemovableMedia */
    g_ram[media_gpa + 0x05] = 1; /* MediaPresent */
    g_ram[media_gpa + 0x06] = 1; /* LogicalPartition */
    g_ram[media_gpa + 0x07] = 1; /* ReadOnly */
    *(uint32_t *)(g_ram + media_gpa + 0x0C) = 512;
    *(uint32_t *)(g_ram + media_gpa + 0x10) = 1;
    *(uint64_t *)(g_ram + media_gpa + 0x18) = (img_sz >= 512) ? (img_sz / 512ULL - 1ULL) : 0ULL;

    uint64_t *bp = (uint64_t *)(g_ram + blk_gpa);
    bp[0] = 0x00010000ULL;
    bp[1] = media_gpa;
    bp[2] = stub_addr(SVC_BLK_RESET);
    bp[3] = stub_addr(SVC_BLK_READ);
    bp[4] = stub_addr(SVC_BLK_WRITE);
    bp[5] = stub_addr(SVC_BLK_FLUSH);

    uint64_t *fp = (uint64_t *)(g_ram + fs_gpa);
    fp[0] = 0x00010000ULL;
    fp[1] = stub_addr(SVC_FS_OPEN_VOL);

    uint64_t ch = uefi_alloc_handle();
    parsed.used = true;
    parsed.handle = ch;
    parsed.fs_gpa = fs_gpa;
    parsed.blk_gpa = blk_gpa;
    parsed.media_gpa = media_gpa;
    parsed.dp_gpa = child_dp;
    parsed.img = img;
    parsed.img_size = img_sz;
    g_dyn_fs[slot] = parsed;

    register_proto(ch, &G_DEVICE_PATH, child_dp);
    register_proto(ch, &G_BLOCK_IO, blk_gpa);
    register_proto(ch, &G_SIMPLE_FS, fs_gpa);
    fprintf(stderr, "[UEFI-PART] Mounted FAT%d (%llu KiB, %s, label='%s') child=0x%llx of parent=0x%llx\n",
            parsed.fat_bits, (unsigned long long)(img_sz >> 10),
            is_cdrom ? "ElTorito" : (is_gpt ? "GPT" : "MBR"),
            parsed.vol_label, (unsigned long long)ch, (unsigned long long)parent_h);
    return ch;
}

static bool dyn_fs_has_child_for_parent(uint64_t parent_h) {
    uint64_t pdp = find_proto(parent_h, &G_DEVICE_PATH);
    if (!pdp) return false;
    uint64_t psz = dp_size_bytes(pdp);
    if (psz < 4) return false;
    uint64_t pre = psz - 4ULL;
    for (int i = 0; i < MAX_DYN_FS; i++) {
        if (!g_dyn_fs[i].used || !g_dyn_fs[i].dp_gpa) continue;
        uint64_t csz = dp_size_bytes(g_dyn_fs[i].dp_gpa);
        if (csz >= pre + 4ULL && (!pre || memcmp(g_ram + pdp, g_ram + g_dyn_fs[i].dp_gpa, (size_t)pre) == 0))
            return true;
    }
    return false;
}
