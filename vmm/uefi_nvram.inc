// Included by bm_uefi_x64.c. Initialization is single-threaded. The runtime
// dispatcher holds nv_lock through mutation, persistence and enumeration.
#include <pthread.h>
#include <uchar.h>
static pthread_mutex_t nv_lock = PTHREAD_MUTEX_INITIALIZER;
enum { SLOTS = 64, NAME_UNITS = 128, MAX_DATA = 2048, CHUNK = 3500, NV_LIMIT = 4 * CHUNK };
typedef struct {
    char16_t name[NAME_UNITS];
    XGuid guid;
    uint32_t attr, size;
    uint8_t data[MAX_DATA];
} EfiVar;
static EfiVar g_vars[SLOTS];
static int ulen(const char16_t *p) {
    int n = 0;
    while (p[n])
        n++;
    return n;
}
static bool same(const char16_t *a, const char16_t *b) {
    while (*a && *a == *b) {
        a++;
        b++;
    }
    return *a == *b;
}
static void printable(char *dst, size_t cap, const char16_t *src) {
    while (*src && cap > 1) {
        *dst++ = *src >= 32 && *src < 127 ? *src : '?';
        src++;
        cap--;
    }
    *dst = 0;
}
static EfiVar *lookup(const char16_t *name, const XGuid *guid) {
    for (int i = 0; i < SLOTS; i++)
        if (g_vars[i].attr && guid_eq(guid, &g_vars[i].guid) && same(name, g_vars[i].name))
            return &g_vars[i];
    return NULL;
}
static EfiVar *global_var(const char16_t *name) { return lookup(name, &G_GLOBAL_VAR); }
static bool protected_var(const char16_t *n) {
    return same(n, u"BootCurrent") || same(n, u"OsIndicationsSupported") ||
           same(n, u"BootOptionSupport") || same(n, u"SecureBoot") || same(n, u"SetupMode");
}
typedef struct __attribute__((packed)) {
    char magic[4];
    uint16_t version, count;
    uint32_t size, crc, bank;
} NvHeader;
typedef struct __attribute__((packed)) {
    uint16_t units;
    XGuid guid;
    uint32_t attr, len;
} NvEntry;
static unsigned nv_bank;
static int nv_error;
static bool nv_readonly, nv_staging;
static int entry_bytes(EfiVar *v) { return sizeof(NvEntry) + ulen(v->name) * 2 + v->size; }
// Chunk zero is the commit point. Alternate overflow sets so a short
// write or power loss before the last write leaves the old set readable.
static int nv_chunk(unsigned i, unsigned bank, uint8_t *data, int len, bool save) {
    char path[512];
    snprintf(path, sizeof path,
             CHIMERA_EFIVAR_DIR "/ChimeraNvram%u-c1a0e5a0-1234-4b56-9a78-c41e2a000001",
             i ? i + 3 * bank : 0);
    uint8_t buf[CHUNK + 4] = {7};
    if (save) {
        int fd = open(path, O_RDONLY | O_CLOEXEC);
        if (fd >= 0) {
            efivar_clear_immutable(fd);
            close(fd);
        }
        fd = open(path, O_WRONLY | O_CREAT | O_CLOEXEC, 0600);
        if (fd < 0)
            return errno;
        efivar_clear_immutable(fd);
        memcpy(buf + 4, data, len);
        ssize_t n = write(fd, buf, len + 4);
        int err = n < 0 ? errno : n == len + 4 ? 0 : EIO;
        close(fd);
        if (err)
            return err;
    }
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return errno;
    ssize_t n = read(fd, buf, sizeof buf);
    int err = n < 0 ? errno : 0;
    close(fd);
    if (err)
        return err;
    if (n < len + 4 || buf[0] != 7)
        return EIO;
    if (save)
        return memcmp(data, buf + 4, len) ? EIO : 0;
    memcpy(data, buf + 4, len);
    return 0;
}
static int nv_save(void) {
    uint8_t buf[NV_LIMIT] = {0};
    NvHeader h = {"CHMN", 1, 0, sizeof h, 0, 0};
    for (int i = 0; i < SLOTS; i++) {
        EfiVar *v = &g_vars[i];
        if (!(v->attr & 1))
            continue;
        if (h.size + entry_bytes(v) > NV_LIMIT)
            return ENOSPC;
        NvEntry e = {ulen(v->name), v->guid, v->attr, v->size};
        memcpy(buf + h.size, &e, sizeof e);
        h.size += sizeof e;
        memcpy(buf + h.size, v->name, e.units * 2);
        h.size += e.units * 2;
        memcpy(buf + h.size, v->data, e.len);
        h.size += e.len;
        h.count++;
    }
    if (h.size > CHUNK)
        h.bank = 1 - nv_bank;
    memcpy(buf, &h, sizeof h);
    h.crc = crc32_ieee(buf, h.size);
    memcpy(buf, &h, sizeof h);
    for (int i = (h.size - 1) / CHUNK; i >= 0; i--) {
        int len = h.size - i * CHUNK;
        int err = nv_chunk(i, h.bank, buf + i * CHUNK, len > CHUNK ? CHUNK : len, true);
        if (err)
            return err;
    }
    nv_bank = h.bank;
    return 0;
}
static int nv_load(void) {
    uint8_t buf[NV_LIMIT];
    NvHeader h;
    int err = nv_chunk(0, 0, buf, sizeof h, false);
    if (err)
        return err;
    memcpy(&h, buf, sizeof h);
    if (memcmp(h.magic, "CHMN", 4) || h.version != 1 || h.count > SLOTS - 5 || h.bank > 1 ||
        h.size < sizeof h || h.size > NV_LIMIT)
        return EINVAL;
    for (unsigned off = 0; off < h.size; off += CHUNK) {
        unsigned len = h.size - off;
        err = nv_chunk(off / CHUNK, h.bank, buf + off, len > CHUNK ? CHUNK : len, false);
        if (err)
            return err;
    }
    if (memcmp(buf, &h, sizeof h))
        return EIO;
    memset(buf + offsetof(NvHeader, crc), 0, 4);
    if (crc32_ieee(buf, h.size) != h.crc)
        return EBADMSG;
    unsigned pos = sizeof h;
    for (int i = 0; i < h.count; i++) {
        NvEntry e;
        if (pos + sizeof e > h.size)
            goto bad;
        memcpy(&e, buf + pos, sizeof e);
        pos += sizeof e;
        if (!e.units || e.units >= NAME_UNITS || !e.len || e.len > MAX_DATA ||
            pos + 2 * e.units + e.len > h.size || !(e.attr & 1) || !(e.attr & 2) || (e.attr & ~7U))
            goto bad;
        EfiVar *v = &g_vars[i];
        memcpy(v->name, buf + pos, e.units * 2);
        pos += e.units * 2;
        if (ulen(v->name) != e.units || lookup(v->name, &e.guid) ||
            (guid_eq(&e.guid, &G_GLOBAL_VAR) && protected_var(v->name)))
            goto bad;
        v->guid = e.guid;
        v->attr = e.attr;
        v->size = e.len;
        memcpy(v->data, buf + pos, e.len);
        pos += e.len;
    }
    if (pos != h.size)
        goto bad;
    nv_bank = h.bank;
    fprintf(stderr, "[UEFI-NVRAM] ChimeraNvram0 loaded count=%u bytes=%u CRC OK\n", h.count, h.size);
    return 0;
bad:
    memset(g_vars, 0, sizeof g_vars);
    return EINVAL;
}
static uint64_t set_var(const char16_t *name, const XGuid *guid, uint32_t flags, const void *data,
                        uint64_t len, bool internal) {
    bool global = guid_eq(guid, &G_GLOBAL_VAR), append = flags & 64;
    uint32_t attr = flags & ~64U;
    EfiVar *v = lookup(name, guid);
    if (!internal && global && protected_var(name))
        return XEFI_WRITE_PROTECTED;
    if (!*name || !guid || (flags & ~71U))
        return XEFI_INVALID_PARAMETER;
    if (!len && append)
        return 0;
    bool del = !attr || !len;
    if (del && !v)
        return XEFI_NOT_FOUND;
    if (!del && (!data || !(attr & 2) || (v && attr != v->attr)))
        return XEFI_INVALID_PARAMETER;
    if (g_ebs_done && !internal && ((v && (v->attr & 5) != 5) || (!del && (attr & 5) != 5)))
        return XEFI_WRITE_PROTECTED;
    unsigned offset = append && v ? v->size : 0;
    if (!del && len > MAX_DATA - offset)
        return XEFI_OUT_OF_RESOURCES;
    if (!v)
        for (int i = 0; i < SLOTS; i++)
            if (!g_vars[i].attr) {
                v = &g_vars[i];
                break;
            }
    if (!v)
        return XEFI_OUT_OF_RESOURCES;
    EfiVar old = *v;
    if (del)
        memset(v, 0, sizeof *v);
    else {
        memcpy(v->name, name, (ulen(name) + 1) * 2);
        v->guid = *guid;
        v->attr = attr;
        memcpy(v->data + offset, data, len);
        v->size = offset + len;
    }
    if (!nv_staging && ((old.attr | v->attr) & 1)) {
        nv_error = nv_readonly ? EROFS : nv_save();
        char label[NAME_UNITS];
        printable(label, sizeof label, name);
        fprintf(stderr, "[UEFI-NVRAM] persist var='%s' size=%u rc=%d errno=%d ChimeraNvram0\n", label,
                v->size, nv_error ? -1 : 0, nv_error);
        if (nv_error && nv_error != ENOENT && nv_error != EROFS && nv_error != EACCES &&
            nv_error != EPERM) {
            *v = old;
            return nv_error == ENOSPC ? XEFI_OUT_OF_RESOURCES : XEFI_DEVICE_ERROR;
        }
        if (!nv_readonly && global && same(name, u"OsIndications")) {
            uint64_t val = 0;
            int err;
            if (v->size == 8)
                memcpy(&val, v->data, 8);
            if (val)
                efivar_write_u64(EFIVAR_INNER_OS_IND, 7, val, &err);
            else
                efivar_delete(EFIVAR_INNER_OS_IND, &err);
            if (err)
                fprintf(stderr, "[UEFI-NVRAM] indication mirror errno=%d\n", err);
        }
    }
    return 0;
}
static uint64_t put_global(const char16_t *n, const void *data, int len, int attr) {
    return set_var(n, &G_GLOBAL_VAR, attr, data, len, true);
}
