#include "bm_acpi_loader.h"
#include "bm_ram_map.h"

#include <stdlib.h>
#include <string.h>

#define TABLES_FILE "etc/acpi/tables"
#define RSDP_FILE "etc/acpi/rsdp"

enum { ZONE_HIGH = 1, ZONE_FSEG = 2, SDT_HEADER = 36, FACS_SIZE = 64,
       FADT_SIZE = 244, RSDT_SIZE = 44, XSDT_SIZE = 52, RSDP_SIZE = 36 };

/* Byte arrays keep unaligned little-endian fields independent of host ABI. */
typedef uint8_t Le32[4];
typedef uint8_t Le64[8];
typedef struct __attribute__((packed)) {
    Le32 command;
    union {
        struct { char file[56]; Le32 align; uint8_t zone; } alloc;
        struct { char dest_file[56], src_file[56]; Le32 offset; uint8_t size; } pointer;
        struct { char file[56]; Le32 offset, start, length; } cksum;
        struct {
            char dest_file[56], src_file[56];
            Le32 dest_offset, src_offset;
            uint8_t size;
        } write_pointer;
        uint8_t payload[124];
    };
} BiosLinkerLoaderEntry;

#define CHECK_OFFSET(field, n) \
    _Static_assert(offsetof(BiosLinkerLoaderEntry, field) == (n), #field " offset")
CHECK_OFFSET(command, 0);
CHECK_OFFSET(payload, 4);
CHECK_OFFSET(alloc.file, 4);
CHECK_OFFSET(alloc.align, 60);
CHECK_OFFSET(alloc.zone, 64);
CHECK_OFFSET(pointer.dest_file, 4);
CHECK_OFFSET(pointer.src_file, 60);
CHECK_OFFSET(pointer.offset, 116);
CHECK_OFFSET(pointer.size, 120);
CHECK_OFFSET(cksum.file, 4);
CHECK_OFFSET(cksum.offset, 60);
CHECK_OFFSET(cksum.start, 64);
CHECK_OFFSET(cksum.length, 68);
CHECK_OFFSET(write_pointer.dest_file, 4);
CHECK_OFFSET(write_pointer.src_file, 60);
CHECK_OFFSET(write_pointer.dest_offset, 116);
CHECK_OFFSET(write_pointer.src_offset, 120);
CHECK_OFFSET(write_pointer.size, 124);
#undef CHECK_OFFSET
_Static_assert(sizeof(BiosLinkerLoaderEntry) == 128, "fw_cfg loader command");

typedef struct __attribute__((packed)) {
    Le64 addr, len;
    Le32 type;
} E820Entry;
_Static_assert(sizeof(E820Entry) == 20, "fw_cfg E820 entry");

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v)
{
    put16(p, (uint16_t)v);
    put16(p + 2, (uint16_t)(v >> 16));
}

static void put64(uint8_t *p, uint64_t v)
{
    put32(p, (uint32_t)v);
    put32(p + 4, (uint32_t)(v >> 32));
}

static uint8_t checksum(const uint8_t *p, size_t n)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < n; ++i) sum += p[i];
    return (uint8_t)-sum;
}

/* AML is emitted inside-out. Reserve the longest supported PkgLength and
 * compact it as each package closes, including its own length in the count. */
typedef struct {
    uint8_t *data;
    size_t len, capacity;
    bool failed;
} Aml;

static void emit(Aml *a, const void *data, size_t n)
{
    if (a->failed || n > a->capacity - a->len) {
        a->failed = true;
        return;
    }
    memcpy(a->data + a->len, data, n);
    a->len += n;
}

#define BYTES(a, ...) emit((a), (const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__}))

static size_t pkg_begin(Aml *a, uint8_t opcode)
{
    BYTES(a, opcode);
    size_t pos = a->len;
    BYTES(a, 0, 0, 0);
    return pos;
}

static void pkg_end(Aml *a, size_t pos)
{
    if (a->failed) return;
    size_t body = a->len - pos - 3;
    unsigned width = body + 1 < 64 ? 1 : body + 2 < 4096 ? 2 : 3;
    size_t total = body + width;
    if (total >= (1u << 20)) {
        a->failed = true;
        return;
    }
    uint8_t *p = a->data + pos;
    memmove(p + width, p + 3, body);
    p[0] = width == 1 ? total : ((width - 1) << 6) | (total & 15);
    if (width >= 2) p[1] = (uint8_t)(total >> 4);
    if (width == 3) p[2] = (uint8_t)(total >> 12);
    a->len = pos + total;
}

static void aml_name(Aml *a, const char *name)
{
    BYTES(a, 0x08);
    emit(a, name, 4);
}

static void aml_integer(Aml *a, uint32_t v)
{
    if (v <= 1) {
        BYTES(a, v);
    } else if (v <= UINT8_MAX) {
        BYTES(a, 0x0a, v);
    } else {
        uint8_t dword[5] = {0x0c};
        put32(dword + 1, v);
        emit(a, dword, sizeof dword);
    }
}

static void aml_sleep(Aml *a, const char *name, uint8_t typ)
{
    aml_name(a, name);
    size_t pkg = pkg_begin(a, 0x12);
    BYTES(a, 4);
    aml_integer(a, typ);
    aml_integer(a, typ);
    BYTES(a, 0, 0);
    pkg_end(a, pkg);
}

static size_t device(Aml *a, const char *name)
{
    BYTES(a, 0x5b);
    size_t pos = pkg_begin(a, 0x82);
    emit(a, name, 4);
    return pos;
}

static void pnp_id(Aml *a, const char *name, uint16_t id)
{
    aml_name(a, name);
    /* EISA compressed PNP prefix followed by the two product bytes. */
    BYTES(a, 0x0c, 0x41, 0xd0, id >> 8, id & 255);
}

static size_t crs_begin(Aml *a)
{
    aml_name(a, "_CRS");
    size_t pos = pkg_begin(a, 0x11);
    BYTES(a, 0x0a, 0); /* ByteConst resource buffer length */
    return pos;
}

static void crs_end(Aml *a, size_t pos)
{
    BYTES(a, 0x79, 0);
    if (a->failed) return;
    size_t len = a->len - (pos + 3 + 2);
    if (len > UINT8_MAX) {
        a->failed = true;
        return;
    }
    a->data[pos + 4] = (uint8_t)len;
    pkg_end(a, pos);
}

static void word_range(Aml *a, uint8_t type, uint16_t first, uint16_t last)
{
    /* Producer, positive decode, min/max fixed. IO covers ISA and non-ISA. */
    uint8_t r[16] = {0x88, 13, 0, type, 0x0c, type == 1 ? 3 : 0};
    put16(r + 8, first);
    put16(r + 10, last);
    put16(r + 14, last - first + 1);
    emit(a, r, sizeof r);
}

static void memory_range(Aml *a, uint32_t first, uint32_t last)
{
    uint8_t r[26] = {0x87, 23, 0, 0, 0x0c, 1};
    put32(r + 10, first);
    put32(r + 14, last);
    put32(r + 22, last - first + 1);
    emit(a, r, sizeof r);
}

static void pci_root(Aml *a, uint32_t hole_start, uint32_t hole_end)
{
    size_t pci = device(a, "PCI0");
    pnp_id(a, "_HID", 0x0a03);
    pnp_id(a, "_CID", 0x0a08);
    aml_name(a, "_UID");
    aml_integer(a, 0);
    aml_name(a, "_BBN");
    aml_integer(a, 0);
    aml_name(a, "_ADR");
    aml_integer(a, 0);

    size_t crs = crs_begin(a);
    word_range(a, 2, 0, 0xff);
    /* Carve out legacy PS/2 ports 0x60 & 0x64 so sibling _SB_.KBD0 has zero ACPI resource conflict on Windows. */
    word_range(a, 1, 0, 0x5f);
    word_range(a, 1, 0x61, 0x63);
    word_range(a, 1, 0x65, 0xcf7);
    word_range(a, 1, 0xd00, 0xffff);
    memory_range(a, 0xa0000, 0xbffff);
    memory_range(a, hole_start, hole_end);
    crs_end(a, crs);

    aml_name(a, "_PRT");
    size_t prt = pkg_begin(a, 0x12);
    BYTES(a, 15 * 4);
    for (unsigned slot = 1; slot <= 15; ++slot) {
        for (unsigned pin = 0; pin < 4; ++pin) {
            unsigned gsi = 10 + ((slot + pin) & 1);
            if (slot == 2 && pin == 0) gsi = 11;      /* AHCI */
            else if (slot == 3 && pin == 0) gsi = 10; /* NIC (VMXNET3/E1000) */
            else if (slot == 4 && pin == 0) gsi = 5;  /* UHCI */
            else if (slot == 4 && pin == 1) gsi = 17; /* HDA */
            else if (slot == 5 && pin == 0) gsi = 16; /* SVGA3 / VGA */
            else if (slot == 6 && pin == 0) gsi = 11; /* NVMe */
            else if (slot == 7 && pin == 0) gsi = 5;  /* xHCI */
            size_t route = pkg_begin(a, 0x12);
            BYTES(a, 4);
            aml_integer(a, (slot << 16) | 0xffff);
            aml_integer(a, pin);
            aml_integer(a, 0); /* Direct GSI, no link device. */
            aml_integer(a, gsi);
            pkg_end(a, route);
        }
    }
    pkg_end(a, prt);
    pkg_end(a, pci);
}

static void ps2_device(Aml *a, bool keyboard)
{
    size_t dev = device(a, keyboard ? "KBD0" : "MOU0");
    pnp_id(a, "_HID", keyboard ? 0x0303 : 0x0f13);
    aml_name(a, "_STA");
    aml_integer(a, 0x0f);
    size_t crs = crs_begin(a);
    if (keyboard) {
        BYTES(a, 0x47, 1, 0x60, 0, 0x60, 0, 1, 1);
        BYTES(a, 0x47, 1, 0x64, 0, 0x64, 0, 1, 1);
        BYTES(a, 0x22, 2, 0);
    } else {
        BYTES(a, 0x22, 0, 0x10);
    }
    crs_end(a, crs);
    pkg_end(a, dev);
}

static void build_aml(Aml *a, uint32_t ncpus, uint32_t hole_start, uint32_t hole_end)
{
    aml_sleep(a, "_S3_", 1);
    aml_sleep(a, "_S5_", 5);
    size_t sb = pkg_begin(a, 0x10);
    emit(a, "_SB_", 4);
    pci_root(a, hole_start, hole_end);
    ps2_device(a, true);
    ps2_device(a, false);
    pkg_end(a, sb);

    size_t pr = pkg_begin(a, 0x10);
    emit(a, "_PR_", 4);
    for (unsigned cpu = 0; cpu < ncpus; ++cpu) {
        BYTES(a, 0x5b);
        size_t proc = pkg_begin(a, 0x83);
        BYTES(a, 'C', 'P', '0' + cpu / 10, '0' + cpu % 10, cpu, 0, 0, 0, 0, 0);
        pkg_end(a, proc);
    }
    pkg_end(a, pr);
}
#undef BYTES

typedef struct {
    uint32_t off, len;
} Sdt;

static Sdt next_sdt(Sdt prev, uint32_t len)
{
    return (Sdt){ (prev.off + prev.len + 15) & ~15u, len };
}

static uint8_t *sdt_header(uint8_t *tables, Sdt table, const char *sig, uint8_t rev)
{
    uint8_t *p = tables + table.off;
    memcpy(p, sig, 4);
    put32(p + 4, table.len);
    p[8] = rev;
    /* Byte 9 stays zero until firmware has added all guest addresses. */
    memcpy(p + 10, "CHIMER", 6);
    memcpy(p + 16, "CHIMBM  ", 8);
    put32(p + 24, 1);
    memcpy(p + 28, "CHIM", 4);
    put32(p + 32, 1);
    return p;
}

static void io_gas(uint8_t *p, uint8_t width, uint8_t access, uint16_t port)
{
    p[0] = 1; /* SystemIO */
    p[1] = width;
    p[3] = access;
    put64(p + 4, port);
}

static void build_fadt(uint8_t *p, const BmAcpiConfig *cfg)
{
    uint16_t pm = cfg->pm_base;
    p[45] = 1;
    put16(p + 46, cfg->sci_irq);
    put32(p + 56, pm);
    put32(p + 64, pm + 4);
    put32(p + 76, pm + 8);
    put32(p + 80, pm + 0x20);
    p[88] = 4;
    p[89] = 2;
    p[91] = 4;
    p[92] = 4;
    put16(p + 96, 0x65);
    put16(p + 98, 0x3e9);
    p[108] = 0x32;
    put16(p + 109, 2); /* 8042 */
    /* WBINVD, C1, control-method power/sleep buttons, reset register. */
    put32(p + 112, (1u << 0) | (1u << 2) | (1u << 4) | (1u << 5) | (1u << 10));
    io_gas(p + 116, 8, 1, 0xcf9);
    p[128] = 6;
    io_gas(p + 148, 32, 2, pm);
    io_gas(p + 172, 16, 2, pm + 4);
    io_gas(p + 208, 32, 3, pm + 8);
    io_gas(p + 220, 32, 1, pm + 0x20);
}

static void irq_override(uint8_t *p, uint8_t irq, uint32_t gsi, uint16_t flags)
{
    p[0] = 2;
    p[1] = 10;
    p[3] = irq;
    put32(p + 4, gsi);
    put16(p + 8, flags);
}

static void build_madt(uint8_t *p, const BmAcpiConfig *cfg)
{
    put32(p + 36, cfg->lapic_base);
    put32(p + 40, 1); /* PCAT_COMPAT */
    p += 44;
    for (unsigned i = 0; i < cfg->ncpus; ++i, p += 8) {
        p[1] = 8;
        p[2] = p[3] = (uint8_t)i;
        put32(p + 4, 1);
    }
    p[0] = 1;
    p[1] = 12;
    put32(p + 4, cfg->ioapic_base);
    irq_override(p + 12, 0, 2, 0);
    irq_override(p + 22, (uint8_t)cfg->sci_irq, cfg->sci_irq, 0x000f);
}

static void allocate_file(BiosLinkerLoaderEntry *e, const char *file,
                          uint32_t align, uint8_t zone)
{
    put32(e->command, BM_BIOS_LINKER_CMD_ALLOCATE);
    strcpy(e->alloc.file, file);
    put32(e->alloc.align, align);
    e->alloc.zone = zone;
}

static void add_checksum(BiosLinkerLoaderEntry *e, const char *file,
                         uint32_t offset, uint32_t start, uint32_t len)
{
    put32(e->command, BM_BIOS_LINKER_CMD_ADD_CHECKSUM);
    strcpy(e->cksum.file, file);
    put32(e->cksum.offset, offset);
    put32(e->cksum.start, start);
    put32(e->cksum.length, len);
}

static bool build_loader(BmAcpiBlobs *out, Sdt dsdt, Sdt fadt, Sdt madt, Sdt rsdt, Sdt xsdt)
{
    /* Keep each initial file-relative addend with its relocation. All source
     * addresses belong to the tables file, including FACS at offset zero. */
    const struct {
        bool rsdp;
        uint32_t field, target;
        uint8_t width;
    } refs[] = {
        {false, fadt.off + 36, 0, 4},        {false, fadt.off + 40, dsdt.off, 4},
        {false, fadt.off + 132, 0, 8},       {false, fadt.off + 140, dsdt.off, 8},
        {false, rsdt.off + 36, fadt.off, 4}, {false, rsdt.off + 40, madt.off, 4},
        {false, xsdt.off + 36, fadt.off, 8}, {false, xsdt.off + 44, madt.off, 8},
        {true, 16, rsdt.off, 4},             {true, 24, xsdt.off, 8}
    };
    const Sdt sums[] = {dsdt, fadt, madt, rsdt, xsdt};
    const size_t nrefs = sizeof refs / sizeof refs[0];
    const size_t nsums = sizeof sums / sizeof sums[0];
    size_t count = 2 + nrefs + nsums + 2;
    BiosLinkerLoaderEntry *e = calloc(count, sizeof *e);
    if (!e) return false;
    out->table_loader = (uint8_t *)e;
    out->table_loader_len = count * sizeof *e;

    allocate_file(e++, TABLES_FILE, 64, ZONE_HIGH);
    allocate_file(e++, RSDP_FILE, 16, ZONE_FSEG);
    for (size_t i = 0; i < nrefs; ++i, ++e) {
        uint8_t *dest = refs[i].rsdp ? out->acpi_rsdp : out->acpi_tables;
        uint8_t *field = dest + refs[i].field;
        if (refs[i].width == 4) put32(field, refs[i].target);
        else put64(field, refs[i].target);
        put32(e->command, BM_BIOS_LINKER_CMD_ADD_POINTER);
        strcpy(e->pointer.dest_file, refs[i].rsdp ? RSDP_FILE : TABLES_FILE);
        strcpy(e->pointer.src_file, TABLES_FILE);
        put32(e->pointer.offset, refs[i].field);
        e->pointer.size = refs[i].width;
    }
    for (size_t i = 0; i < nsums; ++i)
        add_checksum(e++, TABLES_FILE, sums[i].off + 9, sums[i].off, sums[i].len);
    /* The extended checksum includes the already patched v1 checksum. */
    add_checksum(e++, RSDP_FILE, 8, 0, 20);
    add_checksum(e, RSDP_FILE, 32, 0, RSDP_SIZE);
    return true;
}

static bool build_acpi(const BmAcpiConfig *cfg, BmAcpiBlobs *out)
{
    uint32_t hole = (uint32_t)((cfg->low_ram_bytes + 0xfffff) & ~0xfffffULL);
    if (hole > cfg->pci_hole32_end) return false;

    uint8_t aml_data[4096];
    Aml aml = { .data = aml_data, .capacity = sizeof aml_data };
    build_aml(&aml, cfg->ncpus, hole, cfg->pci_hole32_end);
    if (aml.failed) return false;

    Sdt dsdt = {FACS_SIZE, SDT_HEADER + (uint32_t)aml.len};
    Sdt fadt = next_sdt(dsdt, FADT_SIZE);
    Sdt madt = next_sdt(fadt, 44 + 8 * cfg->ncpus + 12 + 2 * 10);
    Sdt rsdt = next_sdt(madt, RSDT_SIZE);
    Sdt xsdt = next_sdt(rsdt, XSDT_SIZE);
    out->acpi_tables_len = xsdt.off + xsdt.len;
    out->acpi_rsdp_len = RSDP_SIZE;
    uint8_t *tables = out->acpi_tables = calloc(1, out->acpi_tables_len);
    uint8_t *rsdp = out->acpi_rsdp = calloc(1, RSDP_SIZE);
    if (!tables || !rsdp) return false;

    memcpy(tables, "FACS", 4);
    put32(tables + 4, FACS_SIZE);
    tables[32] = 2;
    uint8_t *d = sdt_header(tables, dsdt, "DSDT", 2);
    memcpy(d + SDT_HEADER, aml.data, aml.len);
    build_fadt(sdt_header(tables, fadt, "FACP", 4), cfg);
    build_madt(sdt_header(tables, madt, "APIC", 3), cfg);
    sdt_header(tables, rsdt, "RSDT", 1);
    sdt_header(tables, xsdt, "XSDT", 1);

    memcpy(rsdp, "RSD PTR ", 8);
    memcpy(rsdp + 9, "CHIMER", 6);
    rsdp[15] = 2;
    put32(rsdp + 20, RSDP_SIZE);
    return build_loader(out, dsdt, fadt, madt, rsdt, xsdt);
}

static bool build_e820(const BmAcpiConfig *cfg, BmAcpiBlobs *out)
{
    size_t count = cfg->high_ram_bytes ? 2 : 1;
    E820Entry *entries = calloc(count, sizeof *entries);
    if (!entries) return false;
    out->e820 = (uint8_t *)entries;
    out->e820_len = count * sizeof *entries;
    put64(entries[0].len, cfg->low_ram_bytes);
    put32(entries[0].type, 1);
    if (cfg->high_ram_bytes) {
        put64(entries[1].addr, BM_HIGH_RAM_BASE);
        put64(entries[1].len, cfg->high_ram_bytes);
        put32(entries[1].type, 1);
    }
    return true;
}

/* SMBIOS 2.8. One virtual CPU socket and one memory device cover the VM.
 * The firmware supplies the physical table address when installing the EPS. */
static bool build_smbios(const BmAcpiConfig *cfg, BmAcpiBlobs *out)
{
    /* Generic virtual BIOS identity, with the 256 KiB legacy ROM size. */
    uint8_t bios[0x18] = {
        [4] = 1, [5] = 2, [8] = 3, [9] = 3,
        [10] = 0x90, /* ISA and PCI */
        [18] = 1, /* ACPI */
        [20] = 0xff, [21] = 0xff, [22] = 0xff, [23] = 0xff
    };
    put16(bios + 6, 0xe000);
    uint8_t system[0x1b] = {[4] = 1, [5] = 2, [6] = 3, [24] = 6};
    uint8_t cpu[0x2a] = {
        [4] = 1, [5] = 3, [6] = 2, [7] = 2, [16] = 3,
        [24] = 0x41, [25] = 2, /* Socket populated and enabled */
        [35] = cfg->ncpus, [36] = cfg->ncpus, [37] = cfg->ncpus,
        [38] = 4, [40] = 2
    };
    memset(cpu + 26, 0xff, 6); /* No associated cache handles. */

    uint64_t bytes = cfg->low_ram_bytes + cfg->high_ram_bytes;
    uint64_t kb = bytes >> 10, mb = bytes >> 20;
    uint8_t array[0x17] = {[4] = 3, [5] = 3, [6] = 3};
    put32(array + 7, kb < 0x80000000ULL ? (uint32_t)kb : 0x80000000u);
    if (kb >= 0x80000000ULL) put64(array + 15, bytes);
    put16(array + 11, 0xfffe);
    put16(array + 13, 1);

    uint8_t dimm[0x28] = {[14] = 9, [16] = 1, [17] = 2, [18] = 3, [19] = 0x80};
    put16(dimm + 4, 0x1000); /* Type 16 handle */
    put16(dimm + 6, 0xfffe);
    put16(dimm + 8, 64);
    put16(dimm + 10, 64);
    if (!mb && kb) {
        put16(dimm + 12, 0x8000 | (uint16_t)kb);
    } else if (!mb || mb > 0x7fffffffu) {
        put16(dimm + 12, 0xffff); /* Size cannot be represented. */
    } else if (mb < 0x7fff) {
        put16(dimm + 12, (uint16_t)mb);
    } else {
        put16(dimm + 12, 0x7fff);
        put32(dimm + 28, (uint32_t)mb);
    }

    uint8_t end[4] = {0};
    /* Each literal includes its implicit final NUL, completing the double NUL. */
    const struct {
        uint8_t type;
        uint16_t handle;
        uint8_t *data;
        size_t len;
        const char *strings;
        size_t strings_len;
    } records[] = {
#define RECORD(type, handle, data, strings) \
        {type, handle, data, sizeof(data), strings, sizeof(strings)}
        RECORD(0, 0x0000, bios, "ChimeraVM\0" "1.0\0" "01/01/2026\0"),
        RECORD(1, 0x0100, system, "ChimeraVM\0Virtual Machine\0" "1.0\0"),
        RECORD(4, 0x0400, cpu, "CPU0\0ChimeraVM\0Virtual x86-64 Processor\0"),
        RECORD(16, 0x1000, array, "\0"),
        RECORD(17, 0x1100, dimm, "DIMM0\0BANK0\0"),
        RECORD(127, 0x7f00, end, "\0")
#undef RECORD
    };
    const size_t count = sizeof records / sizeof records[0];
    size_t max_size = 0, total = 0;
    for (size_t i = 0; i < count; ++i) {
        size_t size = records[i].len + records[i].strings_len;
        if (size > max_size) max_size = size;
        total += size;
    }
    out->smbios_tables_len = total;
    out->smbios_anchor_len = 31;
    uint8_t *p = out->smbios_tables = malloc(total);
    uint8_t *anchor = out->smbios_anchor = calloc(1, out->smbios_anchor_len);
    if (!p || !anchor) return false;
    for (size_t i = 0; i < count; ++i) {
        memcpy(p, records[i].data, records[i].len);
        p[0] = records[i].type;
        p[1] = (uint8_t)records[i].len;
        put16(p + 2, records[i].handle);
        p += records[i].len;
        memcpy(p, records[i].strings, records[i].strings_len);
        p += records[i].strings_len;
    }
    memcpy(anchor, "_SM_", 4);
    anchor[5] = 31;
    anchor[6] = 2;
    anchor[7] = 8;
    put16(anchor + 8, (uint16_t)max_size);
    memcpy(anchor + 16, "_DMI_", 5);
    put16(anchor + 22, (uint16_t)total);
    put16(anchor + 28, (uint16_t)count);
    anchor[30] = 0x28;
    anchor[21] = checksum(anchor + 16, 15);
    anchor[4] = checksum(anchor, 31);
    return true;
}

void bm_acpi_blobs_free(BmAcpiBlobs *blobs)
{
    if (!blobs) return;
    free(blobs->acpi_tables);
    free(blobs->acpi_rsdp);
    free(blobs->table_loader);
    free(blobs->e820);
    free(blobs->smbios_anchor);
    free(blobs->smbios_tables);
    *blobs = (BmAcpiBlobs){0};
}

bool bm_acpi_blobs_build(const BmAcpiConfig *cfg, BmAcpiBlobs *out)
{
    if (!out) return false;
    *out = (BmAcpiBlobs){0};
    if (!cfg || !cfg->low_ram_bytes || cfg->low_ram_bytes > BM_LOW_RAM_LIMIT ||
        cfg->high_ram_bytes > UINT64_MAX - BM_HIGH_RAM_BASE ||
        !cfg->ncpus || cfg->ncpus > 64 || cfg->sci_irq > UINT8_MAX) return false;

    BmAcpiConfig c = *cfg;
    c.pm_base = c.pm_base ? c.pm_base & 0xffc0u : 0x600;
    if (!c.pci_hole32_end) c.pci_hole32_end = 0xfebfffff;
    if (!c.lapic_base) c.lapic_base = 0xfee00000;
    if (!c.ioapic_base) c.ioapic_base = 0xfec00000;
    if (!c.sci_irq) c.sci_irq = 9;
    if (!build_acpi(&c, out) || !build_e820(&c, out) || !build_smbios(&c, out)) {
        bm_acpi_blobs_free(out);
        return false;
    }
    return true;
}
