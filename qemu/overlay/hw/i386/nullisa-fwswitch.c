/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * nullisa-fwswitch.c — In-process UEFI (OVMF) <-> Legacy BIOS (SeaBIOS)
 * hot firmware switcher for NuLLiSA QEMU-EL1 on Q35.
 *
 * Allows a single QEMU-EL1 instance to boot directly into OVMF + NullisaPicker.efi,
 * hot-switch into SeaBIOS targeting any Boot Picker selected disk/USB/CD without
 * restarting QEMU or reallocating CMA guest RAM / SVGA3-PT, and hot-switch back
 * from SeaBIOS (or any BIOS guest / Ctrl+Alt+Backspace) directly into UEFI.
 *
 * I/O Port Protocol (0x520..0x523):
 *   0x520 (R) : signature 0x4E ('N')
 *   0x520 (W) : command
 *                 0x00 = clear payload buffer
 *                 0x01 = SWITCH_TO_BIOS (payload = OFW path or "ID=<drive_id>")
 *                 0x02 = SWITCH_TO_UEFI (payload = optional handoff string)
 *                 0x03 = RESCAN_HOST    (exit QEMU with RC=84 to rescan host USB)
 *                 0x04 = RESET_META     (rebuild & rewind 0x522 metadata stream)
 *                 0x05 = BIOS_REBOOT_POLICY ("STAY" vs default "UEFI")
 *   0x521 (W) : append byte to payload buffer
 *   0x522 (R) : stream NUL-terminated live machine/disk/handoff metadata
 *   0x523 (R) : current firmware mode (0 = UEFI/OVMF, 1 = Legacy BIOS/SeaBIOS)
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/pci/pci_device.h"
#include "hw/pci-host/q35.h"
#include "hw/core/qdev.h"
#include "hw/core/sysbus.h"
#include "hw/block/flash.h"
#include "hw/nvram/fw_cfg.h"
#include "hw/i386/x86.h"
#include "hw/i386/pc.h"
#include "hw/i386/nullisa-fwswitch.h"
#include "system/block-backend.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "system/system.h"

#define NULLISA_FWSWITCH_PORT_BASE 0x520U
#define NULLISA_FWSWITCH_MAGIC     0x4EU /* 'N' */

#define FWSW_CMD_CLEAR       0x00U
#define FWSW_CMD_TO_BIOS     0x01U
#define FWSW_CMD_TO_UEFI     0x02U
#define FWSW_CMD_RESCAN_HOST 0x03U
#define FWSW_CMD_RESET_META  0x04U
#define FWSW_CMD_BIOS_POLICY 0x05U

#define FWSW_MODE_UEFI 0U
#define FWSW_MODE_BIOS 1U

extern void engine_el1_svga3_reset_guest(void) __attribute__((weak));
extern void engine_el1_hda_reset_guest(void) __attribute__((weak));
extern void engine_el1_vmxnet3_reset_guest(void) __attribute__((weak));
extern void engine_el1_ahci_reset_guest(void) __attribute__((weak));
extern void engine_el1_nvme_reset_guest(void) __attribute__((weak));
extern void engine_el1_xhci_reset_guest(void) __attribute__((weak));
extern void engine_el1_e1000_reset_guest(void) __attribute__((weak));
extern uint32_t engine_el1_ahci_port_sig(unsigned port) __attribute__((weak));
extern bool nullisa_ahci_pt_fwswitch_info(uint8_t *pci_slot_out,
                                          uint32_t *port_mask_out) __attribute__((weak));

typedef struct NullisaFwSwitchState {
    bool enabled;
    MachineState *machine;
    MemoryRegion *pflash_mr[2];
    MemoryRegion *uefi_isa_bios;
    MemoryRegion bios_rom;
    MemoryRegion bios_isa;
    MemoryRegion io_mr;
    MemoryRegion dbg_mr;
    char dbg_line[256];
    size_t dbg_len;

    uint8_t cur_mode;
    uint8_t next_mode;
    bool explicit_switch_pending;
    bool bios_reboot_to_uefi;
    bool boot_seen_reset;

    char cmd_buf[512];
    size_t cmd_len;

    char bios_bootorder[512];
    char uefi_handoff[256];

    char *meta_buf;
    size_t meta_len;
    size_t meta_pos;

    Notifier machine_done;
} NullisaFwSwitchState;

static NullisaFwSwitchState g_fwsw;

typedef struct DevCollectCtx {
    GString *out;
    const char *match_id;
    char *matched_path;
} DevCollectCtx;

static int collect_block_dev_cb(Object *obj, void *opaque)
{
    DevCollectCtx *ctx = opaque;
    bool is_ide = (object_dynamic_cast(obj, "ide-device") != NULL);
    bool is_scsi = (object_dynamic_cast(obj, "scsi-device") != NULL);
    if (!is_ide && !is_scsi) {
        return 0;
    }

    DeviceState *dev = DEVICE(obj);
    char *drive_name = object_property_get_str(obj, "drive", NULL);
    if (!drive_name || !drive_name[0]) {
        g_free(drive_name);
        return 0;
    }

    /* Hide the internal NullisaPicker virtual disk from user boot lists. */
    if (strcmp(drive_name, "nullisapicker") == 0) {
        g_free(drive_name);
        return 0;
    }

    char *base_path = qdev_get_fw_dev_path(dev);
    if (!base_path) {
        g_free(drive_name);
        return 0;
    }

    char *full_path = NULL;
    const char *kind = "hd";
    if (is_ide) {
        int64_t unit = object_property_get_int(obj, "unit", NULL);
        full_path = g_strdup_printf("%s%s", base_path, unit ? "/disk@1" : "/disk@0");
        if (object_dynamic_cast(obj, "ide-cd") != NULL) {
            kind = "cd";
        } else {
            kind = "hd";
        }
    } else {
        full_path = g_strdup(base_path);
        if (strstr(full_path, "/usb") != NULL || strstr(full_path, "storage@") != NULL) {
            kind = "usb";
        } else if (object_dynamic_cast(obj, "scsi-cd") != NULL) {
            kind = "cd";
        } else {
            kind = "hd";
        }
    }
    g_free(base_path);

    if (ctx->match_id) {
        if (!ctx->matched_path && strcmp(drive_name, ctx->match_id) == 0) {
            ctx->matched_path = g_strdup(full_path);
        }
    } else if (ctx->out) {
        BlockBackend *blk = blk_by_name(drive_name);
        int64_t sz = blk ? blk_getlength(blk) : 0;
        if (sz < 0) {
            sz = 0;
        }
        g_string_append_printf(ctx->out, "DEV=%s|%s|%" PRId64 "|%s\n",
                               drive_name, kind, sz, full_path);
    }

    g_free(full_path);
    g_free(drive_name);
    return 0;
}

static char *resolve_bios_target_path(const char *target)
{
    if (!target || !target[0]) {
        return NULL;
    }
    if (target[0] == '/') {
        return g_strdup(target);
    }
    const char *id = target;
    if (strncmp(target, "ID=", 3) == 0) {
        id = target + 3;
    }
    DevCollectCtx ctx = { .out = NULL, .match_id = id, .matched_path = NULL };
    object_child_foreach_recursive(OBJECT(qdev_get_machine()),
                                   collect_block_dev_cb, &ctx);
    if (!ctx.matched_path && strncmp(id, "ahcipt_p", 8) == 0 &&
        nullisa_ahci_pt_fwswitch_info) {
        uint8_t slot = 0;
        uint32_t mask = 0;
        unsigned port = (unsigned)strtoul(id + 8, NULL, 10);
        if (port < 32U && nullisa_ahci_pt_fwswitch_info(&slot, &mask) &&
            (mask & (1U << port))) {
            ctx.matched_path = g_strdup_printf(
                "/pci@i0cf8/pci15ad,07e0@%x/drive@%u/disk@0", (unsigned)slot, port);
        }
    }
    return ctx.matched_path;
}

static void nullisa_fwswitch_rebuild_meta(NullisaFwSwitchState *s)
{
    GString *gs = g_string_new(NULL);
    MachineState *ms = s->machine ? s->machine : MACHINE(qdev_get_machine());
    uint64_t ram_mb = ms ? ((uint64_t)ms->ram_size >> 20) : 0ULL;
    unsigned cpus = ms ? ms->smp.cpus : 1U;
    const char *svga3 = getenv("NULLISA_SVGA3_PT");
    int svga3_on = (svga3 && strcmp(svga3, "1") == 0) ? 1 : 0;

    g_string_append_printf(gs, "FW=%s\nCPUS=%u\nRAM_MB=%" PRIu64 "\nSVGA3=%d\n",
                           s->cur_mode == FWSW_MODE_BIOS ? "BIOS" : "UEFI",
                           cpus, ram_mb, svga3_on);
    if (s->uefi_handoff[0]) {
        g_string_append_printf(gs, "HANDOFF=%s\n", s->uefi_handoff);
    }

    DevCollectCtx ctx = { .out = gs, .match_id = NULL, .matched_path = NULL };
    object_child_foreach_recursive(OBJECT(ms), collect_block_dev_cb, &ctx);

    if (nullisa_ahci_pt_fwswitch_info) {
        uint8_t slot = 0;
        uint32_t mask = 0;
        if (nullisa_ahci_pt_fwswitch_info(&slot, &mask)) {
            for (unsigned p = 0; p < 32U; p++) {
                if (!(mask & (1U << p))) {
                    continue;
                }
                uint32_t sig = engine_el1_ahci_port_sig ? engine_el1_ahci_port_sig(p) : 0U;
                const char *kind = (sig == 0xEB140101U) ? "cd" : "hd";
                g_string_append_printf(gs,
                    "DEV=ahcipt_p%u|%s|0|/pci@i0cf8/pci15ad,07e0@%x/drive@%u/disk@0\n",
                    p, kind, (unsigned)slot, p);
            }
        }
    }

    g_free(s->meta_buf);
    s->meta_len = gs->len + 1; /* include trailing NUL */
    s->meta_buf = g_string_free(gs, FALSE);
    s->meta_pos = 0;
}

/* Build a valid 512-byte SeaBIOS PnP BEV Option ROM ("NuLLiSA UEFI Boot Picker")
 * whose BEV executes `cli; mov dx, 0x520; mov al, 0x02; out dx, al; 1: hlt; jmp 1b`
 * so SeaBIOS can jump directly back into UEFI (OVMF) from its Boot Menu or fallback. */
static uint8_t *build_uefi_jump_bev_rom(size_t *out_len)
{
    uint8_t *rom = g_malloc0(512);
    rom[0x00] = 0x55;
    rom[0x01] = 0xAA;
    rom[0x02] = 0x01; /* 1 * 512 bytes */
    rom[0x03] = 0xCB; /* retf (init routine: no-op) */

    /* Pointer to PnP expansion header at 0x0020 */
    rom[0x1A] = 0x20;
    rom[0x1B] = 0x00;

    /* $PnP header (32 bytes at 0x20..0x3F) */
    rom[0x20] = '$';
    rom[0x21] = 'P';
    rom[0x22] = 'n';
    rom[0x23] = 'P';
    rom[0x24] = 0x01; /* revision */
    rom[0x25] = 0x02; /* length = 2 * 16 = 32 bytes */
    rom[0x2E] = 0x40; /* manufacturer string offset */
    rom[0x2F] = 0x00;
    rom[0x30] = 0x50; /* product string offset */
    rom[0x31] = 0x00;
    rom[0x35] = 0x04; /* device indicators: IPL / bootable device */
    rom[0x3A] = 0x80; /* BEV (Bootstrap Entry Vector) at PnP +0x1A */
    rom[0x3B] = 0x00;

    uint8_t pnp_sum = 0;
    for (int i = 0x20; i < 0x40; i++) {
        pnp_sum = (uint8_t)(pnp_sum + rom[i]);
    }
    rom[0x29] = (uint8_t)(0U - pnp_sum);

    memcpy(rom + 0x40, "NuLLiSA", 8);
    memcpy(rom + 0x50, "NuLLiSA UEFI Boot Picker", 25);

    /* 16-bit x86 BEV entry at 0x80 */
    static const uint8_t bev_code[] = {
        0xFA,             /* cli */
        0xBA, 0x20, 0x05, /* mov dx, 0x0520 */
        0xB0, 0x02,       /* mov al, 0x02 (FWSW_CMD_TO_UEFI) */
        0xEE,             /* out dx, al */
        0xF4,             /* hlt */
        0xEB, 0xFD        /* jmp -3 */
    };
    memcpy(rom + 0x80, bev_code, sizeof(bev_code));

    uint8_t sum = 0;
    for (int i = 0; i < 511; i++) {
        sum = (uint8_t)(sum + rom[i]);
    }
    rom[511] = (uint8_t)(0U - sum);

    *out_len = 512;
    return rom;
}

static void nullisa_fwswitch_apply_mapping(NullisaFwSwitchState *s, uint8_t mode)
{
    bool bios = (mode == FWSW_MODE_BIOS);

    memory_region_transaction_begin();
    if (s->pflash_mr[0]) {
        memory_region_set_enabled(s->pflash_mr[0], !bios);
    }
    if (s->pflash_mr[1]) {
        memory_region_set_enabled(s->pflash_mr[1], !bios);
    }
    if (s->uefi_isa_bios) {
        memory_region_set_enabled(s->uefi_isa_bios, !bios);
    }
    memory_region_set_enabled(&s->bios_rom, bios);
    memory_region_set_enabled(&s->bios_isa, bios);
    memory_region_transaction_commit();
}

static void nullisa_fwswitch_reset(void *opaque)
{
    NullisaFwSwitchState *s = opaque;
    if (!s->enabled) {
        return;
    }

    uint8_t prev_mode = s->cur_mode;

    if (s->explicit_switch_pending) {
        s->cur_mode = s->next_mode;
        s->explicit_switch_pending = false;
    } else if (s->boot_seen_reset && s->cur_mode == FWSW_MODE_BIOS &&
               s->bios_reboot_to_uefi) {
        /* Warm/cold reboot initiated inside Legacy BIOS returns cleanly to UEFI Boot Picker. */
        s->cur_mode = FWSW_MODE_UEFI;
        s->next_mode = FWSW_MODE_UEFI;
        s->bios_bootorder[0] = '\0';
        fprintf(stderr, "[FWSWITCH] BIOS guest reset -> returning to UEFI (OVMF)\n");
    }

    bool mode_changed = (s->boot_seen_reset && prev_mode != s->cur_mode);
    s->boot_seen_reset = true;

    nullisa_fwswitch_apply_mapping(s, s->cur_mode);

    /* Clear low 1 MiB RAM (IVT/BDA/EBDA/PAM shadows) and reset Q35 MCH PAM0..PAM6
     * back to ROM-read/RAM-write (0x00) when transitioning between firmwares so
     * SeaBIOS always cold-boots from ROM on repeated UEFI->BIOS->UEFI->BIOS cycles
     * instead of jumping into zeroed PAM shadow RAM at 0xF0000..0xFFFFF. */
    if (mode_changed) {
        Object *mch_obj = object_resolve_path_type("", TYPE_MCH_PCI_DEVICE, NULL);
        if (mch_obj) {
            PCIDevice *mch_dev = PCI_DEVICE(mch_obj);
            PCIDeviceClass *k = PCI_DEVICE_GET_CLASS(mch_dev);
            if (k && k->config_write) {
                for (int i = 0; i < MCH_HOST_BRIDGE_PAM_NB; i++) {
                    k->config_write(mch_dev, MCH_HOST_BRIDGE_PAM0 + i, 0, 1);
                }
            }
        }
        if (s->machine && s->machine->ram) {
            uint8_t *ram_ptr = memory_region_get_ram_ptr(s->machine->ram);
            if (ram_ptr) {
                memset(ram_ptr, 0, 1 * MiB);
            }
        }
    }

    if (engine_el1_svga3_reset_guest) {
        engine_el1_svga3_reset_guest();
    }
    if (engine_el1_hda_reset_guest) {
        engine_el1_hda_reset_guest();
    }
    if (engine_el1_vmxnet3_reset_guest) {
        engine_el1_vmxnet3_reset_guest();
    }
    if (engine_el1_ahci_reset_guest) {
        engine_el1_ahci_reset_guest();
    }
    if (engine_el1_nvme_reset_guest) {
        engine_el1_nvme_reset_guest();
    }
    if (engine_el1_xhci_reset_guest) {
        engine_el1_xhci_reset_guest();
    }
    if (engine_el1_e1000_reset_guest) {
        engine_el1_e1000_reset_guest();
    }

    if (mode_changed) {
        fprintf(stderr, "[FWSWITCH] Active firmware switched: %s -> %s%s%s\n",
                prev_mode == FWSW_MODE_BIOS ? "BIOS" : "UEFI",
                s->cur_mode == FWSW_MODE_BIOS ? "BIOS" : "UEFI",
                (s->cur_mode == FWSW_MODE_BIOS && s->bios_bootorder[0]) ? " target=" : "",
                (s->cur_mode == FWSW_MODE_BIOS && s->bios_bootorder[0]) ? s->bios_bootorder : "");
        fflush(stderr);
    }
}

void nullisa_fwswitch_request_bios(const char *target)
{
    NullisaFwSwitchState *s = &g_fwsw;
    if (!s->enabled) {
        return;
    }
    char *resolved = resolve_bios_target_path(target);
    if (resolved) {
        snprintf(s->bios_bootorder, sizeof(s->bios_bootorder), "%s", resolved);
        g_free(resolved);
    } else if (target && target[0] == '/') {
        snprintf(s->bios_bootorder, sizeof(s->bios_bootorder), "%s", target);
    } else {
        s->bios_bootorder[0] = '\0';
    }
    s->next_mode = FWSW_MODE_BIOS;
    s->explicit_switch_pending = true;
    fprintf(stderr, "[FWSWITCH] Request UEFI -> BIOS (target='%s')\n",
            s->bios_bootorder[0] ? s->bios_bootorder : "(default)");
    fflush(stderr);
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

void nullisa_fwswitch_request_uefi(const char *handoff_arg)
{
    NullisaFwSwitchState *s = &g_fwsw;
    if (!s->enabled) {
        return;
    }
    if (handoff_arg && handoff_arg[0]) {
        snprintf(s->uefi_handoff, sizeof(s->uefi_handoff), "%s", handoff_arg);
    } else {
        s->uefi_handoff[0] = '\0';
    }
    s->bios_bootorder[0] = '\0';
    s->next_mode = FWSW_MODE_UEFI;
    s->explicit_switch_pending = true;
    fprintf(stderr, "[FWSWITCH] Request -> UEFI (handoff='%s')\n",
            s->uefi_handoff[0] ? s->uefi_handoff : "picker");
    fflush(stderr);
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static uint64_t fwsw_io_read(void *opaque, hwaddr addr, unsigned size)
{
    NullisaFwSwitchState *s = opaque;
    (void)size;
    switch (addr) {
    case 0:
        return NULLISA_FWSWITCH_MAGIC;
    case 2:
        if (!s->meta_buf) {
            nullisa_fwswitch_rebuild_meta(s);
        }
        if (s->meta_buf && s->meta_pos < s->meta_len) {
            return (uint8_t)s->meta_buf[s->meta_pos++];
        }
        return 0;
    case 3:
        return s->cur_mode;
    default:
        return 0xFF;
    }
}

static void fwsw_io_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    NullisaFwSwitchState *s = opaque;
    uint8_t b = (uint8_t)val;
    (void)size;

    if (addr == 1) {
        if (s->cmd_len + 1 < sizeof(s->cmd_buf)) {
            s->cmd_buf[s->cmd_len++] = (char)b;
            s->cmd_buf[s->cmd_len] = '\0';
        }
        return;
    }
    if (addr != 0) {
        return;
    }

    switch (b) {
    case FWSW_CMD_CLEAR:
        s->cmd_len = 0;
        s->cmd_buf[0] = '\0';
        break;
    case FWSW_CMD_TO_BIOS:
        s->cmd_buf[s->cmd_len] = '\0';
        nullisa_fwswitch_request_bios(s->cmd_buf);
        s->cmd_len = 0;
        s->cmd_buf[0] = '\0';
        break;
    case FWSW_CMD_TO_UEFI:
        s->cmd_buf[s->cmd_len] = '\0';
        nullisa_fwswitch_request_uefi(s->cmd_buf);
        s->cmd_len = 0;
        s->cmd_buf[0] = '\0';
        break;
    case FWSW_CMD_RESCAN_HOST:
        fprintf(stderr, "[FWSWITCH] Host USB rescan requested -> exiting rc=84\n");
        fflush(stderr);
        qemu_system_shutdown_request_with_code(SHUTDOWN_CAUSE_HOST_UI, 84);
        break;
    case FWSW_CMD_RESET_META:
        nullisa_fwswitch_rebuild_meta(s);
        /* One-shot handoff consumed once UEFI Picker starts reading it. */
        s->uefi_handoff[0] = '\0';
        break;
    case FWSW_CMD_BIOS_POLICY:
        s->cmd_buf[s->cmd_len] = '\0';
        s->bios_reboot_to_uefi = (strcmp(s->cmd_buf, "STAY") != 0);
        s->cmd_len = 0;
        s->cmd_buf[0] = '\0';
        break;
    default:
        break;
    }
}

static uint64_t fwsw_dbg_read(void *opaque, hwaddr addr, unsigned size)
{
    (void)opaque; (void)addr; (void)size;
    return 0xE9; /* QEMU debugcon magic */
}

static void fwsw_dbg_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    NullisaFwSwitchState *s = opaque;
    (void)addr; (void)size;
    if (s->cur_mode != FWSW_MODE_BIOS) {
        return;
    }
    char c = (char)(val & 0xFFU);
    if (c == '\r') {
        return;
    }
    if (c == '\n' || s->dbg_len + 1 >= sizeof(s->dbg_line)) {
        s->dbg_line[s->dbg_len] = '\0';
        if (s->dbg_len > 0) {
            fprintf(stderr, "[SEABIOS] %s\n", s->dbg_line);
        }
        s->dbg_len = 0;
        if (c != '\n') {
            s->dbg_line[s->dbg_len++] = c;
        }
    } else {
        s->dbg_line[s->dbg_len++] = c;
    }
}

static const MemoryRegionOps fwsw_dbg_ops = {
    .read = fwsw_dbg_read,
    .write = fwsw_dbg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 1 },
    .impl  = { .min_access_size = 1, .max_access_size = 1 },
};

static const MemoryRegionOps fwsw_io_ops = {
    .read = fwsw_io_read,
    .write = fwsw_io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 1,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 1,
    },
};

static void nullisa_fwswitch_machine_done(Notifier *n, void *data)
{
    NullisaFwSwitchState *s = container_of(n, NullisaFwSwitchState, machine_done);
    FWCfgState *fw_cfg = fw_cfg_find();
    if (fw_cfg) {
        size_t rom_len = 0;
        uint8_t *rom = build_uefi_jump_bev_rom(&rom_len);
        fw_cfg_add_file(fw_cfg, "genroms/nullisa-uefi.bin", rom, rom_len);
    }
    const char *init_handoff = getenv("NULLISA_INIT_HANDOFF");
    if (init_handoff && init_handoff[0]) {
        snprintf(s->uefi_handoff, sizeof(s->uefi_handoff), "%s", init_handoff);
    }
}

void nullisa_fwswitch_attach_firmware(PCMachineState *pcms,
                                      MemoryRegion *rom_memory)
{
    const char *bios_path = getenv("NULLISA_DUAL_FW_BIOS");
    if (!bios_path || !bios_path[0]) {
        return;
    }

    int bios_size = get_image_size(bios_path, NULL);
    if (bios_size <= 0 || (bios_size % 65536) != 0 || bios_size > (2 * MiB)) {
        error_report("[FWSWITCH] invalid secondary BIOS image '%s' (size=%d)",
                     bios_path, bios_size);
        return;
    }

    NullisaFwSwitchState *s = &g_fwsw;
    memset(s, 0, sizeof(*s));
    s->enabled = true;
    s->machine = MACHINE(pcms);
    s->cur_mode = FWSW_MODE_UEFI;
    s->next_mode = FWSW_MODE_UEFI;
    s->bios_reboot_to_uefi = true;

    for (int i = 0; i < 2; i++) {
        if (pcms->flash[i]) {
            s->pflash_mr[i] = sysbus_mmio_get_region(SYS_BUS_DEVICE(pcms->flash[i]), 0);
        }
    }
    s->uefi_isa_bios = &X86_MACHINE(pcms)->isa_bios;

    memory_region_init_ram(&s->bios_rom, NULL, "nullisa.seabios",
                           bios_size, &error_fatal);
    void *ptr = memory_region_get_ram_ptr(&s->bios_rom);
    if (load_image_size(bios_path, ptr, bios_size) != bios_size) {
        error_report("[FWSWITCH] failed to load '%s'", bios_path);
        return;
    }
    memory_region_set_readonly(&s->bios_rom, true);
    memory_region_add_subregion_overlap(get_system_memory(),
                                        0x100000000ULL - (uint64_t)bios_size,
                                        &s->bios_rom, 2);
    memory_region_set_enabled(&s->bios_rom, false);

    uint64_t isa_sz = MIN((uint64_t)bios_size, 128 * KiB);
    memory_region_init_alias(&s->bios_isa, NULL, "nullisa.seabios.isa",
                             &s->bios_rom, (uint64_t)bios_size - isa_sz, isa_sz);
    memory_region_set_readonly(&s->bios_isa, true);
    memory_region_add_subregion_overlap(rom_memory, 1 * MiB - isa_sz,
                                        &s->bios_isa, 2);
    memory_region_set_enabled(&s->bios_isa, false);

    memory_region_init_io(&s->io_mr, NULL, &fwsw_io_ops, s,
                          "nullisa-fwswitch", 4);
    memory_region_add_subregion(get_system_io(), NULLISA_FWSWITCH_PORT_BASE,
                                &s->io_mr);

    memory_region_init_io(&s->dbg_mr, NULL, &fwsw_dbg_ops, s,
                          "nullisa-seabios-dbg", 1);
    memory_region_add_subregion(get_system_io(), 0x402, &s->dbg_mr);

    qemu_register_reset(nullisa_fwswitch_reset, s);
    s->machine_done.notify = nullisa_fwswitch_machine_done;
    qemu_add_machine_init_done_notifier(&s->machine_done);

    fprintf(stderr, "[FWSWITCH] Dual-firmware hot switch READY (OVMF <-> %s %d KiB, ports 0x%x..0x%x)\n",
            bios_path, bios_size / 1024,
            NULLISA_FWSWITCH_PORT_BASE, NULLISA_FWSWITCH_PORT_BASE + 3U);
}

bool nullisa_fwswitch_enabled(void)
{
    return g_fwsw.enabled;
}

bool nullisa_fwswitch_is_bios_mode(void)
{
    return g_fwsw.enabled && g_fwsw.cur_mode == FWSW_MODE_BIOS;
}

static int append_all_bios_devs_cb(Object *obj, void *opaque)
{
    GString *gs = opaque;
    if (!object_dynamic_cast(obj, TYPE_DEVICE)) {
        return 0;
    }
    const char *tname = object_get_typename(obj);
    bool is_ide = (strcmp(tname, "ide-hd") == 0 || strcmp(tname, "ide-cd") == 0);
    bool is_scsi = (strcmp(tname, "scsi-hd") == 0 || strcmp(tname, "scsi-cd") == 0);
    if (!is_ide && !is_scsi) {
        return 0;
    }
    /* Reuse collect_block_dev_cb format to filter out nullisapicker cleanly. */
    GString *tmp = g_string_new(NULL);
    DevCollectCtx ctx = { .out = tmp, .match_id = NULL, .matched_path = NULL };
    collect_block_dev_cb(obj, &ctx);
    if (tmp->len > 0) {
        const char *p = strrchr(tmp->str, '|');
        if (p && p[1]) {
            g_string_append(gs, p + 1); /* already ends with '\n' */
        }
    }
    g_string_free(tmp, TRUE);
    return 0;
}

char *nullisa_fwswitch_get_bootorder(size_t *len_out)
{
    NullisaFwSwitchState *s = &g_fwsw;
    if (!s->enabled || s->cur_mode != FWSW_MODE_BIOS) {
        return NULL;
    }

    GString *gs = g_string_new(NULL);
    if (s->bios_bootorder[0]) {
        g_string_append_printf(gs, "%s\n", s->bios_bootorder);
    } else if (s->machine) {
        if (nullisa_ahci_pt_fwswitch_info) {
            uint8_t slot = 0;
            uint32_t mask = 0;
            if (nullisa_ahci_pt_fwswitch_info(&slot, &mask)) {
                for (unsigned p = 0; p < 32U; p++) {
                    if (mask & (1U << p)) {
                        g_string_append_printf(gs,
                            "/pci@i0cf8/pci15ad,07e0@%x/drive@%u/disk@0\n",
                            (unsigned)slot, p);
                    }
                }
            }
        }
        object_child_foreach_recursive(OBJECT(s->machine),
                                       append_all_bios_devs_cb, gs);
    }
    /* Always append the UEFI return BEV ROM so BIOS ESC menu & fallback jump back to UEFI. */
    g_string_append(gs, "/rom@genroms/nullisa-uefi.bin\n");
    *len_out = gs->len + 1;
    return g_string_free(gs, FALSE);
}
