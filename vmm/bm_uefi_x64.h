#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "../vendor_hh/CEngine/include/engine_abi.h"

typedef enum { FW_NATIVE, FW_OVMF, FW_SEABIOS } FirmwareMode;
FirmwareMode bm_picker_firmware(void);
bool bm_picker_boot_optical(void);
bool bm_picker_efi_shell(void);
void bm_uefi_x64_set_force_native(bool force);

void bm_uefi_retry_selection(void);
bool bm_storage_cached_ide(void);
void bm_storage_save_ide(void);
#define BM_MAX_RAM_FILES 1024

typedef struct {
    char     path[128]; /* normalized lowercase forward-slash path, e.g. "efi/boot/bootx64.efi" */
    uint8_t *data;      /* identity-mapped host RAM pointer (above heap) */
    uint64_t size;
} BmRamFile;

void bm_uefi_x64_set_ahci_disk(int host_port);
void bm_uefi_x64_set_cpu_count(int ncpus);
void bm_uefi_x64_set_prep_wait(void (*fn)(void));
void bm_uefi_x64_push_key(uint16_t scan_code, uint16_t unicode_char);
bool bm_uefi_x64_has_key(void);

bool bm_uefi_x64_init(uint8_t *guest_ram, uint64_t guest_ram_size,
                      uint64_t fb_gpa, uint32_t fb_w, uint32_t fb_h, uint32_t fb_pitch, uint32_t fb_fmt,
                      const BmRamFile *files, int file_count,
                      uint8_t *raw_disk, uint64_t raw_disk_size,
                      uint64_t *entry_rip_out, uint64_t *img_handle_out, uint64_t *sys_table_out);

/* Called from bm_engine.c on `out 0xE9, eax` (4-byte write) */
void bm_uefi_x64_call(EngineCtx *ctx, uint32_t svc_id);

bool bm_uefi_x64_image_exited(uint64_t *status);
bool bm_uefi_x64_ebs_done(void);
void bm_uefi_x64_return_to_picker(uint64_t status);
void bm_uefi_x64_dump_stats(void);

int bm_uefi_bios_drive(void);
bool bm_uefi_optical_boot(void);
uint64_t bm_uefi_facs_address(void);
void bm_uefi_x64_build_acpi_for_bios(uint8_t *,uint64_t);
