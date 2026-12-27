/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * nullisa-fwswitch.h — In-process UEFI (OVMF) <-> Legacy BIOS (SeaBIOS)
 * hot firmware switcher for NuLLiSA QEMU-EL1 on Q35.
 */
#ifndef HW_I386_NULLISA_FWSWITCH_H
#define HW_I386_NULLISA_FWSWITCH_H

#include "hw/i386/pc.h"
#include "system/memory.h"

void nullisa_fwswitch_attach_firmware(PCMachineState *pcms,
                                      MemoryRegion *rom_memory);
bool nullisa_fwswitch_enabled(void);
bool nullisa_fwswitch_is_bios_mode(void);
char *nullisa_fwswitch_get_bootorder(size_t *len_out);
void nullisa_fwswitch_request_uefi(const char *handoff_arg);
void nullisa_fwswitch_request_bios(const char *target);

#endif
