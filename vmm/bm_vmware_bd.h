#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "../vendor_hh/CEngine/include/engine_abi.h"

/*
 * bm_vmware_bd.h — VMware Backdoor (0x5658 / 0x5659) protocol engine and
 * transparent bridge to outer VMware Fusion ARM64 via CHIMERA_IOC_VMW_BD (#9).
 *
 * Command IDs verified against open-vm-tools lib/include/backdoor_def.h and
 * linux-6.12.123 (arch/x86/include/asm/vmware.h, drivers/input/mouse/vmmouse.c,
 * drivers/gpu/drm/vmwgfx/vmwgfx_msg.c, vmwgfx_msg_arm64.h).
 */

#define VMW_BD_MAGIC 0x564D5868U /* "VMXh" */
#define VMW_PORT_CMD 0x5658U     /* Low-bandwidth backdoor port */
#define VMW_PORT_HB  0x5659U     /* High-bandwidth backdoor port */

/* Verified VMware backdoor command IDs */
#define VMW_CMD_GETMHZ              1U
#define VMW_CMD_GETVERSION          10U
#define VMW_CMD_GETGUIOPTIONS       13U
#define VMW_CMD_GETSCREENSIZE       15U
#define VMW_CMD_GETHWVERSION        17U
#define VMW_CMD_GETBIOSUUID         19U /* BDOOR_CMD_GETUUID */
#define VMW_CMD_GETMEMSIZE          20U
#define VMW_CMD_GETTIME             23U
#define VMW_CMD_GETOS2INTCURSOR     28U
#define VMW_CMD_MESSAGE             30U
#define VMW_CMD_ABSPOINTER_DATA     39U
#define VMW_CMD_ABSPOINTER_STATUS   40U
#define VMW_CMD_ABSPOINTER_COMMAND  41U
#define VMW_CMD_GETHZ               45U
#define VMW_CMD_GETTIMEFULL         46U
#define VMW_CMD_GETVCPU_INFO        68U
#define VMW_CMD_ABSPOINTER_RESTRICT 86U

void bm_vmware_bd_init(uint64_t ram_size, uint32_t scr_w, uint32_t scr_h);

/* Bind guest RAM pointer so 0x5659 high-bandwidth transfers can walk CR3.
 * Without this, local mock omits MESSAGE_STATUS_HB and HB transfers fail cleanly. */
void bm_vmware_bd_set_ram(uint8_t *ram, uint64_t ram_size);

/* Bind /dev/chimeravm fd for real outer-Fusion bridging via CHIMERA_IOC_VMW_BD (#9).
 * Pass fd < 0 to stay in local mock fallback mode (e.g. non-Fusion/QEMU hosts). */
void bm_vmware_bd_set_host_fd(int dev_fd);

/* Close all open host RPCI/TCLO channels cleanly on VMM exit. */
void bm_vmware_bd_shutdown(void);

/* Push an absolute pointer event (x,y in 0..65535; btns bit0=L, bit1=R, bit2=M). */
void bm_vmware_bd_set_abs_mouse(uint16_t x, uint16_t y, uint8_t btns, int8_t wheel);

/* Handle IN/OUT on 0x5658 or 0x5659 directly against EngineCtx GPRs.
 * Returns true if EAX matched VMW_BD_MAGIC and the command was processed. */
bool bm_vmware_bd_handle(EngineCtx *c, uint16_t port, int size, bool is_write);

void bm_vmware_bd_dump_stats(void);
