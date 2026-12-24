#pragma once
#include <stdbool.h>
#include <stdint.h>

#define FW_CFG_PORT_SEL  0x510
#define FW_CFG_PORT_DATA 0x511
#define FW_CFG_PORT_DMA  0x514

#define FW_CFG_SIGNATURE     0x0000
#define FW_CFG_ID            0x0001
#define FW_CFG_RAM_SIZE      0x0003
#define FW_CFG_NOGRAPHIC     0x0004
#define FW_CFG_NB_CPUS       0x0005
#define FW_CFG_BOOT_DEVICE   0x0007
#define FW_CFG_NUMA          0x000d
#define FW_CFG_IRQ0_OVERRIDE 0x000e
#define FW_CFG_MAX_CPUS      0x000f
#define FW_CFG_FILE_DIR      0x0019
#define FW_CFG_FILE_FIRST    0x0020

#define FW_CFG_DMA_CTL_ERROR  0x01U
#define FW_CFG_DMA_CTL_READ   0x02U
#define FW_CFG_DMA_CTL_SKIP   0x04U
#define FW_CFG_DMA_CTL_SELECT 0x08U
#define FW_CFG_DMA_CTL_WRITE  0x10U

typedef struct BmRamfbCfg {
    uint64_t addr;
    uint32_t fourcc, flags, width, height, stride;
    bool configured;
} BmRamfbCfg;

/* As in bm_ram_map.h, ram_size is the exclusive GPA top. Pass the packed
 * RAM mapping as ram (no PCI hole in the host allocation). */
bool     bm_fwcfg_init(uint8_t *ram, uint64_t ram_size, uint16_t ncpus, uint16_t max_cpus);
void     bm_fwcfg_shutdown(void);
void     bm_fwcfg_set_boot_device(uint16_t dev);
void     bm_fwcfg_set_nographic(uint16_t val);

/* add_file copies the data. add_file_cb borrows buf until shutdown and
 * notifies after each write under the device lock. Do not re-enter fw_cfg. */
typedef void (*bm_fwcfg_write_cb_t)(void *opaque, uint32_t offset, uint32_t len);
uint16_t bm_fwcfg_add_file(const char *name, const void *data, uint32_t len);
uint16_t bm_fwcfg_add_file_cb(const char *name, void *buf, uint32_t len, bool writable,
                              bm_fwcfg_write_cb_t write_cb, void *opaque);

bool     bm_fwcfg_io_hit(uint16_t port);
uint32_t bm_fwcfg_io_read(uint16_t port, int size);
void     bm_fwcfg_io_write(uint16_t port, int size, uint32_t val);
bool     bm_fwcfg_get_ramfb(BmRamfbCfg *out);
bool     bm_fwcfg_blit_ramfb(uint32_t *dst_fb, uint32_t fb_w, uint32_t fb_h, uint32_t dst_pitch_px);
