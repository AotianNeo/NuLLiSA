#pragma once
#include <stdint.h>
#include <stdbool.h>

#define BM_VGPU_WIDTH   1280U
#define BM_VGPU_HEIGHT  800U
#define BM_VGPU_FB_BYTES (BM_VGPU_WIDTH * BM_VGPU_HEIGHT * 4U) /* ~4 MiB */

bool bm_host_vgpu_init(uint64_t fb_pa, uint32_t width, uint32_t height);
bool bm_host_vgpu_ready(void);
void bm_host_vgpu_flush(void);
