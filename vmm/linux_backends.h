#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "bm_uefi_x64.h"

uint32_t linux_disk_ahci_expose_mask(void);
void linux_disk_close_for_pt(void);
bool linux_disk_open(const char *path_or_null);
const char *linux_disk_path(void);
bool linux_disk_preload_esp(uint8_t *stage, uint8_t *stage_end, BmRamFile *files, int max_files, int *count_out);
bool linux_net_open(const char *ifname_or_null);
void linux_hw_inventory_dump(void);
void linux_display_start(const uint8_t *vfb, uint32_t w, uint32_t h, uint32_t pitch_px);
void linux_set_input_hooks(void (*lock_fn)(void), void (*unlock_fn)(void), void (*notify_fn)(void));
void linux_input_start(uint32_t scr_w, uint32_t scr_h);
void linux_console_stop(void);
void linux_backends_stop(void);
void linux_idle_init(int cpus);
uint64_t linux_wake_seq_cpu(int cpu);
void linux_wait_idle_cpu_us_seq(int cpu, uint64_t us, uint64_t seq);
void linux_wake_cpu(int cpu);
void linux_wake_all(void);
void bm_engine_s3_input(void);
void linux_wake_signal(void);
uint64_t linux_wake_seq(void);
void linux_wait_idle_us_seq(uint64_t us, uint64_t expected_seq);
void linux_wait_idle_us(uint64_t us);
