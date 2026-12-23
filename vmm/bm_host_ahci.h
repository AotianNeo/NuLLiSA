#pragma once
#include <stdint.h>
#include <stdbool.h>

#define BM_HOST_AHCI_ABAR 0x02140000ULL
#define BM_HOST_AHCI_NONE  0
#define BM_HOST_AHCI_HDD   1
#define BM_HOST_AHCI_CDROM 2

bool     bm_host_ahci_init(void);
int      bm_host_ahci_port_type(int port);
uint64_t bm_host_ahci_port_sectors(int port);
uint32_t bm_host_ahci_port_blocksize(int port);
bool     bm_host_ahci_read(int port, uint64_t lba, uint32_t count, void *dst);
bool     bm_host_ahci_write(int port, uint64_t lba, uint32_t count, const void *src);
bool     bm_host_ahci_flush(int port);
void     bm_host_ahci_dump_stats(void);
