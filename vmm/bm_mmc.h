#pragma once
#include <stdint.h>
typedef struct {
    uint8_t sense_key, sense_asc, sense_ascq;
    uint64_t lba;
    uint32_t count, length;
    uint8_t data[128];
    bool error;
} BmMmc;
void bm_mmc_decode(BmMmc *gp, int host_port, const uint8_t *cdb);
