#ifndef BM_PIIX4_H
#define BM_PIIX4_H

#include <stdbool.h>
#include <stdint.h>

typedef struct BmPiix4State {
    /* Install callbacks after init. Reset preserves them and the default base. */
    uint64_t (*clock_ticks)(void *opaque);
    uint64_t clock_freq_hz;
    void (*on_poweroff)(void *opaque, uint8_t slp_typ);
    void (*on_s3_sleep)(void *opaque, uint8_t slp_typ);
    void (*on_pam_change)(void *opaque, unsigned pam_idx, uint8_t old_val, uint8_t new_val);
    void *opaque;
    uint16_t default_pm_base;

    uint8_t cfg_i440fx[256];
    uint8_t cfg_piix3_isa[256];
    uint8_t cfg_piix4_pm[256];

    uint16_t pm1_sts, pm1_en, pm1_cnt;
    uint16_t gpe0_sts, gpe0_en;
    uint8_t last_slp_typ;
    uint64_t poweroff_count, s3_count;
} BmPiix4State;

void bm_piix4_init(BmPiix4State *s, uint16_t default_pm_base);
void bm_piix4_reset(BmPiix4State *s);

bool bm_piix4_pci_hit(uint8_t bus, uint8_t dev, uint8_t func);
uint32_t bm_piix4_pci_read(const BmPiix4State *s, uint8_t bus, uint8_t dev,
                           uint8_t func, uint32_t reg, int size);
void bm_piix4_pci_write(BmPiix4State *s, uint8_t bus, uint8_t dev,
                        uint8_t func, uint32_t reg, int size, uint32_t val);
uint8_t bm_piix4_pam_read(const BmPiix4State *s, unsigned idx);
void bm_piix4_pam_write(BmPiix4State *s, unsigned idx, uint8_t val);
uint8_t bm_piix4_smram_read(const BmPiix4State *s);
uint8_t bm_piix4_pirq_read(const BmPiix4State *s, unsigned pirq_idx);
uint16_t bm_piix4_pm_base(const BmPiix4State *s);
bool bm_piix4_pm_io_enabled(const BmPiix4State *s);
uint16_t bm_piix4_smb_base(const BmPiix4State *s);

bool bm_piix4_io_hit(const BmPiix4State *s, uint16_t port);
bool bm_piix4_io_read(BmPiix4State *s, uint16_t port, int size, uint32_t *out_val);
bool bm_piix4_io_write(BmPiix4State *s, uint16_t port, int size, uint32_t val);
uint32_t bm_piix4_pmtmr_now(const BmPiix4State *s);
void bm_piix4_raise_pm1_sts(BmPiix4State *s, uint16_t bits);
void bm_piix4_raise_gpe0_sts(BmPiix4State *s, uint16_t bits);
bool bm_piix4_sci_pending(const BmPiix4State *s);

/* Update only the indicated memory and CPU fields in an existing RTC image. */
void bm_piix4_fill_cmos_mem(uint8_t cmos[128], uint64_t low_ram_bytes, uint64_t high_ram_bytes);
void bm_piix4_fill_cmos_smp(uint8_t cmos[128], uint32_t ncpus);
void bm_piix4_fill_cmos(uint8_t cmos[128], uint64_t low_ram_bytes,
                        uint64_t high_ram_bytes, uint32_t ncpus);

#endif
