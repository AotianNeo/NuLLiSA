#ifndef BM_ACPI_LOADER_H
#define BM_ACPI_LOADER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    BM_BIOS_LINKER_CMD_ALLOCATE = 1,
    BM_BIOS_LINKER_CMD_ADD_POINTER = 2,
    BM_BIOS_LINKER_CMD_ADD_CHECKSUM = 3,
    BM_BIOS_LINKER_CMD_WRITE_POINTER = 4
};

typedef struct BmAcpiConfig {
    uint64_t low_ram_bytes;
    uint64_t high_ram_bytes; /* Bytes mapped starting at 4 GiB. */
    uint32_t ncpus;          /* 1..64 */
    /* Zero selects the platform default for each of the following fields. */
    uint16_t pm_base;
    uint32_t pci_hole32_end; /* Inclusive */
    uint32_t lapic_base;
    uint32_t ioapic_base;
    uint16_t sci_irq;
} BmAcpiConfig;

typedef struct BmAcpiBlobs {
    uint8_t *acpi_tables;   /* etc/acpi/tables */
    size_t acpi_tables_len;
    uint8_t *acpi_rsdp;     /* etc/acpi/rsdp */
    size_t acpi_rsdp_len;
    uint8_t *table_loader;  /* etc/table-loader */
    size_t table_loader_len;
    uint8_t *e820;          /* etc/e820 */
    size_t e820_len;
    uint8_t *smbios_anchor; /* etc/smbios/smbios-anchor */
    size_t smbios_anchor_len;
    uint8_t *smbios_tables; /* etc/smbios/smbios-tables */
    size_t smbios_tables_len;
} BmAcpiBlobs;

/* Pass an unused output object. On success it owns all six buffers until free.
 * Failure leaves the output empty. Firmware applies the ACPI relocations. */
bool bm_acpi_blobs_build(const BmAcpiConfig *cfg, BmAcpiBlobs *out);
void bm_acpi_blobs_free(BmAcpiBlobs *blobs);

#endif
