#pragma once
#include <stdint.h>
#include <stdbool.h>
typedef struct {
    uint32_t base, limit;
    uint16_t sel, attr;
} BiosSegment;
typedef struct {
    uint32_t r[8], ip, f, cr[5], dr[8], gdt, idt;
    uint16_t gl, il, fcw, fsw;
    uint64_t efer, apic, xcr0;
    BiosSegment s[8]; // ES CS SS DS FS GS LDTR TR
} BmBiosCpu;
enum { BIOS_RETURN_TO_PICKER, BIOS_HANDOFF_LONG64, BIOS_AP_PARKED, BIOS_AP_CANCELLED };
bool bm_bios_probe(int drive);
int bm_bios_csm_run(uint8_t *, uint64_t, uint32_t *, unsigned, unsigned, int, BmBiosCpu *);
void bm_bios_io(bool open);
void bm_bios_display(void);
int bm_bios_key(int *mods);
uint32_t bm_bios_cd_efi(uint8_t *dst, uint32_t cap);
void bm_bios_render(void);
void bm_text_scanout(const uint8_t *, uint32_t *, unsigned, unsigned);
bool bm_bios_vga_enabled(void);
bool bm_bios_vga_io(uint16_t port, int size, bool write, uint32_t *value);
uint64_t bm_bios_vga_mem(uint32_t off, int size, bool write, uint64_t value);

int bm_bios_csm_wake_s3(uint8_t *, uint64_t, uint32_t, BmBiosCpu *);

uint32_t bm_bios_cd_grub(uint8_t *dst, uint32_t cap);
int bm_csm_resume32(uint8_t *memory, uint64_t bytes, BmBiosCpu *state);
int bm_csm_sipi(uint8_t *, uint64_t, uint32_t, BmBiosCpu *,
                unsigned, bool (*)(unsigned));
