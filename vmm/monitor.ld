/*
 * monitor.ld — Bare-metal EL1 ELF64 linker script for ChimeraVM Monitor/.
 * Exact layout matching engine_abi.h:
 *   .text/.rodata  @ 0xF00000000000 (PRIV_VA + OFF_MON_TEXT)
 *   .data/.bss     @ 0xF00000200000 (PRIV_VA + OFF_MON_DATA)
 *   .el0_stubs     @ 0xF00000400000 (PRIV_VA + OFF_STUBS)
 */
ENTRY(mon_init)

PHDRS {
    text  PT_LOAD FLAGS(5); /* R E */
    data  PT_LOAD FLAGS(6); /* R W */
    stubs PT_LOAD FLAGS(5); /* R E */
}

SECTIONS {
    . = 0xF00000000000;
    .text ALIGN(4096) : {
        *(.text .text.*)
    } :text
    .rodata ALIGN(4096) : {
        *(.rodata .rodata.*)
    } :text
    ASSERT(. <= 0xF00000200000, "Monitor .text/.rodata exceeds 2 MiB")

    . = 0xF00000200000;
    .data ALIGN(4096) : {
        *(.data .data.*)
    } :data
    .bss ALIGN(4096) : {
        *(COMMON)
        *(.bss .bss.*)
    } :data
    ASSERT(. <= 0xF00000281000, "Monitor .data/.bss collides with HV_SHARED_OFF (0x81000) / BM_ENV (0x82000)")

    . = 0xF00000400000;
    .el0_stubs ALIGN(4096) : {
        *(.el0_stubs)
    } :stubs
    ASSERT(. <= 0xF00000600000, "EL0 stubs exceed 2 MiB")

    /DISCARD/ : {
        *(.comment)
        *(.eh_frame*)
        *(.note*)
    }
}
