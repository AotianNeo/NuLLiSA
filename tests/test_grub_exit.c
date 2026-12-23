// Build three x64 EFI applications from the same entry point.
typedef unsigned long long U64;
typedef U64 (*Service)(void *, U64, U64, void *);
U64 efi_main(void *handle, void **system) {
    Service *bs = system[12];
    // Verify live BlockIO on every launch, including retries. Loading the
    // preloaded EFI files alone would not detect a prematurely closed disk.
    U64 guid[2] = {0x11d26459964e5b21ULL, 0x3b7269c9a000398eULL};
    U64 *disk = 0, sector[64];
    typedef U64 (*ReadBlocks)(void *, unsigned, U64, U64, void *);
    if (bs[3+37](guid, 0, (U64)&disk, 0) || !disk)
        __builtin_trap();
    ReadBlocks read = (ReadBlocks)disk[3];
    unsigned media = *(unsigned *)disk[1];
    if (read(disk, media, 1, 512, sector) || sector[0] != 0x5452415020494645ULL ||
        read(disk, media, 2048, 512, sector) || (sector[63] >> 48) != 0xaa55)
        __builtin_trap();
#if MODE == 0
    bs[3+24](handle,0,0,0); // EFI_BOOT_SERVICES.Exit
    __builtin_trap();
#elif MODE == 1
    return 0;
#else
    bs[3+26](handle,0,0,0); // ExitBootServices (Chimera accepts key zero)
    for (;;) __asm__ volatile("hlt");
#endif
}
