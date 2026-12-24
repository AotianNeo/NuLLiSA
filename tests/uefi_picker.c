#define CHIMERA_EFIVAR_DIR "/tmp/codex_uefi_picker_vars"
#include "bm_uefi_x64.c"
static bool bios_test;
bool bm_bios_probe(int drive) { return bios_test && (drive==128 || drive==224); }
static LinuxExtraDisk mock_extra[2];
static int mock_extra_cnt;
static int mock_extra_selected = -1;
int linux_extra_disk_count(void) { return mock_extra_cnt; }
const LinuxExtraDisk *linux_extra_disk_get(int idx) {
    return (idx >= 0 && idx < mock_extra_cnt) ? &mock_extra[idx] : NULL;
}
bool linux_disk_select_extra(int idx) {
    if (idx < 0 || idx >= mock_extra_cnt) return false;
    mock_extra_selected = idx;
    return true;
}
#include <assert.h>
#include <sys/stat.h>
uint64_t bm_engine_gva_to_gpa(uint64_t cr3, uint64_t va) {
    (void)cr3;
    return (va >> 12) == 1 ? va + 4096 : va;
}
static void test_runtime(void) {
    static EngineCtx ctx;
    static uint64_t ram[2048];
    g_ram = (uint8_t *)ram;
    g_ram_size = sizeof ram;
    g_ebs_done = true;
    ctx.x[4] = 512;
    ram[(512 + 40) / 8] = 4094;
    memcpy(g_ram + 64, u"Test\u2603", 12);
    memcpy(g_ram + 128, &G_GLOBAL_VAR, 16);
    memcpy(g_ram + 4094, "ab", 2);
    memcpy(g_ram + 8192, "cd", 2);
    assert(!variable_service(&ctx, SVC_RT_SET_VAR, 64, 128, 7, 4));
    assert(!memcmp(global_var(u"Test\u2603")->data, "abcd", 4));
    assert(variable_service(&ctx, SVC_RT_GET_VAR, 64, 128, 160, 168) == XEFI_BUFFER_TOO_SMALL);
    assert(ram[21] == 4 && ram[20] == 7);
    memset(g_ram + 8192, 0, 2);
    assert(!variable_service(&ctx, SVC_RT_GET_VAR, 64, 128, 160, 168));
    assert(!memcmp(g_ram + 8192, "cd", 2));
    assert(!variable_service(&ctx, SVC_RT_QUERY_VAR_INFO, 7, 192, 200, 208));
    assert(ram[24] > ram[25] && ram[26] == 2048);
    ram[21] = 2;
    g_ram[64] = 0;
    assert(variable_service(&ctx, SVC_RT_GET_NEXT_VAR, 168, 64, 128, 0) == XEFI_BUFFER_TOO_SMALL);
    assert(!variable_service(&ctx, SVC_RT_GET_NEXT_VAR, 168, 64, 128, 0));
    assert(same((char16_t *)(g_ram + 64), u"Test\u2603"));
    assert(!variable_service(&ctx, SVC_RT_SET_VAR, 64, 128, 0, 4));
    assert(!global_var(u"Test\u2603"));
    g_ebs_done = false;
}
static void reload(void) {
    memset(g_vars, 0, sizeof g_vars);
    assert(!nv_load());
}
// Deterministic device fixtures, with the real shell and private store.
bool bm_svga3_pt_active(void) { return true; }
void bm_svga3_pt_blit_fb(const uint32_t *p, uint32_t w, uint32_t h, uint32_t stride) {
    assert(p && w == 1024 && h == 768 && stride == 1024);
}
uint64_t bm_host_ahci_port_sectors(int port) {
    return port == 2 ? 74000 : 123456;
}
static unsigned char media;
bool bm_host_ahci_read(int port, uint64_t lba, uint32_t count, void *dst) {
    assert(!lba && count == 1);
    memset(dst, media, port == 1 ? 512 : 2048);
    return true;
}
bool bm_uhci_ready(void) { return true; }
bool bm_hda_ready(void) { return true; }
#define DEVICE(name, id)                                                                                \
    uint32_t name(uint32_t r, int s) {                                                                  \
        assert(!r && s == 4);                                                                           \
        return id;                                                                                      \
    }
DEVICE(bm_ahci_pci_read, 0x29228086)
DEVICE(bm_e1000_pci_read, 0x100e8086)
DEVICE(bm_uhci_pci_read, 0x70208086)
DEVICE(bm_hda_pci_read, 0x26688086)
uint32_t bm_pc_pci_cfg_io_at(uint32_t a, uint16_t p, int s, bool write, uint32_t v) {
    assert(p == 0xcfc && s == 4 && !write && !v);
    return a & 2048 ? 0x70008086 : 0x12378086;
}
uint32_t bm_svga3_pt_pci_read(uint8_t b, uint8_t d, uint8_t f, uint32_t r, int s) {
    assert(!b && d == 5 && !f && !r && s == 4);
    return 0x040515ad;
}
static int script(BootMenuCtx *m, const char *commands) {
    int fd[2];
    assert(!pipe(fd));
    assert(write(fd[1], commands, strlen(commands)) == (ssize_t)strlen(commands));
    close(fd[1]);
    assert(!dup2(fd[0], 0));
    close(fd[0]);
    m->have_stdin = true;
    m->nfd = 1;
    m->pfds[0] = (struct pollfd){0, POLLIN, 0};
    alarm(10);
    int result = run_uefi_shell(m);
    alarm(0);
    return result;
}
static void test_shell(BootMenuCtx *m, uint8_t *guid) {
    g_ram = NULL;
    g_ram_size = 3584ULL << 20;
    g_raw_disk_size = 32ULL << 30;
    g_ahci_boot_port = 1;
    g_ebs_done = false;
    assert(action(m, KEY_S, 0) == SHELL);
    assert(action(m, KEY_DOWN, 0) == WAIT && action(m, KEY_ENTER, 0) == SHELL);
    assert(script(m, "help\rver\rmap\rfs0:\rls \\EFI\\Microsoft\\Boot\rcd "
                     "\\EFI\\Microsoft\\Boot\rpwd\rbcfg boot dump\rbcfg boot add 1 "
                     "fs0:\\EFI\\BOOT\\bootx64.efi \"Shell Added\"\rdmpstore\rpci\rmemmap\rexit\r") ==
           SHELL_RET_MENU);
    reload();
    boot_list(1, guid, true);
    assert(card_count == 3 && !strcmp(cards[1].label, "Shell Added"));
    assert(script(m, "bcfg boot mv 1 2\rbcfg boot next 2\rexit 7\r") == SHELL_RET_MENU);
    reload();
    boot_list(1, guid, true);
    assert(default_card == 2 && !strcmp(cards[2].label, "Shell Added"));
    assert(script(m, "bcfg boot mv 2 1\rbcfg boot rm 1\rexit\r") == SHELL_RET_MENU);
    reload();
    boot_list(1, guid, true);
    assert(card_count == 2 && !global_var(u"Boot0000"));
    assert(script(m, "fs0:\\EFI\\Microsoft\\Boot\\bootmgfw.efi\r") == SHELL_RET_BOOT &&
           cards[m->sel].file == 0);
    assert(script(m, "cd /EFI/Microsoft/Boot\rbootm\t\r") == SHELL_RET_BOOT && cards[m->sel].file == 0);
    assert(script(m, "help\rver\rmap\rbcfg boot dump\rpci\rmemmap\rexit\r") == SHELL_RET_MENU);
    bios_test=true;
    boot_list(1,guid,true);
    assert(script(m,"bios hdd\r")==SHELL_RET_BOOT && cards[m->sel].drive==128);
    assert(script(m,"bios cd\r")==SHELL_RET_BOOT && cards[m->sel].drive==224);
    bios_test=false;
    boot_list(1,guid,true);
    FILE *f = fopen("/out/shell.raw", "wb");
    assert(f && fwrite(m->vfb, 4096, 768, f) == 768);
    fclose(f);
    m->sel = 0;
    m->dock = -1;
    m->have_stdin = false;
    m->nfd = 0;
}
static void test_optical_map(void) {
    XMemDesc map[MAP_CAPACITY];
    uint64_t high = X64_ALLOC_END - 4096, pool = 0;
    optical_boot = true;
    assert(!optical_allocate(2, 2, 1, &high));
    assert(optical_allocate(2, 2, 1, &high) == XEFI_OUT_OF_RESOURCES);
    assert(!optical_allocate(0, 4, 2, &pool) && pool == X64_ALLOC_BASE);
    int n = optical_map(map, describe_memory(map));
    int gap = 0;
    for (int i = 0; i < n; i++) {
        if (i) assert(map[i-1].phys + map[i-1].pages*4096 == map[i].phys);
        if (map[i].phys == pool + 8192 && map[i].type == 7) gap++;
    }
    assert(gap == 1);
    assert(!optical_release(high, 1) && !optical_release(pool, 0));
    assert(!g_seg_cnt);
    optical_boot = false;
    puts("optical fixed allocation and pool gap PASS");
}
int main(void) {
    g_ram_size = BM_LOW_RAM_LIMIT;
    test_optical_map();
    g_ram_size = bm_top(8ULL << 30);
    XMemDesc split[MAP_CAPACITY];
    int last = optical_map(split, describe_memory(split)) - 1;
    assert(split[last].phys == BM_HIGH_RAM_BASE && split[last].type == 7);
    assert(split[last].pages == (4608ULL << 8));
    assert(split[last-1].phys + split[last-1].pages*4096 == BM_LOW_RAM_LIMIT);
    g_ram_size = BM_LOW_RAM_LIMIT;
    assert(!mkdir(CHIMERA_EFIVAR_DIR, 0700));
    assert(!bm_storage_cached_ide());
    bm_storage_save_ide();
    memset(ide_cache, 0, sizeof ide_cache);
    assert(bm_storage_cached_ide());
    bios_drive = 128;
    assert(!bm_storage_cached_ide());
    bios_drive = 0;
    media++;
    assert(!bm_storage_cached_ide());
    media--;
    last_selection++;
    assert(!bm_storage_cached_ide());
    last_selection--;
    test_runtime();
    uint8_t pe[512] = {'M', 'Z', [0x3c] = 0x80};
    memcpy(pe + 0x80, "PE\0\0\x64\x86", 6);
    pe[0x98] = 11;
    pe[0x99] = 2;
    const BmRamFile files[] = {
        {.data = pe, .size = sizeof pe, .path = "efi/microsoft/boot/bootmgfw.efi"},
        {.path = "efi/boot/bootx64.efi"}};
    uint8_t guid[16] = {0xab, 0xcd};
    g_files = files;
    g_file_count = 2;
    g_part_lba_start = 2048;
    g_part_lba_count = 100000;
    boot_list(1, guid, true);
    reload();
    boot_list(1, guid, true);
    assert(!global_var(u"Timeout") && timeout_sec == 5);
    const uint16_t timeouts[] = {3, 0, 16};
    const int expected[] = {3, 1, 15};
    for (unsigned i = 0; i < 3; i++) {
        assert(!put_global(u"Timeout", &timeouts[i], 2, 7));
        boot_list(1, guid, true);
        assert(timeout_sec == expected[i]);
    }
    assert(!put_global(u"Timeout", NULL, 0, 0));
    boot_list(1, guid, true);
    assert(timeout_sec == 5);
    assert(card_count == 2 && cards[0].id == 1 && cards[1].id == 2 &&
           global_var(u"BootOrder")->size == 4);
    EfiVar *win = global_var(u"Boot0001");
    assert(win && read16(win->data + 4) == 42 + 4 + 2 * (strlen(cards[0].path) + 1) + 4);
    uint8_t *hd = win->data + 6 + 2 * (strlen(cards[0].label) + 1);
    assert(hd[0] == 4 && hd[1] == 1 && hd[4] == 1 && read16(hd + 8) == 2048 &&
           !memcmp(hd + 16, &g_part_lba_count, 8) && !memcmp(hd + 24, guid, 16) && hd[40] == 2 &&
           hd[41] == 2);
    assert(!strcmp(cards[0].path, "\\EFI\\Microsoft\\Boot\\bootmgfw.efi"));
    BootMenuCtx m = {.w = 1024,
                     .h = 768,
                     .pitch_px = 1024,
                     .menu = true,
                     .mx = 512,
                     .my = 384,
                     .hover = -1,
                     .dock = -1,
                     .last_card = -1};
    g_uefi_ncpus = 8;
    g_outer_os_ind_supp = 3;
    m.vfb = calloc(768, 4096);
    m.back = calloc(768, 4096);
    scene(&m, 0);
    compose(&m);
    FILE *out = fopen("/out/picker.raw", "wb");
    assert(out && fwrite(m.vfb, 4096, 768, out) == 768);
    fclose(out);
    printf("frame_crc=%08x\n", crc32_ieee(m.vfb, 768 * 4096));
    uint32_t idle_crc = crc32_ieee(m.vfb, 768 * 4096);
    int widest = 0;
    for (int sec = 1; sec <= 15; sec++) {
        char msg[128];
        snprintf(msg, sizeof msg, countdown_fmt, sec);
        if (width(msg, 14) > widest)
            widest = width(msg, 14);
    }
    printf("countdown width=%d hint width=%d\n", widest, width(picker_hint, 14));
    assert(widest <= 476 && width(picker_hint, 14) <= 980);
    m.countdown = true;
    scene(&m, 5);
    compose(&m);
    uint32_t timed_crc = crc32_ieee(m.vfb, 768 * 4096);
    assert(timed_crc != idle_crc);
    printf("countdown_crc=%08x\n", timed_crc);
    out = fopen("/out/picker_countdown.raw", "wb");
    assert(out && fwrite(m.vfb, 4096, 768, out) == 768);
    fclose(out);
    m.countdown = false;
    scene(&m, 5);
    compose(&m);
    assert(crc32_ieee(m.vfb, 768 * 4096) == idle_crc);

    m.sel = 1;
    int cancel_keys[] = {KEY_F2, KEY_LEFTALT, KEY_A, KEY_ESC};
    for (unsigned i = 0; i < sizeof cancel_keys / sizeof *cancel_keys; i++) {
        m.countdown = true;
        assert(action(&m, cancel_keys[i], 0) == WAIT && !m.countdown && m.sel == 1);
    }
    assert(action(&m, KEY_ESC, 0) == BOOT && m.sel == default_card);
    m.countdown = true;
    assert(action(&m, KEY_F8, 0) == WAIT && !m.countdown);
    assert(bm_uefi_x64_has_key() && g_uefi_keys[g_uefi_kh].scan == 0x12);
    g_uefi_kh = g_uefi_kt;
    m.countdown = true;
    assert(action(&m, KEY_RIGHT, 0) == WAIT && !m.countdown && m.sel == 1);
    m.countdown = true;
    assert(action(&m, KEY_ENTER, 0) == BOOT && !m.countdown);
    m.countdown = true;
    m.mx = card_x(&m, 0);
    m.my = 280;
    assert(action(&m, BTN_LEFT, 1) == WAIT && !m.countdown && m.sel == 0);
    m.my = 444;
    assert(action(&m, BTN_LEFT, 2) == BOOT);
    test_shell(&m, guid);
    m.mx = card_x(&m, 1);
    m.my = 280;
    assert(action(&m, BTN_LEFT, 1) == WAIT && m.sel == 1);
    assert(action(&m, BTN_LEFT, 399000001) == BOOT);
    m.my = 444;
    assert(hit(&m) == ARROW && action(&m, BTN_LEFT, 0) == BOOT);
    m.ctrl = true;
    m.my = 300;
    assert(action(&m, BTN_LEFT, 0) == SET_DEFAULT && promote(&cards[m.sel]));
    reload();
    assert(read16(global_var(u"BootOrder")->data) == 2);
    for (int i = 0; i < 4; i++) {
        m.mx = 512 + (2 * i - 3) * 84;
        m.my = 662;
        assert(action(&m, BTN_LEFT, 0) == SHELL + i);
    }
    int keys[] = {KEY_LEFTALT, KEY_RIGHTALT, KEY_LEFTSHIFT, KEY_RIGHTSHIFT,
                  KEY_DELETE,  KEY_F2,       KEY_F12,       KEY_ESC};
    InputState *d = m.dev;
    for (size_t i = 0; i < sizeof keys / sizeof *keys; i++) {
        int k = keys[i];
        uint8_t bits[(KEY_CNT + 7) / 8] = {0};
        bits[k / 8] |= 1 << (k % 8);
        assert(held(d, bits) == k);
    }
#define EV(t, c, v) input_event_key(&m, d, (struct input_event){.type = t, .code = c, .value = v})
    assert(!EV(EV_KEY, KEY_ESC, 2) && !EV(EV_KEY, KEY_ESC, 1) && !EV(EV_KEY, KEY_ESC, 0) &&
           EV(EV_KEY, KEY_ESC, 1) == KEY_ESC);
    d->abs = d->rel = true;
    d->axis[0].maximum = d->axis[1].maximum = 32767;
    m.countdown = true;
    assert(EV(EV_KEY, KEY_LEFTALT, 1) == KEY_LEFTALT);
    assert(EV(EV_KEY, KEY_LEFTALT, 2) == KEY_LEFTALT);
    assert(!EV(EV_KEY, KEY_LEFTALT, 0));
    assert(!EV(EV_ABS, ABS_X, 32767));
    EV(EV_ABS, ABS_Y, -1);
    assert(m.mx == 1023 && m.my == 0);
    assert(!EV(EV_REL, REL_X, -2048));
    EV(EV_REL, REL_Y, 1000);
    assert(!m.mx && m.my == 767);
    assert(m.countdown);
    assert(action(&m, EV(EV_KEY, KEY_ESC, 2), 0) == WAIT && !m.countdown);
    assert(!EV(EV_KEY, KEY_ESC, 2) && !EV(EV_KEY, KEY_ESC, 0));
    uint16_t id = 3;
    assert(!create_option(3, "Test", cards[0].path));
    assert(!put_global(u"Boot0003", "abc", 3, 71));
    assert(!put_global(u"BootNext", &id, 2, 7));
    uint8_t data[2048] = {5};
    assert(!put_global(u"A", data, 2048, 7) && !put_global(u"B", data, 2048, 7));
    reload();
    boot_list(1, guid, true);
    assert(cards[default_card].id == 3 && cards[default_card].len == 3 &&
           !memcmp(cards[default_card].opts, "abc", 3));
    reload();
    assert(!global_var(u"BootNext") && global_var(u"B")->data[0] == 5);
    assert(!put_global(u"A", NULL, 0, 0));
    reload();
    assert(!global_var(u"A"));
    assert(set_var(u"BootCurrent", &G_GLOBAL_VAR, 7, data, 2, false) == XEFI_WRITE_PROTECTED);
    int fd = open(CHIMERA_EFIVAR_DIR "/ChimeraNvram0-c1a0e5a0-1234-4b56-9a78-c41e2a000001", O_WRONLY);
    assert(fd >= 0 && pwrite(fd, "!", 1, 32) == 1);
    close(fd);
    memset(g_vars, 0, sizeof g_vars);
    assert(nv_load() == EBADMSG);

    /* Multi-disk & USB Boot Picker enumeration, icon rendering, scoped FS lookup, and Legacy USB MBR */
    mock_extra_cnt = 1;
    mock_extra[0] = (LinuxExtraDisk){
        .dev_path = "/dev/sdc",
        .label = "USB Flash Drive (32G)",
        .esp_part = "/dev/sdc1",
        .bytes = 32ULL << 30,
        .esp_lba_start = 2048,
        .esp_lba_count = 204800,
        .esp_part_num = 1,
        .esp_is_gpt = true,
        .is_usb = true,
        .removable = true,
        .has_bios_mbr = true,
        .has_efi = true,
    };
    const BmRamFile usb_files[] = {
        {.data = pe, .size = sizeof pe, .path = "efi/microsoft/boot/bootmgfw.efi"},
        {.path = "efi/boot/bootx64.efi"},
        {.data = pe, .size = sizeof pe, .path = "disk0/efi/boot/bootx64.efi"},
        {.data = pe, .size = sizeof pe, .path = "disk0/efi/boot/grubx64.efi"},
        {.data = pe, .size = sizeof pe, .path = "disk0/efi/microsoft/boot/bcd"},
    };
    g_files = usb_files;
    g_file_count = 5;
    memset(g_vars, 0, sizeof g_vars);
    boot_list(1, guid, true);
    /* Expect: Boot0001 (Windows), Boot0002 (EFI Fallback), USB UEFI (grubx64 skipped as companion), Legacy USB */
    int usb_uefi = -1, usb_bios = -1;
    for (int i = 0; i < card_count; i++) {
        if (cards[i].extra_disk == 1 && !cards[i].drive) usb_uefi = i;
        if (cards[i].extra_disk == 1 && cards[i].drive == 128) usb_bios = i;
    }
    assert(usb_uefi >= 0 && usb_bios >= 0);
    assert(cards[usb_uefi].usb && !strcmp(cards[usb_uefi].label, "USB Flash Drive (32G)") &&
           !strcmp(cards[usb_uefi].path, "\\efi\\boot\\bootx64.efi"));
    assert(cards[usb_bios].usb && !strcmp(cards[usb_bios].label, "Legacy USB Flash Drive (32G)"));
    assert(!promote(&cards[usb_uefi]));
    /* Verify scoped SimpleFS lookup resolves disk0/ files without leaking primary disk files */
    snprintf(g_fs_prefix, sizeof g_fs_prefix, "disk0/");
    bool is_d = false;
    assert(find_ram_file("efi/microsoft/boot/bcd", &is_d) == 4 && !is_d);
    assert(find_ram_file("efi/microsoft/boot/bootmgfw.efi", &is_d) == -2);
    g_fs_prefix[0] = 0;
    /* Verify USB icon renders cleanly without crashing or clobbering bounds */
    m.sel = usb_uefi;
    scene(&m, 0);
    compose(&m);
    assert(crc32_ieee(m.vfb, 768 * 4096) != idle_crc);
    assert(linux_disk_select_extra(0) && mock_extra_selected == 0);
    mock_extra_cnt = 0;
    puts("PASS");
}
