#include "../kmod/bm_ram_map.h"
/*
 * bm_uefi_x64.c — Minimal x86_64 UEFI 2.7 Firmware Shim + ACPI 2.0 + PE32+ Loader
 * + In-RAM SimpleFileSystem for booting Windows 10 x64 PE (bootx64.efi -> winload.efi
 * -> boot.wim -> ntoskrnl.exe) on ChimeraVM Bare-Metal ARM64 EL1.
 *
 * Every x86_64 EFI function pointer points to an 8-byte stub in guest RAM:
 *     mov eax, <svc_id>   ; B8 <id:32>
 *     out 0xE9, eax       ; E7 E9
 *     ret                 ; C3
 * Intercepted synchronously by bm_engine.c HC_PORT -> bm_uefi_x64_call().
 */
#include "bm_uefi_x64.h"
#include "linux_backends.h"
#include "bm_pc.h"
#include "bm_bios_csm.h"
#include "bm_host_ahci.h"
#include "bm_host_input.h"
#include "fb_console.h"
#include <string.h>
#include <stddef.h>
#include <stdlib.h>
#ifdef __linux__
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <sys/wait.h>
#include "bm_svga3_pt.h"
#include <linux/fb.h>
#include <linux/fs.h>
#include <linux/input.h>
#include <poll.h>
#include <stdio.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#endif

/* Guest physical layout (inside 3 GiB RAM @ 0x00000000..0xC0000000) */
#define X64_RSDP_GPA      0x000F0000ULL
#define X64_STUB_BASE     0x00100000ULL /* Default low stub base (used by unit tests / legacy) */
#define X64_ACPI_BASE     0x00110000ULL /* Default low ACPI base (used by BIOS CSM / unit tests) */
#define X64_DATA_BASE     0x00120000ULL /* Default low data base */
#define X64_IMAGE_BASE    0x01000000ULL /* Loaded bootx64.efi */
#define X64_ALLOC_BASE    0x02000000ULL /* Free conventional memory start */
#define X64_LOW_LIMIT (bm_low(g_ram_size) < 0xdf000000ULL ? bm_low(g_ram_size) : 0xdf000000ULL)
#define X64_ALLOC_END (g_fw_end ? g_stub_base : X64_LOW_LIMIT) /* Free conventional memory end */

/* EFI Status codes (64-bit) */
#define XEFI_SUCCESS             0ULL
#define XEFI_LOAD_ERROR          (0x8000000000000000ULL | 1ULL)
#define XEFI_INVALID_PARAMETER   (0x8000000000000000ULL | 2ULL)
#define XEFI_UNSUPPORTED         (0x8000000000000000ULL | 3ULL)
#define XEFI_BAD_BUFFER_SIZE     (0x8000000000000000ULL | 4ULL)
#define XEFI_BUFFER_TOO_SMALL    (0x8000000000000000ULL | 5ULL)
#define XEFI_NOT_READY           (0x8000000000000000ULL | 6ULL)
#define XEFI_DEVICE_ERROR        (0x8000000000000000ULL | 7ULL)
#define XEFI_WRITE_PROTECTED     (0x8000000000000000ULL | 8ULL)
#define XEFI_OUT_OF_RESOURCES    (0x8000000000000000ULL | 9ULL)
#define XEFI_NOT_FOUND           (0x8000000000000000ULL | 14ULL)
#define XEFI_ACCESS_DENIED       (0x8000000000000000ULL | 15ULL)
#define XEFI_ALREADY_STARTED     (0x8000000000000000ULL | 20ULL)
#define XEFI_END_OF_FILE         (0x8000000000000000ULL | 31ULL)

typedef struct __attribute__((packed)) {
    uint32_t d1; uint16_t d2, d3; uint8_t d4[8];
} XGuid;

static bool guid_eq(const XGuid *a, const XGuid *b) {
    return a && b && memcmp(a, b, 16) == 0;
}

static const XGuid G_LOADED_IMAGE    = {0x5b1b31a1,0x9562,0x11d2,{0x8e,0x3f,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const XGuid G_LOADED_IMAGE_DP = {0xbc62157e,0x3e33,0x4fec,{0x99,0x20,0x2d,0x3b,0x36,0xd7,0x50,0xdf}};
static const XGuid G_DEVICE_PATH     = {0x09576e91,0x6d3f,0x11d2,{0x8e,0x39,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const XGuid G_DP_TO_TEXT      = {0x8b843e20,0x8132,0x4852,{0x90,0xcc,0x55,0x1a,0x4e,0x4a,0x7f,0x1c}};
static const XGuid G_DP_FROM_TEXT    = {0x05c99a21,0xc70f,0x4ad2,{0x8a,0x5f,0x35,0xdf,0x33,0x43,0xf5,0x1e}};
static const XGuid G_DP_UTILITIES    = {0x0379be4e,0xd706,0x437d,{0xb0,0x37,0xed,0xb8,0x2f,0xb7,0x72,0xa4}};
static const XGuid G_UNICODE_COLL2   = {0xa4c751fc,0x23ae,0x4c3e,{0x92,0xe9,0x49,0x64,0xcf,0x63,0xf3,0x49}};
static const XGuid G_UNICODE_COLL1   = {0x1d85cd7f,0xf43d,0x11d2,{0x9a,0x0c,0x00,0x90,0x27,0x3f,0xc1,0x4d}};
static const XGuid G_HII_DATABASE    = {0xef9fc172,0xa1b2,0x4693,{0xb3,0x27,0x6d,0x32,0xfc,0x41,0x60,0x42}};
static const XGuid G_HII_STRING      = {0x0fd96974,0x23aa,0x4cdc,{0xb9,0xcb,0x98,0xd1,0x77,0x50,0x32,0x2a}};
static const XGuid G_PCI_ROOT_IO     = {0x2f707ebb,0x4a1a,0x11d4,{0x9a,0x38,0x00,0x90,0x27,0x3f,0xc1,0x4d}};
static const XGuid G_DRIVER_BINDING  = {0x18a031ab,0xb443,0x4d1a,{0xa5,0xc0,0x0c,0x09,0x26,0x1e,0x9f,0x71}};
static const XGuid G_SIMPLE_FS       = {0x964e5b22,0x6459,0x11d2,{0x8e,0x39,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const XGuid G_BLOCK_IO        = {0x964e5b21,0x6459,0x11d2,{0x8e,0x39,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const XGuid G_DISK_IO         = {0xce345171,0xba0b,0x11d2,{0x8e,0x4f,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const XGuid G_FILE_INFO       = {0x09576e92,0x6d3f,0x11d2,{0x8e,0x39,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const XGuid G_FS_INFO         = {0x09576e93,0x6d3f,0x11d2,{0x8e,0x39,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const XGuid G_FS_VOL_LABEL    = {0xdb47d7d3,0xfe81,0x11d3,{0x9a,0x35,0x00,0x90,0x27,0x3f,0xc1,0x4d}};
static const XGuid G_GOP             = {0x9042a9de,0x23dc,0x4a38,{0x96,0xfb,0x7a,0xde,0xd0,0x80,0x51,0x6a}};
static const XGuid G_TEXT_OUT        = {0x387477c2,0x69c7,0x11d2,{0x8e,0x39,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const XGuid G_TEXT_IN         = {0x387477c1,0x69c7,0x11d2,{0x8e,0x39,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const XGuid G_TEXT_IN_EX      = {0xdd9e7534,0x7762,0x4698,{0x8c,0x14,0xf5,0x85,0x17,0xa6,0x25,0xaa}};
static const XGuid G_ACPI20          = {0x8868e871,0xe4f1,0x11d3,{0xbc,0x22,0x00,0x80,0xc7,0x3c,0x88,0x81}};
static const XGuid G_GLOBAL_VAR      = {0x8be4df61,0x93ca,0x11d2,{0xaa,0x0d,0x00,0xe0,0x98,0x03,0x2b,0x8c}};
static const XGuid G_CHIMERA_NVRAM __attribute__((unused)) = {0xc1a0e5a0,0x1234,0x4b56,{0x9a,0x78,0xc4,0x1e,0x2a,0x00,0x00,0x01}};

#ifndef CHIMERA_EFIVAR_DIR
#define CHIMERA_EFIVAR_DIR "/sys/firmware/efi/efivars"
#endif
#define EFIVAR_INNER_OS_IND       CHIMERA_EFIVAR_DIR "/ChimeraOsIndications-c1a0e5a0-1234-4b56-9a78-c41e2a000001"
#define EFIVAR_OUTER_OS_IND_SUPP  CHIMERA_EFIVAR_DIR "/OsIndicationsSupported-8be4df61-93ca-11d2-aa0d-00e098032b8c"
#define EFIVAR_OUTER_OS_IND       CHIMERA_EFIVAR_DIR "/OsIndications-8be4df61-93ca-11d2-aa0d-00e098032b8c"
#define EFI_OS_IND_BOOT_TO_FW_UI  0x1ULL

typedef struct __attribute__((packed)) {
    uint64_t sig; uint32_t rev, hdr_sz, crc32, rsv;
} XHdr;

typedef struct __attribute__((packed)) {
    uint32_t type, pad;
    uint64_t phys, virt, pages, attr;
} XMemDesc;

typedef struct __attribute__((packed)) {
    uint64_t base, pages;
    uint32_t type, used;
} MemSeg;

/* Service IDs for trampoline stubs */
enum {
    /* Boot Services */
    SVC_BS_RAISE_TPL = 1, SVC_BS_RESTORE_TPL,
    SVC_BS_ALLOC_PAGES, SVC_BS_FREE_PAGES, SVC_BS_GET_MEM_MAP, SVC_BS_ALLOC_POOL, SVC_BS_FREE_POOL,
    SVC_BS_CREATE_EVENT, SVC_BS_SET_TIMER, SVC_BS_WAIT_EVENT, SVC_BS_SIGNAL_EVENT, SVC_BS_CLOSE_EVENT, SVC_BS_CHECK_EVENT,
    SVC_BS_INSTALL_PROTO, SVC_BS_REINSTALL_PROTO, SVC_BS_UNINSTALL_PROTO, SVC_BS_HANDLE_PROTO,
    SVC_BS_RESERVED, SVC_BS_REG_PROTO_NOTIFY, SVC_BS_LOCATE_HANDLE, SVC_BS_LOCATE_DEVPATH, SVC_BS_INSTALL_CFG,
    SVC_BS_LOAD_IMAGE, SVC_BS_START_IMAGE, SVC_BS_EXIT, SVC_BS_UNLOAD_IMAGE, SVC_BS_EXIT_BS,
    SVC_BS_GET_MONO, SVC_BS_STALL, SVC_BS_SET_WDT,
    SVC_BS_CONNECT_CTRL, SVC_BS_DISCONNECT_CTRL,
    SVC_BS_OPEN_PROTO, SVC_BS_CLOSE_PROTO, SVC_BS_OPEN_PROTO_INFO,
    SVC_BS_PROTOS_PER_HANDLE, SVC_BS_LOCATE_HANDLE_BUF, SVC_BS_LOCATE_PROTO,
    SVC_BS_INSTALL_MULTI, SVC_BS_UNINSTALL_MULTI,
    SVC_BS_CRC32, SVC_BS_COPYMEM, SVC_BS_SETMEM, SVC_BS_CREATE_EVENT_EX,
    /* Runtime Services */
    SVC_RT_GET_TIME, SVC_RT_SET_TIME, SVC_RT_GET_WAKE, SVC_RT_SET_WAKE,
    SVC_RT_SET_VAMAP, SVC_RT_CONVERT_PTR,
    SVC_RT_GET_VAR, SVC_RT_GET_NEXT_VAR, SVC_RT_SET_VAR,
    SVC_RT_GET_HIGH_MONO, SVC_RT_RESET,
    SVC_RT_UPDATE_CAP, SVC_RT_QUERY_CAP, SVC_RT_QUERY_VAR_INFO,
    /* Text Output */
    SVC_OUT_RESET, SVC_OUT_STR, SVC_OUT_TEST, SVC_OUT_QUERY_MODE, SVC_OUT_SET_MODE,
    SVC_OUT_SET_ATTR, SVC_OUT_CLEAR, SVC_OUT_SET_POS, SVC_OUT_EN_CURSOR,
    /* Text Input */
    SVC_IN_RESET, SVC_IN_READ,
    /* Text Input Ex */
    SVC_INEX_RESET, SVC_INEX_READ, SVC_INEX_SET_STATE, SVC_INEX_REG_NOTIFY, SVC_INEX_UNREG_NOTIFY,
    /* GOP */
    SVC_GOP_QUERY, SVC_GOP_SET, SVC_GOP_BLT,
    /* SimpleFS / File */
    SVC_FS_OPEN_VOL,
    SVC_FILE_OPEN, SVC_FILE_CLOSE, SVC_FILE_DELETE, SVC_FILE_READ, SVC_FILE_WRITE,
    SVC_FILE_GET_POS, SVC_FILE_SET_POS, SVC_FILE_GET_INFO, SVC_FILE_SET_INFO, SVC_FILE_FLUSH,
    /* LoadedImage Unload */
    SVC_IMG_UNLOAD,
    /* BlockIO & DiskIO */
    SVC_BLK_RESET, SVC_BLK_READ, SVC_BLK_WRITE, SVC_BLK_FLUSH,
    SVC_DISK_READ, SVC_DISK_WRITE,
    /* Unicode Collation */
    SVC_UC_STRICOLL, SVC_UC_METAIMATCH, SVC_UC_STRLWR, SVC_UC_STRUPR, SVC_UC_FAT_TO_STR, SVC_UC_STR_TO_FAT,
    /* HII Database */
    SVC_HII_NEW_PKG_LIST, SVC_HII_REM_PKG_LIST, SVC_HII_UPD_PKG_LIST, SVC_HII_LIST_PKG_LISTS,
    SVC_HII_EXP_PKG_LISTS, SVC_HII_REG_NOTIFY, SVC_HII_UNREG_NOTIFY,
    SVC_HII_FIND_KBD, SVC_HII_GET_KBD, SVC_HII_SET_KBD, SVC_HII_GET_PKG_HANDLE,
    /* HII String */
    SVC_HIIS_NEW_STR, SVC_HIIS_GET_STR, SVC_HIIS_SET_STR, SVC_HIIS_GET_LANGS, SVC_HIIS_GET_SEC_LANGS,
    /* DevicePath ToText / FromText / Utilities */
    SVC_DP_NODE_TO_TEXT, SVC_DP_PATH_TO_TEXT, SVC_DP_TEXT_TO_NODE, SVC_DP_TEXT_TO_PATH,
    SVC_DPU_GET_SIZE, SVC_DPU_DUP, SVC_DPU_APPEND_PATH, SVC_DPU_APPEND_NODE,
    SVC_DPU_APPEND_INST, SVC_DPU_NEXT_INST, SVC_DPU_IS_MULTI, SVC_DPU_CREATE_NODE,
    /* PCI Root Bridge I/O */
    SVC_PRB_PCI_RD, SVC_PRB_PCI_WR, SVC_PRB_MEM_RD, SVC_PRB_MEM_WR,
    SVC_PRB_IO_RD, SVC_PRB_IO_WR, SVC_PRB_FLUSH, SVC_PRB_GET_ATTR, SVC_PRB_SET_ATTR,
    SVC_PRB_CONFIG, SVC_PRB_UNSUP,
    /* Child image direct return trampoline (uses 2 slots for 11-byte custom stub) */
    SVC_CHILD_RETURN, SVC_CHILD_RETURN_PAD,
    /* Host-to-Guest coroutine return trampoline (uses 2 slots for 11-byte custom stub) */
    SVC_CORO_RET, SVC_CORO_RET_PAD,
    SVC_COUNT
};

static uint8_t *g_ram = 0;
static uint64_t g_ram_size = 0;
static uint64_t g_stub_base = X64_STUB_BASE;
static uint64_t g_data_base = X64_DATA_BASE;
static uint64_t g_fw_end    = 0;
static uint64_t g_data_cur  = X64_DATA_BASE;
static uint64_t g_fb_gpa = 0;
static uint32_t g_fb_w = 0, g_fb_h = 0, g_fb_pitch = 0, g_fb_fmt = 1;

static const BmRamFile *g_files = 0;
static int g_file_count = 0;
static uint8_t *g_raw_disk = 0;
static uint64_t g_raw_disk_size = 0;
static int      g_ahci_boot_port = -1;
static uint8_t  g_gpt_bounce[512];
static uint8_t  g_blk_sec_bounce[512];

void bm_uefi_x64_set_ahci_disk(int host_port) {
    g_ahci_boot_port = host_port;
}
static uint64_t g_part_lba_start = 0;
static uint64_t g_part_lba_count = 0;
static bool optical_boot;
static char g_fs_prefix[16];
static uint64_t g_blk_disk_gpa = 0, g_blk_part_gpa = 0;
static uint64_t g_dsk_disk_gpa = 0, g_dsk_part_gpa = 0;
static uint64_t g_blk_reads = 0;

/* Handles (arbitrary distinct nonzero guest pointers) */
#define H_IMAGE    0x00120100ULL
#define H_FS       0x00120200ULL
#define H_CONOUT   0x00120300ULL
#define H_CONIN    0x00120400ULL
#define H_GOP      0x00120500ULL
#define H_DISK     0x00120600ULL
#define H_EDK2     0x00120700ULL
#define H_PCI_ROOT 0x00120800ULL

#define SELECTION_EDK2_SHELL     (-2)
#define SELECTION_DIRECT_OVMF    (-3)
#define SELECTION_DIRECT_SEABIOS (-4)
#ifndef NULLISA_EDK2_SHELL_PATH
#define NULLISA_EDK2_SHELL_PATH "/usr/share/nullisa/shellx64.efi"
#endif

static uint64_t g_st_gpa = 0, g_bs_gpa = 0, g_rt_gpa = 0, g_cfg_gpa = 0;
static uint64_t g_cfg_cnt = 0;
#define MAX_CFG_TABLES 32
static uint64_t g_li_gpa = 0, g_dp_gpa = 0, g_fs_gpa = 0, g_gop_gpa = 0;
static uint64_t g_conout_gpa = 0, g_conin_gpa = 0, g_conin_ex_gpa = 0;
#define EV_WAIT_KEY    0x2001ULL
#define EV_WAIT_KEY_EX 0x2002ULL
static uint8_t  g_key_toggle_state = 0;
typedef struct { bool used; uint16_t scan, uni; uint64_t fn; } KeyNotify;
static KeyNotify g_key_notifies[16];
typedef struct { bool used, active, periodic; uint64_t handle, deadline_ns, period_ns; } UefiTimer;
#define MAX_UEFI_TIMERS 32
static UefiTimer g_uefi_timers[MAX_UEFI_TIMERS];
static uint64_t g_tpl = 4;
static uint64_t g_mono = 1;
static uint64_t g_map_key = 1;
static uint64_t g_call_count = 0;
static uint32_t g_last_svc = 0;
static uint32_t g_svc_hist[12];
static _Atomic bool g_ebs_done = false;
static bool     g_verbose_log = true;

/* Guest protocol binding registry */
typedef struct { uint64_t handle; XGuid guid; uint64_t iface; } ProtoEntry;
static ProtoEntry g_protos[512];
static int g_proto_cnt = 0;

/* Guest page allocator (sorted segment table for GetMemoryMap) */
#define MAX_SEGS 4096
#define MAP_CAPACITY (16 + 2 * MAX_SEGS)
static MemSeg g_segs[MAX_SEGS];
static int g_seg_cnt = 0;

/* Open EFI_FILE handles */
typedef struct {
    bool     used;
    bool     is_dir;
    int      file_idx;
    int      dyn_fs_idx; /* -1 for built-in ESP g_files[], >=0 for mounted DynFs */
    uint32_t fat_clus;
    uint32_t fat_size;
    bool     fat_is_root;
    uint64_t pos;
    uint64_t gpa; /* guest EFI_FILE_PROTOCOL struct address */
    char     dir_path[160];
    char     fat_name[128];
} OpenFile;
#define MAX_OPEN_FILES 64
static OpenFile g_open_files[MAX_OPEN_FILES];

/* Saved EFI_MEMORY_RUNTIME virtual mappings for SetVirtualAddressMap / ConvertPointer */
static XMemDesc g_rt_vmap[64];
static int      g_rt_vmap_cnt = 0;

static uint64_t rt_pa_to_va(uint64_t pa) {
    for (int i = 0; i < g_rt_vmap_cnt; i++) {
        uint64_t start = g_rt_vmap[i].phys;
        uint64_t len   = g_rt_vmap[i].pages << 12;
        if (pa >= start && pa < start + len)
            return g_rt_vmap[i].virt + (pa - start);
    }
    return pa;
}

/* Cached official TianoCore EDK2 Full Profile Shell.efi binary */
static uint8_t *g_edk2_shell_buf = NULL;
static size_t   g_edk2_shell_sz  = 0;

static bool edk2_shell_load_cached(void) {
    if (g_edk2_shell_buf && g_edk2_shell_sz >= 0x100) return true;
#ifdef __linux__
    const char *path = getenv("NULLISA_SHELL_EFI");
    if (!path || !path[0]) path = NULLISA_EDK2_SHELL_PATH;
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd >= 0) {
        struct stat st;
        if (fstat(fd, &st) != 0 || st.st_size < 0x100 || st.st_size > (8L << 20)) {
            close(fd);
            return false;
        }
        uint8_t *buf = (uint8_t *)malloc((size_t)st.st_size);
        if (!buf) { close(fd); return false; }
        size_t got = 0;
        while (got < (size_t)st.st_size) {
            ssize_t r = read(fd, buf + got, (size_t)st.st_size - got);
            if (r <= 0) break;
            got += (size_t)r;
        }
        close(fd);
        if (got != (size_t)st.st_size) { free(buf); return false; }
        g_edk2_shell_buf = buf;
        g_edk2_shell_sz  = got;
        fprintf(stderr, "[UEFI-SHELL] loaded full EDK2 shellx64.efi (%zu KiB) from %s\n", got >> 10, path);
        return true;
    }
    /* Lazy-decompress gzip-compressed shell image on demand. */
    char gz[PATH_MAX];
    int gn = snprintf(gz, sizeof(gz), "%s.gz", path);
    if (gn <= 0 || (size_t)gn >= sizeof(gz) || access(gz, R_OK) != 0)
        return false;
    int pfd[2];
    if (pipe(pfd) != 0) return false;
    pid_t pid = fork();
    if (pid < 0) { close(pfd[0]); close(pfd[1]); return false; }
    if (pid == 0) {
        dup2(pfd[1], STDOUT_FILENO);
        close(pfd[0]); close(pfd[1]);
        execl("/bin/busybox", "busybox", "zcat", gz, (char *)NULL);
        execlp("gzip", "gzip", "-dc", gz, (char *)NULL);
        _exit(127);
    }
    close(pfd[1]);
    size_t cap = 2ULL << 20, got = 0;
    uint8_t *buf = (uint8_t *)malloc(cap);
    bool ok = buf != NULL;
    while (ok) {
        if (got == cap) {
            if (cap >= (8ULL << 20)) { ok = false; break; }
            cap *= 2;
            uint8_t *nb = (uint8_t *)realloc(buf, cap);
            if (!nb) { ok = false; break; }
            buf = nb;
        }
        ssize_t r = read(pfd[0], buf + got, cap - got);
        if (r < 0) { if (errno == EINTR) continue; ok = false; break; }
        if (r == 0) break;
        got += (size_t)r;
    }
    close(pfd[0]);
    int st = 0;
    while (waitpid(pid, &st, 0) < 0 && errno == EINTR) {}
    if (!ok || got < 0x100 || !WIFEXITED(st) || WEXITSTATUS(st) != 0) {
        free(buf);
        return false;
    }
    g_edk2_shell_buf = buf;
    g_edk2_shell_sz  = got;
    fprintf(stderr, "[UEFI-SHELL] loaded full EDK2 shellx64.efi (%zu KiB) from %s\n", got >> 10, gz);
    return true;
#else
    return false;
#endif
}

static uint64_t g_outer_os_ind_supp = 0;

/* ---- Outer Linux efivarfs helpers (GUID-isolated: NEVER touch guest BootOrder/PK/KEK/db) ---- */
#ifdef __linux__
static void efivar_clear_immutable(int fd) {
    int flags = 0;
    if (ioctl(fd, FS_IOC_GETFLAGS, &flags) == 0 && (flags & FS_IMMUTABLE_FL)) {
        flags &= ~FS_IMMUTABLE_FL;
        (void)ioctl(fd, FS_IOC_SETFLAGS, &flags);
    }
}

static bool efivar_read_u64(const char *path, uint64_t *val_out, uint32_t *attr_out) {
    if (val_out) *val_out = 0;
    if (attr_out) *attr_out = 0;
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return false;
    uint8_t buf[12];
    ssize_t n = read(fd, buf, sizeof(buf));
    close(fd);
    if (n != (ssize_t)sizeof(buf)) return false;
    uint32_t attr = 0;
    uint64_t val = 0;
    memcpy(&attr, buf, 4);
    memcpy(&val, buf + 4, 8);
    if (attr_out) *attr_out = attr;
    if (val_out) *val_out = val;
    return true;
}

static int efivar_write_u64(const char *path, uint32_t attr, uint64_t val, int *errno_out) {
    int rfd = open(path, O_RDONLY | O_CLOEXEC);
    if (rfd >= 0) {
        efivar_clear_immutable(rfd);
        close(rfd);
    }
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        if (errno_out) *errno_out = errno;
        return -1;
    }
    efivar_clear_immutable(fd);
    uint8_t buf[12];
    memcpy(buf, &attr, 4);
    memcpy(buf + 4, &val, 8);
    ssize_t n = write(fd, buf, sizeof(buf)); /* single write required by Linux efivarfs */
    int err = (n == (ssize_t)sizeof(buf)) ? 0 : (n < 0 ? errno : EIO);
    close(fd);
    if (errno_out) *errno_out = err;
    return (n == (ssize_t)sizeof(buf)) ? 0 : -1;
}

static int efivar_delete(const char *path, int *errno_out) {
    int rfd = open(path, O_RDONLY | O_CLOEXEC);
    if (rfd >= 0) {
        efivar_clear_immutable(rfd);
        close(rfd);
    }
    if (unlink(path) == 0 || errno == ENOENT) {
        if (errno_out) *errno_out = 0;
        return 0;
    }
    if (errno_out) *errno_out = errno;
    return -1;
}

static int efivar_dir_state(void) {
    if (access(CHIMERA_EFIVAR_DIR, W_OK) == 0) return 2;
    if (access(CHIMERA_EFIVAR_DIR, F_OK) == 0) return 1;
    return 0;
}
#else
static bool efivar_read_u64(const char *path, uint64_t *val_out, uint32_t *attr_out) {
    (void)path;
    if (val_out) *val_out = 0;
    if (attr_out) *attr_out = 0;
    return false;
}
static int efivar_write_u64(const char *path, uint32_t attr, uint64_t val, int *errno_out) {
    (void)path; (void)attr; (void)val;
    if (errno_out) *errno_out = 0;
    return -1;
}
static int efivar_delete(const char *path, int *errno_out) {
    (void)path;
    if (errno_out) *errno_out = 0;
    return -1;
}
static int efivar_dir_state(void) { return 0; }
#endif

static uint64_t data_alloc(uint64_t sz, uint64_t align) {
    g_data_cur = (g_data_cur + align - 1ULL) & ~(align - 1ULL);
    uint64_t p = g_data_cur;
    g_data_cur += sz;
    memset(g_ram + p, 0, (size_t)sz);
    return p;
}

static uint64_t stub_addr(uint32_t id) { return g_stub_base + (uint64_t)id * 8ULL; }

static void emit_all_stubs(void) {
    for (uint32_t id = 1; id < SVC_COUNT; id++) {
        if (id == SVC_CHILD_RETURN || id == SVC_CHILD_RETURN_PAD ||
            id == SVC_CORO_RET || id == SVC_CORO_RET_PAD) continue;
        uint8_t *p = g_ram + stub_addr(id);
        /* mov eax, id (B8 <id:32>); out 0xE9, eax (E7 E9); ret (C3) */
        p[0] = 0xB8;
        p[1] = (uint8_t)(id & 0xFF);
        p[2] = (uint8_t)((id >> 8) & 0xFF);
        p[3] = (uint8_t)((id >> 16) & 0xFF);
        p[4] = (uint8_t)((id >> 24) & 0xFF);
        p[5] = 0xE7;
        p[6] = 0xE9;
        p[7] = 0xC3;
    }
    /* Custom 11-byte stubs preserving callee RAX in RCX before out 0xE9 */
    const uint32_t ret_ids[2] = { SVC_CHILD_RETURN, SVC_CORO_RET };
    for (int k = 0; k < 2; k++) {
        uint32_t cid = ret_ids[k];
        uint8_t *cr = g_ram + stub_addr(cid);
        cr[0] = 0x48; cr[1] = 0x89; cr[2] = 0xC1; /* mov rcx, rax */
        cr[3] = 0xB8;
        cr[4] = (uint8_t)(cid & 0xFF);
        cr[5] = (uint8_t)((cid >> 8) & 0xFF);
        cr[6] = (uint8_t)((cid >> 16) & 0xFF);
        cr[7] = (uint8_t)((cid >> 24) & 0xFF);
        cr[8] = 0xE7; cr[9] = 0xE9; /* out 0xE9, eax */
        cr[10] = 0xC3; /* ret */
    }
}

static uint32_t crc32_ieee(const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    uint32_t c = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; i++) {
        c ^= p[i];
        for (int b = 0; b < 8; b++) c = (c >> 1) ^ (0xEDB88320U & -(c & 1U));
    }
    return ~c;
}

static void acpi_fix_cksum(uint8_t *tbl, uint32_t len) {
    tbl[9] = 0;
    uint8_t s = 0;
    for (uint32_t i = 0; i < len; i++) s = (uint8_t)(s + tbl[i]);
    tbl[9] = (uint8_t)(0 - s);
}

static int g_uefi_ncpus = 1;
static struct { uint16_t scan, uni; } g_uefi_keys[64];
static volatile uint32_t g_uefi_kh = 0, g_uefi_kt = 0;

void bm_uefi_x64_push_key(uint16_t scan_code, uint16_t unicode_char) {
    uint32_t t = __atomic_load_n(&g_uefi_kt, __ATOMIC_RELAXED);
    uint32_t h = __atomic_load_n(&g_uefi_kh, __ATOMIC_ACQUIRE);
    uint32_t nt = (t + 1U) & 63U;
    if (nt == h) return;
    g_uefi_keys[t].scan = scan_code;
    g_uefi_keys[t].uni  = unicode_char;
    __atomic_store_n(&g_uefi_kt, nt, __ATOMIC_RELEASE);
}

bool bm_uefi_x64_has_key(void) {
    return __atomic_load_n(&g_uefi_kh, __ATOMIC_ACQUIRE) != __atomic_load_n(&g_uefi_kt, __ATOMIC_ACQUIRE);
}

void bm_uefi_x64_set_cpu_count(int ncpus) { g_uefi_ncpus = (ncpus >= 1 && ncpus <= 16) ? ncpus : 1; }

static uint64_t uefi_now_ns(void) {
#ifdef __linux__
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0)
        return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
#endif
    uint64_t f = bm_pc_cntfrq();
    uint64_t v = bm_pc_cntvct();
    return f ? (v / f) * 1000000000ULL + ((v % f) * 1000000000ULL) / f : v * 41ULL;
}

static void uefi_sleep_us(uint64_t us) {
#ifdef __linux__
    usleep((useconds_t)us);
#else
    bm_pc_stall_us(us);
#endif
}

static bool is_key_event(uint64_t ev) {
    return ev == EV_WAIT_KEY || ev == EV_WAIT_KEY_EX;
}

static bool pop_uefi_key(uint16_t *sc_out, uint16_t *un_out) {
    uint32_t h = __atomic_load_n(&g_uefi_kh, __ATOMIC_RELAXED);
    uint32_t t = __atomic_load_n(&g_uefi_kt, __ATOMIC_ACQUIRE);
    if (h == t) return false;
    *sc_out = g_uefi_keys[h].scan;
    *un_out = g_uefi_keys[h].uni;
    __atomic_store_n(&g_uefi_kh, (h + 1U) & 63U, __ATOMIC_RELEASE);
    return true;
}

#include "uefi_nvram.inc"
static FirmwareMode picker_choice;
static bool picker_optical;
static bool picker_efi_shell;
static bool picker_force_native;
FirmwareMode bm_picker_firmware(void) { return picker_choice; }
bool bm_picker_boot_optical(void) { return picker_optical; }
bool bm_picker_efi_shell(void) { return picker_efi_shell; }
void bm_uefi_x64_set_force_native(bool force) { picker_force_native = force; }
#include "uefi_options.inc"
#include "uefi_input.inc"

static void bmenu_open_io(BootMenuCtx *m) {
    extern uint64_t g_bm_fb_pa;
    memset(m, 0, sizeof(*m));
    m->vfb = (g_fb_gpa == 0xFD000000ULL && g_bm_fb_pa) ? (uint32_t *)(uintptr_t)g_bm_fb_pa : NULL;
    m->w = g_fb_w; m->h = g_fb_h; m->pitch_px = g_fb_pitch;
#ifdef __linux__
    m->fb_fd = -1;
    int fbfd = open("/dev/fb0", O_RDWR | O_CLOEXEC);
    if (fbfd >= 0) {
        struct fb_var_screeninfo vinfo;
        struct fb_fix_screeninfo finfo;
        if (ioctl(fbfd, FBIOGET_VSCREENINFO, &vinfo) == 0 &&
            ioctl(fbfd, FBIOGET_FSCREENINFO, &finfo) == 0 &&
            vinfo.bits_per_pixel == 32 &&
            finfo.line_length >= vinfo.xres * 4U &&
            finfo.smem_len >= (size_t)vinfo.yres * finfo.line_length) {
            uint8_t *map = mmap(0, finfo.smem_len, PROT_READ | PROT_WRITE, MAP_SHARED, fbfd, 0);
            if (map != MAP_FAILED) {
                m->fb_fd = fbfd;
                m->fb_map = map;
                m->fb_len = finfo.smem_len;
                m->fb_w = vinfo.xres;
                m->fb_h = vinfo.yres;
                m->fb_pitch_px = finfo.line_length / 4U;
            } else close(fbfd);
        } else close(fbfd);
    }
    open_devices(m);
#endif
}

static void bmenu_close_io(BootMenuCtx *m) {
#ifdef __linux__
    int ev_end = m->have_stdin ? m->nfd - 1 : m->nfd;
    for (int i = 0; i < ev_end; i++) {
        ioctl(m->pfds[i].fd, EVIOCGRAB, 0);
        close(m->pfds[i].fd);
    }
    if (m->have_stdin) tcsetattr(0, TCSANOW, &m->original);
    free(m->saved);
    free(m->back);
    if (m->fb_map) munmap(m->fb_map, m->fb_len);
    if (m->fb_fd >= 0) close(m->fb_fd);
#else
    (void)m;
#endif
}

static void bmenu_mirror_fb(BootMenuCtx *m, uint32_t y0, uint32_t h) {
#ifdef __linux__
    if (!m->vfb) return;
    /* vmwgfx is already unbound, and the SVGA mirror thread starts after UEFI init. */
    if (bm_svga3_pt_active()) {
        bm_svga3_pt_blit_fb(m->vfb, m->w, m->h, m->pitch_px);
    }
    if (!m->fb_map) return;
    uint32_t cw = m->w < m->fb_w ? m->w : m->fb_w;
    for (uint32_t r = 0; r < h && y0 + r < m->h && y0 + r < m->fb_h; r++) {
        memcpy((uint32_t *)m->fb_map + (size_t)(y0 + r) * m->fb_pitch_px,
               m->vfb + (size_t)(y0 + r) * m->pitch_px,
               (size_t)cw * 4U);
    }
#else
    (void)m; (void)y0; (void)h;
#endif
}

static bool g_image_exited, returned;
static uint64_t g_image_exit_status;
static void (*g_prep_wait_fn)(void);
static bool g_fw_tables_emitted;
static void build_acpi20(void);
void bm_uefi_x64_set_prep_wait(void (*fn)(void)) { g_prep_wait_fn = fn; }
static void ensure_fw_tables_ready(void) {
    if (g_prep_wait_fn) g_prep_wait_fn();
    if (!g_fw_tables_emitted) {
        emit_all_stubs();
        build_acpi20();
        g_fw_tables_emitted = true;
    }
}
bool bm_uefi_x64_image_exited(uint64_t *status) {
    if (status)
        *status = g_image_exit_status;
    return g_image_exited;
}
bool bm_uefi_x64_ebs_done(void) { return g_ebs_done; }
void bm_uefi_x64_return_to_picker(uint64_t status) {
    returned = true;
    g_image_exit_status = status;
}
static int describe_memory(XMemDesc *tmp);
static bool x64_header(const uint8_t *data, uint64_t size) {
    if (!data || size < 0x100 || memcmp(data, "MZ", 2))
        return false;
    uint32_t pe;
    memcpy(&pe, data + 0x3c, 4);
    return pe <= size - 0x100 && !memcmp(data + pe, "PE\0\0\x64\x86", 6) && read16(data + pe + 24) == 0x20b;
}
#include "uefi_shell.inc"
static BootMenuCtx bios_io;
static int bios_drive, last_selection, retry_selection = -1;
void bm_uefi_retry_selection(void) { retry_selection = last_selection; }

// Four direct-mapped slots bound variable use. Hash opaque bytes only,
// including the selected boot slot and the media geometry, never paths.
static uint64_t storage_key, ide_cache[4];
static char storage_path[192];
bool bm_storage_cached_ide(void) {
    /* Version the key to discard legacy hints inferred solely from AHCI timeouts. */
    uint64_t h = 14695981039346656037ULL ^ (1ULL << 48) ^ ((uint64_t)last_selection << 8) ^ bios_drive;
    unsigned char block[2048];
    storage_key = 0;
    for (int port = 1; port <= 2; ++port) {
        uint64_t n = bm_host_ahci_port_sectors(port);
        h = (h ^ n) * 1099511628211ULL;
        if (!n) continue;
        if (!bm_host_ahci_read(port, 0, 1, block)) return false;
        for (int i = 0; i < (port == 1 ? 512 : 2048); ++i)
            h = (h ^ block[i]) * 1099511628211ULL;
    }
    storage_key = h;
    snprintf(storage_path, sizeof storage_path,
             CHIMERA_EFIVAR_DIR "/ChimeraStorage%u-c1a0e5a0-1234-4b56-9a78-c41e2a000001",
             (unsigned)(h & 3));
    uint64_t saved;
    return h && (ide_cache[h & 3] == h ||
                 (efivar_read_u64(storage_path, &saved, NULL) && saved == h));
}
void bm_storage_save_ide(void) {
    if (!storage_key) return;
    ide_cache[storage_key & 3] = storage_key;
    int err = 0;
    if (efivar_write_u64(storage_path, 7, storage_key, &err))
        fprintf(stderr, "[STORAGE-PROBE] IDE cache RAM only (errno=%d)\n", err);
}
int bm_uefi_bios_drive(void) { return bios_drive; }
void bm_bios_io(bool open) {
    if (open) {
        bmenu_open_io(&bios_io);
        bios_io.menu=bios_io.shell=true;
    } else bmenu_close_io(&bios_io);
}
void bm_bios_display(void) { bmenu_mirror_fb(&bios_io,0,bios_io.h); }
int bm_bios_key(int *mods) {
    BootMenuCtx *m=&bios_io;
    if (poll(m->pfds,m->nfd,0)<=0) return 0;
    int k=bmenu_poll_event(m);
    *mods=m->ctrl?4:0;
    for(int i=0;i<32;i++) *mods|=m->dev[i].shift|(m->dev[i].alt?8:0);
    if(k==KEY_ESC && (*mods&12)==12) return -1;
    if (!k || k==KEY_LEFTCTRL || k==KEY_RIGHTCTRL || k==KEY_LEFTALT || k==KEY_RIGHTALT ||
        k==KEY_LEFTSHIFT || k==KEY_RIGHTSHIFT || k==BTN_LEFT) return 0;
    int ch=k==KEY_ESC?27:ascii_key(m,k);
    int scan=k==KEY_UP?72:k==KEY_DOWN?80:k==KEY_LEFT?75:k==KEY_RIGHT?77:k<128?k:0;
    return scan*256+(ch==10?13:ch>0?ch:0);
}

extern bool linux_picker_poll(bool);
extern int picker_files(void);
static uint8_t part_guid[16];
static uint32_t part_num;
static bool is_gpt;
static uint64_t disk_sectors;
static void scan_cards(void) {
    uint8_t *raw_disk = g_raw_disk;
    uint64_t raw_disk_size = g_raw_disk_size;
    g_fs_prefix[0] = 0;
    /* Parse real GPT ESP partition from live AHCI disk or raw_disk */
    memset(part_guid,0,16);
    part_num = 1;
    is_gpt = false;
    disk_sectors = 0;
    if (g_ahci_boot_port >= 0) {
        disk_sectors = bm_host_ahci_port_sectors(g_ahci_boot_port);
        g_raw_disk_size = disk_sectors * 512ULL;
        g_part_lba_start = 0;
        g_part_lba_count = disk_sectors;
        if (bm_host_ahci_read(g_ahci_boot_port, 1, 1, g_gpt_bounce) &&
            memcmp(g_gpt_bounce, "EFI PART", 8) == 0) {
            uint64_t ent_lba = *(const uint64_t *)(g_gpt_bounce + 72);
            uint32_t ent_sz  = *(const uint32_t *)(g_gpt_bounce + 84);
            uint32_t nent    = *(const uint32_t *)(g_gpt_bounce + 80);
            static const uint8_t esp_guid[16] = {
                0x28,0x73,0x2a,0xc1,0x1f,0xf8,0xd2,0x11,0xba,0x4b,0x00,0xa0,0xc9,0x3e,0xc9,0x3b
            };
            if (ent_sz >= 128 && ent_sz <= 512 && 512 % ent_sz == 0 && ent_lba < disk_sectors && nent >= 1) {
                uint32_t max_check = nent > 32 ? 32 : nent;
                uint32_t per_sec = 512 / ent_sz;
                for (uint32_t idx = 0; idx < max_check && !is_gpt; idx++) {
                    uint64_t slba = ent_lba + (idx / per_sec);
                    if (!bm_host_ahci_read(g_ahci_boot_port, slba, 1, g_gpt_bounce)) break;
                    const uint8_t *e = g_gpt_bounce + (idx % per_sec) * ent_sz;
                    if (memcmp(e, esp_guid, 16) == 0 || (idx == 0 && *(const uint64_t *)(e + 32) != 0)) {
                        uint64_t s_lba = *(const uint64_t *)(e + 32);
                        uint64_t e_lba = *(const uint64_t *)(e + 40);
                        if (e_lba > s_lba && e_lba < disk_sectors) {
                            if (memcmp(e, esp_guid, 16) == 0) {
                                is_gpt = true;
                                part_num = idx + 1;
                                g_part_lba_start = s_lba;
                                g_part_lba_count = e_lba - s_lba + 1;
                                memcpy(part_guid, e + 16, 16);
                            }
                        }
                    }
                }
            }
            if (is_gpt) {
                fb_console_puts("[UEFI-X64] AHCI GPT ESP #"); fb_console_put_dec(part_num);
                fb_console_puts(" LBA "); fb_console_put_dec(g_part_lba_start);
                fb_console_puts(".."); fb_console_put_dec(g_part_lba_start + g_part_lba_count - 1);
                fb_console_putc('\n');
            }
        }
    } else {
        disk_sectors = raw_disk_size / 512ULL;
        if (raw_disk && raw_disk_size >= 4096 && memcmp(raw_disk + 512, "EFI PART", 8) == 0) {
            uint64_t ent_lba = *(const uint64_t *)(raw_disk + 512 + 72);
            uint32_t ent_sz  = *(const uint32_t *)(raw_disk + 512 + 84);
            uint32_t nent    = *(const uint32_t *)(raw_disk + 512 + 80);
            if (ent_sz >= 128 && nent >= 1 && ent_lba < raw_disk_size / 512) {
                const uint8_t *e0 = raw_disk + ent_lba * 512;
                uint64_t s_lba = *(const uint64_t *)(e0 + 32);
                uint64_t e_lba = *(const uint64_t *)(e0 + 40);
                if (e_lba > s_lba && e_lba < disk_sectors) {
                    is_gpt = true;
                    g_part_lba_start = s_lba;
                    g_part_lba_count = e_lba - s_lba + 1;
                    memcpy(part_guid, e0 + 16, 16);
                    fb_console_puts("[UEFI-X64] GPT Part1 LBA "); fb_console_put_dec(s_lba);
                    fb_console_puts(".."); fb_console_put_dec(e_lba); fb_console_putc('\n');
                }
            }
        }
    }

    boot_list(part_num, part_guid, is_gpt);
}

static bool rescan(BootMenuCtx *m, bool force) {
    if (g_raw_disk || !linux_picker_poll(force)) return false;
    BootCard old = cards[m->sel];
    int count = card_count;
    g_file_count = picker_files();
    scan_cards();
    fprintf(stderr,"[PICKER-HOTPLUG] rescan: added=%d removed=%d media_changed=%d entries=%d\n",
            card_count>count?card_count-count:0,count>card_count?count-card_count:0,count==card_count,card_count);
    if (!card_count) {
        cards[0]=(BootCard){.id=-1,.file=-1,.label="No bootable media",.path="Insert media or select EFI Shell"};
        card_count=1;
    }
    m->sel=default_card;
    for (int i=0;i<card_count;i++)
        if (old.firmware == cards[i].firmware && old.drive == cards[i].drive &&
            old.extra_disk == cards[i].extra_disk && !strcmp(old.path, cards[i].path))
            m->sel = i;
    m->last_card=-1;
    return true;
}

static int run_uefi_boot_menu(bool force) {
    if (!card_count) {
        cards[0]=(BootCard){.id=-1,.file=-1,.label="No bootable media",.path="Insert media or select EFI Shell"};
        card_count=1;
        force=true;
    }
    uint64_t poll_at=0;
    BootMenuCtx m;
    bmenu_open_io(&m);
    bool hold = m.menu || force || returned || !card_count;
    m.menu = true;
    m.countdown = !hold && (cards[m.sel].drive || cards[m.sel].file >= 0);
    if (returned && bios_drive) strcpy(m.status,"Returned from Legacy BIOS");
    else if(returned) snprintf(m.status,sizeof m.status,"Returned from EFI application (status=0x%llx)",(unsigned long long)g_image_exit_status);
    returned=false;
    uint64_t end = uefi_now_ns() + timeout_sec * 1000000000ULL, frame = 0;
    int sel = -1, dock = -2, seconds = -1, mx = -1, my = -1;
    bool menu = false, ctrl = false, checked = false;
    bool countdown = m.countdown;
    if (m.countdown)
        fprintf(stderr, "[UEFI-BOOT] Boot Picker open: auto-booting %s in %ds [Enter: Boot | Any key: Cancel]\n",
                cards[m.sel].label, timeout_sec);
    else
        fprintf(stderr, "[UEFI-BOOT] Boot Picker open (countdown disabled)\n");
    for (;;) {
        uint64_t now = uefi_now_ns();
        if (now >= poll_at) {
            poll_at = now + 500000000;
            if (rescan(&m, false)) {
                cancel_countdown(&m);
                sel = -1;
                frame = 0;
                menu = false;
            }
        }
        if (m.countdown && now >= end)
            break;
        int left = m.countdown ? (int)((end - now + 999999999ULL) / 1000000000ULL) : 0;
        if (now >= frame) {
            bool dirty = sel != m.sel || dock != m.dock || seconds != left || menu != m.menu ||
                         countdown != m.countdown ||
                         ctrl != m.ctrl || m.hover != hit(&m);
            if (m.menu && !menu) {
                for (int i = 0; i < card_count; i++)
                    fprintf(stderr, "[UEFI-BOOT] %d %s %s\n", i + 1, cards[i].label, cards[i].path);
                fprintf(stderr, "[UEFI-BOOT] Down: EFI Shell / Outer UEFI / Restart / Shut Down\n");
            }
            if (m.menu && (m.sel != sel || m.dock != dock))
                fprintf(stderr, "[UEFI-BOOT] focus %s %s\n",
                        m.dock < 0 ? cards[m.sel].label : dock_label[m.dock], m.status);
            sel = m.sel;
            dock = m.dock;
            menu = m.menu;
            countdown = m.countdown;
            seconds = left;
            ctrl = m.ctrl;
            m.hover = hit(&m);
            if (m.back && (dirty || mx != m.mx || my != m.my)) {
                if (dirty)
                    scene(&m, left);
                compose(&m);
                bmenu_mirror_fb(&m, 0, m.h);
                if (m.menu && !checked && bm_svga3_pt_active()) {
                    const uint8_t *bar = bm_svga3_pt_bar2_ptr();
                    unsigned pitch = bm_svga3_pt_bar2_pitch();
                    if (bar && pitch >= 4 * m.w) {
                        unsigned diff = 0;
                        for (unsigned y = 0; y < m.h; y++)
                            diff += memcmp(bar + y * pitch, m.vfb + y * m.pitch_px, 4 * m.w) != 0;
                        fprintf(stderr, "[UEFI-BOOT] BAR2 %ux%u mismatched_rows=%u frame_crc=%08x\n",
                                m.w, m.h, diff, crc32_ieee(m.vfb, 4 * m.h * m.pitch_px));
                        checked = true;
                    }
                }
            }
            mx = m.mx;
            my = m.my;
            frame = now + 16000000;
        }
        int key = bmenu_poll_event(&m);
        if (!key)
            continue;
        if (key==KEY_R || key==KEY_F5 || (key==BTN_LEFT && hit(&m)==REFRESH)) {
            cancel_countdown(&m);
            rescan(&m,true);
            sel=-1; frame=0; menu=false;
            continue;
        }
        int a = action(&m, key, uefi_now_ns());
        if (a == SHELL) {
            if (!picker_force_native && fw_image_available("ovmf_code.fd")) {
                bmenu_close_io(&m);
                return SELECTION_EDK2_SHELL;
            }
            if (edk2_shell_load_cached()) {
                fprintf(stderr, "[UEFI-BOOT] launching full EDK2 UEFI Shell (shellx64.efi)\n");
                bmenu_close_io(&m);
                return SELECTION_EDK2_SHELL;
            }
            ensure_fw_tables_ready();
            int result = run_uefi_shell(&m);
            if (result == SHELL_RET_BOOT)
                break;
            if (result == SHELL_RET_MENU)
                rescan(&m,true);
            m.sel = default_card;
            m.dock = m.last_card = -1;
            m.status[0] = 0;
            sel = -1;
            menu = checked = false;
            frame = 0;
            if (result == SHELL_RET_MENU)
                fprintf(stderr, "[UEFI-BOOT] returned from EFI Shell -> redrawing Boot Picker\n");
            if (result == SHELL_RET_MENU)
                continue;
            a = result;
        }
        if (a == BOOT_OVMF || a == BOOT_SEABIOS) {
            bmenu_close_io(&m);
            return a == BOOT_OVMF ? SELECTION_DIRECT_OVMF : SELECTION_DIRECT_SEABIOS;
        }
        if ((a == BOOT_FIRMWARE || a == BOOT) && cards[m.sel].firmware != FW_NATIVE)
            break;
        if (a == BOOT && (cards[m.sel].drive || cards[m.sel].file>=0))
            break;
        if (a == SET_DEFAULT && cards[m.sel].file>=0) {
            bool ok = promote(&cards[m.sel]);
            snprintf(m.status, sizeof m.status,
                     ok ? "Default boot order updated: Boot%04X" : "Unable to persist default: Boot%04X",
                     cards[m.sel].id);
            if (ok)
                default_card = m.sel;
            sel = -1;
            continue;
        }
        if (a == OUTER) {
            int err = 0;
            uint64_t value = 0;
            if (!(g_outer_os_ind_supp & 1)) {
                strcpy(m.status, "Outer UEFI unsupported");
                sel = -1;
                continue;
            }
            efivar_read_u64(EFIVAR_OUTER_OS_IND, &value, NULL);
            if (efivar_write_u64(EFIVAR_OUTER_OS_IND, 7, value | 1, &err)) {
                snprintf(m.status, sizeof m.status, "Outer UEFI write failed (%d)", err);
                sel = -1;
                continue;
            }
        }
        if (a >= OUTER) {
            bmenu_close_io(&m);
            bm_host_system_reset(a == SHUTDOWN);
            return -1;
        }
    }
    if (m.back) {
        for (unsigned y = 0; y < m.h; y++)
            memcpy(m.vfb + y * m.pitch_px, m.saved + y * m.w, 4 * m.w);
        bmenu_mirror_fb(&m, 0, m.h);
    }
    bmenu_close_io(&m);
    return m.sel;
}

/* A bzImage loaded at 1 MiB overwrites the normal firmware tables.
 * Keep optical ACPI above the allocator, in the reserved RAM tail. */
static uint64_t acpi_base = X64_ACPI_BASE;
bool bm_uefi_optical_boot(void) { return optical_boot || bios_drive == 224; }
uint64_t bm_uefi_facs_address(void) { return acpi_base + 0x4000; }

static void build_acpi20(void) {
    /* Valid DSDT AML: \_S3_ + \_S5_ + Scope(\_SB_) { PCI0(PNP0A03 + _PRT GSI11/10/5 + 0:5..7->10/11/5), KBD0(PNP0303), MOU0(PNP0F13) } */
    static const uint8_t dsdt_aml[] = {
        0x08, '_', 'S', '3', '_', 0x12, 6, 4, 1, 1, 0, 0,
        0x08, '_', 'S', '5', '_', 0x12, 8, 4, 0x0a, 5, 0x0a, 5, 0, 0,
        0x10, 0x43, 0x17, 0x5F, 0x53, 0x42, 0x5F, 0x5B, 0x82, 0x4F, 0x10, 0x50,
        0x43, 0x49, 0x30, 0x08, 0x5F, 0x48, 0x49, 0x44, 0x0C, 0x41, 0xD0, 0x0A,
        0x03, 0x08, 0x5F, 0x55, 0x49, 0x44, 0x00, 0x08, 0x5F, 0x42, 0x42, 0x4E,
        0x00, 0x08, 0x5F, 0x41, 0x44, 0x52, 0x00, 0x08, 0x5F, 0x50, 0x52, 0x54,
        0x12, 0x47, 0x05, 0x07,
        0x12, 0x0B, 0x04, 0x0C, 0xFF, 0xFF, 0x04, 0x00, 0x01, 0x00, 0x0A, 0x11,
        0x12, 0x0B, 0x04, 0x0C, 0xFF, 0xFF, 0x02, 0x00, 0x00, 0x00, 0x0A, 0x0B,
        0x12, 0x0B, 0x04, 0x0C, 0xFF, 0xFF, 0x03, 0x00, 0x00, 0x00, 0x0A, 0x0A,
        0x12, 0x0B, 0x04, 0x0C, 0xFF, 0xFF, 0x04, 0x00, 0x00, 0x00, 0x0A, 0x05,
        0x12, 0x0B, 0x04, 0x0C, 0xFF, 0xFF, 0x05, 0x00, 0x00, 0x00, 0x0A, 0x10,
        0x12, 0x0B, 0x04, 0x0C, 0xFF, 0xFF, 0x06, 0x00, 0x00, 0x00, 0x0A, 0x0B,
        0x12, 0x0B, 0x04, 0x0C, 0xFF, 0xFF, 0x07, 0x00, 0x00, 0x00, 0x0A, 0x05,
        0x08, 0x5F, 0x43, 0x52, 0x53, 0x11, 0x4A, 0x08, 0x0A,
        0x86, 0x88, 0x0D, 0x00, 0x02, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
        0x00, 0x00, 0x00, 0x00, 0x01, 0x88, 0x0D, 0x00, 0x01, 0x0C, 0x03, 0x00,
        0x00, 0x00, 0x00, 0x5F, 0x00, 0x00, 0x00, 0x60, 0x00, 0x88, 0x0D, 0x00,
        0x01, 0x0C, 0x03, 0x00, 0x00, 0x61, 0x00, 0x63, 0x00, 0x00, 0x00, 0x03,
        0x00, 0x88, 0x0D, 0x00, 0x01, 0x0C, 0x03, 0x00, 0x00, 0x65, 0x00, 0xF7,
        0x0C, 0x00, 0x00, 0x93, 0x0C, 0x88, 0x0D, 0x00, 0x01, 0x0C, 0x03, 0x00,
        0x00, 0x00, 0x0D, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0xF3, 0x87, 0x17, 0x00,
        0x00, 0x0C, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0A, 0x00, 0xFF,
        0xFF, 0x0B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x87,
        0x17, 0x00, 0x00, 0x0C, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xE0, 0xFF, 0xFF, 0xBF, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0,
        0x1E, 0x79, 0x00, 0x5B, 0x82, 0x34, 0x4B, 0x42, 0x44, 0x30, 0x08, 0x5F,
        0x48, 0x49, 0x44, 0x0C, 0x41, 0xD0, 0x03, 0x03, 0x08, 0x5F, 0x53, 0x54,
        0x41, 0x0A, 0x0F, 0x08, 0x5F, 0x43, 0x52, 0x53, 0x11, 0x18, 0x0A, 0x15,
        0x47, 0x01, 0x60, 0x00, 0x60, 0x00, 0x01, 0x01, 0x47, 0x01, 0x64, 0x00,
        0x64, 0x00, 0x01, 0x01, 0x22, 0x02, 0x00, 0x79, 0x00, 0x5B, 0x82, 0x24,
        0x4D, 0x4F, 0x55, 0x30, 0x08, 0x5F, 0x48, 0x49, 0x44, 0x0C, 0x41, 0xD0,
        0x0F, 0x13, 0x08, 0x5F, 0x53, 0x54, 0x41, 0x0A, 0x0F, 0x08, 0x5F, 0x43,
        0x52, 0x53, 0x11, 0x08, 0x0A, 0x05, 0x22, 0x00, 0x10, 0x79, 0x00,
    };
    _Static_assert(sizeof dsdt_aml == 398, "Update BIOS AML layout when changing the DSDT");
    static const uint8_t power_aml[] = {
#include "power_aml.inc"
    };
    _Static_assert(sizeof power_aml + sizeof dsdt_aml + 512 < 4096, "DSDT overflow");
    uint64_t dsdt_gpa = acpi_base;
    uint8_t *dsdt = g_ram + dsdt_gpa;
    memset(dsdt, 0, 36 + sizeof(dsdt_aml));
    memcpy(dsdt, "DSDT", 4);
    uint32_t dsdt_len = 36 + (uint32_t)sizeof(dsdt_aml) + sizeof power_aml;
    *(uint32_t *)(dsdt + 4) = dsdt_len;
    dsdt[8] = 2;
    memcpy(dsdt + 10, "CHIMER", 6);
    memcpy(dsdt + 16, "CHIMBM  ", 8);
    memcpy(dsdt + 36, dsdt_aml, sizeof(dsdt_aml));
    memcpy(dsdt + 36 + sizeof dsdt_aml, power_aml, sizeof power_aml);
    // Processor IDs in Scope (_PR_) match the MADT.
    unsigned pkg = 6 + 23 * g_uefi_ncpus;
    uint8_t scope[] = {0x10, 0x40 | (pkg & 15), pkg >> 4, '_', 'P', 'R', '_'};
    memcpy(dsdt + dsdt_len, scope, sizeof scope);
    dsdt_len += sizeof scope;
    for (int cpu = 0; cpu < g_uefi_ncpus; ++cpu) {
        uint8_t proc[] = {0x5b, 0x83, 21, 'C', 'P', '0' + cpu / 10, '0' + cpu % 10,
                          cpu, 0, 0, 0, 0, 0, 0x06, 0x5c, 'C','S','T','P','_','C','S','T'};
        memcpy(dsdt + dsdt_len, proc, sizeof proc);
        dsdt_len += sizeof proc;
    }
    memcpy(dsdt + 4, &dsdt_len, 4);
    acpi_fix_cksum(dsdt, dsdt_len);

    /* FACS (64 bytes, required when HW_REDUCED_ACPI is not set) */
    uint64_t facs_gpa = acpi_base + 0x4000;
    uint8_t *facs = g_ram + facs_gpa;
    memset(facs, 0, 64);
    memcpy(facs, "FACS", 4);
    *(uint32_t *)(facs + 4) = 64;
    facs[32] = 2; /* Version 2 */

    /* FADT (276 bytes, ACPI 6.0) */
    uint64_t fadt_gpa = acpi_base + 0x1000;
    uint8_t *fadt = g_ram + fadt_gpa;
    memset(fadt, 0, 276);
    memcpy(fadt, "FACP", 4);
    *(uint32_t *)(fadt + 4) = 276;
    fadt[8] = 6;
    memcpy(fadt + 10, "CHIMER", 6);
    memcpy(fadt + 16, "CHIMBM  ", 8);
    *(uint32_t *)(fadt + 36) = (uint32_t)facs_gpa; /* FIRMWARE_CTRL */
    *(uint32_t *)(fadt + 40) = (uint32_t)dsdt_gpa; /* DSDT */
    fadt[45] = 1; /* Preferred_PM_Profile: Desktop */
    *(uint16_t *)(fadt + 46) = 9; /* SCI_INT */
    *(uint32_t *)(fadt + 56) = 0x600; /* PM1a_EVT_BLK */
    *(uint32_t *)(fadt + 64) = 0x604; /* PM1a_CNT_BLK */
    *(uint32_t *)(fadt + 76) = 0x608; /* PM_TMR_BLK (24-bit 3.579545 MHz) */
    *(uint32_t *)(fadt + 80) = 0x620; /* GPE0_BLK */
    fadt[88] = 4; /* PM1_EVT_LEN */
    fadt[89] = 2; /* PM1_CNT_LEN */
    fadt[91] = 4; /* PM_TMR_LEN */
    fadt[92] = 8; /* GPE0_BLK_LEN */
    *(uint16_t *)(fadt + 96) = 0x0065; /* P_LVL2_LAT (>100 disables C2) */
    *(uint16_t *)(fadt + 98) = 0x03E9; /* P_LVL3_LAT (>1000 disables C3) */
    fadt[108] = 0x32; /* CENTURY CMOS index */
    *(uint16_t *)(fadt + 109) = 0x0002; /* IAPC_BOOT_ARCH: 8042 */
    *(uint32_t *)(fadt + 112) = (1U << 0) | (1U << 2) | (1U << 5) | (1U << 10); /* WBINVD | PROC_C1 | SLP_BTN | RESET_REG_SUP */
    /* RESET_REG @ 116: SystemIO, 8-bit, offset 0, byte access (1), addr 0xCF9; RESET_VALUE @ 128: 0x06 */
    fadt[116] = 1; fadt[117] = 8; fadt[118] = 0; fadt[119] = 1;
    *(uint64_t *)(fadt + 120) = 0xCF9ULL;
    fadt[128] = 0x06U;
    fadt[131] = 2; /* FADT minor version */
    *(uint64_t *)(fadt + 132) = facs_gpa; /* X_FIRMWARE_CTRL */
    *(uint64_t *)(fadt + 140) = dsdt_gpa; /* X_DSDT */
    /* X_PM1a_EVT_BLK @ 148 (0x94): SystemIO, 32-bit, offset 0, word access (2), addr 0x600 */
    fadt[148] = 1; fadt[149] = 32; fadt[150] = 0; fadt[151] = 2;
    *(uint64_t *)(fadt + 152) = 0x600ULL;
    /* X_PM1a_CNT_BLK @ 172 (0xAC): SystemIO, 16-bit, offset 0, word access (2), addr 0x604 */
    fadt[172] = 1; fadt[173] = 16; fadt[174] = 0; fadt[175] = 2;
    *(uint64_t *)(fadt + 176) = 0x604ULL;
    /* X_PM_TMR_BLK @ 208 (0xD0): SystemIO, 32-bit, offset 0, dword access (3), addr 0x608 */
    fadt[208] = 1; fadt[209] = 32; fadt[210] = 0; fadt[211] = 3;
    *(uint64_t *)(fadt + 212) = 0x608ULL;
    /* X_GPE0_BLK @ 220 (0xDC): SystemIO, 64-bit, offset 0, byte access (1), addr 0x620 */
    fadt[220] = 1; fadt[221] = 64; fadt[222] = 0; fadt[223] = 1;
    *(uint64_t *)(fadt + 224) = 0x620ULL;
    acpi_fix_cksum(fadt, 276);

    /* MADT (Nx Local APIC + 1x IOAPIC + IRQ0->GSI2 + IRQ9->GSI9 SCI overrides) */
    uint64_t madt_gpa = acpi_base + 0x2000;
    uint8_t *madt = g_ram + madt_gpa;
    memset(madt, 0, 256);
    memcpy(madt, "APIC", 4);
    madt[8] = 3;
    memcpy(madt + 10, "CHIMER", 6);
    memcpy(madt + 16, "CHIMBM  ", 8);
    *(uint32_t *)(madt + 36) = 0xFEE00000U;
    *(uint32_t *)(madt + 40) = 1; /* PCAT_COMPAT */
    uint32_t off = 44;
    for (int cpu = 0; cpu < g_uefi_ncpus; cpu++) {
        /* Type 0: Processor Local APIC */
        madt[off + 0] = 0; madt[off + 1] = 8; madt[off + 2] = (uint8_t)cpu; madt[off + 3] = (uint8_t)cpu;
        *(uint32_t *)(madt + off + 4) = 1; /* Enabled */
        off += 8;
    }
    /* Type 1: IOAPIC */
    madt[off + 0] = 1; madt[off + 1] = 12; madt[off + 2] = 0; madt[off + 3] = 0;
    *(uint32_t *)(madt + off + 4) = 0xFEC00000U;
    *(uint32_t *)(madt + off + 8) = 0;
    off += 12;
    /* Type 2: Interrupt Source Override (IRQ0 -> GSI2) */
    madt[off + 0] = 2; madt[off + 1] = 10; madt[off + 2] = 0; madt[off + 3] = 0;
    *(uint32_t *)(madt + off + 4) = 2;
    *(uint16_t *)(madt + off + 8) = 0;
    off += 10;
    /* Type 2: Interrupt Source Override (IRQ9 -> GSI9, active-high, level-triggered) */
    madt[off + 0] = 2; madt[off + 1] = 10; madt[off + 2] = 0; madt[off + 3] = 9;
    *(uint32_t *)(madt + off + 4) = 9;
    *(uint16_t *)(madt + off + 8) = 0x000D;
    off += 10;
    *(uint32_t *)(madt + 4) = off;
    acpi_fix_cksum(madt, off);

    /* XSDT */
    uint64_t xsdt_gpa = acpi_base + 0x3000;
    uint8_t *xsdt = g_ram + xsdt_gpa;
    memset(xsdt, 0, 64);
    memcpy(xsdt, "XSDT", 4);
    uint32_t xsdt_len = 36 + 16;
    *(uint32_t *)(xsdt + 4) = xsdt_len;
    xsdt[8] = 1;
    memcpy(xsdt + 10, "CHIMER", 6);
    memcpy(xsdt + 16, "CHIMBM  ", 8);
    *(uint64_t *)(xsdt + 36) = fadt_gpa;
    *(uint64_t *)(xsdt + 44) = madt_gpa;
    acpi_fix_cksum(xsdt, xsdt_len);

    /* RSDP v2 */
    uint8_t *rsdp = g_ram + X64_RSDP_GPA;
    memset(rsdp, 0, 36);
    memcpy(rsdp, "RSD PTR ", 8);
    memcpy(rsdp + 9, "CHIMER", 6);
    rsdp[15] = 2;
    *(uint32_t *)(rsdp + 20) = 36;
    *(uint64_t *)(rsdp + 24) = xsdt_gpa;
    uint8_t s = 0;
    for (int i = 0; i < 20; i++) s = (uint8_t)(s + rsdp[i]);
    rsdp[8] = (uint8_t)(0 - s);
    s = 0;
    for (int i = 0; i < 36; i++) s = (uint8_t)(s + rsdp[i]);
    rsdp[32] = (uint8_t)(0 - s);
}

static void register_proto(uint64_t handle, const XGuid *g, uint64_t iface) {
    for (int i = 0; i < g_proto_cnt; i++) {
        if (g_protos[i].handle == handle && guid_eq(&g_protos[i].guid, g)) {
            g_protos[i].iface = iface;
            return;
        }
    }
    if (g_proto_cnt < (int)(sizeof(g_protos) / sizeof(g_protos[0]))) {
        g_protos[g_proto_cnt].handle = handle;
        g_protos[g_proto_cnt].guid = *g;
        g_protos[g_proto_cnt].iface = iface;
        g_proto_cnt++;
    }
}

static bool unregister_proto(uint64_t handle, const XGuid *g) {
    for (int i = 0; i < g_proto_cnt; i++) {
        if (g_protos[i].handle == handle && guid_eq(&g_protos[i].guid, g)) {
            g_protos[i] = g_protos[--g_proto_cnt];
            return true;
        }
    }
    return false;
}

static uint64_t find_proto(uint64_t handle, const XGuid *g) {
    for (int i = 0; i < g_proto_cnt; i++) {
        if (g_protos[i].handle == handle && guid_eq(&g_protos[i].guid, g))
            return g_protos[i].iface;
    }
    return 0;
}

static void write_u16_str(uint64_t gpa, const char *s) {
    uint16_t *p = (uint16_t *)(g_ram + gpa);
    while (*s) *p++ = (uint16_t)(uint8_t)*s++;
    *p = 0;
}

/* Allocator backed by X64_ALLOC_BASE..X64_ALLOC_END (sorted hole-preserving segment table) */
static uint64_t g_alloc_cur = X64_ALLOC_BASE;
#include "uefi_optical.inc"
static uint64_t alloc_pages_internal(int type, uint32_t mem_type, uint64_t pages, uint64_t *addr_io) {
    return optical_allocate(type, mem_type, pages, addr_io);
}

static int describe_memory(XMemDesc *tmp){
    /* Emit compact non-overlapping descriptors covering 0..bm_low(g_ram_size) + high RAM */
    int n = 0;
    tmp[n++] = (XMemDesc){0, 0, 0x00000000ULL, 0, 0x030, 0xF}; /* Reserved 0..192 KiB (IVT, boot PT/GDT) */
    tmp[n++] = (XMemDesc){7, 0, 0x00030000ULL, 0, 0x060, 0xF}; /* Conventional 192..576 KiB (Win10 AP SIPI trampoline!) */
    tmp[n++] = (XMemDesc){0, 0, 0x00090000ULL, 0, 0x070, 0xF}; /* Reserved 576 KiB..1 MiB (stack, RSDP) */
    if (g_fw_end) {
        /* High-RAM UEFI firmware mode: 1..16 MiB is clean Conventional RAM (safe for legacy Linux 0x100000 load) */
        tmp[n++] = (XMemDesc){7, 0, 0x00100000ULL, 0, 0xF00, 0xF};
    } else {
        tmp[n++] = (XMemDesc){5, 0, 0x00100000ULL, 0, 0x001, 0x800000000000000FULL}; /* RT Code (stubs) */
        tmp[n++] = (XMemDesc){6, 0, 0x00101000ULL, 0, 0x013, 0x800000000000000FULL};
        tmp[n++] = (XMemDesc){10, 0, X64_ACPI_BASE + 0x4000, 0, 1, 0xF}; /* FACS NVS */
        tmp[n++] = (XMemDesc){6, 0, 0x00115000ULL, 0, 0x0EB, 0x800000000000000FULL}; /* RT Data (ACPI/ST/RT) */
        tmp[n++] = (XMemDesc){7, 0, 0x00200000ULL, 0, 0xE00, 0xF}; /* Conventional 2..16 MiB */
    }
    tmp[n++] = (XMemDesc){1, 0, 0x01000000ULL, 0, 0x1000, 0xF}; /* LoaderCode 16..32 MiB (bootx64.efi) */
    if (g_alloc_cur > X64_ALLOC_BASE) {
        tmp[n++] = (XMemDesc){2, 0, X64_ALLOC_BASE, 0, (g_alloc_cur - X64_ALLOC_BASE) >> 12, 0xF};
    }
    if (g_alloc_cur < X64_ALLOC_END) {
        tmp[n++] = (XMemDesc){7, 0, g_alloc_cur, 0, (X64_ALLOC_END - g_alloc_cur) >> 12, 0xF};
    }
    uint64_t tail = X64_ALLOC_END;
    if (g_fw_end) {
        tmp[n++] = (XMemDesc){5, 0, g_stub_base, 0, 0x001, 0x800000000000000FULL}; /* RT Code (stubs) */
        tmp[n++] = (XMemDesc){6, 0, g_stub_base + 0x1000ULL, 0, (acpi_base - (g_stub_base + 0x1000ULL)) >> 12, 0x800000000000000FULL};
        tmp[n++] = (XMemDesc){9, 0, acpi_base, 0, 4, 0xF}; /* ACPI Reclaim (DSDT/FADT/MADT/XSDT) */
        tmp[n++] = (XMemDesc){10, 0, acpi_base + 0x4000ULL, 0, 1, 0xF}; /* ACPI NVS (FACS) */
        tmp[n++] = (XMemDesc){9, 0, acpi_base + 0x5000ULL, 0, (g_data_base - (acpi_base + 0x5000ULL)) >> 12, 0xF};
        tmp[n++] = (XMemDesc){6, 0, g_data_base, 0, (g_fw_end - g_data_base) >> 12, 0x800000000000000FULL}; /* RT Data (ST/RT/Protocols) */
        tail = g_fw_end;
    } else if (acpi_base == tail) {
        tmp[n++] = (XMemDesc){9, 0, tail, 0, 4, 0xF};
        tmp[n++] = (XMemDesc){10, 0, tail + 0x4000, 0, 1, 0xF};
        tail += 0x5000;
    }
    if (bm_low(g_ram_size) > tail)
        tmp[n++] = (XMemDesc){0, 0, tail, 0, (bm_low(g_ram_size) - tail) >> 12, 0xF};
    if (bm_high(g_ram_size))
        tmp[n++] = (XMemDesc){7, 0, BM_HIGH_RAM_BASE, 0, bm_high(g_ram_size) >> 12, 0xF};
    return n;
}
static uint64_t build_memmap(uint64_t *size_io, uint64_t buf_gpa, uint64_t *key_out, uint64_t *dsz_out, uint32_t *dver_out) {
    static XMemDesc tmp[MAP_CAPACITY];
    int n = describe_memory(tmp);
    n = optical_map(tmp, n);
    uint64_t need = (uint64_t)n * sizeof(XMemDesc);
    if (dsz_out) *dsz_out = sizeof(XMemDesc);
    if (dver_out) *dver_out = 1;
    if (key_out) *key_out = g_map_key;
    if (!size_io || *size_io < need || !bm_span(buf_gpa,need,g_ram_size)) {
        if (size_io) *size_io = need;
        return XEFI_BUFFER_TOO_SMALL;
    }
    memcpy(g_ram + buf_gpa, tmp, (size_t)need);
    *size_io = need;
    return XEFI_SUCCESS;
}

static void normalize_u16_path(const uint16_t *in, char *out, size_t cap) {
    size_t j = 0;
    if (!in) { out[0] = 0; return; }
    for (size_t i = 0; in[i] && j + 1 < cap; i++) {
        char c = (char)(in[i] & 0xFF);
        if (c == '\\') c = '/';
        if (c >= 'A' && c <= 'Z') c = (char)(c + 32);
        if (j == 0 && c == '/') continue;
        if (j == 0 && c == '.' && in[i + 1] == '/') { i++; continue; }
        if (j == 0 && c == '.' && in[i + 1] == '\\') { i++; continue; }
        out[j++] = c;
    }
    while (j > 0 && out[j - 1] == '/') j--;
    out[j] = 0;
}

static int find_ram_file_exact(const char *norm, bool *is_dir) {
    size_t nl = strlen(norm);
    for (int i = 0; i < g_file_count; i++) {
        if (strcmp(g_files[i].path, norm) == 0) { *is_dir = false; return i; }
    }
    for (int i = 0; i < g_file_count; i++) {
        if (strncmp(g_files[i].path, norm, nl) == 0 && g_files[i].path[nl] == '/') {
            *is_dir = true;
            return -1;
        }
    }
    *is_dir = false;
    return -2;
}

static int find_ram_file(const char *norm, bool *is_dir) {
    if (!norm[0]) { *is_dir = true; return -1; }
    if (g_fs_prefix[0]) {
        size_t pl = strlen(g_fs_prefix);
        if (strncmp(norm, g_fs_prefix, pl) != 0) {
            char scoped[160];
            snprintf(scoped, sizeof scoped, "%s%s", g_fs_prefix, norm);
            return find_ram_file_exact(scoped, is_dir);
        }
    }
    return find_ram_file_exact(norm, is_dir);
}

static uint64_t alloc_file_handle(bool is_dir, int file_idx, const char *dir_path) {
    for (int i = 0; i < MAX_OPEN_FILES; i++) {
        if (!g_open_files[i].used) {
            g_open_files[i].used = true;
            g_open_files[i].is_dir = is_dir;
            g_open_files[i].file_idx = file_idx;
            g_open_files[i].dyn_fs_idx = -1;
            g_open_files[i].fat_clus = 0;
            g_open_files[i].fat_size = 0;
            g_open_files[i].fat_is_root = false;
            g_open_files[i].fat_name[0] = '\0';
            g_open_files[i].pos = 0;
            snprintf(g_open_files[i].dir_path, sizeof(g_open_files[i].dir_path), "%s", dir_path ? dir_path : "");
            if (!g_open_files[i].gpa) {
                g_open_files[i].gpa = data_alloc(128, 16);
                uint64_t *fp = (uint64_t *)(g_ram + g_open_files[i].gpa);
                fp[0] = 0x00010000ULL;
                fp[1] = stub_addr(SVC_FILE_OPEN);
                fp[2] = stub_addr(SVC_FILE_CLOSE);
                fp[3] = stub_addr(SVC_FILE_DELETE);
                fp[4] = stub_addr(SVC_FILE_READ);
                fp[5] = stub_addr(SVC_FILE_WRITE);
                fp[6] = stub_addr(SVC_FILE_GET_POS);
                fp[7] = stub_addr(SVC_FILE_SET_POS);
                fp[8] = stub_addr(SVC_FILE_GET_INFO);
                fp[9] = stub_addr(SVC_FILE_SET_INFO);
                fp[10] = stub_addr(SVC_FILE_FLUSH);
            }
            return g_open_files[i].gpa;
        }
    }
    return 0;
}

static OpenFile *lookup_open_file(uint64_t gpa) {
    for (int i = 0; i < MAX_OPEN_FILES; i++) {
        if (g_open_files[i].used && g_open_files[i].gpa == gpa) return &g_open_files[i];
    }
    return 0;
}

static bool load_pe32plus_x64(const uint8_t *data, uint64_t sz, uint64_t load_base,
                              uint64_t *entry_out, uint64_t *img_size_out) {
    if (!x64_header(data,sz)) return false;
    uint32_t pe_off = *(const uint32_t *)(data + 0x3C);
    if (pe_off + 0x100 > sz || memcmp(data + pe_off, "PE\0\0", 4) != 0) return false;
    uint16_t nsec = *(const uint16_t *)(data + pe_off + 6);
    uint16_t opt_sz = *(const uint16_t *)(data + pe_off + 20);
    const uint8_t *opt = data + pe_off + 24;
    if (*(const uint16_t *)opt != 0x020B) return false; /* PE32+ */
    uint32_t entry_rva = *(const uint32_t *)(opt + 16);
    uint64_t pref_base = *(const uint64_t *)(opt + 24);
    uint32_t img_size = *(const uint32_t *)(opt + 56);
    uint32_t hdr_size = *(const uint32_t *)(opt + 60);
    if (!bm_span(load_base, img_size, g_ram_size) || entry_rva >= img_size ||
        hdr_size > img_size || hdr_size > sz || opt_sz < 112 ||
        (uint64_t)pe_off+24+opt_sz+40ULL*nsec > sz) return false;
    memset(g_ram + load_base, 0, img_size);
    memcpy(g_ram + load_base, data, hdr_size < sz ? hdr_size : sz);
    const uint8_t *sec = opt + opt_sz;
    for (uint16_t i = 0; i < nsec; i++, sec += 40) {
        uint32_t vaddr = *(const uint32_t *)(sec + 12);
        uint32_t raw_sz = *(const uint32_t *)(sec + 16);
        uint32_t raw_off = *(const uint32_t *)(sec + 20);
        if (raw_sz && (uint64_t)raw_off + raw_sz <= sz && (uint64_t)vaddr + raw_sz <= img_size) {
            memcpy(g_ram + load_base + vaddr, data + raw_off, raw_sz);
        }
    }
    /* Apply base relocations if relocated */
    int64_t delta = (int64_t)(load_base - pref_base);
    uint32_t ndir = *(const uint32_t *)(opt + 108);
    if (delta != 0 && ndir > 5 && opt_sz >= 160) {
        uint32_t rel_rva = *(const uint32_t *)(opt + 112 + 5 * 8);
        uint32_t rel_sz  = *(const uint32_t *)(opt + 112 + 5 * 8 + 4);
        if ((uint64_t)rel_rva+rel_sz > img_size) return false;
        uint32_t pos = 0;
        while (pos + 8 <= rel_sz && rel_rva + pos + 8 <= img_size) {
            uint32_t page_rva = *(const uint32_t *)(g_ram + load_base + rel_rva + pos);
            uint32_t blk_sz   = *(const uint32_t *)(g_ram + load_base + rel_rva + pos + 4);
            if (blk_sz < 8 || blk_sz>rel_sz-pos) return false;
            for (uint32_t k = 8; k + 2 <= blk_sz; k += 2) {
                uint16_t ent = *(const uint16_t *)(g_ram + load_base + rel_rva + pos + k);
                uint16_t type = ent >> 12, off = ent & 0xFFF;
                if (type == 10 && (uint64_t)page_rva + off + 8 <= img_size) {
                    *(uint64_t *)(g_ram + load_base + page_rva + off) += (uint64_t)delta;
                } else if (type == 3 && (uint64_t)page_rva + off + 4 <= img_size) {
                    *(uint32_t *)(g_ram + load_base + page_rva + off) += (uint32_t)delta;
                }
            }
            pos += blk_sz;
        }
    }
    *entry_out = load_base + entry_rva;
    *img_size_out = img_size;
    return true;
}

extern uint64_t bm_engine_gva_to_gpa(uint64_t cr3, uint64_t va);
static uint8_t *rt_ptr(EngineCtx *ctx, uint64_t va) {
    if (!va) return 0;
    if (bm_span(va, 1, g_ram_size) && !g_ebs_done) return g_ram + va;
    uint64_t gpa = bm_engine_gva_to_gpa(ctx->cr3, va);
    if (gpa != ~0ULL && bm_span(gpa, 1, g_ram_size)) return g_ram + gpa;
    return 0;
}

static uint64_t arg_n(EngineCtx *ctx, int n) {
    if (n == 0) return ctx->x[1]; /* RCX */
    if (n == 1) return ctx->x[2]; /* RDX */
    if (n == 2) return ctx->x[8]; /* R8 */
    if (n == 3) return ctx->x[9]; /* R9 */
    uint64_t sp_va = ctx->x[4] + 0x28ULL + (uint64_t)(n - 4) * 8ULL;
    uint8_t *p = rt_ptr(ctx, sp_va);
    if (p) return *(const uint64_t *)p;
    return 0;
}

#include "uefi_edk2_protocols.inc"

void bm_uefi_x64_build_acpi_for_bios(uint8_t *ram,uint64_t size) {
    if (size<0x120000) return;
    g_ram=ram;
    g_ram_size=size;
    build_acpi20();
    // The legacy PCI root has a segment number and no parent slot.
    uint8_t *dsdt = ram + acpi_base;
    uint32_t len;
    memcpy(&len, dsdt + 4, sizeof len);
    uint8_t *aml = dsdt + 36;
    // The shared AML template has two-byte Scope and PCI0 package lengths.
    // XP must enumerate PS/2 IRQ resources after the PCI bus is available.
    const uint8_t isa[] = {
        0x5b, 0x82, 0x4c, 0x06, 'I', 'S', 'A', '0',  // Device (ISA0)
        0x08, '_', 'A', 'D', 'R', 0x0c, 0, 0, 1, 0   // 00:01.0
    };
    enum { SCOPE_LEN = 27, PCI_LEN = 35, PS2_START = 306, PS2_SIZE = 92 };
    uint8_t *adr = memmem(aml, PS2_START, "_ADR", 4);
    if (adr) memcpy(adr, "_SEG", 4);
    memmove(aml + PS2_START + sizeof isa, aml + PS2_START, len - 36 - PS2_START);
    memcpy(aml + PS2_START, isa, sizeof isa);
    len += sizeof isa;
    const unsigned offsets[] = {SCOPE_LEN, PCI_LEN};
    for (unsigned j = 0; j < 2; ++j) {
        unsigned i = offsets[j];
        unsigned size = PS2_START + PS2_SIZE + sizeof isa - i;
        aml[i] = 0x40 | (size & 15);
        aml[i + 1] = size >> 4;
    }
    // Include the PS/2 ports in the PCI parent I/O windows now that
    // the controller is a child of ISA0. Range 0x61..63 becomes 0x60..64.
    static const uint8_t io[] = {0x88,13,0,1,12,3,0,0,0x61,0,0x63,0,0,0,3,0};
    uint8_t *ports = memmem(aml, PS2_START, io, sizeof io);
    if (ports) {
        ports[8] = 0x60;
        ports[10] = 0x64;
        ports[14] = 5;
    }
    uint8_t *fadt = ram + acpi_base + 0x1000;
    fadt[109] |= 1; // Legacy devices on the ISA bus
    acpi_fix_cksum(fadt, 276);
    // Static interrupt routes are the same in PIC and APIC mode.
    const uint8_t pic[] = {0x14, 0x06, '_', 'P', 'I', 'C', 1};
    memcpy(dsdt + len, pic, sizeof pic);
    len += sizeof pic;
    memcpy(dsdt + 4, &len, sizeof len);
    acpi_fix_cksum(dsdt, len);
    // Legacy NT loaders also walk the 32-bit root table.
    uint32_t addr = acpi_base + 0x3100;
    uint8_t *root = ram + addr, *rsdp = ram + X64_RSDP_GPA;
    memcpy(root, ram + acpi_base + 0x3000, 36);
    root[0] = 'R';
    root[4] = 44;
    uint32_t entries[] = {acpi_base + 0x1000, acpi_base + 0x2000};
    memcpy(root + 36, entries, sizeof entries);
    acpi_fix_cksum(root, 44);
    memcpy(rsdp + 16, &addr, 4);
    rsdp[8] = 0;
    for (int i = 0; i < 20; ++i)
        if (i != 8) rsdp[8] -= rsdp[i];
}

bool bm_uefi_x64_init(uint8_t *guest_ram, uint64_t guest_ram_size,
                      uint64_t fb_gpa, uint32_t fb_w, uint32_t fb_h, uint32_t fb_pitch, uint32_t fb_fmt,
                      const BmRamFile *files, int file_count,
                      uint8_t *raw_disk, uint64_t raw_disk_size,
                      uint64_t *entry_rip_out, uint64_t *img_handle_out, uint64_t *sys_table_out) {
    picker_choice = FW_NATIVE;
    picker_optical = false;
    picker_efi_shell = false;
    g_ram = guest_ram;
    g_ram_size = guest_ram_size;
    g_fb_gpa = fb_gpa;
    g_fb_w = fb_w; g_fb_h = fb_h; g_fb_pitch = fb_pitch; g_fb_fmt = fb_fmt;
    g_files = files;
    g_file_count = file_count;
    g_raw_disk = raw_disk;
    g_raw_disk_size = raw_disk_size;
    g_part_lba_start = 0;
    g_part_lba_count = raw_disk_size / 512ULL;
    g_blk_reads = 0;
    {
        uint64_t low_lim = X64_LOW_LIMIT;
        if (low_lim >= 0x04000000ULL) {
            /* Reserve top 256 KiB of low RAM (< 4 GiB) for UEFI stubs, ACPI tables, and RT data
             * so legacy Linux bzImage / GRUB 1.99 loaders at 0x100000 never overwrite them,
             * while preserving maximum contiguous RAM for huge WinPE boot.wim ramdisks. */
            uint64_t fw_base = (low_lim - 0x00040000ULL) & ~0xFFFFULL;
            g_stub_base = fw_base;
            acpi_base   = fw_base + 0x00010000ULL;
            g_data_base = fw_base + 0x00020000ULL;
            g_fw_end    = low_lim;
        } else {
            g_stub_base = X64_STUB_BASE;
            acpi_base   = X64_ACPI_BASE;
            g_data_base = X64_DATA_BASE;
            g_fw_end    = 0;
        }
    }
    g_data_cur = g_data_base;
    g_alloc_cur = X64_ALLOC_BASE;
    g_proto_cnt = 0;
    g_seg_cnt = 0;
    uefi_pool_reset();
    optical_boot = false;
    g_fs_prefix[0] = 0;
    g_key_toggle_state = 0;
    g_uefi_kh = g_uefi_kt = 0;
    memset(g_open_files, 0, sizeof(g_open_files));
    memset(g_vars, 0, sizeof(g_vars));
    memset(g_key_notifies, 0, sizeof(g_key_notifies));
    memset(g_uefi_timers, 0, sizeof(g_uefi_timers));
    memset(g_children, 0, sizeof(g_children));
    g_img_depth = 0;
    g_rt_vmap_cnt = 0;
    hii_reset_all();
    coro_reset_all();
    dyn_fs_reset_all();

    g_tpl=4; g_map_key=1; g_call_count=0;
    g_image_exited=false;
    g_ebs_done = false;
    nv_bank = 0;
    int load_status = nv_load();
    nv_readonly = load_status && load_status != ENOENT;
    if (nv_readonly)
        fprintf(stderr, "[UEFI-NVRAM] load failed errno=%d\n", load_status);
    uint64_t supported = 1, zero = 0;
    put_global(u"OsIndicationsSupported", &supported, 8, 6);
    put_global(u"BootOptionSupport", &supported, 4, 6);
    put_global(u"SecureBoot", &zero, 1, 6);
    put_global(u"SetupMode", &zero, 1, 6);
    put_global(u"BootCurrent", &zero, 2, 6);

    /* Probe outer efivarfs and consume one-shot private ChimeraOsIndications flag */
    bool force_menu = false;
    {
        int efiv_st = efivar_dir_state();
        uint64_t inner_os_ind = 0;
        g_outer_os_ind_supp = 0;
        (void)efivar_read_u64(EFIVAR_OUTER_OS_IND_SUPP, &g_outer_os_ind_supp, NULL);
        (void)efivar_read_u64(EFIVAR_INNER_OS_IND, &inner_os_ind, NULL);
#ifdef __linux__
        fprintf(stderr, "[UEFI-NVRAM] efivars=%d outer_os_ind_supp=0x%llx inner_os_ind=0x%llx\n",
                efiv_st, (unsigned long long)g_outer_os_ind_supp, (unsigned long long)inner_os_ind);
#else
        (void)efiv_st;
#endif
        EfiVar *os = global_var(u"OsIndications");
        if (os && os->size == 8) {
            memcpy(&inner_os_ind, os->data, 8);
            if (inner_os_ind & 1) {
                uint64_t remaining = inner_os_ind & ~1ULL;
                put_global(u"OsIndications", &remaining, 8, os->attr);
            }
        }
        if (inner_os_ind & EFI_OS_IND_BOOT_TO_FW_UI) {
            if (!os) efivar_delete(EFIVAR_INNER_OS_IND, NULL);
            fb_console_puts("[UEFI-NVRAM] ChimeraOsIndications consumed -> forcing inner UEFI Boot Menu\n");
            force_menu = true;
        }
        /* Windows reads the variable before requesting a firmware reboot.
         * Seed it only after consuming the legacy one-shot flag. */
        if (!os)
            put_global(u"OsIndications", &zero, 8, 7);
    }

    g_fw_tables_emitted = false;
    if (returned && !g_raw_disk) {
        linux_picker_poll(true);
        g_file_count = picker_files();
    }
    scan_cards();
    int selection = retry_selection;
    retry_selection = -1;
    if (selection < 0) selection = run_uefi_boot_menu(force_menu);
    if (selection == SELECTION_DIRECT_OVMF || selection == SELECTION_DIRECT_SEABIOS) {
        picker_choice = (selection == SELECTION_DIRECT_OVMF) ? FW_OVMF : FW_SEABIOS;
        return true;
    }
    if (selection == SELECTION_EDK2_SHELL && !picker_force_native && fw_image_available("ovmf_code.fd")) {
        picker_choice = FW_OVMF;
        picker_efi_shell = true;
        picker_optical = false;
        fprintf(stderr, "[UEFI-BOOT] routing EFI Shell -> EDK2 OVMF Internal Shell\n");
        return true;
    }
    bool edk2_shell_boot = (selection == SELECTION_EDK2_SHELL && g_edk2_shell_buf && g_edk2_shell_sz >= 0x100);
    if (!edk2_shell_boot && (selection < 0 || selection >= card_count)) return false;
    BootCard shell_card = {.id = -1, .file = -1, .label = "EDK2 UEFI Shell", .path = "\\EFI\\BOOT\\Shell.efi"};
    BootCard *chosen = edk2_shell_boot ? &shell_card : &cards[selection];
    if (chosen->firmware != FW_NATIVE) {
        picker_choice = chosen->firmware;
        return true; /* VMM consumes this before using any EFI output */
    }
    if (chosen->extra_disk > 0) {
        int ed_idx = chosen->extra_disk - 1;
        const LinuxExtraDisk *ed = linux_extra_disk_get(ed_idx);
        if (!ed || !linux_disk_select_extra(ed_idx)) {
            fb_console_puts("[UEFI-X64] ERROR: failed to select extra/USB boot disk\n");
            return false;
        }
        disk_sectors = ed->bytes / 512ULL;
        g_raw_disk_size = ed->bytes;
        is_gpt = ed->esp_is_gpt;
        part_num = ed->esp_part_num ? ed->esp_part_num : 1;
        g_part_lba_start = ed->esp_lba_start;
        g_part_lba_count = ed->esp_lba_count ? ed->esp_lba_count : disk_sectors;
        memcpy(part_guid, ed->esp_guid, 16);
        if (!chosen->drive)
            snprintf(g_fs_prefix, sizeof g_fs_prefix, "disk%d/", ed_idx);
    }
    if (!edk2_shell_boot && !picker_force_native) {
        if (chosen->drive && fw_image_available("seabios.bin")) {
            picker_optical = (chosen->drive == 224);
            picker_choice = FW_SEABIOS;
            fprintf(stderr, "[UEFI-BOOT] routing Legacy BIOS '%s' (drive=0x%x optical=%d) -> SeaBIOS\n",
                    chosen->label, chosen->drive, picker_optical ? 1 : 0);
            return true;
        }
        if (!chosen->drive && fw_image_available("ovmf_code.fd")) {
            picker_optical = (chosen->file >= 0 && !strncmp(g_files[chosen->file].path, "cdrom/", 6));
            picker_choice = FW_OVMF;
            fprintf(stderr, "[UEFI-BOOT] routing UEFI '%s' (path=%s optical=%d) -> EDK2 OVMF\n",
                    chosen->label, chosen->path, picker_optical ? 1 : 0);
            return true;
        }
    }
    if (g_prep_wait_fn) g_prep_wait_fn();
    if (!edk2_shell_boot) last_selection = selection;
    bios_drive=chosen->drive;
    if (bios_drive) {
        g_fw_end = 0;
        g_stub_base = X64_STUB_BASE;
        g_data_base = X64_DATA_BASE;
        acpi_base = (bios_drive == 224 && g_ram_size >= X64_LOW_LIMIT + 0x5000)
                        ? X64_LOW_LIMIT : X64_ACPI_BASE;
        build_acpi20();
        g_ebs_done = true;
        return true;
    }
    ensure_fw_tables_ready();
    const uint8_t *pe_data = NULL;
    uint64_t pe_size = 0;
    const char *boot_win = chosen->path;
    const char *boot_rel = "shellx64.efi";
    if (edk2_shell_boot) {
        pe_data = g_edk2_shell_buf;
        pe_size = g_edk2_shell_sz;
    } else {
        int boot_idx = chosen->file;
        boot_rel = g_files[boot_idx].path;
        pe_data = g_files[boot_idx].data;
        pe_size = g_files[boot_idx].size;
    }
    uint16_t current = chosen->id;
    put_global(u"BootCurrent", &current, chosen->id < 0 ? 0 : 2, 6);
    fprintf(stderr, "[UEFI-BOOT] BootCurrent=%04X path=%s options=%u\n", current, boot_win, chosen->len);
    fb_console_puts("[UEFI-X64] Loading "); fb_console_puts(boot_rel); fb_console_putc('\n');
    uint64_t entry_rip = 0, img_sz = 0;
    if (!load_pe32plus_x64(pe_data, pe_size, X64_IMAGE_BASE, &entry_rip, &img_sz)) {
        fb_console_puts("[UEFI-X64] ERROR: failed to load PE32+ boot image\n");
        return false;
    }

    /* Firmware vendor string & boot file path */
    uint64_t vendor_gpa = data_alloc(64, 8);
    write_u16_str(vendor_gpa, "ChimeraVM-BM");

    /* H_DISK DevicePath: ACPI(PNP0A03,0) / PCI(0x1F,2) / Sata(0,0xFFFF,0) / End */
    uint64_t disk_dp_gpa = data_alloc(64, 8);
    uint8_t *ddp = g_ram + disk_dp_gpa;
    ddp[0] = 2; ddp[1] = 1; ddp[2] = 12; ddp[3] = 0;
    *(uint32_t *)(ddp + 4) = 0x0A0341D0U; *(uint32_t *)(ddp + 8) = 0;
    ddp[12] = 1; ddp[13] = 1; ddp[14] = 6; ddp[15] = 0;
    ddp[16] = (g_ahci_boot_port >= 0) ? 0 : 2;
    ddp[17] = (g_ahci_boot_port >= 0) ? 2 : 0x1F;
    ddp[18] = 3; ddp[19] = 18; ddp[20] = 10; ddp[21] = 0;
    *(uint16_t *)(ddp + 22) = (g_ahci_boot_port >= 0) ? 1 : 0;
    *(uint16_t *)(ddp + 24) = 0xFFFF; *(uint16_t *)(ddp + 26) = 0;
    ddp[28] = 0x7F; ddp[29] = 0xFF; ddp[30] = 4; ddp[31] = 0;

    /* H_FS DevicePath: same prefix + HD(part_num, GPT/MBR, ...) + End */
    g_dp_gpa = data_alloc(96, 8);
    uint8_t *dp = g_ram + g_dp_gpa;
    memcpy(dp, ddp, 28);
    uint8_t *hd = dp + 28;
    hd[0] = 4; hd[1] = 1; hd[2] = 42; hd[3] = 0;
    *(uint32_t *)(hd + 4) = part_num;
    *(uint64_t *)(hd + 8) = g_part_lba_start;
    *(uint64_t *)(hd + 16) = g_part_lba_count;
    if (is_gpt) {
        memcpy(hd + 24, part_guid, 16);
        hd[40] = 2; hd[41] = 2;
    } else {
        *(uint32_t *)(hd + 24) = 0x12345678U;
        hd[40] = 1; hd[41] = 1;
    }
    hd[42] = 0x7F; hd[43] = 0xFF; hd[44] = 4; hd[45] = 0;

    optical_boot = !strncmp(boot_rel, "cdrom/", 6);
    if (optical_boot) {
        if (!g_fw_end && g_ram_size >= X64_ALLOC_END + 0x5000) {
            acpi_base = X64_ALLOC_END;
            build_acpi20();
        }
        /* The optical filesystem lives on the whole medium, not the HDD ESP. */
        memcpy(dp, ddp, 32);
        dp[22] = 2;
    }

    /* H_GOP DevicePath: ACPI(PNP0A03,0) / PCI(0x10,0) / End */
    uint64_t gop_dp_gpa = data_alloc(32, 8);
    uint8_t *gdp = g_ram + gop_dp_gpa;
    memcpy(gdp, ddp, 12);
    gdp[12] = 1; gdp[13] = 1; gdp[14] = 6; gdp[15] = 0; gdp[16] = 0; gdp[17] = 0x10;
    gdp[18] = 0x7F; gdp[19] = 0xFF; gdp[20] = 4; gdp[21] = 0;

    /* BlockIO & DiskIO for H_DISK and H_FS */
    uint64_t disk_media_gpa = data_alloc(32, 8);
    *(uint32_t *)(g_ram + disk_media_gpa + 0x00) = 1;
    g_ram[disk_media_gpa + 0x05] = 1; /* MediaPresent */
    g_ram[disk_media_gpa + 0x06] = 0; /* LogicalPartition = 0 */
    g_ram[disk_media_gpa + 0x07] = (g_ahci_boot_port >= 0) ? 0 : 1; /* ReadOnly */
    *(uint32_t *)(g_ram + disk_media_gpa + 0x0C) = 512;
    *(uint32_t *)(g_ram + disk_media_gpa + 0x10) = 1;
    *(uint64_t *)(g_ram + disk_media_gpa + 0x18) = disk_sectors ? disk_sectors - 1 : 0;
    g_blk_disk_gpa = data_alloc(48, 8);
    uint64_t *bd = (uint64_t *)(g_ram + g_blk_disk_gpa);
    bd[0] = 0x00010000ULL; bd[1] = disk_media_gpa;
    bd[2] = stub_addr(SVC_BLK_RESET); bd[3] = stub_addr(SVC_BLK_READ);
    bd[4] = stub_addr(SVC_BLK_WRITE); bd[5] = stub_addr(SVC_BLK_FLUSH);

    uint64_t part_media_gpa = data_alloc(32, 8);
    *(uint32_t *)(g_ram + part_media_gpa + 0x00) = 1;
    g_ram[part_media_gpa + 0x05] = 1;
    g_ram[part_media_gpa + 0x06] = 1; /* LogicalPartition = 1 */
    g_ram[part_media_gpa + 0x07] = (g_ahci_boot_port >= 0) ? 0 : 1;
    *(uint32_t *)(g_ram + part_media_gpa + 0x0C) = 512;
    *(uint32_t *)(g_ram + part_media_gpa + 0x10) = 1;
    *(uint64_t *)(g_ram + part_media_gpa + 0x18) = g_part_lba_count ? g_part_lba_count - 1 : 0;
    if (optical_boot) {
        uint8_t *media = g_ram + part_media_gpa;
        media[4] = media[7] = 1;
        media[6] = 0;
        *(uint32_t *)(media + 12) = 2048;
        uint64_t blocks = bm_host_ahci_port_sectors(2);
        *(uint64_t *)(media + 24) = blocks ? blocks - 1 : 0;
    }
    g_blk_part_gpa = data_alloc(48, 8);
    uint64_t *bp = (uint64_t *)(g_ram + g_blk_part_gpa);
    bp[0] = 0x00010000ULL; bp[1] = part_media_gpa;
    bp[2] = stub_addr(SVC_BLK_RESET); bp[3] = stub_addr(SVC_BLK_READ);
    bp[4] = stub_addr(SVC_BLK_WRITE); bp[5] = stub_addr(SVC_BLK_FLUSH);

    g_dsk_disk_gpa = data_alloc(24, 8);
    uint64_t *ddi = (uint64_t *)(g_ram + g_dsk_disk_gpa);
    ddi[0] = 0x00010000ULL; ddi[1] = stub_addr(SVC_DISK_READ); ddi[2] = stub_addr(SVC_DISK_WRITE);
    g_dsk_part_gpa = data_alloc(24, 8);
    uint64_t *pdi = (uint64_t *)(g_ram + g_dsk_part_gpa);
    pdi[0] = 0x00010000ULL; pdi[1] = stub_addr(SVC_DISK_READ); pdi[2] = stub_addr(SVC_DISK_WRITE);

    /* FilePath for LoadedImage: FilePathMedia(4,4) boot_win + End */
    uint64_t img_fp_gpa = data_alloc(8 + (strlen(boot_win) + 1) * 2, 8);
    uint8_t *ifp = g_ram + img_fp_gpa;
    const char *bpath = boot_win;
    size_t bplen = strlen(bpath) + 1;
    uint16_t node_len = (uint16_t)(4 + bplen * 2);
    ifp[0] = 4; ifp[1] = 4;
    *(uint16_t *)(ifp + 2) = node_len;
    write_u16_str(img_fp_gpa + 4, bpath);
    ifp[node_len] = 0x7F; ifp[node_len + 1] = 0xFF; ifp[node_len + 2] = 4; ifp[node_len + 3] = 0;

    /* SimpleTextOut (always GOP-backed so GRUB/Ventoy Text Mode & tools render visibly) */
    uint64_t out_mode_gpa = data_alloc(32, 8);
    con_init(out_mode_gpa, true, edk2_shell_boot);
    g_conout_gpa = data_alloc(80, 8);
    uint64_t *co = (uint64_t *)(g_ram + g_conout_gpa);
    for (int i = 0; i < 9; i++) co[i] = stub_addr(SVC_OUT_RESET + (uint32_t)i);
    co[9] = out_mode_gpa;

    /* SimpleTextIn & SimpleTextInEx */
    g_conin_gpa = data_alloc(32, 8);
    uint64_t *ci = (uint64_t *)(g_ram + g_conin_gpa);
    ci[0] = stub_addr(SVC_IN_RESET);
    ci[1] = stub_addr(SVC_IN_READ);
    ci[2] = EV_WAIT_KEY; /* WaitForKey event token */

    g_conin_ex_gpa = data_alloc(48, 8);
    uint64_t *cie = (uint64_t *)(g_ram + g_conin_ex_gpa);
    cie[0] = stub_addr(SVC_INEX_RESET);
    cie[1] = stub_addr(SVC_INEX_READ);
    cie[2] = EV_WAIT_KEY_EX; /* WaitForKeyEx event token */
    cie[3] = stub_addr(SVC_INEX_SET_STATE);
    cie[4] = stub_addr(SVC_INEX_REG_NOTIFY);
    cie[5] = stub_addr(SVC_INEX_UNREG_NOTIFY);

    /* GOP */
    uint64_t gop_info_gpa = data_alloc(64, 8);
    uint32_t *gi = (uint32_t *)(g_ram + gop_info_gpa);
    gi[0] = 0; /* Version */
    gi[1] = g_fb_w; gi[2] = g_fb_h;
    gi[3] = g_fb_fmt; /* 1 = BGRX */
    gi[8] = g_fb_pitch;
    uint64_t gop_mode_gpa = data_alloc(48, 8);
    *(uint32_t *)(g_ram + gop_mode_gpa + 0) = 1;
    *(uint32_t *)(g_ram + gop_mode_gpa + 4) = 0;
    *(uint64_t *)(g_ram + gop_mode_gpa + 8) = gop_info_gpa;
    *(uint64_t *)(g_ram + gop_mode_gpa + 16) = 36;
    *(uint64_t *)(g_ram + gop_mode_gpa + 24) = g_fb_gpa;
    *(uint64_t *)(g_ram + gop_mode_gpa + 32) = (uint64_t)g_fb_pitch * g_fb_h * 4ULL;
    g_gop_gpa = data_alloc(32, 8);
    uint64_t *gp = (uint64_t *)(g_ram + g_gop_gpa);
    gp[0] = stub_addr(SVC_GOP_QUERY);
    gp[1] = stub_addr(SVC_GOP_SET);
    gp[2] = stub_addr(SVC_GOP_BLT);
    gp[3] = gop_mode_gpa;

    /* SimpleFileSystem */
    g_fs_gpa = data_alloc(16, 8);
    ((uint64_t *)(g_ram + g_fs_gpa))[0] = 0x00010000ULL;
    ((uint64_t *)(g_ram + g_fs_gpa))[1] = stub_addr(SVC_FS_OPEN_VOL);

    /* Boot Services (0x178 bytes) */
    g_bs_gpa = data_alloc(0x180, 16);
    XHdr *bsh = (XHdr *)(g_ram + g_bs_gpa);
    bsh->sig = 0x56524553544f4f42ULL; bsh->rev = 0x00020046; bsh->hdr_sz = 0x178;
    uint64_t *bs = (uint64_t *)(g_ram + g_bs_gpa + 24);
    for (int i = 0; i < 44; i++) bs[i] = stub_addr(SVC_BS_RAISE_TPL + (uint32_t)i);
    bs[17] = 0; /* Reserved @ offset 0xA0 */
    bsh->crc32 = crc32_ieee(bsh, bsh->hdr_sz);

    /* Runtime Services (0x88 bytes) */
    g_rt_gpa = data_alloc(0x90, 16);
    XHdr *rth = (XHdr *)(g_ram + g_rt_gpa);
    rth->sig = 0x56524553544e5552ULL; rth->rev = 0x00020046; rth->hdr_sz = 0x88;
    uint64_t *rt = (uint64_t *)(g_ram + g_rt_gpa + 24);
    for (int i = 0; i < 14; i++) rt[i] = stub_addr(SVC_RT_GET_TIME + (uint32_t)i);
    rth->crc32 = crc32_ieee(rth, rth->hdr_sz);

    /* Configuration Table (pre-allocate MAX_CFG_TABLES slots; entry 0: ACPI 2.0) */
    g_cfg_gpa = data_alloc(MAX_CFG_TABLES * 24ULL, 8);
    g_cfg_cnt = 1;
    memcpy(g_ram + g_cfg_gpa, &G_ACPI20, 16);
    *(uint64_t *)(g_ram + g_cfg_gpa + 16) = X64_RSDP_GPA;

    /* System Table (0x78 bytes) */
    g_st_gpa = data_alloc(0x80, 16);
    XHdr *sth = (XHdr *)(g_ram + g_st_gpa);
    sth->sig = 0x5453595320494249ULL; sth->rev = 0x00020046; sth->hdr_sz = 0x78;
    uint64_t *st = (uint64_t *)(g_ram + g_st_gpa);
    st[3] = vendor_gpa;
    *(uint32_t *)(g_ram + g_st_gpa + 0x20) = 0x00010000;
    st[5] = H_CONIN;  st[6] = g_conin_gpa;
    st[7] = H_CONOUT; st[8] = g_conout_gpa;
    st[9] = H_CONOUT; st[10] = g_conout_gpa;
    st[11] = g_rt_gpa;
    st[12] = g_bs_gpa;
    st[13] = g_cfg_cnt;
    st[14] = g_cfg_gpa;
    sth->crc32 = crc32_ieee(sth, sth->hdr_sz);

    /* LoadedImage */
    g_li_gpa = data_alloc(0x60, 16);
    if (chosen->len) {
        uint64_t options = data_alloc(chosen->len, 8);
        memcpy(g_ram + options, chosen->opts, chosen->len);
        *(uint32_t *)(g_ram + g_li_gpa + 0x30) = chosen->len;
        *(uint64_t *)(g_ram + g_li_gpa + 0x38) = options;
    }
    *(uint32_t *)(g_ram + g_li_gpa + 0x00) = 0x1000;
    *(uint64_t *)(g_ram + g_li_gpa + 0x08) = 0;
    *(uint64_t *)(g_ram + g_li_gpa + 0x10) = g_st_gpa;
    *(uint64_t *)(g_ram + g_li_gpa + 0x18) = H_FS;
    *(uint64_t *)(g_ram + g_li_gpa + 0x20) = img_fp_gpa;
    *(uint64_t *)(g_ram + g_li_gpa + 0x40) = X64_IMAGE_BASE;
    *(uint64_t *)(g_ram + g_li_gpa + 0x48) = img_sz;
    *(uint32_t *)(g_ram + g_li_gpa + 0x50) = 1; /* EfiLoaderCode */
    *(uint32_t *)(g_ram + g_li_gpa + 0x54) = 2; /* EfiLoaderData */
    *(uint64_t *)(g_ram + g_li_gpa + 0x58) = stub_addr(SVC_IMG_UNLOAD);

    /* Register initial handles & protocols */
    register_proto(H_IMAGE,  &G_LOADED_IMAGE,    g_li_gpa);
    register_proto(H_IMAGE,  &G_LOADED_IMAGE_DP, img_fp_gpa);
    register_proto(H_IMAGE,  &G_DEVICE_PATH,     img_fp_gpa);
    register_proto(H_DISK,   &G_BLOCK_IO,     g_blk_disk_gpa);
    register_proto(H_DISK,   &G_DISK_IO,      g_dsk_disk_gpa);
    register_proto(H_DISK,   &G_DEVICE_PATH,  disk_dp_gpa);
    register_proto(H_FS,     &G_SIMPLE_FS,    g_fs_gpa);
    register_proto(H_FS,     &G_BLOCK_IO,     g_blk_part_gpa);
    if (!optical_boot) register_proto(H_FS,     &G_DISK_IO,      g_dsk_part_gpa);
    register_proto(H_FS,     &G_DEVICE_PATH,  g_dp_gpa);
    register_proto(H_GOP,    &G_GOP,          g_gop_gpa);
    register_proto(H_GOP,    &G_DEVICE_PATH,  gop_dp_gpa);
    register_proto(H_CONOUT, &G_TEXT_OUT,     g_conout_gpa);
    register_proto(H_CONIN,  &G_TEXT_IN,      g_conin_gpa);
    register_proto(H_CONIN,  &G_TEXT_IN_EX,   g_conin_ex_gpa);
    register_edk2_shell_protocols();

    *entry_rip_out = entry_rip;
    *img_handle_out = H_IMAGE;
    *sys_table_out = g_st_gpa;

    fb_console_puts("[UEFI-X64] Loaded bootx64.efi @ "); fb_console_put_hex(X64_IMAGE_BASE);
    fb_console_puts(" entry="); fb_console_put_hex(entry_rip);
    fb_console_puts(" sz="); fb_console_put_dec(img_sz >> 10); fb_console_puts(" KB\n");
    return true;
}

static void log_guid(const XGuid *g) {
    if (!g) { fb_console_puts("null"); return; }
    fb_console_put_hex(g->d1);
    fb_console_putc('-'); fb_console_put_hex(g->d2);
    fb_console_putc('-'); fb_console_put_hex(g->d3);
}

#include "uefi_runtime.inc"

void bm_uefi_x64_call(EngineCtx *ctx, uint32_t id) {
    g_svc_hist[g_call_count % 12] = id;
    g_call_count++;
    g_last_svc = id;
    uint64_t a0 = arg_n(ctx, 0), a1 = arg_n(ctx, 1), a2 = arg_n(ctx, 2), a3 = arg_n(ctx, 3);
    uint64_t ret = XEFI_UNSUPPORTED;

    switch (id) {
    case SVC_BS_RAISE_TPL: ret = g_tpl; g_tpl = a0; break;
    case SVC_BS_RESTORE_TPL: g_tpl = a0; ret = XEFI_SUCCESS; break;
    case SVC_BS_ALLOC_PAGES: {
        uint64_t *mem = a3 && bm_span(a3, 8, g_ram_size) ? (uint64_t *)(g_ram + a3) : 0;
        uint64_t req_in = mem ? *mem : 0;
        ret = mem ? alloc_pages_internal((int)a0, (uint32_t)a1, a2, mem) : XEFI_INVALID_PARAMETER;
        if (g_call_count < 35) {
            fb_console_puts("  [AP] t="); fb_console_put_dec(a0);
            fb_console_puts(" mt="); fb_console_put_dec(a1);
            fb_console_puts(" pgs="); fb_console_put_hex(a2);
            fb_console_puts(" in="); fb_console_put_hex(req_in);
            fb_console_puts(" out="); fb_console_put_hex(mem ? *mem : 0);
            fb_console_putc('\n');
        }
        break;
    }
    case SVC_BS_FREE_PAGES: {
        ret = a1 ? optical_release(a0, a1) : XEFI_INVALID_PARAMETER;
        break;
    }
    case SVC_BS_GET_MEM_MAP: {
        uint64_t *msz = a0 && bm_span(a0, 8, g_ram_size) ? (uint64_t *)(g_ram + a0) : 0;
        uint64_t *mk  = a2 && bm_span(a2, 8, g_ram_size) ? (uint64_t *)(g_ram + a2) : 0;
        uint64_t *dsz = a3 && bm_span(a3, 8, g_ram_size) ? (uint64_t *)(g_ram + a3) : 0;
        uint64_t a4 = arg_n(ctx, 4);
        uint32_t *dv  = a4 && bm_span(a4, 4, g_ram_size) ? (uint32_t *)(g_ram + a4) : 0;
        ret = build_memmap(msz, a1, mk, dsz, dv);
        break;
    }
    case SVC_BS_ALLOC_POOL: {
        if (!a2 || !bm_span(a2, 8, g_ram_size)) { ret = XEFI_INVALID_PARAMETER; break; }
        uint64_t addr = uefi_pool_alloc_typed((uint32_t)a0, a1);
        if (addr) { *(uint64_t *)(g_ram + a2) = addr; ret = XEFI_SUCCESS; }
        else ret = XEFI_OUT_OF_RESOURCES;
        break;
    }
    case SVC_BS_FREE_POOL: {
        ret = uefi_pool_free(a0);
        break;
    }

    case SVC_BS_CREATE_EVENT:
    case SVC_BS_CREATE_EVENT_EX: {
        uint64_t ev_out = (id == SVC_BS_CREATE_EVENT) ? arg_n(ctx, 4) : arg_n(ctx, 5);
        uint64_t tok = 0x2010ULL + g_call_count;
        if (a0 & 0x80000000U /* EVT_TIMER */) {
            for (int i = 0; i < MAX_UEFI_TIMERS; i++) {
                if (!g_uefi_timers[i].used) {
                    g_uefi_timers[i].used = true;
                    g_uefi_timers[i].active = false;
                    g_uefi_timers[i].periodic = false;
                    g_uefi_timers[i].handle = tok;
                    g_uefi_timers[i].deadline_ns = 0;
                    g_uefi_timers[i].period_ns = 0;
                    break;
                }
            }
        }
        if (ev_out && bm_span(ev_out, 8, g_ram_size)) *(uint64_t *)(g_ram + ev_out) = tok;
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_BS_SET_TIMER: {
        for (int i = 0; i < MAX_UEFI_TIMERS; i++) {
            if (g_uefi_timers[i].used && g_uefi_timers[i].handle == a0) {
                if (a1 == 0 /* TimerCancel */) {
                    g_uefi_timers[i].active = false;
                    g_uefi_timers[i].periodic = false;
                    g_uefi_timers[i].period_ns = 0;
                } else if (a1 == 1 /* TimerPeriodic */) {
                    uint64_t per = a2 ? (a2 * 100ULL) : 10000000ULL;
                    g_uefi_timers[i].active = true;
                    g_uefi_timers[i].periodic = true;
                    g_uefi_timers[i].period_ns = per;
                    g_uefi_timers[i].deadline_ns = uefi_now_ns() + per;
                } else { /* TimerRelative (2) */
                    g_uefi_timers[i].active = true;
                    g_uefi_timers[i].periodic = false;
                    g_uefi_timers[i].period_ns = 0;
                    g_uefi_timers[i].deadline_ns = uefi_now_ns() + a2 * 100ULL;
                }
                break;
            }
        }
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_BS_SIGNAL_EVENT:
        ret = XEFI_SUCCESS; break;
    case SVC_BS_CLOSE_EVENT:
        for (int i = 0; i < MAX_UEFI_TIMERS; i++) {
            if (g_uefi_timers[i].used && g_uefi_timers[i].handle == a0) {
                g_uefi_timers[i].used = false;
                g_uefi_timers[i].active = false;
                g_uefi_timers[i].periodic = false;
                g_uefi_timers[i].period_ns = 0;
                break;
            }
        }
        ret = XEFI_SUCCESS; break;
    case SVC_BS_CHECK_EVENT: {
        if (is_key_event(a0)) {
            ret = bm_uefi_x64_has_key() ? XEFI_SUCCESS : XEFI_NOT_READY;
            break;
        }
        bool ready = false;
        uint64_t now = uefi_now_ns();
        for (int i = 0; i < MAX_UEFI_TIMERS; i++) {
            if (g_uefi_timers[i].used && g_uefi_timers[i].handle == a0 &&
                g_uefi_timers[i].active && now >= g_uefi_timers[i].deadline_ns) {
                ready = true;
                if (g_uefi_timers[i].periodic && g_uefi_timers[i].period_ns) {
                    g_uefi_timers[i].deadline_ns = now + g_uefi_timers[i].period_ns;
                } else {
                    g_uefi_timers[i].active = false;
                }
                break;
            }
        }
        ret = ready ? XEFI_SUCCESS : XEFI_NOT_READY;
        break;
    }
    case SVC_BS_WAIT_EVENT: {
        uint64_t n = a0;
        if (n == 0 || n > 64 || !a1 || !bm_span(a1,n*8ULL,g_ram_size)) {
            ret = XEFI_INVALID_PARAMETER;
            break;
        }
        const uint64_t *evs = (const uint64_t *)(g_ram + a1);
        uint64_t *idx_out = (a2 && bm_span(a2, 8, g_ram_size)) ? (uint64_t *)(g_ram + a2) : NULL;
        bool has_wait = false;
        uint64_t hit = 0;
        bool signaled = false;
        for (uint64_t i = 0; i < n; i++) {
            uint64_t ev = evs[i];
            if (is_key_event(ev)) {
                has_wait = true;
                if (bm_uefi_x64_has_key()) { hit = i; signaled = true; break; }
            } else {
                bool is_known_tmr = false;
                uint64_t now = uefi_now_ns();
                for (int t = 0; t < MAX_UEFI_TIMERS; t++) {
                    if (g_uefi_timers[t].used && g_uefi_timers[t].handle == ev) {
                        is_known_tmr = true;
                        if (g_uefi_timers[t].active) {
                            has_wait = true;
                            if (now >= g_uefi_timers[t].deadline_ns) {
                                if (g_uefi_timers[t].periodic && g_uefi_timers[t].period_ns) {
                                    g_uefi_timers[t].deadline_ns = now + g_uefi_timers[t].period_ns;
                                } else {
                                    g_uefi_timers[t].active = false;
                                }
                                hit = i; signaled = true;
                            }
                        }
                        break;
                    }
                }
                if (signaled) break;
                if (!is_known_tmr) { hit = i; signaled = true; break; }
            }
        }
        if (!signaled && has_wait) {
            uint64_t cap_ns = uefi_now_ns() + 50000000ULL; /* 50ms max so bootmgfw/IRQs stay responsive */
            while (!signaled) {
                uint64_t now = uefi_now_ns();
                for (uint64_t i = 0; i < n; i++) {
                    uint64_t ev = evs[i];
                    if (is_key_event(ev) && bm_uefi_x64_has_key()) {
                        hit = i; signaled = true; break;
                    }
                    for (int t = 0; t < MAX_UEFI_TIMERS; t++) {
                        if (g_uefi_timers[t].used && g_uefi_timers[t].handle == ev &&
                            g_uefi_timers[t].active && now >= g_uefi_timers[t].deadline_ns) {
                            if (g_uefi_timers[t].periodic && g_uefi_timers[t].period_ns) {
                                g_uefi_timers[t].deadline_ns = now + g_uefi_timers[t].period_ns;
                            } else {
                                g_uefi_timers[t].active = false;
                            }
                            hit = i; signaled = true; break;
                        }
                    }
                    if (signaled) break;
                }
                if (signaled || now >= cap_ns) break;
                uefi_sleep_us(2000);
            }
        }
        if (idx_out) *idx_out = hit;
        ret = XEFI_SUCCESS;
        break;
    }

    case SVC_BS_HANDLE_PROTO: {
        const XGuid *g = a1 && bm_span(a1, 16, g_ram_size) ? (const XGuid *)(g_ram + a1) : 0;
        uint64_t *iface_out = a2 && bm_span(a2, 8, g_ram_size) ? (uint64_t *)(g_ram + a2) : 0;
        uint64_t found = g ? find_proto(a0, g) : 0;
        if (found) {
            if (iface_out) *iface_out = found;
            ret = XEFI_SUCCESS;
        } else {
            if (g_verbose_log && g_call_count < 80) {
                fb_console_puts("[UEFI] miss HandleProto h="); fb_console_put_hex(a0);
                fb_console_puts(" g="); log_guid(g); fb_console_putc('\n');
            }
            ret = XEFI_UNSUPPORTED;
        }
        break;
    }
    case SVC_BS_OPEN_PROTO:
        ret = uefi_open_protocol(a0, a1, a2, a3, arg_n(ctx, 4), (uint32_t)arg_n(ctx, 5));
        break;
    case SVC_BS_CLOSE_PROTO:
        ret = uefi_close_protocol(a0, a1, a2, a3);
        break;
    case SVC_BS_OPEN_PROTO_INFO:
        ret = uefi_open_protocol_info(a0, a1, a2, a3);
        break;
    case SVC_BS_LOCATE_PROTO: {
        const XGuid *g = a0 && bm_span(a0, 16, g_ram_size) ? (const XGuid *)(g_ram + a0) : 0;
        uint64_t *iface_out = a2 && bm_span(a2, 8, g_ram_size) ? (uint64_t *)(g_ram + a2) : 0;
        uint64_t found = 0;
        for (int i = 0; g && i < g_proto_cnt; i++) {
            if (guid_eq(&g_protos[i].guid, g)) { found = g_protos[i].iface; break; }
        }
        if (found) {
            if (iface_out) *iface_out = found;
            ret = XEFI_SUCCESS;
        } else {
            if (g_verbose_log && g_call_count < 120) {
                fb_console_puts("[UEFI] miss LocateProto g="); log_guid(g); fb_console_putc('\n');
            }
            ret = XEFI_NOT_FOUND;
        }
        break;
    }
    case SVC_BS_LOCATE_HANDLE:
    case SVC_BS_LOCATE_HANDLE_BUF: {
        const XGuid *g = a1 && bm_span(a1, 16, g_ram_size) ? (const XGuid *)(g_ram + a1) : 0;
        uint64_t hits[128]; int nh = 0;
        for (int i = 0; i < g_proto_cnt && nh < 128; i++) {
            if (a0 == 0 /* AllHandles */ || (a0 == 2 /* ByProtocol */ && g && guid_eq(&g_protos[i].guid, g))) {
                bool dup = false;
                for (int j = 0; j < nh; j++) {
                    if (hits[j] == g_protos[i].handle) { dup = true; break; }
                }
                if (!dup) hits[nh++] = g_protos[i].handle;
            }
        }
        if (!nh) {
            if (g_verbose_log && g_call_count < 90) {
                fb_console_puts("[LH] miss t="); fb_console_put_dec(a0);
                fb_console_puts(" g="); log_guid(g); fb_console_putc('\n');
            }
            ret = XEFI_NOT_FOUND; break;
        }
        if (id == SVC_BS_LOCATE_HANDLE) {
            uint64_t *bsz = a3 && bm_span(a3, 8, g_ram_size) ? (uint64_t *)(g_ram + a3) : 0;
            uint64_t a4 = arg_n(ctx, 4);
            uint64_t need = (uint64_t)nh * 8ULL;
            if (!bsz || *bsz < need || !a4 || !bm_span(a4, need, g_ram_size)) {
                if (bsz) *bsz = need;
                ret = XEFI_BUFFER_TOO_SMALL;
                break;
            }
            memcpy(g_ram + a4, hits, (size_t)need);
            *bsz = need;
        } else {
            uint64_t *cnt = a3 && bm_span(a3, 8, g_ram_size) ? (uint64_t *)(g_ram + a3) : 0;
            uint64_t a4 = arg_n(ctx, 4);
            uint64_t *buf_out = a4 && bm_span(a4, 8, g_ram_size) ? (uint64_t *)(g_ram + a4) : 0;
            uint64_t mem = uefi_pool_alloc((uint64_t)nh * 8ULL);
            if (!mem) { ret = XEFI_OUT_OF_RESOURCES; break; }
            memcpy(g_ram + mem, hits, (size_t)nh * 8);
            if (cnt) *cnt = (uint64_t)nh;
            if (buf_out) *buf_out = mem;
        }
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_BS_INSTALL_PROTO: {
        uint64_t *hp = a0 && bm_span(a0, 8, g_ram_size) ? (uint64_t *)(g_ram + a0) : 0;
        const XGuid *g = a1 && bm_span(a1, 16, g_ram_size) ? (const XGuid *)(g_ram + a1) : 0;
        if (hp && g) {
            if (*hp == 0) *hp = uefi_alloc_handle();
            register_proto(*hp, g, a3);
            if (guid_eq(g, &G_BLOCK_IO)) ensure_disk_io_for_handle(*hp);
            ret = XEFI_SUCCESS;
        } else ret = XEFI_INVALID_PARAMETER;
        break;
    }
    case SVC_BS_REINSTALL_PROTO: {
        const XGuid *g = a1 && bm_span(a1, 16, g_ram_size) ? (const XGuid *)(g_ram + a1) : 0;
        if (a0 && g) {
            register_proto(a0, g, a3);
            if (guid_eq(g, &G_BLOCK_IO)) ensure_disk_io_for_handle(a0);
            ret = XEFI_SUCCESS;
        } else ret = XEFI_INVALID_PARAMETER;
        break;
    }
    case SVC_BS_UNINSTALL_PROTO: {
        const XGuid *g = a1 && bm_span(a1, 16, g_ram_size) ? (const XGuid *)(g_ram + a1) : 0;
        ret = (a0 && g && unregister_proto(a0, g)) ? XEFI_SUCCESS : XEFI_NOT_FOUND;
        break;
    }
    case SVC_BS_INSTALL_MULTI: {
        uint64_t *hp = a0 && bm_span(a0, 8, g_ram_size) ? (uint64_t *)(g_ram + a0) : 0;
        if (hp) {
            if (*hp == 0) *hp = uefi_alloc_handle();
            bool has_bio = false;
            for (int k = 1; k < 31; k += 2) {
                uint64_t gp = arg_n(ctx, k);
                if (!gp) break;
                if (!bm_span(gp, 16, g_ram_size)) { ret = XEFI_INVALID_PARAMETER; break; }
                uint64_t ifp = arg_n(ctx, k + 1);
                const XGuid *gg = (const XGuid *)(g_ram + gp);
                register_proto(*hp, gg, ifp);
                if (guid_eq(gg, &G_BLOCK_IO)) has_bio = true;
            }
            if (has_bio) ensure_disk_io_for_handle(*hp);
            ret = XEFI_SUCCESS;
        } else ret = XEFI_INVALID_PARAMETER;
        break;
    }
    case SVC_BS_UNINSTALL_MULTI: {
        for (int k = 1; k < 31; k += 2) {
            uint64_t gp = arg_n(ctx, k);
            if (!gp) break;
            if (bm_span(gp, 16, g_ram_size))
                unregister_proto(a0, (const XGuid *)(g_ram + gp));
        }
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_BS_INSTALL_CFG: {
        if (!a0 || !bm_span(a0, 16, g_ram_size)) { ret = XEFI_INVALID_PARAMETER; break; }
        const XGuid *g = (const XGuid *)(g_ram + a0);
        int found = -1;
        for (uint64_t i = 0; i < g_cfg_cnt; i++) {
            if (guid_eq((const XGuid *)(g_ram + g_cfg_gpa + i * 24ULL), g)) { found = (int)i; break; }
        }
        if (a1 == 0) {
            if (found < 0) { ret = XEFI_NOT_FOUND; break; }
            for (uint64_t i = (uint64_t)found; i + 1 < g_cfg_cnt; i++)
                memcpy(g_ram + g_cfg_gpa + i * 24ULL, g_ram + g_cfg_gpa + (i + 1) * 24ULL, 24);
            g_cfg_cnt--;
        } else if (found >= 0) {
            *(uint64_t *)(g_ram + g_cfg_gpa + (uint64_t)found * 24ULL + 16ULL) = a1;
        } else {
            if (g_cfg_cnt >= MAX_CFG_TABLES) { ret = XEFI_OUT_OF_RESOURCES; break; }
            memcpy(g_ram + g_cfg_gpa + g_cfg_cnt * 24ULL, g, 16);
            *(uint64_t *)(g_ram + g_cfg_gpa + g_cfg_cnt * 24ULL + 16ULL) = a1;
            g_cfg_cnt++;
        }
        uint64_t *st = (uint64_t *)(g_ram + g_st_gpa);
        st[13] = g_cfg_cnt;
        XHdr *sth = (XHdr *)(g_ram + g_st_gpa);
        sth->crc32 = 0;
        sth->crc32 = crc32_ieee(sth, sth->hdr_sz);
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_BS_REG_PROTO_NOTIFY:
        ret = XEFI_SUCCESS; break;
    case SVC_BS_CONNECT_CTRL:
        if (uefi_connect_controller(ctx, a0, a1, a2, a3 != 0, &ret)) {
            ctx->x[0] = 0;
            return;
        }
        break;
    case SVC_BS_DISCONNECT_CTRL:
        if (uefi_disconnect_controller(ctx, a0, a1, a2, &ret)) {
            ctx->x[0] = 0;
            return;
        }
        break;
    case SVC_BS_LOCATE_DEVPATH: {
        /* (Protocol, **DevicePath, *Device) */
        const XGuid *g = a0 && bm_span(a0, 16, g_ram_size) ? (const XGuid *)(g_ram + a0) : 0;
        uint64_t *dpp = a1 && bm_span(a1, 8, g_ram_size) ? (uint64_t *)(g_ram + a1) : 0;
        uint64_t *dev_out = a2 && bm_span(a2, 8, g_ram_size) ? (uint64_t *)(g_ram + a2) : 0;
        if (!g || !dpp || !dev_out || !*dpp || !bm_span(*dpp, 4, g_ram_size)) {
            ret = XEFI_INVALID_PARAMETER; break;
        }
        uint64_t req_dp = *dpp;
        uint64_t req_sz = dp_size_bytes(req_dp);
        uint64_t best_h = 0, best_len = 0;
        for (int i = 0; i < g_proto_cnt; i++) {
            if (!guid_eq(&g_protos[i].guid, g)) continue;
            uint64_t hdp = find_proto(g_protos[i].handle, &G_DEVICE_PATH);
            if (!hdp) continue;
            uint64_t hsz = dp_size_bytes(hdp);
            if (hsz < 4 || hsz > req_sz) continue;
            uint64_t pre = hsz - 4ULL;
            if (pre >= best_len && (!pre || memcmp(g_ram + req_dp, g_ram + hdp, (size_t)pre) == 0)) {
                best_len = pre;
                best_h = g_protos[i].handle;
            }
        }
        if (best_h) {
            *dpp = req_dp + best_len;
            *dev_out = best_h;
            ret = XEFI_SUCCESS;
        } else {
            ret = XEFI_NOT_FOUND;
        }
        break;
    }
    case SVC_BS_PROTOS_PER_HANDLE: {
        /* (Handle, ***ProtocolBuffer, *ProtocolBufferCount) */
        uint64_t *buf_out = a1 && bm_span(a1, 8, g_ram_size) ? (uint64_t *)(g_ram + a1) : 0;
        uint64_t *cnt_out = a2 && bm_span(a2, 8, g_ram_size) ? (uint64_t *)(g_ram + a2) : 0;
        if (!a0 || !buf_out || !cnt_out) { ret = XEFI_INVALID_PARAMETER; break; }
        XGuid gs[64]; int ng = 0;
        for (int i = 0; i < g_proto_cnt && ng < 64; i++) {
            if (g_protos[i].handle == a0) gs[ng++] = g_protos[i].guid;
        }
        if (!ng) { *buf_out = 0; *cnt_out = 0; ret = XEFI_SUCCESS; break; }
        uint64_t mem = uefi_pool_alloc((uint64_t)ng * (8ULL + 16ULL));
        if (!mem) { ret = XEFI_OUT_OF_RESOURCES; break; }
        uint64_t gbase = mem + (uint64_t)ng * 8ULL;
        for (int i = 0; i < ng; i++) {
            *(uint64_t *)(g_ram + mem + (uint64_t)i * 8ULL) = gbase + (uint64_t)i * 16ULL;
            memcpy(g_ram + gbase + (uint64_t)i * 16ULL, &gs[i], 16);
        }
        *buf_out = mem;
        *cnt_out = (uint64_t)ng;
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_BS_LOAD_IMAGE: {
        /* (BootPolicy, ParentImageHandle, DevicePath, SourceBuffer, SourceSize, *ImageHandle) */
        uint64_t src_sz = arg_n(ctx, 4);
        uint64_t ih_gpa = arg_n(ctx, 5);
        if (!ih_gpa || !bm_span(ih_gpa, 8, g_ram_size)) { ret = XEFI_INVALID_PARAMETER; break; }
        if ((!a3 || !src_sz) && a2 && uefi_load_image_from_guest_fs(ctx, a1, a2, ih_gpa, &ret)) {
            ctx->x[0] = 0;
            return;
        }
        uint64_t new_h = 0;
        ret = uefi_load_child_image(a1, a2, a3, src_sz, &new_h);
        if (ret == XEFI_SUCCESS) *(uint64_t *)(g_ram + ih_gpa) = new_h;
        break;
    }
    case SVC_BS_START_IMAGE: {
        /* (ImageHandle, *ExitDataSize, **ExitData) */
        ret = uefi_start_child_image(ctx, a0, a1, a2);
        if (ret == XEFI_SUCCESS) {
            ctx->x[0] = 0;
            return; /* ctx->x[1], x[2], x[4] already primed for child entry */
        }
        break;
    }
    case SVC_BS_UNLOAD_IMAGE: {
        LoadedChild *ch = find_child(a0);
        if (ch) { ch->used = false; ret = XEFI_SUCCESS; }
        else ret = XEFI_INVALID_PARAMETER;
        break;
    }
    case SVC_BS_GET_MONO:
        if (a0 && bm_span(a0, 8, g_ram_size)) *(uint64_t *)(g_ram + a0) = g_mono++;
        ret = XEFI_SUCCESS; break;
    case SVC_BS_STALL: bm_pc_stall_us(a0); ret = XEFI_SUCCESS; break;
    case SVC_BS_SET_WDT: ret = XEFI_SUCCESS; break;
    case SVC_BS_CRC32: {
        if (!a0 || !a2 || !bm_span(a0, a1, g_ram_size) || !bm_span(a2, 4, g_ram_size)) {
            ret = XEFI_INVALID_PARAMETER; break;
        }
        uint64_t c = crc32_ieee(g_ram + a0, (size_t)a1);
        *(uint32_t *)(g_ram + a2) = (uint32_t)c;
        ret = XEFI_SUCCESS; break;
    }
    case SVC_BS_COPYMEM:
        if (a0 && a1 && a2 && bm_span(a0, a2, g_ram_size) && bm_span(a1, a2, g_ram_size))
            memmove(g_ram + a0, g_ram + a1, (size_t)a2);
        ret = XEFI_SUCCESS; break;
    case SVC_BS_SETMEM:
        if (a0 && bm_span(a0, a1, g_ram_size))
            memset(g_ram + a0, (int)(a2 & 0xFF), (size_t)a1);
        ret = XEFI_SUCCESS; break;
    case SVC_BS_EXIT_BS:
        g_ebs_done = true;
        fb_console_puts("[UEFI-X64] *** ExitBootServices() CALLED! *** calls=");
        fb_console_put_dec(g_call_count); fb_console_putc('\n');
        { extern void bm_engine_notify_ebs(void); bm_engine_notify_ebs(); }
        ret = XEFI_SUCCESS; break;

    /* Runtime Services (all pointers translated via rt_ptr() for post-SetVirtualAddressMap calls!) */
    case SVC_RT_GET_TIME: {
        uint8_t *t = rt_ptr(ctx, a0);
        if (t) {
            memset(t, 0, 16);
#ifdef __linux__
            struct timespec ts;
            if (clock_gettime(CLOCK_REALTIME, &ts) == 0) {
                struct tm tm_utc;
                if (gmtime_r(&ts.tv_sec, &tm_utc)) {
                    *(uint16_t *)(t + 0) = (uint16_t)(tm_utc.tm_year + 1900);
                    t[2] = (uint8_t)(tm_utc.tm_mon + 1);
                    t[3] = (uint8_t)tm_utc.tm_mday;
                    t[4] = (uint8_t)tm_utc.tm_hour;
                    t[5] = (uint8_t)tm_utc.tm_min;
                    t[6] = (uint8_t)tm_utc.tm_sec;
                    *(uint32_t *)(t + 8) = (uint32_t)ts.tv_nsec;
                    *(int16_t *)(t + 12) = 0x07FF; /* EFI_UNSPECIFIED_TIMEZONE */
                }
            } else {
                *(uint16_t *)(t + 0) = 2026;
                t[2] = 12; t[3] = 24; t[4] = 8; t[5] = 0; t[6] = 0;
            }
#else
            *(uint16_t *)(t + 0) = 2026;
            t[2] = 12; t[3] = 24; t[4] = 8; t[5] = 0; t[6] = 0;
#endif
        }
        uint8_t *cap = a1 ? rt_ptr(ctx, a1) : NULL;
        if (cap) {
            *(uint32_t *)(cap + 0) = 1;        /* Resolution: 1 Hz */
            *(uint32_t *)(cap + 4) = 50000000; /* Accuracy: 50 ppm */
            cap[8] = 0;                        /* SetsToZero: FALSE */
        }
        ret = XEFI_SUCCESS; break;
    }
    case SVC_RT_SET_TIME:
        ret = XEFI_SUCCESS; break;
    case SVC_RT_SET_VAMAP: {
        /* SetVirtualAddressMap(MemoryMapSize, DescriptorSize, DescriptorVersion, VirtualMap) */
        uint64_t map_sz = a0, desc_sz = a1, vmap_va = a3;
        if (!desc_sz || desc_sz < sizeof(XMemDesc) || !vmap_va || map_sz < desc_sz) {
            ret = XEFI_INVALID_PARAMETER; break;
        }
        g_rt_vmap_cnt = 0;
        for (uint64_t off = 0; off + desc_sz <= map_sz && g_rt_vmap_cnt < 64; off += desc_sz) {
            uint8_t *dp = rt_ptr(ctx, vmap_va + off);
            if (!dp) break;
            XMemDesc d;
            memcpy(&d, dp, sizeof(d));
            if ((d.attr & 0x8000000000000000ULL) && d.pages && d.virt) {
                g_rt_vmap[g_rt_vmap_cnt++] = d;
            }
        }
        /* Relocate RuntimeServices function pointers and SystemTable runtime pointers */
        if (g_rt_vmap_cnt > 0 && g_st_gpa && g_rt_gpa) {
            uint64_t *rt = (uint64_t *)(g_ram + g_rt_gpa + 24);
            for (int i = 0; i < 14; i++) rt[i] = rt_pa_to_va(rt[i]);
            XHdr *rth = (XHdr *)(g_ram + g_rt_gpa);
            rth->crc32 = 0;
            rth->crc32 = crc32_ieee(rth, rth->hdr_sz);

            uint64_t *st = (uint64_t *)(g_ram + g_st_gpa);
            st[11] = rt_pa_to_va(st[11]); /* RuntimeServices */
            st[14] = rt_pa_to_va(st[14]); /* ConfigurationTable */
            XHdr *sth = (XHdr *)(g_ram + g_st_gpa);
            sth->crc32 = 0;
            sth->crc32 = crc32_ieee(sth, sth->hdr_sz);
            fprintf(stderr, "[UEFI-RT] SetVirtualAddressMap(%d runtime regions): RT=0x%llx GetVar=0x%llx\n",
                    g_rt_vmap_cnt, (unsigned long long)st[11], (unsigned long long)rt[6]);
        }
        ret = XEFI_SUCCESS; break;
    }
    case SVC_RT_CONVERT_PTR: {
        uint64_t *pp = (uint64_t *)rt_ptr(ctx, a1);
        if (!pp) { ret = XEFI_INVALID_PARAMETER; break; }
        if (*pp) *pp = rt_pa_to_va(*pp);
        ret = XEFI_SUCCESS; break;
    }
    case SVC_RT_GET_VAR:
    case SVC_RT_GET_NEXT_VAR:
    case SVC_RT_SET_VAR:
    case SVC_RT_QUERY_VAR_INFO:
        pthread_mutex_lock(&nv_lock);
        ret = variable_service(ctx, id, a0, a1, a2, a3);
        pthread_mutex_unlock(&nv_lock);
        break;
    case SVC_RT_GET_HIGH_MONO: {
        uint32_t *hp = (uint32_t *)rt_ptr(ctx, a0);
        if (hp) *hp = 1;
        ret = XEFI_SUCCESS; break;
    }
    case SVC_RT_RESET:
        fb_console_set_overlay(true);
        fb_console_puts("\n[UEFI-X64] ResetSystem() type="); fb_console_put_dec(a0);
        fb_console_puts(" status="); fb_console_put_hex(a1); fb_console_putc('\n');
        bm_pc_dump_stats();
        bm_uefi_x64_dump_stats();
        for (int hp = 1; hp < 8; hp++) bm_host_ahci_flush(hp);
        bm_host_system_reset(a0 == 2); /* EfiResetShutdown=2, Cold=0, Warm=1 */
        for (;;) __asm__ volatile("wfi");

    /* Console Text Output (GOP-backed 16-color terminal + serial mirror) */
    case SVC_OUT_RESET:
        g_con.attr = 0x07;
        con_clear_screen();
        ret = XEFI_SUCCESS; break;
    case SVC_OUT_TEST:
        ret = XEFI_SUCCESS; break;
    case SVC_OUT_SET_MODE:
        if (a1 > 1) { ret = XEFI_UNSUPPORTED; break; }
        con_apply_mode((uint32_t)a1);
        con_clear_screen();
        ret = XEFI_SUCCESS; break;
    case SVC_OUT_SET_ATTR:
        g_con.attr = (uint8_t)(a1 & 0x7FU);
        con_sync_guest_mode();
        ret = XEFI_SUCCESS; break;
    case SVC_OUT_SET_POS:
        if (a1 >= g_con.cols || a2 >= g_con.rows) { ret = XEFI_UNSUPPORTED; break; }
        con_erase_cursor();
        g_con.cx = (uint32_t)a1;
        g_con.cy = (uint32_t)a2;
        con_draw_cursor();
        con_sync_guest_mode();
        ret = XEFI_SUCCESS; break;
    case SVC_OUT_EN_CURSOR:
        con_erase_cursor();
        g_con.cursor_vis = (a1 != 0);
        con_draw_cursor();
        con_sync_guest_mode();
        ret = XEFI_SUCCESS; break;
    case SVC_OUT_CLEAR:
        con_clear_screen();
        fb_console_clear(0x0A1018);
        ret = XEFI_SUCCESS; break;
    case SVC_OUT_QUERY_MODE: {
        if (a1 > 1) { ret = XEFI_UNSUPPORTED; break; }
        uint32_t full_c = g_fb_w ? (g_fb_w / 8U) : 80U;
        uint32_t full_r = g_fb_h ? (g_fb_h / 16U) : 25U;
        if (full_c > CON_MAX_COLS) full_c = CON_MAX_COLS;
        if (full_r > CON_MAX_ROWS) full_r = CON_MAX_ROWS;
        uint64_t qc = (a1 == 0) ? 80ULL : (uint64_t)(full_c < 80U ? 80U : full_c);
        uint64_t qr = (a1 == 0) ? 25ULL : (uint64_t)(full_r < 25U ? 25U : full_r);
        if (a2 && bm_span(a2, 8, g_ram_size)) *(uint64_t *)(g_ram + a2) = qc;
        if (a3 && bm_span(a3, 8, g_ram_size)) *(uint64_t *)(g_ram + a3) = qr;
        ret = XEFI_SUCCESS; break;
    }
    case SVC_OUT_STR: {
        const uint16_t *s = a1 && bm_span(a1, 2, g_ram_size) ? (const uint16_t *)(g_ram + a1) : 0;
        if (s) {
            for (int i = 0; s[i] && i < 8192; i++) con_putc_u16(s[i]);
        }
        ret = XEFI_SUCCESS; break;
    }
    case SVC_IN_RESET:
    case SVC_INEX_RESET:
        __atomic_store_n(&g_uefi_kh, __atomic_load_n(&g_uefi_kt, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
        ret = XEFI_SUCCESS;
        break;
    case SVC_IN_READ: {
        uint16_t sc = 0, un = 0;
        if (!pop_uefi_key(&sc, &un)) { ret = XEFI_NOT_READY; break; }
        if (a1 && bm_span(a1, 4, g_ram_size)) {
            uint16_t *k = (uint16_t *)(g_ram + a1);
            k[0] = sc;
            k[1] = un;
        }
        fb_console_puts("[UEFI-KEY] scan="); fb_console_put_hex(sc);
        fb_console_puts(" uni="); fb_console_put_hex(un); fb_console_putc('\n');
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_INEX_READ: {
        if (!a1 || !bm_span(a1, 12, g_ram_size)) { ret = XEFI_INVALID_PARAMETER; break; }
        uint16_t sc = 0, un = 0;
        if (!pop_uefi_key(&sc, &un)) { ret = XEFI_NOT_READY; break; }
        memset(g_ram + a1, 0, 12);
        uint16_t *kd16 = (uint16_t *)(g_ram + a1);
        kd16[0] = sc;
        kd16[1] = un;
        *(uint32_t *)(g_ram + a1 + 4) = 0x80000000U; /* EFI_SHIFT_STATE_VALID */
        g_ram[a1 + 8] = (uint8_t)(0x80U | g_key_toggle_state); /* EFI_TOGGLE_STATE_VALID */
        fb_console_puts("[UEFI-KEY-EX] scan="); fb_console_put_hex(sc);
        fb_console_puts(" uni="); fb_console_put_hex(un); fb_console_putc('\n');
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_INEX_SET_STATE:
        if (a1 && bm_span(a1, 1, g_ram_size)) g_key_toggle_state = g_ram[a1] & 0x07U;
        ret = XEFI_SUCCESS;
        break;
    case SVC_INEX_REG_NOTIFY: {
        if (!a1 || !bm_span(a1, 12, g_ram_size) || !a3 || !bm_span(a3, 8, g_ram_size)) {
            ret = XEFI_INVALID_PARAMETER;
            break;
        }
        int slot = -1;
        for (int i = 0; i < 16; i++) {
            if (!g_key_notifies[i].used) { slot = i; break; }
        }
        if (slot < 0) { ret = XEFI_OUT_OF_RESOURCES; break; }
        g_key_notifies[slot].used = true;
        g_key_notifies[slot].scan = *(const uint16_t *)(g_ram + a1);
        g_key_notifies[slot].uni  = *(const uint16_t *)(g_ram + a1 + 2);
        g_key_notifies[slot].fn   = a2;
        *(uint64_t *)(g_ram + a3) = 0x3000ULL + (uint64_t)slot;
        ret = XEFI_SUCCESS;
        break;
    }
    case SVC_INEX_UNREG_NOTIFY: {
        if (a1 >= 0x3000ULL && a1 < 0x3010ULL) {
            int slot = (int)(a1 - 0x3000ULL);
            if (g_key_notifies[slot].used) {
                g_key_notifies[slot].used = false;
                ret = XEFI_SUCCESS;
                break;
            }
        }
        ret = XEFI_INVALID_PARAMETER;
        break;
    }

    /* GOP */
    case SVC_GOP_QUERY: {
        uint64_t *sz_out = a2 && bm_span(a2, 8, g_ram_size) ? (uint64_t *)(g_ram + a2) : 0;
        uint64_t *info_out = a3 && bm_span(a3, 8, g_ram_size) ? (uint64_t *)(g_ram + a3) : 0;
        if (a1 != 0) { ret = XEFI_INVALID_PARAMETER; break; }
        uint64_t mem = 0;
        alloc_pages_internal(0, 4, 1, &mem);
        uint32_t *gi = (uint32_t *)(g_ram + mem);
        gi[0] = 0; gi[1] = g_fb_w; gi[2] = g_fb_h; gi[3] = g_fb_fmt; gi[8] = g_fb_pitch;
        if (sz_out) *sz_out = 36;
        if (info_out) *info_out = mem;
        ret = XEFI_SUCCESS; break;
    }
    case SVC_GOP_SET: ret = (a1 == 0) ? XEFI_SUCCESS : XEFI_UNSUPPORTED; break;
    case SVC_GOP_BLT: {
        /* Blt(This, BltBuffer, BltOp, SrcX, SrcY, DstX, DstY, Width, Height, Delta) */
        uint64_t buf_gpa = a1;
        uint32_t op = (uint32_t)a2;
        uint64_t sx = a3, sy = arg_n(ctx, 4), dx = arg_n(ctx, 5), dy = arg_n(ctx, 6);
        uint64_t w = arg_n(ctx, 7), h = arg_n(ctx, 8), delta = arg_n(ctx, 9);
        if (!delta) delta = w * 4ULL;
        extern uint64_t g_bm_fb_pa;
        volatile uint32_t *fb = (volatile uint32_t *)(uintptr_t)(g_fb_gpa == 0xFD000000ULL ? (g_bm_fb_pa ? g_bm_fb_pa : 0x10000000ULL) : g_fb_gpa);
        if (op == 0 && !bm_span(buf_gpa, 4, g_ram_size)) {
            ret = XEFI_INVALID_PARAMETER; break;
        }
        if (op == 0 /* VideoFill */) {
            uint32_t px = *(const uint32_t *)(g_ram + buf_gpa);
            for (uint64_t y = 0; y < h && dy + y < g_fb_h; y++)
                for (uint64_t x = 0; x < w && dx + x < g_fb_w; x++)
                    fb[(dy + y) * g_fb_pitch + (dx + x)] = px;
        } else if (op == 2 /* BufferToVideo */) {
            uint64_t rows, bytes, end;
            if (!w || !h || w > g_fb_w || h > g_fb_h ||
                __builtin_add_overflow(sy, h - 1, &rows) ||
                __builtin_mul_overflow(rows, delta, &bytes) ||
                __builtin_add_overflow(sx, w, &end) ||
                __builtin_mul_overflow(end, 4ULL, &end) ||
                __builtin_add_overflow(bytes, end, &bytes) ||
                !bm_span(buf_gpa, bytes, g_ram_size)) {
                ret = XEFI_INVALID_PARAMETER; break;
            }
            for (uint64_t y = 0; y < h && dy + y < g_fb_h; y++) {
                const uint32_t *row = (const uint32_t *)(g_ram + buf_gpa + (sy + y) * delta) + sx;
                for (uint64_t x = 0; x < w && dx + x < g_fb_w; x++)
                    fb[(dy + y) * g_fb_pitch + (dx + x)] = row[x];
            }
        }
        ret = XEFI_SUCCESS; break;
    }

    /* SimpleFileSystem & File */
    case SVC_FS_OPEN_VOL: {
        uint64_t *root_out = a1 && bm_span(a1, 8, g_ram_size) ? (uint64_t *)(g_ram + a1) : 0;
        int dfi = dyn_fs_find_by_fs_gpa(a0);
        uint64_t h = alloc_file_handle(true, -1, "");
        if (h && root_out) {
            if (dfi >= 0) {
                OpenFile *of = lookup_open_file(h);
                if (of) {
                    of->dyn_fs_idx = dfi;
                    of->fat_is_root = true;
                    of->fat_clus = (g_dyn_fs[dfi].fat_bits == 32) ? g_dyn_fs[dfi].root_clus : 0;
                }
            }
            *root_out = h;
            ret = XEFI_SUCCESS;
        } else ret = XEFI_OUT_OF_RESOURCES;
        break;
    }
    case SVC_FILE_OPEN: {
        OpenFile *parent = lookup_open_file(a0);
        uint64_t *new_h = a1 && bm_span(a1, 8, g_ram_size) ? (uint64_t *)(g_ram + a1) : 0;
        const uint16_t *fn = a2 && bm_span(a2, 2, g_ram_size) ? (const uint16_t *)(g_ram + a2) : 0;
        bool is_abs = fn && (fn[0] == '\\' || fn[0] == '/');
        char raw_norm[128], norm[160];
        normalize_u16_path(fn, raw_norm, sizeof(raw_norm));
        combine_rel_path((parent && parent->is_dir) ? parent->dir_path : "", raw_norm, is_abs, norm, sizeof(norm));
        if (parent && parent->dyn_fs_idx >= 0) {
            int dfi = parent->dyn_fs_idx;
            FatDirEnt ent;
            if (!fat_resolve_path(&g_dyn_fs[dfi], norm, &ent)) {
                ret = XEFI_NOT_FOUND;
                break;
            }
            uint64_t h = alloc_file_handle(ent.is_dir, -1, ent.is_dir ? norm : "");
            OpenFile *of = h ? lookup_open_file(h) : NULL;
            if (h && of && new_h) {
                of->dyn_fs_idx = dfi;
                of->fat_clus = ent.start_clus;
                of->fat_size = ent.size;
                of->fat_is_root = (norm[0] == '\0');
                snprintf(of->fat_name, sizeof(of->fat_name), "%s", ent.name);
                *new_h = h;
                ret = XEFI_SUCCESS;
            } else ret = XEFI_OUT_OF_RESOURCES;
            break;
        }
        bool is_dir = false;
        int idx = find_ram_file(norm, &is_dir);
        if (idx == -2) {
            fb_console_puts("[FS] MISS: "); fb_console_puts(norm); fb_console_putc('\n');
            ret = XEFI_NOT_FOUND;
            break;
        }
        fb_console_puts("[FS] OPEN: "); fb_console_puts(norm[0] ? norm : "/");
        if (is_dir) fb_console_puts(" (dir)\n");
        else { fb_console_puts(" ("); fb_console_put_dec(g_files[idx].size); fb_console_puts(" B)\n"); }
        uint64_t h = alloc_file_handle(is_dir, idx, is_dir ? norm : "");
        if (h && new_h) { *new_h = h; ret = XEFI_SUCCESS; }
        else ret = XEFI_OUT_OF_RESOURCES;
        break;
    }
    case SVC_FILE_CLOSE: {
        OpenFile *f = lookup_open_file(a0);
        if (f) f->used = false;
        ret = XEFI_SUCCESS; break;
    }
    case SVC_FILE_READ: {
        OpenFile *f = lookup_open_file(a0);
        uint64_t *szp = a1 && bm_span(a1, 8, g_ram_size) ? (uint64_t *)(g_ram + a1) : 0;
        if (!f || !szp) { ret = XEFI_INVALID_PARAMETER; break; }
        if (f->dyn_fs_idx >= 0) {
            const DynFs *dfs = &g_dyn_fs[f->dyn_fs_idx];
            if (f->is_dir) {
                FatDirEnt ent;
                if (!fat_read_dir_at(dfs, f->fat_clus, f->fat_is_root, NULL, (uint32_t)f->pos, &ent)) {
                    *szp = 0; ret = XEFI_SUCCESS; break;
                }
                uint64_t need = 80ULL + (strlen(ent.name) + 1ULL) * 2ULL;
                if (*szp < need) { *szp = need; ret = XEFI_BUFFER_TOO_SMALL; break; }
                if (!a2 || !bm_span(a2, need, g_ram_size)) { ret = XEFI_INVALID_PARAMETER; break; }
                uint8_t *info = g_ram + a2;
                memset(info, 0, (size_t)need);
                *(uint64_t *)(info + 0)  = need;
                *(uint64_t *)(info + 8)  = ent.is_dir ? 0ULL : (uint64_t)ent.size;
                *(uint64_t *)(info + 16) = ent.is_dir ? 0ULL : (((uint64_t)ent.size + 4095ULL) & ~4095ULL);
                *(uint64_t *)(info + 72) = ent.is_dir ? 0x10ULL : 0x20ULL;
                write_u16_str(a2 + 80, ent.name);
                f->pos++;
                *szp = need;
                ret = XEFI_SUCCESS; break;
            }
            if (f->pos >= f->fat_size) { *szp = 0; ret = XEFI_SUCCESS; break; }
            uint64_t want = *szp;
            if (want > (uint64_t)f->fat_size - f->pos) want = (uint64_t)f->fat_size - f->pos;
            if (!bm_span(a2, want, g_ram_size)) { ret = XEFI_INVALID_PARAMETER; break; }
            uint64_t got = fat_read_chain(dfs, f->fat_clus, f->pos, f->fat_size, g_ram + a2, want);
            f->pos += got;
            *szp = got;
            ret = XEFI_SUCCESS; break;
        }
        if (f->is_dir) {
            ret = dir_read_next_entry(f, szp, a2);
            break;
        }
        const BmRamFile *rf = &g_files[f->file_idx];
        if (f->pos >= rf->size) { *szp = 0; ret = XEFI_SUCCESS; break; }
        uint64_t avail = rf->size - f->pos;
        uint64_t n = *szp < avail ? *szp : avail;
        if (bm_span(a2, n, g_ram_size)) memcpy(g_ram + a2, rf->data + f->pos, (size_t)n);
        f->pos += n;
        *szp = n;
        ret = XEFI_SUCCESS; break;
    }
    case SVC_FILE_GET_POS: {
        OpenFile *f = lookup_open_file(a0);
        if (f && a1 && bm_span(a1, 8, g_ram_size)) { *(uint64_t *)(g_ram + a1) = f->pos; ret = XEFI_SUCCESS; }
        else ret = XEFI_INVALID_PARAMETER;
        break;
    }
    case SVC_FILE_SET_POS: {
        OpenFile *f = lookup_open_file(a0);
        if (!f) { ret = XEFI_INVALID_PARAMETER; break; }
        if (a1 == ~0ULL && !f->is_dir) f->pos = (f->dyn_fs_idx >= 0) ? (uint64_t)f->fat_size : g_files[f->file_idx].size;
        else f->pos = a1;
        ret = XEFI_SUCCESS; break;
    }
    case SVC_FILE_GET_INFO: {
        OpenFile *f = lookup_open_file(a0);
        const XGuid *g = a1 && bm_span(a1, 16, g_ram_size) ? (const XGuid *)(g_ram + a1) : 0;
        uint64_t *bsz = a2 && bm_span(a2, 8, g_ram_size) ? (uint64_t *)(g_ram + a2) : 0;
        if (!f || !g || !bsz) { ret = XEFI_INVALID_PARAMETER; break; }
        if (guid_eq(g, &G_FILE_INFO)) {
            const char *sl = "";
            uint64_t fsz = 0;
            if (f->dyn_fs_idx >= 0) {
                sl = f->fat_name;
                fsz = f->is_dir ? 0ULL : (uint64_t)f->fat_size;
            } else {
                const char *nm = f->is_dir ? "" : g_files[f->file_idx].path;
                sl = nm;
                for (const char *p = nm; *p; p++) if (*p == '/') sl = p + 1;
                fsz = f->is_dir ? 0ULL : g_files[f->file_idx].size;
            }
            uint64_t need = 80 + (strlen(sl) + 1) * 2;
            if (*bsz < need) { *bsz = need; ret = XEFI_BUFFER_TOO_SMALL; break; }
            if (!a3 || !bm_span(a3, need, g_ram_size)) { ret = XEFI_INVALID_PARAMETER; break; }
            uint8_t *info = g_ram + a3;
            memset(info, 0, (size_t)need);
            *(uint64_t *)(info + 0) = need;
            *(uint64_t *)(info + 8) = fsz;
            *(uint64_t *)(info + 16) = (fsz + 4095ULL) & ~4095ULL;
            *(uint64_t *)(info + 72) = f->is_dir ? 0x10ULL : 0x20ULL;
            write_u16_str(a3 + 80, sl);
            *bsz = need;
            ret = XEFI_SUCCESS;
        } else if (guid_eq(g, &G_FS_INFO)) {
            const char *lbl = (f->dyn_fs_idx >= 0) ? g_dyn_fs[f->dyn_fs_idx].vol_label : "CHIMERABM";
            uint64_t need = 36 + (strlen(lbl) + 1) * 2;
            if (*bsz < need) { *bsz = need; ret = XEFI_BUFFER_TOO_SMALL; break; }
            if (!a3 || !bm_span(a3, need, g_ram_size)) { ret = XEFI_INVALID_PARAMETER; break; }
            uint8_t *info = g_ram + a3;
            memset(info, 0, (size_t)need);
            *(uint64_t *)(info + 0) = need;
            info[8] = 1; /* ReadOnly (+ 7 bytes pad to offset 16) */
            *(uint64_t *)(info + 16) = (f->dyn_fs_idx >= 0) ? g_dyn_fs[f->dyn_fs_idx].img_size : (1024ULL << 20);
            *(uint64_t *)(info + 24) = (f->dyn_fs_idx >= 0) ? 0ULL : (256ULL << 20);
            *(uint32_t *)(info + 32) = 4096;
            write_u16_str(a3 + 36, lbl);
            *bsz = need;
            ret = XEFI_SUCCESS;
        } else if (guid_eq(g, &G_FS_VOL_LABEL)) {
            const char *lbl = (f->dyn_fs_idx >= 0) ? g_dyn_fs[f->dyn_fs_idx].vol_label : "CHIMERABM";
            uint64_t need = (strlen(lbl) + 1) * 2;
            if (*bsz < need) { *bsz = need; ret = XEFI_BUFFER_TOO_SMALL; break; }
            if (!a3 || !bm_span(a3, need, g_ram_size)) { ret = XEFI_INVALID_PARAMETER; break; }
            write_u16_str(a3, lbl);
            *bsz = need;
            ret = XEFI_SUCCESS;
        } else ret = XEFI_UNSUPPORTED;
        break;
    }
    case SVC_FILE_WRITE:
    case SVC_FILE_DELETE:
    case SVC_FILE_SET_INFO:
    case SVC_FILE_FLUSH:
        ret = XEFI_UNSUPPORTED; break;

    case SVC_BLK_RESET:
    case SVC_BLK_FLUSH:
        ret = XEFI_SUCCESS; break;
    case SVC_BLK_WRITE: {
        if (optical_boot && a0 == g_blk_part_gpa) { ret = XEFI_WRITE_PROTECTED; break; }
        uint64_t lba = a2, bsz = a3, buf_gpa = arg_n(ctx, 4);
        if (bsz == 0) { ret = XEFI_SUCCESS; break; }
        uint64_t base_lba = (a0 == g_blk_part_gpa) ? g_part_lba_start : 0ULL;
        uint64_t max_lba  = (a0 == g_blk_part_gpa) ? (g_part_lba_start + g_part_lba_count) : (g_raw_disk_size / 512ULL);
        uint64_t nsec = bsz / 512ULL;
        if (g_ahci_boot_port >= 0 && (bsz % 512ULL) == 0 && base_lba + lba + nsec <= max_lba && bm_span(buf_gpa, bsz, g_ram_size)) {
            ret = bm_host_ahci_write(g_ahci_boot_port, base_lba + lba, (uint32_t)nsec, g_ram + buf_gpa)
                ? XEFI_SUCCESS : XEFI_DEVICE_ERROR;
        } else {
            ret = XEFI_UNSUPPORTED;
        }
        break;
    }
    case SVC_DISK_WRITE: {
        if (a0 != g_dsk_disk_gpa && a0 != g_dsk_part_gpa) {
            if (uefi_dyn_disk_io(ctx, true, a0, (uint32_t)a1, a2, a3, arg_n(ctx, 4), &ret)) {
                ctx->x[0] = 0;
                return;
            }
            break;
        }
        ret = XEFI_SUCCESS; break;
    }
    case SVC_BLK_READ: {
        /* ReadBlocks(This, MediaId, Lba, BufferSize, Buffer) */
        uint64_t lba = a2, bsz = a3, buf_gpa = arg_n(ctx, 4);
        if (bsz == 0) { ret = XEFI_SUCCESS; break; }
        int dfb = dyn_fs_find_by_blk_gpa(a0);
        if (dfb >= 0) {
            uint64_t off = lba * 512ULL;
            if (off + bsz <= g_dyn_fs[dfb].img_size && bm_span(buf_gpa, bsz, g_ram_size)) {
                memcpy(g_ram + buf_gpa, g_dyn_fs[dfb].img + off, (size_t)bsz);
                ret = XEFI_SUCCESS;
            } else {
                ret = XEFI_DEVICE_ERROR;
            }
            break;
        }
        uint64_t base_lba = (a0 == g_blk_part_gpa) ? g_part_lba_start : 0ULL;
        uint64_t max_lba  = (a0 == g_blk_part_gpa) ? (g_part_lba_start + g_part_lba_count) : (g_raw_disk_size / 512ULL);
        g_blk_reads++;
        if (optical_boot && a0 == g_blk_part_gpa) {
            uint64_t blocks = bm_host_ahci_port_sectors(2), count = bsz / 2048;
            ret = XEFI_INVALID_PARAMETER;
            if (a1 == 1 && !(bsz % 2048) && lba <= blocks && count <= blocks - lba &&
                bm_span(buf_gpa,bsz,g_ram_size) && count <= UINT32_MAX)
                ret = (!count || bm_host_ahci_read(2, lba, (uint32_t)count, g_ram + buf_gpa))
                    ? XEFI_SUCCESS : XEFI_DEVICE_ERROR;
            break;
        }
        if (g_ahci_boot_port >= 0) {
            uint64_t nsec = bsz / 512ULL;
            if ((bsz % 512ULL) == 0 && base_lba + lba + nsec <= max_lba && bm_span(buf_gpa, bsz, g_ram_size)) {
                ret = bm_host_ahci_read(g_ahci_boot_port, base_lba + lba, (uint32_t)nsec, g_ram + buf_gpa)
                    ? XEFI_SUCCESS : XEFI_DEVICE_ERROR;
            } else {
                ret = XEFI_DEVICE_ERROR;
            }
        } else {
            uint64_t off = (base_lba + lba) * 512ULL;
            uint64_t max_off = max_lba * 512ULL;
            if (g_raw_disk && off + bsz <= max_off && off + bsz <= g_raw_disk_size && bm_span(buf_gpa, bsz, g_ram_size)) {
                memcpy(g_ram + buf_gpa, g_raw_disk + off, (size_t)bsz);
                ret = XEFI_SUCCESS;
            } else {
                ret = XEFI_DEVICE_ERROR;
            }
        }
        break;
    }
    case SVC_DISK_READ: {
        /* ReadDisk(This, MediaId, Offset, BufferSize, Buffer) */
        if (a0 != g_dsk_disk_gpa && a0 != g_dsk_part_gpa) {
            if (uefi_dyn_disk_io(ctx, false, a0, (uint32_t)a1, a2, a3, arg_n(ctx, 4), &ret)) {
                ctx->x[0] = 0;
                return;
            }
            break;
        }
        uint64_t doff = a2, bsz = a3, buf_gpa = arg_n(ctx, 4);
        uint64_t base_off = (a0 == g_dsk_part_gpa) ? (g_part_lba_start * 512ULL) : 0ULL;
        uint64_t max_off  = (a0 == g_dsk_part_gpa) ? ((g_part_lba_start + g_part_lba_count) * 512ULL) : g_raw_disk_size;
        uint64_t off = base_off + doff;
        if (g_ahci_boot_port >= 0) {
            if (off + bsz <= max_off && bm_span(buf_gpa, bsz, g_ram_size)) {
                uint64_t rem = bsz, cur_off = off, cur_dst = buf_gpa;
                ret = XEFI_SUCCESS;
                while (rem > 0) {
                    uint64_t slba = cur_off / 512ULL;
                    uint64_t soff = cur_off % 512ULL;
                    if (soff == 0 && rem >= 512ULL) {
                        uint32_t nsec = (uint32_t)(rem / 512ULL);
                        if (nsec > 128) nsec = 128;
                        if (!bm_host_ahci_read(g_ahci_boot_port, slba, nsec, g_ram + cur_dst)) {
                            ret = XEFI_DEVICE_ERROR; break;
                        }
                        uint64_t n = (uint64_t)nsec * 512ULL;
                        cur_off += n; cur_dst += n; rem -= n;
                    } else {
                        if (!bm_host_ahci_read(g_ahci_boot_port, slba, 1, g_blk_sec_bounce)) {
                            ret = XEFI_DEVICE_ERROR; break;
                        }
                        uint64_t n = 512ULL - soff;
                        if (n > rem) n = rem;
                        memcpy(g_ram + cur_dst, g_blk_sec_bounce + soff, (size_t)n);
                        cur_off += n; cur_dst += n; rem -= n;
                    }
                }
            } else {
                ret = XEFI_DEVICE_ERROR;
            }
        } else {
            if (g_raw_disk && off + bsz <= max_off && off + bsz <= g_raw_disk_size && bm_span(buf_gpa, bsz, g_ram_size)) {
                memcpy(g_ram + buf_gpa, g_raw_disk + off, (size_t)bsz);
                ret = XEFI_SUCCESS;
            } else {
                ret = XEFI_DEVICE_ERROR;
            }
        }
        break;
    }

    case SVC_BS_EXIT:
        if (!g_ebs_done) {
            if (g_img_depth > 0 && uefi_return_from_child(ctx, a1, a2, a3))
                return;
            fprintf(stderr,"[UEFI-X64] BS->Exit(handle=0x%llx, status=0x%llx) -> returning to Boot Picker\n",
                    (unsigned long long)a0,(unsigned long long)a1);
            g_image_exit_status = a1;
            g_image_exited = true;
            return;
        }
        ret = XEFI_UNSUPPORTED;
        break;

    default:
        if (dispatch_edk2_svc(ctx, id, a0, a1, a2, a3, &ret)) break;
        if (g_call_count < 64) {
            fb_console_puts("[UEFI-X64] unhandled svc=");
            fb_console_put_dec(id);
            fb_console_putc('\n');
        }
        ret = XEFI_UNSUPPORTED;
        break;
    }

    if (g_verbose_log && g_call_count <= 20 && id != SVC_OUT_STR && id != SVC_BS_SETMEM && id != SVC_BS_COPYMEM) {
        fb_console_puts("[U] #"); fb_console_put_dec(g_call_count);
        fb_console_puts(" svc="); fb_console_put_dec(id);
        fb_console_puts(" a0="); fb_console_put_hex(a0);
        fb_console_puts(" a1="); fb_console_put_hex(a1);
        fb_console_puts(" -> "); fb_console_put_hex(ret);
        fb_console_putc('\n');
    }
    ctx->x[0] = ret; /* RAX */
}

void bm_uefi_x64_dump_stats(void) {
    fb_console_puts("[UEFI-X64] calls="); fb_console_put_dec(g_call_count);
    fb_console_puts(" last_svc="); fb_console_put_dec(g_last_svc);
    fb_console_puts(" alloc_mb="); fb_console_put_dec((g_alloc_cur - X64_ALLOC_BASE) >> 20);
    fb_console_puts(" blk_rd="); fb_console_put_dec(g_blk_reads);
    fb_console_puts(" ebs="); fb_console_put_dec(g_ebs_done ? 1 : 0);
    fb_console_puts("\n  recent:");
    uint64_t start = g_call_count > 12 ? g_call_count - 12 : 0;
    for (uint64_t i = start; i < g_call_count; i++) {
        fb_console_putc(' '); fb_console_put_dec(g_svc_hist[i % 12]);
    }
    fb_console_putc('\n');
}
