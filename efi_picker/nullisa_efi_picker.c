/*
 * nullisa_efi_picker.c — Standalone x86_64 UEFI Apple-style Boot Picker
 * for NuLLiSA QEMU-EL1.
 *
 * Compiled with Clang freestanding PE32+ target (-target x86_64-unknown-windows)
 * + lld-link /subsystem:efi_application (zero external UEFI SDK/CRT deps).
 *
 * Features:
 *   - Runs directly inside OVMF on boot (zero Linux DRM Boot Picker delay,
 *     zero vmwgfx unbind/rebind, zero QEMU preload FIFO).
 *   - 0 ms direct UEFI chainload (gBS->LoadImage + gBS->StartImage) for
 *     Windows, Ventoy USB, FirPE, Linux, ISO, and bundled full EDK2 EFI Shell.
 *   - In-process hot switch UEFI (OVMF) -> Legacy BIOS (SeaBIOS) via QEMU
 *     nullisa-fwswitch I/O ports 0x514..0x517, passing exact OpenFirmware
 *     bootorder target without restarting QEMU or reallocating CMA/SVGA3-PT.
 *   - Full GOP anti-aliased rendering (reusing vmm/picker_font.h), keyboard
 *     (ConIn) + mouse (AbsolutePointer / SimplePointer) + 5s auto-boot countdown.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "../vmm/picker_font.h"

/* Required symbol for Clang/MSVC freestanding when large stack frames exist. */
int _fltused = 0;

/* ---- Minimal UEFI 2.7 ABI definitions (x86_64 MS ABI) ---- */
typedef uint64_t EFI_STATUS;
typedef void    *EFI_HANDLE;
typedef void    *EFI_EVENT;
typedef uint16_t CHAR16;
typedef uint64_t UINTN;
typedef int64_t  INTN;
typedef uint64_t EFI_PHYSICAL_ADDRESS;
typedef uint64_t EFI_VIRTUAL_ADDRESS;
typedef uint64_t EFI_LBA;

#define EFI_SUCCESS              0ULL
#define EFI_ERROR_BIT            (1ULL << 63)
#define EFI_ERROR(s)             (((s) & EFI_ERROR_BIT) != 0)
#define EFI_NOT_READY            (EFI_ERROR_BIT | 6ULL)

#define EVT_TIMER                0x80000000U
#define TPL_APPLICATION          4ULL
#define TIMER_CANCEL             0
#define TIMER_PERIODIC           1
#define TIMER_RELATIVE           2

#define ALL_HANDLES              0
#define BY_PROTOCOL              2
#define EFI_RESET_COLD           0
#define EFI_RESET_WARM           1
#define EFI_RESET_SHUTDOWN       2

#define EFI_FILE_MODE_READ       0x0000000000000001ULL

typedef struct {
    uint32_t Data1;
    uint16_t Data2;
    uint16_t Data3;
    uint8_t  Data4[8];
} EFI_GUID;

typedef struct {
    uint64_t Signature;
    uint32_t Revision;
    uint32_t HeaderSize;
    uint32_t CRC32;
    uint32_t Reserved;
} EFI_TABLE_HEADER;

typedef struct {
    uint16_t ScanCode;
    CHAR16   UnicodeChar;
} EFI_INPUT_KEY;

typedef struct _EFI_SIMPLE_TEXT_INPUT_PROTOCOL EFI_SIMPLE_TEXT_INPUT_PROTOCOL;
struct _EFI_SIMPLE_TEXT_INPUT_PROTOCOL {
    EFI_STATUS (*Reset)(EFI_SIMPLE_TEXT_INPUT_PROTOCOL *This, bool ExtendedVerification);
    EFI_STATUS (*ReadKeyStroke)(EFI_SIMPLE_TEXT_INPUT_PROTOCOL *This, EFI_INPUT_KEY *Key);
    EFI_EVENT  WaitForKey;
};

typedef struct _EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL;
struct _EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL {
    EFI_STATUS (*Reset)(EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL *This, bool ExtendedVerification);
    EFI_STATUS (*OutputString)(EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL *This, const CHAR16 *String);
    void      *TestString;
    void      *QueryMode;
    void      *SetMode;
    void      *SetAttribute;
    EFI_STATUS (*ClearScreen)(EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL *This);
    void      *SetCursorPosition;
    EFI_STATUS (*EnableCursor)(EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL *This, bool Visible);
    void      *Mode;
};

typedef struct __attribute__((packed)) {
    uint8_t  Type;
    uint8_t  SubType;
    uint16_t Length;
} EFI_DEVICE_PATH_PROTOCOL;

typedef struct {
    EFI_TABLE_HEADER Hdr;
    void *GetTime;
    void *SetTime;
    void *GetWakeupTime;
    void *SetWakeupTime;
    void *SetVirtualAddressMap;
    void *ConvertPointer;
    void *GetVariable;
    void *GetNextVariableName;
    void *SetVariable;
    void *GetNextHighMonotonicCount;
    void (*ResetSystem)(uint32_t ResetType, EFI_STATUS ResetStatus, UINTN DataSize, void *ResetData);
} EFI_RUNTIME_SERVICES;

typedef struct {
    EFI_TABLE_HEADER Hdr;
    void *RaiseTPL;
    void *RestoreTPL;
    void *AllocatePages;
    void *FreePages;
    void *GetMemoryMap;
    EFI_STATUS (*AllocatePool)(uint32_t PoolType, UINTN Size, void **Buffer);
    EFI_STATUS (*FreePool)(void *Buffer);
    EFI_STATUS (*CreateEvent)(uint32_t Type, UINTN NotifyTpl, void *NotifyFunction, void *NotifyContext, EFI_EVENT *Event);
    EFI_STATUS (*SetTimer)(EFI_EVENT Event, uint32_t Type, uint64_t TriggerTime);
    EFI_STATUS (*WaitForEvent)(UINTN NumberOfEvents, EFI_EVENT *Event, UINTN *Index);
    void *SignalEvent;
    EFI_STATUS (*CloseEvent)(EFI_EVENT Event);
    EFI_STATUS (*CheckEvent)(EFI_EVENT Event);
    void *InstallProtocolInterface;
    void *ReinstallProtocolInterface;
    void *UninstallProtocolInterface;
    EFI_STATUS (*HandleProtocol)(EFI_HANDLE Handle, const EFI_GUID *Protocol, void **Interface);
    void *Reserved;
    void *RegisterProtocolNotify;
    void *LocateHandle;
    void *LocateDevicePath;
    void *InstallConfigurationTable;
    EFI_STATUS (*LoadImage)(bool BootPolicy, EFI_HANDLE ParentImageHandle, EFI_DEVICE_PATH_PROTOCOL *DevicePath,
                            void *SourceBuffer, UINTN SourceSize, EFI_HANDLE *ImageHandle);
    EFI_STATUS (*StartImage)(EFI_HANDLE ImageHandle, UINTN *ExitDataSize, CHAR16 **ExitData);
    void *Exit;
    EFI_STATUS (*UnloadImage)(EFI_HANDLE ImageHandle);
    void *ExitBootServices;
    void *GetNextMonotonicCount;
    EFI_STATUS (*Stall)(UINTN Microseconds);
    EFI_STATUS (*SetWatchdogTimer)(UINTN Timeout, uint64_t WatchdogCode, UINTN DataSize, CHAR16 *WatchdogData);
    EFI_STATUS (*ConnectController)(EFI_HANDLE ControllerHandle, EFI_HANDLE *DriverImageHandle,
                                    EFI_DEVICE_PATH_PROTOCOL *RemainingDevicePath, bool Recursive);
    void *DisconnectController;
    void *OpenProtocol;
    void *CloseProtocol;
    void *OpenProtocolInformation;
    void *ProtocolsPerHandle;
    EFI_STATUS (*LocateHandleBuffer)(uint32_t SearchType, const EFI_GUID *Protocol, void *SearchKey,
                                     UINTN *NoHandles, EFI_HANDLE **Buffer);
    EFI_STATUS (*LocateProtocol)(const EFI_GUID *Protocol, void *Registration, void **Interface);
} EFI_BOOT_SERVICES;

typedef struct {
    EFI_TABLE_HEADER                Hdr;
    CHAR16                         *FirmwareVendor;
    uint32_t                        FirmwareRevision;
    EFI_HANDLE                      ConsoleInHandle;
    EFI_SIMPLE_TEXT_INPUT_PROTOCOL *ConIn;
    EFI_HANDLE                      ConsoleOutHandle;
    EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL *ConOut;
    EFI_HANDLE                      StandardErrorHandle;
    EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL *StdErr;
    EFI_RUNTIME_SERVICES           *RuntimeServices;
    EFI_BOOT_SERVICES              *BootServices;
    UINTN                           NumberOfTableEntries;
    void                           *ConfigurationTable;
} EFI_SYSTEM_TABLE;

/* GOP */
typedef struct {
    uint32_t Version;
    uint32_t HorizontalResolution;
    uint32_t VerticalResolution;
    uint32_t PixelFormat; /* 0 = RGBR, 1 = BGRR */
    uint32_t PixelInformation[4];
    uint32_t PixelsPerScanLine;
} EFI_GRAPHICS_OUTPUT_MODE_INFORMATION;

typedef struct {
    uint32_t MaxMode;
    uint32_t Mode;
    EFI_GRAPHICS_OUTPUT_MODE_INFORMATION *Info;
    UINTN SizeOfInfo;
    EFI_PHYSICAL_ADDRESS FrameBufferBase;
    UINTN FrameBufferSize;
} EFI_GRAPHICS_OUTPUT_PROTOCOL_MODE;

typedef struct _EFI_GRAPHICS_OUTPUT_PROTOCOL EFI_GRAPHICS_OUTPUT_PROTOCOL;
struct _EFI_GRAPHICS_OUTPUT_PROTOCOL {
    EFI_STATUS (*QueryMode)(EFI_GRAPHICS_OUTPUT_PROTOCOL *This, uint32_t ModeNumber, UINTN *SizeOfInfo,
                            EFI_GRAPHICS_OUTPUT_MODE_INFORMATION **Info);
    EFI_STATUS (*SetMode)(EFI_GRAPHICS_OUTPUT_PROTOCOL *This, uint32_t ModeNumber);
    void *Blt;
    EFI_GRAPHICS_OUTPUT_PROTOCOL_MODE *Mode;
};

/* Loaded Image */
typedef struct {
    uint32_t Revision;
    EFI_HANDLE ParentHandle;
    EFI_SYSTEM_TABLE *SystemTable;
    EFI_HANDLE DeviceHandle;
    EFI_DEVICE_PATH_PROTOCOL *FilePath;
    void *Reserved;
    uint32_t LoadOptionsSize;
    void *LoadOptions;
    void *ImageBase;
    uint64_t ImageSize;
    uint32_t ImageCodeType;
    uint32_t ImageDataType;
    void *Unload;
} EFI_LOADED_IMAGE_PROTOCOL;

/* File System */
typedef struct _EFI_FILE_PROTOCOL EFI_FILE_PROTOCOL;
struct _EFI_FILE_PROTOCOL {
    uint64_t Revision;
    EFI_STATUS (*Open)(EFI_FILE_PROTOCOL *This, EFI_FILE_PROTOCOL **NewHandle, const CHAR16 *FileName,
                       uint64_t OpenMode, uint64_t Attributes);
    EFI_STATUS (*Close)(EFI_FILE_PROTOCOL *This);
    void *Delete;
    EFI_STATUS (*Read)(EFI_FILE_PROTOCOL *This, UINTN *BufferSize, void *Buffer);
    void *Write;
    void *GetPosition;
    void *SetPosition;
    EFI_STATUS (*GetInfo)(EFI_FILE_PROTOCOL *This, const EFI_GUID *InformationType, UINTN *BufferSize, void *Buffer);
    void *SetInfo;
    void *Flush;
};

typedef struct _EFI_SIMPLE_FILE_SYSTEM_PROTOCOL EFI_SIMPLE_FILE_SYSTEM_PROTOCOL;
struct _EFI_SIMPLE_FILE_SYSTEM_PROTOCOL {
    uint64_t Revision;
    EFI_STATUS (*OpenVolume)(EFI_SIMPLE_FILE_SYSTEM_PROTOCOL *This, EFI_FILE_PROTOCOL **Root);
};

typedef struct {
    uint64_t Size;
    bool     ReadOnly;
    uint64_t VolumeSize;
    uint64_t FreeSpace;
    uint32_t BlockSize;
    CHAR16   VolumeLabel[1];
} EFI_FILE_SYSTEM_INFO;

/* Block I/O */
typedef struct {
    uint32_t MediaId;
    bool     RemovableMedia;
    bool     MediaPresent;
    bool     LogicalPartition;
    bool     ReadOnly;
    bool     WriteCaching;
    uint32_t BlockSize;
    uint32_t IoAlign;
    EFI_LBA  LastBlock;
} EFI_BLOCK_IO_MEDIA;

typedef struct _EFI_BLOCK_IO_PROTOCOL EFI_BLOCK_IO_PROTOCOL;
struct _EFI_BLOCK_IO_PROTOCOL {
    uint64_t Revision;
    EFI_BLOCK_IO_MEDIA *Media;
    EFI_STATUS (*Reset)(EFI_BLOCK_IO_PROTOCOL *This, bool ExtendedVerification);
    EFI_STATUS (*ReadBlocks)(EFI_BLOCK_IO_PROTOCOL *This, uint32_t MediaId, EFI_LBA Lba, UINTN BufferSize, void *Buffer);
    void *WriteBlocks;
    void *FlushBlocks;
};

/* Mouse / Pointer Protocols */
typedef struct {
    int32_t RelativeMovementX;
    int32_t RelativeMovementY;
    int32_t RelativeMovementZ;
    bool    LeftButton;
    bool    RightButton;
} EFI_SIMPLE_POINTER_STATE;

typedef struct {
    uint64_t ResolutionX;
    uint64_t ResolutionY;
    uint64_t ResolutionZ;
    bool     LeftButton;
    bool     RightButton;
} EFI_SIMPLE_POINTER_MODE;

typedef struct _EFI_SIMPLE_POINTER_PROTOCOL EFI_SIMPLE_POINTER_PROTOCOL;
struct _EFI_SIMPLE_POINTER_PROTOCOL {
    EFI_STATUS (*Reset)(EFI_SIMPLE_POINTER_PROTOCOL *This, bool ExtendedVerification);
    EFI_STATUS (*GetState)(EFI_SIMPLE_POINTER_PROTOCOL *This, EFI_SIMPLE_POINTER_STATE *State);
    EFI_EVENT  WaitForInput;
    EFI_SIMPLE_POINTER_MODE *Mode;
};

typedef struct {
    uint64_t CurrentX;
    uint64_t CurrentY;
    uint64_t CurrentZ;
    uint32_t ActiveButtons;
} EFI_ABSOLUTE_POINTER_STATE;

typedef struct {
    uint64_t AbsoluteMinX;
    uint64_t AbsoluteMinY;
    uint64_t AbsoluteMinZ;
    uint64_t AbsoluteMaxX;
    uint64_t AbsoluteMaxY;
    uint64_t AbsoluteMaxZ;
    uint32_t Attributes;
} EFI_ABSOLUTE_POINTER_MODE;

typedef struct _EFI_ABSOLUTE_POINTER_PROTOCOL EFI_ABSOLUTE_POINTER_PROTOCOL;
struct _EFI_ABSOLUTE_POINTER_PROTOCOL {
    EFI_STATUS (*Reset)(EFI_ABSOLUTE_POINTER_PROTOCOL *This, bool ExtendedVerification);
    EFI_STATUS (*GetState)(EFI_ABSOLUTE_POINTER_PROTOCOL *This, EFI_ABSOLUTE_POINTER_STATE *State);
    EFI_EVENT  WaitForInput;
    EFI_ABSOLUTE_POINTER_MODE *Mode;
};

/* GUIDs */
static const EFI_GUID gEfiGopGuid =
    {0x9042a9de, 0x23dc, 0x4a38, {0x96,0xfb,0x7a,0xde,0xd0,0x80,0x51,0x6a}};
static const EFI_GUID gEfiLoadedImageGuid =
    {0x5b1b31a1, 0x9562, 0x11d2, {0x8e,0x3f,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const EFI_GUID gEfiDevicePathGuid =
    {0x09576e91, 0x6d3f, 0x11d2, {0x8e,0x39,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const EFI_GUID gEfiSimpleFsGuid =
    {0x0964e5b22, 0x6459, 0x11d2, {0x8e,0x39,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const EFI_GUID gEfiFileSystemInfoGuid =
    {0x09576e93, 0x6d3f, 0x11d2, {0x8e,0x39,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const EFI_GUID gEfiBlockIoGuid =
    {0x964e5b21, 0x6459, 0x11d2, {0x8e,0x39,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const EFI_GUID gEfiSimplePointerGuid =
    {0x31878c87, 0x0b75, 0x11d5, {0x9a,0x4f,0x00,0x90,0x27,0x3f,0xc1,0x4d}};
static const EFI_GUID gEfiAbsolutePointerGuid =
    {0x8d59d32b, 0xc655, 0x4ae9, {0x9b,0x15,0xf2,0x59,0x04,0x99,0x2a,0x43}};

/* ---- Freestanding memory/string/port helpers ---- */
static EFI_SYSTEM_TABLE  *gST;
static EFI_BOOT_SERVICES *gBS;
static EFI_RUNTIME_SERVICES *gRT;
static EFI_HANDLE gImageHandle;
static EFI_HANDLE gSelfDevHandle;

static inline void outb(uint16_t port, uint8_t val) {
    __asm__ volatile("outb %0, %1" : : "a"(val), "Nd"(port));
}
static inline uint8_t inb(uint16_t port) {
    uint8_t v;
    __asm__ volatile("inb %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}

void *memset(void *dst, int c, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    while (n--) *p++ = (uint8_t)c;
    return dst;
}
void *memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n--) *d++ = *s++;
    return dst;
}
static int memcmp_u(const void *a, const void *b, size_t n) {
    const uint8_t *p = (const uint8_t *)a, *q = (const uint8_t *)b;
    for (size_t i = 0; i < n; i++) if (p[i] != q[i]) return (int)p[i] - (int)q[i];
    return 0;
}
static size_t slen(const char *s) {
    size_t n = 0;
    while (s && s[n]) n++;
    return n;
}
static void scpy(char *dst, const char *src, size_t max) {
    if (!max) return;
    size_t i = 0;
    while (src && src[i] && i + 1 < max) { dst[i] = src[i]; i++; }
    dst[i] = '\0';
}
static void scat(char *dst, const char *src, size_t max) {
    size_t n = slen(dst);
    if (n < max) scpy(dst + n, src, max - n);
}
static int scmp(const char *a, const char *b) {
    while (*a && *a == *b) { a++; b++; }
    return (unsigned char)*a - (unsigned char)*b;
}
static int sncmp(const char *a, const char *b, size_t n) {
    for (size_t i = 0; i < n; i++) {
        if (a[i] != b[i] || !a[i]) return (unsigned char)a[i] - (unsigned char)b[i];
    }
    return 0;
}
static char to_lower(char c) { return (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c; }
static bool str_icontains(const char *hay, const char *needle) {
    if (!hay || !needle || !needle[0]) return false;
    size_t nlen = slen(needle);
    for (size_t i = 0; hay[i]; i++) {
        size_t j = 0;
        while (j < nlen && hay[i + j] && to_lower(hay[i + j]) == to_lower(needle[j])) j++;
        if (j == nlen) return true;
    }
    return false;
}
static uint64_t parse_u64(const char *s) {
    uint64_t v = 0;
    while (s && *s >= '0' && *s <= '9') { v = v * 10 + (uint64_t)(*s - '0'); s++; }
    return v;
}
static void u64_to_str(uint64_t v, char *buf, size_t max) {
    char tmp[32];
    int n = 0;
    if (v == 0) tmp[n++] = '0';
    else while (v > 0 && n < 30) { tmp[n++] = (char)('0' + (v % 10)); v /= 10; }
    size_t i = 0;
    while (n > 0 && i + 1 < max) buf[i++] = tmp[--n];
    buf[i] = '\0';
}
static void w_to_ascii(const CHAR16 *ws, char *out, size_t max) {
    size_t i = 0;
    while (ws && ws[i] && i + 1 < max) {
        out[i] = (ws[i] >= 32 && ws[i] <= 126) ? (char)ws[i] : ' ';
        i++;
    }
    out[i] = '\0';
    while (i > 0 && out[i - 1] == ' ') out[--i] = '\0';
}

/* COM1 serial logger (for Fusion serial.log visibility) */
static void ser_putc(char c) {
    for (int t = 0; t < 2000; t++) {
        if (inb(0x3FD) & 0x20) break;
    }
    outb(0x3F8, (uint8_t)c);
}
static void ser_puts(const char *s) {
    while (s && *s) {
        if (*s == '\n') ser_putc('\r');
        ser_putc(*s++);
    }
}
static void ser_putu(uint64_t v) {
    char b[32];
    u64_to_str(v, b, sizeof(b));
    ser_puts(b);
}

/* ---- QEMU nullisa-fwswitch I/O port bridge (0x520..0x523) ---- */
#define FWSW_PORT_CMD  0x520U
#define FWSW_PORT_DATA 0x521U
#define FWSW_PORT_META 0x522U
#define FWSW_PORT_MODE 0x523U

static bool fwsw_present(void) { return inb(FWSW_PORT_CMD) == 0x4EU; }

static void fwsw_send_cmd(uint8_t cmd, const char *payload) {
    outb(FWSW_PORT_CMD, 0x00);
    if (payload) {
        for (size_t i = 0; payload[i]; i++) {
            outb(FWSW_PORT_DATA, (uint8_t)payload[i]);
        }
    }
    outb(FWSW_PORT_CMD, cmd);
}

/* ---- Host & QEMU device metadata ---- */
#define MAX_QDEVS 24
typedef struct {
    char     id[32];
    char     kind[12]; /* hd, cd, usb */
    uint64_t bytes;
    char     ofw_path[160];
    bool     used;
} QemuDevInfo;

static QemuDevInfo g_qdevs[MAX_QDEVS];
static int         g_qdev_cnt;
static uint32_t    g_host_cpus = 4;
static uint64_t    g_host_ram_mb = 4096;
static bool        g_host_svga3 = false;
static char        g_handoff[256];

static void read_fwsw_meta(void) {
    g_qdev_cnt = 0;
    g_handoff[0] = '\0';
    if (!fwsw_present()) return;

    outb(FWSW_PORT_CMD, 0x04); /* FWSW_CMD_RESET_META */
    static char buf[4096];
    size_t n = 0;
    while (n + 1 < sizeof(buf)) {
        uint8_t b = inb(FWSW_PORT_META);
        if (b == 0) break;
        buf[n++] = (char)b;
    }
    buf[n] = '\0';

    char *p = buf;
    while (*p) {
        char *eol = p;
        while (*eol && *eol != '\n') eol++;
        if (*eol == '\n') *eol++ = '\0';

        if (sncmp(p, "CPUS=", 5) == 0) {
            g_host_cpus = (uint32_t)parse_u64(p + 5);
        } else if (sncmp(p, "RAM_MB=", 7) == 0) {
            g_host_ram_mb = parse_u64(p + 7);
        } else if (sncmp(p, "SVGA3=", 6) == 0) {
            g_host_svga3 = (p[6] == '1');
        } else if (sncmp(p, "HANDOFF=", 8) == 0) {
            scpy(g_handoff, p + 8, sizeof(g_handoff));
        } else if (sncmp(p, "DEV=", 4) == 0 && g_qdev_cnt < MAX_QDEVS) {
            /* DEV=<id>|<kind>|<bytes>|<ofw_path> */
            QemuDevInfo *d = &g_qdevs[g_qdev_cnt];
            memset(d, 0, sizeof(*d));
            char *f1 = p + 4;
            char *sep1 = f1; while (*sep1 && *sep1 != '|') sep1++;
            if (*sep1 == '|') {
                *sep1++ = '\0';
                char *f2 = sep1;
                char *sep2 = f2; while (*sep2 && *sep2 != '|') sep2++;
                if (*sep2 == '|') {
                    *sep2++ = '\0';
                    char *f3 = sep2;
                    char *sep3 = f3; while (*sep3 && *sep3 != '|') sep3++;
                    if (*sep3 == '|') {
                        *sep3++ = '\0';
                        scpy(d->id, f1, sizeof(d->id));
                        scpy(d->kind, f2, sizeof(d->kind));
                        d->bytes = parse_u64(f3);
                        scpy(d->ofw_path, sep3, sizeof(d->ofw_path));
                        g_qdev_cnt++;
                    }
                }
            }
        }
        p = eol;
    }
}

/* ---- DevicePath helpers ---- */
static bool dp_is_end(const EFI_DEVICE_PATH_PROTOCOL *dp) {
    return !dp || (dp->Type == 0x7F && dp->SubType == 0xFF) || dp->Length < 4;
}
static const EFI_DEVICE_PATH_PROTOCOL *dp_next(const EFI_DEVICE_PATH_PROTOCOL *dp) {
    return (const EFI_DEVICE_PATH_PROTOCOL *)((const uint8_t *)dp + dp->Length);
}
static size_t dp_size_no_end(const EFI_DEVICE_PATH_PROTOCOL *dp) {
    size_t total = 0;
    while (!dp_is_end(dp)) {
        total += dp->Length;
        dp = dp_next(dp);
    }
    return total;
}

typedef struct {
    bool is_usb;
    bool is_cdrom;
    int  sata_port;
} DpProps;

static void inspect_device_path(const EFI_DEVICE_PATH_PROTOCOL *dp, DpProps *out) {
    memset(out, 0, sizeof(*out));
    out->sata_port = -1;
    while (!dp_is_end(dp)) {
        if (dp->Type == 0x03 && (dp->SubType == 0x05 || dp->SubType == 0x0F || dp->SubType == 0x10)) {
            out->is_usb = true;
        } else if (dp->Type == 0x03 && dp->SubType == 0x12 && dp->Length >= 6) {
            const uint16_t *p16 = (const uint16_t *)((const uint8_t *)dp + 4);
            out->sata_port = (int)p16[0];
        } else if (dp->Type == 0x04 && dp->SubType == 0x02) {
            out->is_cdrom = true;
        }
        dp = dp_next(dp);
    }
}

static bool dp_is_prefix(const EFI_DEVICE_PATH_PROTOCOL *prefix, const EFI_DEVICE_PATH_PROTOCOL *full) {
    size_t psz = dp_size_no_end(prefix);
    size_t fsz = dp_size_no_end(full);
    if (psz == 0 || psz > fsz) return false;
    return memcmp_u(prefix, full, psz) == 0;
}

static EFI_DEVICE_PATH_PROTOCOL *make_file_device_path(EFI_HANDLE dev_handle, const CHAR16 *file_path) {
    EFI_DEVICE_PATH_PROTOCOL *dev_dp = NULL;
    if (EFI_ERROR(gBS->HandleProtocol(dev_handle, &gEfiDevicePathGuid, (void **)&dev_dp)) || !dev_dp) {
        return NULL;
    }
    size_t dev_len = dp_size_no_end(dev_dp);
    size_t wlen = 0;
    while (file_path[wlen]) wlen++;
    size_t node_len = 4 + (wlen + 1) * 2;
    size_t total = dev_len + node_len + 4;

    uint8_t *buf = NULL;
    if (EFI_ERROR(gBS->AllocatePool(2 /* EfiLoaderData */, total, (void **)&buf)) || !buf) {
        return NULL;
    }
    memcpy(buf, dev_dp, dev_len);
    EFI_DEVICE_PATH_PROTOCOL *fn = (EFI_DEVICE_PATH_PROTOCOL *)(buf + dev_len);
    fn->Type = 0x04;
    fn->SubType = 0x04;
    fn->Length = (uint16_t)node_len;
    memcpy(buf + dev_len + 4, file_path, (wlen + 1) * 2);

    EFI_DEVICE_PATH_PROTOCOL *end = (EFI_DEVICE_PATH_PROTOCOL *)(buf + dev_len + node_len);
    end->Type = 0x7F;
    end->SubType = 0xFF;
    end->Length = 4;
    return (EFI_DEVICE_PATH_PROTOCOL *)buf;
}

/* ---- Boot card discovery ---- */
#define MAX_CARDS 32

typedef enum {
    CARD_UEFI = 0,
    CARD_BIOS,
} CardKind;

typedef struct {
    char       label[96];
    char       sub[140];
    CardKind   kind;
    bool       is_usb;
    bool       is_cdrom;
    bool       is_win;
    bool       bootable;
    int        sort_rank;

    /* For UEFI direct chainload */
    EFI_HANDLE fs_handle;
    CHAR16     efi_path[96];

    /* For BIOS hot-switch via nullisa-fwswitch */
    char       ofw_path[160];
} BootCard;

static BootCard g_cards[MAX_CARDS];
static int      g_card_cnt;

static bool file_exists(EFI_FILE_PROTOCOL *root, const CHAR16 *path) {
    EFI_FILE_PROTOCOL *f = NULL;
    if (EFI_ERROR(root->Open(root, &f, path, EFI_FILE_MODE_READ, 0)) || !f) {
        return false;
    }
    f->Close(f);
    return true;
}

static void wcpy(CHAR16 *dst, const CHAR16 *src, size_t max) {
    size_t i = 0;
    while (src && src[i] && i + 1 < max) { dst[i] = src[i]; i++; }
    dst[i] = 0;
}

static const QemuDevInfo *match_qdev_for_block(const DpProps *dp, uint64_t disk_bytes) {
    /* First try exact SATA port match (drive@N) */
    if (!dp->is_usb && dp->sata_port >= 0) {
        char pat[24];
        scpy(pat, "/drive@", sizeof(pat));
        char num[16];
        u64_to_str((uint64_t)dp->sata_port, num, sizeof(num));
        scat(pat, num, sizeof(pat));
        scat(pat, "/", sizeof(pat));
        for (int i = 0; i < g_qdev_cnt; i++) {
            if (str_icontains(g_qdevs[i].ofw_path, pat)) {
                return &g_qdevs[i];
            }
        }
    }
    /* Next match by kind + exact byte size */
    for (int i = 0; i < g_qdev_cnt; i++) {
        bool q_usb = (scmp(g_qdevs[i].kind, "usb") == 0);
        bool q_cd  = (scmp(g_qdevs[i].kind, "cd") == 0);
        if (q_usb != dp->is_usb) continue;
        if (dp->is_cdrom && !q_cd) continue;
        if (disk_bytes > 0 && g_qdevs[i].bytes == disk_bytes) {
            return &g_qdevs[i];
        }
    }
    /* Fallback: first unused matching kind */
    for (int i = 0; i < g_qdev_cnt; i++) {
        bool q_usb = (scmp(g_qdevs[i].kind, "usb") == 0);
        bool q_cd  = (scmp(g_qdevs[i].kind, "cd") == 0);
        if (g_qdevs[i].used) continue;
        if (dp->is_usb && q_usb) return &g_qdevs[i];
        if (dp->is_cdrom && q_cd) return &g_qdevs[i];
        if (!dp->is_usb && !dp->is_cdrom && !q_usb && !q_cd) return &g_qdevs[i];
    }
    return NULL;
}

static void format_size_label(uint64_t bytes, char *out, size_t max) {
    char num[32];
    if (bytes >= (1ULL << 30)) {
        u64_to_str(bytes >> 30, num, sizeof(num));
        scpy(out, num, max);
        scat(out, " GB", max);
    } else if (bytes >= (1ULL << 20)) {
        u64_to_str(bytes >> 20, num, sizeof(num));
        scpy(out, num, max);
        scat(out, " MB", max);
    } else {
        scpy(out, "Disk", max);
    }
}

static void connect_all_controllers(void) {
    UINTN count = 0;
    EFI_HANDLE *handles = NULL;
    if (EFI_ERROR(gBS->LocateHandleBuffer(ALL_HANDLES, NULL, NULL, &count, &handles)) || !handles) {
        return;
    }
    for (UINTN i = 0; i < count; i++) {
        (void)gBS->ConnectController(handles[i], NULL, NULL, true);
    }
    gBS->FreePool(handles);
}

static void scan_boot_entries(void) {
    g_card_cnt = 0;
    read_fwsw_meta();

    EFI_DEVICE_PATH_PROTOCOL *self_dp = NULL;
    if (gSelfDevHandle) {
        (void)gBS->HandleProtocol(gSelfDevHandle, &gEfiDevicePathGuid, (void **)&self_dp);
    }

    /* 1. Discover UEFI bootable filesystems (0ms LoadImage + StartImage). */
    UINTN fs_count = 0;
    EFI_HANDLE *fs_handles = NULL;
    if (!EFI_ERROR(gBS->LocateHandleBuffer(BY_PROTOCOL, &gEfiSimpleFsGuid, NULL, &fs_count, &fs_handles))) {
        static const CHAR16 *kLoaders[] = {
            L"\\EFI\\Microsoft\\Boot\\bootmgfw.efi",
            L"\\EFI\\BOOT\\BOOTX64.EFI",
            L"\\EFI\\ubuntu\\grubx64.efi",
            L"\\EFI\\debian\\grubx64.efi",
            L"\\EFI\\fedora\\grubx64.efi",
            L"\\EFI\\arch\\grubx64.efi",
            L"\\EFI\\systemd\\systemd-bootx64.efi",
        };
        for (UINTN i = 0; i < fs_count && g_card_cnt < MAX_CARDS; i++) {
            EFI_HANDLE h = fs_handles[i];
            if (h == gSelfDevHandle) continue;

            EFI_SIMPLE_FILE_SYSTEM_PROTOCOL *sfs = NULL;
            EFI_FILE_PROTOCOL *root = NULL;
            if (EFI_ERROR(gBS->HandleProtocol(h, &gEfiSimpleFsGuid, (void **)&sfs)) || !sfs) continue;
            if (EFI_ERROR(sfs->OpenVolume(sfs, &root)) || !root) continue;

            /* Skip NullisaPicker virtual ESP if present on any handle */
            if (file_exists(root, L"\\EFI\\NULLISA\\PICKER.TAG") ||
                file_exists(root, L"\\EFI\\NULLISA\\SHELLX64.EFI")) {
                root->Close(root);
                continue;
            }

            const CHAR16 *found_loader = NULL;
            bool is_win = false;
            bool is_ventoy = file_exists(root, L"\\ventoy\\ventoy.json") ||
                             file_exists(root, L"\\EFI\\BOOT\\grubx64_real.efi") ||
                             file_exists(root, L"\\grub\\grub.cfg");

            for (size_t li = 0; li < sizeof(kLoaders) / sizeof(kLoaders[0]); li++) {
                if (file_exists(root, kLoaders[li])) {
                    found_loader = kLoaders[li];
                    if (li == 0) is_win = true;
                    break;
                }
            }
            if (!found_loader) {
                root->Close(root);
                continue;
            }

            char vol_label[64];
            vol_label[0] = '\0';
            uint8_t info_buf[256];
            UINTN info_sz = sizeof(info_buf);
            if (!EFI_ERROR(root->GetInfo(root, &gEfiFileSystemInfoGuid, &info_sz, info_buf))) {
                EFI_FILE_SYSTEM_INFO *fi = (EFI_FILE_SYSTEM_INFO *)info_buf;
                w_to_ascii(fi->VolumeLabel, vol_label, sizeof(vol_label));
            }
            root->Close(root);

            if (str_icontains(vol_label, "VTOY") || str_icontains(vol_label, "VENTOY")) {
                is_ventoy = true;
            }

            DpProps dp;
            EFI_DEVICE_PATH_PROTOCOL *hdp = NULL;
            if (!EFI_ERROR(gBS->HandleProtocol(h, &gEfiDevicePathGuid, (void **)&hdp)) && hdp) {
                inspect_device_path(hdp, &dp);
            } else {
                memset(&dp, 0, sizeof(dp));
                dp.sata_port = -1;
            }

            BootCard *c = &g_cards[g_card_cnt++];
            memset(c, 0, sizeof(*c));
            c->kind = CARD_UEFI;
            c->fs_handle = h;
            wcpy(c->efi_path, found_loader, 96);
            c->is_usb = dp.is_usb;
            c->is_cdrom = dp.is_cdrom;
            c->is_win = is_win && !dp.is_usb && !is_ventoy;
            c->bootable = true;

            if (c->is_win) {
                scpy(c->label, "Windows", sizeof(c->label));
                c->sort_rank = 10;
            } else if (is_ventoy) {
                scpy(c->label, dp.is_usb ? "Ventoy USB" : "Ventoy", sizeof(c->label));
                c->sort_rank = dp.is_usb ? 30 : 15;
            } else if (dp.is_cdrom) {
                scpy(c->label, vol_label[0] ? vol_label : "CD/DVD Media", sizeof(c->label));
                c->sort_rank = 50;
            } else if (dp.is_usb) {
                scpy(c->label, vol_label[0] ? vol_label : "USB Drive", sizeof(c->label));
                c->sort_rank = 35;
            } else {
                scpy(c->label, vol_label[0] ? vol_label : "UEFI OS", sizeof(c->label));
                c->sort_rank = 20;
            }

            char loader_ascii[96];
            w_to_ascii(found_loader, loader_ascii, sizeof(loader_ascii));
            scpy(c->sub, "UEFI (Direct)   /   ", sizeof(c->sub));
            scat(c->sub, loader_ascii, sizeof(c->sub));
        }
        if (fs_handles) gBS->FreePool(fs_handles);
    }

    /* 2. Discover Legacy BIOS (SeaBIOS) whole-disk / CD-ROM candidates. */
    UINTN blk_count = 0;
    EFI_HANDLE *blk_handles = NULL;
    if (fwsw_present() &&
        !EFI_ERROR(gBS->LocateHandleBuffer(BY_PROTOCOL, &gEfiBlockIoGuid, NULL, &blk_count, &blk_handles))) {
        uint8_t *sec = NULL;
        (void)gBS->AllocatePool(2, 4096, (void **)&sec);
        for (UINTN i = 0; i < blk_count && g_card_cnt < MAX_CARDS && sec; i++) {
            EFI_HANDLE h = blk_handles[i];
            EFI_BLOCK_IO_PROTOCOL *bio = NULL;
            if (EFI_ERROR(gBS->HandleProtocol(h, &gEfiBlockIoGuid, (void **)&bio)) || !bio || !bio->Media) continue;
            if (!bio->Media->MediaPresent || bio->Media->LogicalPartition) continue;

            EFI_DEVICE_PATH_PROTOCOL *bdp = NULL;
            if (EFI_ERROR(gBS->HandleProtocol(h, &gEfiDevicePathGuid, (void **)&bdp)) || !bdp) continue;
            /* Exclude the whole disk that hosts NullisaPicker itself */
            if (self_dp && dp_is_prefix(bdp, self_dp)) continue;

            DpProps dp;
            inspect_device_path(bdp, &dp);
            uint32_t bsz = bio->Media->BlockSize;
            if (bsz == 0 || bsz > 4096) continue;
            uint64_t disk_bytes = (bio->Media->LastBlock + 1ULL) * (uint64_t)bsz;
            if (bsz == 2048) dp.is_cdrom = true;

            const QemuDevInfo *qd = match_qdev_for_block(&dp, disk_bytes);
            if (!qd || !qd->ofw_path[0]) continue;

            bool has_bios = false;
            bool is_ventoy = false;
            if (dp.is_cdrom && bsz == 2048) {
                memset(sec, 0, 2048);
                if (!EFI_ERROR(bio->ReadBlocks(bio, bio->Media->MediaId, 17, 2048, sec))) {
                    if (sec[0] == 0 && memcmp_u(sec + 1, "CD001", 5) == 0 &&
                        memcmp_u(sec + 7, "EL TORITO SPECIFICATION", 23) == 0) {
                        has_bios = true;
                    }
                }
            } else if (bsz == 512) {
                memset(sec, 0, 512);
                if (!EFI_ERROR(bio->ReadBlocks(bio, bio->Media->MediaId, 0, 512, sec))) {
                    if (sec[510] == 0x55 && sec[511] == 0xAA) {
                        bool nonzero_code = false;
                        for (int k = 0; k < 440; k++) {
                            if (sec[k] != 0) { nonzero_code = true; break; }
                        }
                        bool has_active = false;
                        bool only_gpt = true;
                        for (int p = 0; p < 4; p++) {
                            uint8_t *pe = sec + 446 + p * 16;
                            if (pe[0] == 0x80) has_active = true;
                            if (pe[4] != 0 && pe[4] != 0xEE) only_gpt = false;
                        }
                        for (int k = 0; k < 434; k++) {
                            if (memcmp_u(sec + k, "Ventoy", 6) == 0 || memcmp_u(sec + k, "GRUB", 4) == 0) {
                                is_ventoy = true;
                            }
                        }
                        if (nonzero_code && (has_active || !only_gpt || is_ventoy)) {
                            has_bios = true;
                        }
                    }
                }
            }

            if (!has_bios) continue;

            BootCard *c = &g_cards[g_card_cnt++];
            memset(c, 0, sizeof(*c));
            c->kind = CARD_BIOS;
            c->is_usb = dp.is_usb;
            c->is_cdrom = dp.is_cdrom;
            c->bootable = true;
            scpy(c->ofw_path, qd->ofw_path, sizeof(c->ofw_path));

            char sz_str[32];
            format_size_label(disk_bytes, sz_str, sizeof(sz_str));
            if (is_ventoy) {
                scpy(c->label, "Ventoy BIOS", sizeof(c->label));
                c->sort_rank = 40;
            } else if (dp.is_cdrom) {
                scpy(c->label, "CD/DVD BIOS", sizeof(c->label));
                c->sort_rank = 55;
            } else if (dp.is_usb) {
                scpy(c->label, "USB BIOS (", sizeof(c->label));
                scat(c->label, sz_str, sizeof(c->label));
                scat(c->label, ")", sizeof(c->label));
                c->sort_rank = 42;
            } else {
                scpy(c->label, "Legacy Disk (", sizeof(c->label));
                scat(c->label, sz_str, sizeof(c->label));
                scat(c->label, ")", sizeof(c->label));
                c->sort_rank = 25;
            }
            scpy(c->sub, "Legacy BIOS (Hot-Switch SeaBIOS)   /   ", sizeof(c->sub));
            scat(c->sub, qd->id, sizeof(c->sub));
        }
        if (sec) gBS->FreePool(sec);
        if (blk_handles) gBS->FreePool(blk_handles);
    }

    /* Insertion sort by sort_rank */
    for (int i = 1; i < g_card_cnt; i++) {
        BootCard key = g_cards[i];
        int j = i - 1;
        while (j >= 0 && g_cards[j].sort_rank > key.sort_rank) {
            g_cards[j + 1] = g_cards[j];
            j--;
        }
        g_cards[j + 1] = key;
    }

    if (g_card_cnt == 0) {
        BootCard *c = &g_cards[g_card_cnt++];
        memset(c, 0, sizeof(*c));
        scpy(c->label, "No bootable media", sizeof(c->label));
        scpy(c->sub, "Attach a disk/USB/ISO and press R, or open EFI Shell", sizeof(c->sub));
        c->kind = CARD_UEFI;
        c->bootable = false;
    }
}

/* ---- Integer/Fixed-point Apple-style UI rendering (zero libm) ---- */
#define SCENE_W 1024U
#define SCENE_H 768U

enum {
    COL_WHITE = 0xf5f7ff,
    COL_MUTED = 0xa4afc3,
    COL_BLUE  = 0x5599ff,
    PAGE_SZ   = 5,
    DOCK_CNT  = 4,
    HIT_NONE  = -1,
    HIT_ARROW = -2,
    HIT_PREV  = -7,
    HIT_NEXT  = -8,
    HIT_RESCAN = -9,
    HIT_DOCK  = -20,
};

static const char *g_dock_labels[DOCK_CNT] = {"EFI Shell", "Legacy BIOS", "Restart", "Shut Down"};

typedef struct {
    EFI_GRAPHICS_OUTPUT_PROTOCOL *gop;
    uint32_t host_w, host_h, host_ppsl;
    bool     rgb_order; /* true if PixelRedGreenBlueReserved8BitPerColor */
    uint32_t *fb;

    uint32_t *back;
    uint32_t *front;

    EFI_ABSOLUTE_POINTER_PROTOCOL *abs_ptr[4];
    int abs_cnt;
    EFI_SIMPLE_POINTER_PROTOCOL *rel_ptr[4];
    int rel_cnt;
    bool prev_btn;

    int sel, dock, hover;
    int mx, my;
    bool countdown;
    char status[128];
} UiCtx;

static int clamp_i(int64_t v, int lo, int hi) {
    return v < lo ? lo : v > hi ? hi : (int)v;
}
static int iabs(int v) { return v < 0 ? -v : v; }

static uint32_t isqrt32(uint32_t n) {
    uint32_t x = n, y = 0, b = 1U << 30;
    while (b > x) b >>= 2;
    while (b != 0) {
        if (x >= y + b) { x -= y + b; y = (y >> 1) + b; }
        else y >>= 1;
        b >>= 2;
    }
    return y;
}

static uint32_t blend_rgb(uint32_t a, uint32_t b, unsigned t) {
    unsigned rb = ((a & 0xff00ffU) * (256U - t) + (b & 0xff00ffU) * t) >> 8;
    unsigned g  = ((a & 0x00ff00U) * (256U - t) + (b & 0x00ff00U) * t) >> 8;
    return (rb & 0xff00ffU) | (g & 0x00ff00U);
}

static void put_px(UiCtx *u, int x, int y, uint32_t col, int alpha) {
    if ((unsigned)x >= SCENE_W || (unsigned)y >= SCENE_H || alpha <= 0) return;
    uint32_t *p = u->back + (size_t)y * SCENE_W + (size_t)x;
    *p = (alpha >= 256) ? col : blend_rgb(*p, col, (unsigned)alpha);
}

/* Fixed-point (1/16 px) anti-aliased rounded rectangle SDF */
static void draw_box(UiCtx *u, int x, int y, int w, int h, int r, uint32_t col) {
    if (r < 0) r = 0;
    if (r * 2 > w) r = w / 2;
    if (r * 2 > h) r = h / 2;
    int r16 = r * 16;
    int hx = w * 8;
    int hy = h * 8;
    for (int j = 0; j < h; j++) {
        int dy = iabs(j * 16 + 8 - hy) - (hy - r16);
        if (dy < 0) dy = 0;
        for (int i = 0; i < w; i++) {
            int dx = iabs(i * 16 + 8 - hx) - (hx - r16);
            if (dx < 0) dx = 0;
            int a;
            if (dx == 0 && dy == 0) {
                a = 256;
            } else {
                uint32_t dist16 = isqrt32((uint32_t)(dx * dx + dy * dy));
                int edge16 = r16 + 8 - (int)dist16;
                a = clamp_i(edge16 * 16, 0, 256);
            }
            if (a > 0) put_px(u, x + i, y + j, col, a);
        }
    }
}

static void draw_circle(UiCtx *u, int x, int y, int r, uint32_t col) {
    draw_box(u, x - r, y - r, 2 * r, 2 * r, r, col);
}

static void draw_line(UiCtx *u, int x0, int y0, int x1, int y1, uint32_t col) {
    int n = iabs(x1 - x0) + iabs(y1 - y0);
    if (n == 0) { draw_circle(u, x0, y0, 1, col); return; }
    for (int i = 0; i <= n; i++)
        draw_circle(u, x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, 1, col);
}

static const unsigned char *font_glyph(int c, int size) {
    int idx = (c >= 32 && c <= 126) ? (c - 32) : 31;
    return (size == 14) ? glyph14[idx] : glyph22[idx];
}

static int text_width(const char *s, int size) {
    int w = 0;
    while (s && *s) w += *font_glyph((unsigned char)*s++, size);
    return w;
}

static void draw_text_cx(UiCtx *u, int cx, int y, const char *s, int size, int max_w, uint32_t col) {
    char tmp[256];
    scpy(tmp, s, sizeof(tmp));
    int n = (int)slen(tmp);
    if (text_width(tmp, size) > max_w) {
        while (n > 0 && text_width(tmp, size) > max_w - 3 * size / 2) tmp[--n] = '\0';
        if (n < 252) scat(tmp, "...", sizeof(tmp));
    }
    int x = cx - text_width(tmp, size) / 2;
    for (const char *p = tmp; *p; p++) {
        const unsigned char *g = font_glyph((unsigned char)*p, size);
        for (int j = 0; j < size + 6; j++)
            for (int i = 0; i < size + 4; i++)
                put_px(u, x + i, y + j, col, g[1 + j * (size + 4) + i]);
        x += *g;
    }
}

static void draw_card_icon(UiCtx *u, int x, int y, const BootCard *c) {
    if (c->is_usb) {
        draw_box(u, x - 16, y - 48, 32, 22, 3, 0xd8e1ec);
        draw_box(u, x - 11, y - 42, 7, 8, 1, 0x3b4658);
        draw_box(u, x + 4, y - 42, 7, 8, 1, 0x3b4658);
        draw_box(u, x - 26, y - 28, 52, 62, 10, 0x5c6b80);
        draw_box(u, x - 23, y - 25, 46, 56, 8, 0x2d3748);
        draw_box(u, x - 23, y - 25, 46, 8, 4, 0xff4f00);
        draw_line(u, x, y - 10, x, y + 14, 0xc8d3e2);
        draw_circle(u, x, y + 15, 4, 0x55d8bc);
        draw_line(u, x, y + 6, x - 9, y - 2, 0xc8d3e2);
        draw_circle(u, x - 9, y - 4, 3, 0xc8d3e2);
        draw_line(u, x, y + 2, x + 9, y - 5, 0xc8d3e2);
        draw_box(u, x + 6, y - 9, 6, 6, 1, 0xc8d3e2);
        draw_circle(u, x, y + 25, 2, 0x20a275);
        return;
    }
    if (c->is_cdrom) {
        draw_circle(u, x, y, 37, 0xc8d3e2);
        for (int j = -35; j <= 35; j++) {
            for (int i = -35; i <= 35; i++) {
                int r2 = i * i + j * j;
                if (r2 < 1225 && r2 > 144) {
                    int diag = iabs(i + j);
                    unsigned t = (unsigned)clamp_i(240 - diag * 4, 40, 240);
                    put_px(u, x + i, y + j, blend_rgb(0x8693aa, COL_WHITE, t), 256);
                }
            }
        }
        draw_circle(u, x, y, 14, 0x768297);
        draw_circle(u, x, y, 12, 0xdce5f0);
        draw_circle(u, x, y, 9, 0x232936);
        return;
    }
    draw_box(u, x - 40, y + 24, 80, 15, 6, 0x68778c);
    draw_box(u, x - 40, y + 22, 80, 12, 6, 0xc2cbd8);
    draw_box(u, x - 34, y + 27, 46, 3, 1, 0x637086);
    draw_circle(u, x + 29, y + 28, 3, 0x20a275);
    if (c->kind == CARD_BIOS) {
        for (int i = 0; i < 6; i++) draw_box(u, x - 31, y - 37 + 9 * i, 62, 4, 1, 0xc8d3e2);
        draw_box(u, x - 25, y - 44, 50, 58, 5, 0x64748b);
        draw_box(u, x - 21, y - 40, 42, 50, 4, 0x334155);
        draw_circle(u, x - 14, y - 33, 3, 0xf7b955);
    } else if (c->is_win) {
        for (int i = 0; i < 4; i++)
            draw_box(u, x - 29 + 31 * (i % 2), y - 45 + 31 * (i / 2), 27, 27, 3,
                     blend_rgb(0x48caff, 0x0672df, (unsigned)(i * 75)));
    } else {
        draw_box(u, x - 34, y - 39, 68, 52, 8, 0x55d8bc);
        draw_box(u, x - 31, y - 36, 62, 46, 6, 0x122d32);
        draw_line(u, x - 19, y - 23, x - 9, y - 13, COL_WHITE);
        draw_line(u, x - 9, y - 13, x - 19, y - 3, COL_WHITE);
        draw_box(u, x - 3, y - 5, 19, 3, 1, 0x69eac6);
    }
}

static int first_card_idx(const UiCtx *u) { return (u->sel / PAGE_SZ) * PAGE_SZ; }
static int card_center_x(const UiCtx *u, int i) {
    int first = first_card_idx(u);
    int n = clamp_i(g_card_cnt - first, 1, PAGE_SZ);
    return (int)(SCENE_W / 2) + (2 * (i - first) - n + 1) * 90;
}

static int ui_hit(const UiCtx *u) {
    int x = u->mx, y = u->my, cx = (int)(SCENE_W / 2);
    int first = first_card_idx(u);
    if (iabs(x - cx) < 76 && iabs(y - 155) < 22) return HIT_RESCAN;
    if (y >= 212 && y < 404) {
        for (int i = first; i < g_card_cnt && i < first + PAGE_SZ; i++)
            if (iabs(x - card_center_x(u, i)) < 82) return i;
        if (x < cx - 445 && first > 0) return HIT_PREV;
        if (x > cx + 445 && first + PAGE_SZ < g_card_cnt) return HIT_NEXT;
    }
    int dx = x - card_center_x(u, u->sel), dy = y - 444;
    if (dx * dx + dy * dy <= 400) return HIT_ARROW;
    for (int i = 0; i < DOCK_CNT; i++) {
        int bx = cx + (2 * i - (DOCK_CNT - 1)) * 88;
        if (iabs(x - bx) < 76 && iabs(y - 662) < 23) return HIT_DOCK + i;
    }
    return HIT_NONE;
}

static void render_scene(UiCtx *u, int sec_left) {
    int cx = (int)(SCENE_W / 2);
    char s[256], num[32];

    for (unsigned y = 0; y < SCENE_H; y++) {
        uint32_t col = blend_rgb(0x181c24, 0x101217, (256U * y) / SCENE_H);
        uint32_t *row = u->back + (size_t)y * SCENE_W;
        for (unsigned x = 0; x < SCENE_W; x++) row[x] = col;
    }

    draw_text_cx(u, cx, 58, "NuLLiSA", 22, 320, COL_WHITE);
    scpy(s, "QEMU-EL1 UEFI   /   ", sizeof(s));
    u64_to_str(g_host_cpus, num, sizeof(num));
    scat(s, num, sizeof(s));
    scat(s, " Cores   /   ", sizeof(s));
    u64_to_str(g_host_ram_mb, num, sizeof(num));
    scat(s, num, sizeof(s));
    scat(s, " MiB RAM", sizeof(s));
    if (g_host_svga3) scat(s, "   /   SVGA3 3D", sizeof(s));
    draw_text_cx(u, cx, 96, s, 14, 720, COL_MUTED);

    draw_box(u, cx - 76, 134, 152, 42, 21, u->hover == HIT_RESCAN ? 0x404b60 : 0x252b35);
    draw_text_cx(u, cx, 146, "Rescan  (R)", 14, 144, COL_WHITE);

    int first = first_card_idx(u);
    for (int i = first; i < g_card_cnt && i < first + PAGE_SZ; i++) {
        int x = card_center_x(u, i);
        bool active = (i == u->sel);
        uint32_t border = (active && u->dock < 0) ? COL_BLUE : (u->hover == i ? 0xa9b9cf : 0x37404f);
        draw_box(u, x - 82, 212, 164, 192, 20, border);
        draw_box(u, x - 79, 215, 158, 186, 17, u->hover == i ? 0x313b4d : 0x232936);
        draw_card_icon(u, x, 292, &g_cards[i]);
        draw_text_cx(u, x, 352, g_cards[i].label, 14, 146, COL_WHITE);
        if (g_cards[i].kind == CARD_BIOS) {
            draw_box(u, x - 26, 376, 52, 18, 5, 0xf7b955);
            draw_text_cx(u, x, 377, "BIOS", 14, 48, 0x232936);
        } else if (g_cards[i].is_usb) {
            draw_box(u, x - 24, 376, 48, 18, 5, 0xff4f00);
            draw_text_cx(u, x, 377, "USB", 14, 44, COL_WHITE);
        } else if (g_cards[i].bootable) {
            draw_box(u, x - 26, 376, 52, 18, 5, 0x315fa8);
            draw_text_cx(u, x, 377, "UEFI", 14, 48, COL_WHITE);
        }
    }

    if (first > 0)
        draw_text_cx(u, cx - 470, 290, "<", 22, 40, u->hover == HIT_PREV ? COL_BLUE : COL_WHITE);
    if (first + PAGE_SZ < g_card_cnt)
        draw_text_cx(u, cx + 470, 290, ">", 22, 40, u->hover == HIT_NEXT ? COL_BLUE : COL_WHITE);

    int ax = card_center_x(u, u->sel);
    draw_circle(u, ax, 444, 20, u->hover == HIT_ARROW ? COL_BLUE : COL_WHITE);
    draw_line(u, ax, 434, ax, 453, 0x1a2233);
    draw_line(u, ax - 8, 442, ax, 434, 0x1a2233);
    draw_line(u, ax + 8, 442, ax, 434, 0x1a2233);

    const BootCard *c = &g_cards[u->sel];
    draw_text_cx(u, cx, 502, c->label, 22, 940, COL_WHITE);
    draw_text_cx(u, cx, 538, c->sub, 14, 980, COL_MUTED);

    if (u->status[0]) {
        draw_box(u, cx - 250, 584, 500, 36, 18, 0x293348);
        draw_text_cx(u, cx, 593, u->status, 14, 480, COL_WHITE);
    } else if (u->countdown && sec_left > 0) {
        draw_box(u, cx - 260, 582, 520, 40, 20, 0x2ea043);
        draw_box(u, cx - 258, 584, 516, 36, 18, 0x1b3326);
        scpy(s, "Auto-booting in ", sizeof(s));
        u64_to_str((uint64_t)sec_left, num, sizeof(num));
        scat(s, num, sizeof(s));
        scat(s, "s   /   Instant UEFI Ready   /   Enter to boot", sizeof(s));
        draw_text_cx(u, cx, 593, s, 14, 496, COL_WHITE);
    }

    for (int i = 0; i < DOCK_CNT; i++) {
        int bx = cx + (2 * i - (DOCK_CNT - 1)) * 88;
        uint32_t bg = (u->dock == i) ? 0x315fa8 : (u->hover == HIT_DOCK + i ? 0x404b60 : 0x252b35);
        draw_box(u, bx - 76, 639, 152, 46, 23, bg);
        draw_text_cx(u, bx + 12, 653, g_dock_labels[i], 14, 108, COL_WHITE);
        int ix = bx - 51;
        if (i == 0) {
            draw_text_cx(u, ix, 652, ">_", 14, 28, COL_WHITE);
        } else if (i == 1) {
            draw_box(u, ix - 9, 654, 18, 16, 3, 0xf7b955);
            draw_box(u, ix - 6, 657, 12, 10, 2, bg);
            draw_box(u, ix - 3, 660, 6, 4, 1, 0xf7b955);
        } else {
            draw_circle(u, ix, 662, 9, COL_WHITE);
            draw_circle(u, ix, 662, 7, bg);
            draw_box(u, ix - 4, 652, 8, 6, 1, bg);
            if (i == 3) draw_box(u, ix - 1, 651, 2, 11, 1, COL_WHITE);
            else {
                draw_line(u, ix + 3, 650, ix + 3, 656, COL_WHITE);
                draw_line(u, ix + 3, 656, ix + 9, 656, COL_WHITE);
            }
        }
    }
    draw_text_cx(u, cx, 722, "Arrows select  /  Enter boot  /  B Legacy BIOS  /  S EFI Shell  /  R Rescan  /  Ctrl+Alt+Bksp return",
                 14, 996, COL_MUTED);
}

static uint32_t rgb_to_gop(uint32_t c, bool rgb_order) {
    if (!rgb_order) return c;
    return ((c & 0xFFU) << 16) | (c & 0xFF00U) | ((c >> 16) & 0xFFU);
}

static void clear_gop_bg(UiCtx *u, uint32_t col) {
    if (!u->fb) return;
    uint32_t px = rgb_to_gop(col, u->rgb_order);
    for (uint32_t y = 0; y < u->host_h; y++) {
        uint32_t *row = u->fb + (size_t)y * u->host_ppsl;
        for (uint32_t x = 0; x < u->host_w; x++) row[x] = px;
    }
}

static void present_scene(UiCtx *u) {
    if (!u->fb || !u->back || !u->front) return;
    memcpy(u->front, u->back, (size_t)SCENE_W * SCENE_H * 4u);

    static const uint16_t mask[22] = {
        1,3,7,15,31,63,127,255,511,1023,2047,4095,8191,16383,32767,511,927,911,1799,1795,3840,1536
    };
    for (unsigned y = 0; y < 22 && (unsigned)u->my + y < SCENE_H; y++) {
        for (unsigned x = 0; x < 16 && (unsigned)u->mx + x < SCENE_W; x++) {
            int b = 1 << x;
            if (!(mask[y] & b)) continue;
            bool inner = y && y < 21 && (mask[y - 1] & mask[y + 1] & (mask[y] << 1) & (mask[y] >> 1) & b);
            u->front[((unsigned)u->my + y) * SCENE_W + ((unsigned)u->mx + x)] = inner ? 0U : 0xffffffU;
        }
    }

    int ox = (u->host_w > SCENE_W) ? (int)((u->host_w - SCENE_W) / 2) : 0;
    int oy = (u->host_h > SCENE_H) ? (int)((u->host_h - SCENE_H) / 2) : 0;
    uint32_t cw = u->host_w < SCENE_W ? u->host_w : SCENE_W;
    uint32_t ch = u->host_h < SCENE_H ? u->host_h : SCENE_H;

    for (uint32_t y = 0; y < ch; y++) {
        uint32_t *dst = u->fb + (size_t)(oy + (int)y) * u->host_ppsl + (size_t)ox;
        const uint32_t *src = u->front + (size_t)y * SCENE_W;
        if (!u->rgb_order) {
            memcpy(dst, src, (size_t)cw * 4u);
        } else {
            for (uint32_t x = 0; x < cw; x++) dst[x] = rgb_to_gop(src[x], true);
        }
    }
}

/* ---- GOP & Pointer initialization ---- */
static void ui_init(UiCtx *u) {
    memset(u, 0, sizeof(*u));
    u->mx = (int)(SCENE_W / 2);
    u->my = (int)(SCENE_H / 2);
    u->dock = -1;
    u->hover = HIT_NONE;

    EFI_GRAPHICS_OUTPUT_PROTOCOL *gop = NULL;
    if (!EFI_ERROR(gBS->LocateProtocol(&gEfiGopGuid, NULL, (void **)&gop)) && gop && gop->Mode) {
        /* Prefer 1280x800 or best mode >= 1024x768 */
        uint32_t best = gop->Mode->Mode;
        uint32_t best_score = 0;
        for (uint32_t m = 0; m < gop->Mode->MaxMode; m++) {
            EFI_GRAPHICS_OUTPUT_MODE_INFORMATION *info = NULL;
            UINTN isz = 0;
            if (EFI_ERROR(gop->QueryMode(gop, m, &isz, &info)) || !info) continue;
            if (info->PixelFormat > 1) continue;
            uint32_t w = info->HorizontalResolution, h = info->VerticalResolution;
            uint32_t score = 0;
            if (w == 1280 && h == 800) score = 10000;
            else if (w >= 1024 && h >= 768 && w <= 1920 && h <= 1200) score = 5000 + w;
            else if (w >= 800 && h >= 600) score = 1000 + w;
            if (score > best_score) { best_score = score; best = m; }
        }
        if (best != gop->Mode->Mode) {
            (void)gop->SetMode(gop, best);
        }
        u->gop = gop;
        u->host_w = gop->Mode->Info->HorizontalResolution;
        u->host_h = gop->Mode->Info->VerticalResolution;
        u->host_ppsl = gop->Mode->Info->PixelsPerScanLine;
        u->rgb_order = (gop->Mode->Info->PixelFormat == 0);
        u->fb = (uint32_t *)(uintptr_t)gop->Mode->FrameBufferBase;
    }

    (void)gBS->AllocatePool(2, (size_t)SCENE_W * SCENE_H * 4u, (void **)&u->back);
    (void)gBS->AllocatePool(2, (size_t)SCENE_W * SCENE_H * 4u, (void **)&u->front);

    /* Locate USB tablet (AbsolutePointer) & relative mouse (SimplePointer) */
    UINTN cnt = 0;
    EFI_HANDLE *hs = NULL;
    if (!EFI_ERROR(gBS->LocateHandleBuffer(BY_PROTOCOL, &gEfiAbsolutePointerGuid, NULL, &cnt, &hs))) {
        for (UINTN i = 0; i < cnt && u->abs_cnt < 4; i++) {
            EFI_ABSOLUTE_POINTER_PROTOCOL *ap = NULL;
            if (!EFI_ERROR(gBS->HandleProtocol(hs[i], &gEfiAbsolutePointerGuid, (void **)&ap)) && ap) {
                (void)ap->Reset(ap, false);
                u->abs_ptr[u->abs_cnt++] = ap;
            }
        }
        if (hs) gBS->FreePool(hs);
    }
    cnt = 0; hs = NULL;
    if (!EFI_ERROR(gBS->LocateHandleBuffer(BY_PROTOCOL, &gEfiSimplePointerGuid, NULL, &cnt, &hs))) {
        for (UINTN i = 0; i < cnt && u->rel_cnt < 4; i++) {
            EFI_SIMPLE_POINTER_PROTOCOL *sp = NULL;
            if (!EFI_ERROR(gBS->HandleProtocol(hs[i], &gEfiSimplePointerGuid, (void **)&sp)) && sp) {
                u->rel_ptr[u->rel_cnt++] = sp;
            }
        }
        if (hs) gBS->FreePool(hs);
    }
}

static bool poll_mouse(UiCtx *u) {
    bool left_click = false;
    int ox = (u->host_w > SCENE_W) ? (int)((u->host_w - SCENE_W) / 2) : 0;
    int oy = (u->host_h > SCENE_H) ? (int)((u->host_h - SCENE_H) / 2) : 0;

    for (int i = 0; i < u->abs_cnt; i++) {
        EFI_ABSOLUTE_POINTER_STATE st;
        if (!EFI_ERROR(u->abs_ptr[i]->GetState(u->abs_ptr[i], &st))) {
            EFI_ABSOLUTE_POINTER_MODE *m = u->abs_ptr[i]->Mode;
            if (m && m->AbsoluteMaxX > m->AbsoluteMinX && m->AbsoluteMaxY > m->AbsoluteMinY) {
                uint64_t sx = m->AbsoluteMaxX - m->AbsoluteMinX;
                uint64_t sy = m->AbsoluteMaxY - m->AbsoluteMinY;
                int hx = (int)(((st.CurrentX - m->AbsoluteMinX) * (u->host_w ? u->host_w : SCENE_W)) / sx);
                int hy = (int)(((st.CurrentY - m->AbsoluteMinY) * (u->host_h ? u->host_h : SCENE_H)) / sy);
                u->mx = clamp_i(hx - ox, 0, (int)SCENE_W - 1);
                u->my = clamp_i(hy - oy, 0, (int)SCENE_H - 1);
            }
            bool down = (st.ActiveButtons & 1U) != 0;
            if (down && !u->prev_btn) left_click = true;
            u->prev_btn = down;
        }
    }
    for (int i = 0; i < u->rel_cnt; i++) {
        EFI_SIMPLE_POINTER_STATE st;
        if (!EFI_ERROR(u->rel_ptr[i]->GetState(u->rel_ptr[i], &st))) {
            u->mx = clamp_i(u->mx + st.RelativeMovementX / 128, 0, (int)SCENE_W - 1);
            u->my = clamp_i(u->my + st.RelativeMovementY / 128, 0, (int)SCENE_H - 1);
            if (st.LeftButton && !u->prev_btn) left_click = true;
            u->prev_btn = st.LeftButton;
        }
    }
    return left_click;
}

/* ---- Boot launch helpers ---- */
static EFI_STATUS launch_efi_image(UiCtx *u, EFI_HANDLE fs_handle, const CHAR16 *efi_path, const char *label) {
    char pa[128];
    w_to_ascii(efi_path, pa, sizeof(pa));
    ser_puts("[UEFI-PICKER] booting '");
    ser_puts(label);
    ser_puts("' -> ");
    ser_puts(pa);
    ser_puts("\n");

    EFI_DEVICE_PATH_PROTOCOL *dp = make_file_device_path(fs_handle, efi_path);
    if (!dp) return EFI_ERROR_BIT | 14ULL;

    clear_gop_bg(u, 0x000000);
    if (gST->ConOut) {
        gST->ConOut->ClearScreen(gST->ConOut);
        gST->ConOut->EnableCursor(gST->ConOut, true);
    }

    EFI_HANDLE child = NULL;
    EFI_STATUS st = gBS->LoadImage(false, gImageHandle, dp, NULL, 0, &child);
    gBS->FreePool(dp);
    if (EFI_ERROR(st)) {
        ser_puts("[UEFI-PICKER] LoadImage failed status=");
        ser_putu(st & ~EFI_ERROR_BIT);
        ser_puts("\n");
        return st;
    }

    st = gBS->StartImage(child, NULL, NULL);
    ser_puts("[UEFI-PICKER] Child image returned status=");
    ser_putu(st & ~EFI_ERROR_BIT);
    ser_puts("\n");
    /* Drain any delayed Enter/keystrokes from child app (e.g. EFI Shell 'exit') */
    gBS->Stall(150000);
    if (gST->ConIn) {
        (void)gST->ConIn->Reset(gST->ConIn, false);
        EFI_INPUT_KEY dummy;
        while (!EFI_ERROR(gST->ConIn->ReadKeyStroke(gST->ConIn, &dummy))) {}
    }
    if (gST->ConOut) {
        gST->ConOut->EnableCursor(gST->ConOut, false);
    }
    return st;
}

static void launch_bios_hot_switch_path(UiCtx *u, const char *label, const char *ofw_path) {
    ser_puts("[UEFI-PICKER] hot-switching UEFI -> BIOS '");
    ser_puts(label ? label : "Legacy BIOS");
    ser_puts("' target=");
    ser_puts((ofw_path && ofw_path[0]) ? ofw_path : "(default)");
    ser_puts("\n");
    clear_gop_bg(u, 0x000000);
    fwsw_send_cmd(0x01 /* FWSW_CMD_TO_BIOS */, (ofw_path && ofw_path[0]) ? ofw_path : NULL);
    for (;;) {
        __asm__ volatile("hlt");
    }
}

static void launch_bios_hot_switch(UiCtx *u, const BootCard *c) {
    launch_bios_hot_switch_path(u, c->label, c->ofw_path);
}

/* ---- Main UEFI Entry Point ---- */
EFI_STATUS efi_main(EFI_HANDLE ImageHandle, EFI_SYSTEM_TABLE *SystemTable) {
    gImageHandle = ImageHandle;
    gST = SystemTable;
    gBS = SystemTable->BootServices;
    gRT = SystemTable->RuntimeServices;

    (void)gBS->SetWatchdogTimer(0, 0, 0, NULL);

    EFI_LOADED_IMAGE_PROTOCOL *li = NULL;
    if (!EFI_ERROR(gBS->HandleProtocol(ImageHandle, &gEfiLoadedImageGuid, (void **)&li)) && li) {
        gSelfDevHandle = li->DeviceHandle;
    }

    /* Connect all PCI/SATA/USB/BlockIo/SimpleFs controllers so every disk/CD/USB is visible */
    connect_all_controllers();

    UiCtx u;
    ui_init(&u);
    scan_boot_entries();

    ser_puts("[UEFI-PICKER] NuLLiSA UEFI Boot Picker open (cards=");
    ser_putu((uint64_t)g_card_cnt);
    ser_puts(", dual_fw=");
    ser_putu(fwsw_present() ? 1 : 0);
    ser_puts(", gop=");
    ser_putu((uint64_t)u.host_w);
    ser_puts("x");
    ser_putu((uint64_t)u.host_h);
    ser_puts(")\n");
    for (int i = 0; i < g_card_cnt; i++) {
        ser_puts("[UEFI-PICKER]   ");
        ser_putu((uint64_t)(i + 1));
        ser_puts(") ");
        ser_puts(g_cards[i].label);
        ser_puts(" [");
        ser_puts(g_cards[i].sub);
        ser_puts("]\n");
    }

    /* Check one-shot handoff directive (e.g. from BIOS->UEFI jump or auto config). */
    if (g_handoff[0]) {
        ser_puts("[UEFI-PICKER] handoff directive: ");
        ser_puts(g_handoff);
        ser_puts("\n");
        if (str_icontains(g_handoff, "BOOT=SHELL") && gSelfDevHandle) {
            (void)launch_efi_image(&u, gSelfDevHandle, L"\\EFI\\NULLISA\\SHELLX64.EFI", "EFI Shell");
        } else if (str_icontains(g_handoff, "BOOT=BIOS")) {
            for (int i = 0; i < g_card_cnt; i++) {
                if (g_cards[i].kind == CARD_BIOS && g_cards[i].bootable) {
                    launch_bios_hot_switch(&u, &g_cards[i]);
                }
            }
            if (fwsw_present()) {
                launch_bios_hot_switch_path(&u, "Legacy BIOS Menu", NULL);
            }
        } else if (str_icontains(g_handoff, "AUTO=1")) {
            for (int i = 0; i < g_card_cnt; i++) {
                if (g_cards[i].kind == CARD_UEFI && g_cards[i].bootable) {
                    (void)launch_efi_image(&u, g_cards[i].fs_handle, g_cards[i].efi_path, g_cards[i].label);
                    break;
                }
            }
        }
    }

    if (gST->ConOut) {
        gST->ConOut->EnableCursor(gST->ConOut, false);
    }

    EFI_EVENT tick_ev = NULL;
    (void)gBS->CreateEvent(EVT_TIMER, TPL_APPLICATION, NULL, NULL, &tick_ev);
    if (tick_ev) {
        (void)gBS->SetTimer(tick_ev, TIMER_PERIODIC, 500000ULL); /* 50 ms */
    }

    bool first_entry = true;
    for (;;) {
        clear_gop_bg(&u, 0x00101217U);
        u.sel = 0;
        u.dock = -1;
        u.countdown = (first_entry && g_card_cnt > 0 && g_cards[0].bootable);
        first_entry = false;
        u.status[0] = '\0';

        int ticks_left = 100; /* 100 * 50ms = 5.0 seconds */
        int last_sel = -1, last_dock = -2, last_hover = -99, last_sec = -1;
        int last_mx = -1, last_my = -1;
        bool last_cd = !u.countdown;

        /* Flush stale keys */
        if (gST->ConIn) {
            (void)gST->ConIn->Reset(gST->ConIn, false);
            EFI_INPUT_KEY dummy;
            while (!EFI_ERROR(gST->ConIn->ReadKeyStroke(gST->ConIn, &dummy))) {}
        }

        int action = 0; /* 1=boot, 2=shell, 3=reboot, 4=shutdown, 5=rescan, 6=bios_menu */
        for (;;) {
            int sec_left = u.countdown ? ((ticks_left + 19) / 20) : 0;
            u.hover = ui_hit(&u);
            bool dirty = (last_sel != u.sel || last_dock != u.dock || last_sec != sec_left ||
                          last_hover != u.hover || last_cd != u.countdown);
            if (dirty || last_mx != u.mx || last_my != u.my) {
                if (dirty) render_scene(&u, sec_left);
                present_scene(&u);
                last_sel = u.sel; last_dock = u.dock; last_sec = sec_left;
                last_hover = u.hover; last_cd = u.countdown;
                last_mx = u.mx; last_my = u.my;
            }

            if (u.countdown && ticks_left <= 0) {
                action = 1;
                break;
            }

            if (tick_ev) {
                UINTN idx = 0;
                (void)gBS->WaitForEvent(1, &tick_ev, &idx);
            } else {
                gBS->Stall(50000);
            }
            if (u.countdown && ticks_left > 0) ticks_left--;

            /* Poll mouse */
            if (poll_mouse(&u)) {
                u.countdown = false;
                int h = ui_hit(&u);
                if (h == HIT_RESCAN) { action = 5; break; }
                else if (h == HIT_PREV && u.sel >= PAGE_SZ) { u.sel -= PAGE_SZ; }
                else if (h == HIT_NEXT && u.sel + PAGE_SZ < g_card_cnt) { u.sel += PAGE_SZ; }
                else if (h >= 0 && h < g_card_cnt) {
                    if (u.sel == h && u.dock < 0 && g_cards[h].bootable) { action = 1; break; }
                    u.sel = h;
                    u.dock = -1;
                } else if (h == HIT_ARROW && g_cards[u.sel].bootable) { action = 1; break; }
                else if (h >= HIT_DOCK && h < HIT_DOCK + DOCK_CNT) {
                    int di = h - HIT_DOCK;
                    if (di == 0) { action = 2; break; }
                    if (di == 1) { action = 6; break; }
                    if (di == 2) { action = 3; break; }
                    if (di == 3) { action = 4; break; }
                }
            }

            /* Poll keyboard */
            EFI_INPUT_KEY k;
            if (gST->ConIn && !EFI_ERROR(gST->ConIn->ReadKeyStroke(gST->ConIn, &k))) {
                u.countdown = false;
                if (k.ScanCode == 0x01) { /* UP */
                    u.dock = -1;
                } else if (k.ScanCode == 0x02) { /* DOWN */
                    if (u.dock < 0) u.dock = 0;
                } else if (k.ScanCode == 0x03) { /* RIGHT */
                    if (u.dock >= 0) u.dock = (u.dock + 1) % DOCK_CNT;
                    else if (u.sel + 1 < g_card_cnt) u.sel++;
                } else if (k.ScanCode == 0x04) { /* LEFT */
                    if (u.dock >= 0) u.dock = (u.dock + DOCK_CNT - 1) % DOCK_CNT;
                    else if (u.sel > 0) u.sel--;
                } else if (k.ScanCode == 0x17) { /* ESC */
                    u.dock = -1;
                } else if (k.ScanCode == 0x0F || k.UnicodeChar == 'r' || k.UnicodeChar == 'R') { /* F5 / R */
                    action = 5; break;
                } else if (k.UnicodeChar == 's' || k.UnicodeChar == 'S') {
                    action = 2; break;
                } else if ((k.UnicodeChar == 'b' || k.UnicodeChar == 'B') && fwsw_present()) {
                    action = 6; break;
                } else if (k.UnicodeChar >= '1' && k.UnicodeChar <= '9') {
                    int idx = (int)(k.UnicodeChar - '1');
                    if (idx < g_card_cnt && g_cards[idx].bootable) {
                        u.sel = idx;
                        u.dock = -1;
                        action = 1;
                        break;
                    }
                } else if (k.UnicodeChar == '\r' || k.UnicodeChar == '\n' || k.UnicodeChar == ' ') {
                    if (u.dock == 0) { action = 2; break; }
                    if (u.dock == 1) { action = 6; break; }
                    if (u.dock == 2) { action = 3; break; }
                    if (u.dock == 3) { action = 4; break; }
                    if (g_cards[u.sel].bootable) { action = 1; break; }
                }
            }
        }

        if (action == 3) {
            gRT->ResetSystem(EFI_RESET_COLD, EFI_SUCCESS, 0, NULL);
        } else if (action == 4) {
            gRT->ResetSystem(EFI_RESET_SHUTDOWN, EFI_SUCCESS, 0, NULL);
        } else if (action == 6) {
            if (fwsw_present()) {
                launch_bios_hot_switch_path(&u, "Legacy BIOS Menu", NULL);
            }
            continue;
        } else if (action == 5) {
            if (fwsw_present()) {
                fwsw_send_cmd(0x03 /* FWSW_CMD_RESCAN_HOST */, NULL);
                gBS->Stall(200000);
            }
            scan_boot_entries();
            continue;
        } else if (action == 2) {
            if (gSelfDevHandle) {
                (void)launch_efi_image(&u, gSelfDevHandle, L"\\EFI\\NULLISA\\SHELLX64.EFI", "EFI Shell");
            }
            continue;
        } else if (action == 1) {
            const BootCard *c = &g_cards[u.sel];
            if (c->kind == CARD_BIOS) {
                launch_bios_hot_switch(&u, c);
            } else if (c->kind == CARD_UEFI && c->bootable) {
                (void)launch_efi_image(&u, c->fs_handle, c->efi_path, c->label);
                /* If child EFI returns (e.g. error or user exit), redraw Picker cleanly */
                scpy(u.status, "Boot loader returned - select another option", sizeof(u.status));
            }
        }
    }
    return EFI_SUCCESS;
}
