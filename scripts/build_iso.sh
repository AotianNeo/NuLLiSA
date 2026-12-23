#!/usr/bin/env bash
# build_iso.sh — Build universal hybrid ARM64 UEFI bootable ISO9660 image
# Runs inside chimeravm-builder:arm64 (uses /ws and /out by default).
# Override with INPUT_EFI, OUTPUT_ISO, ESP_MB, VOLID if needed.
set -euo pipefail

WS="${WS:-/ws}"
OUT="${OUT:-/out}"
INPUT_EFI="${INPUT_EFI:-$OUT/BOOTAA64.EFI}"
OUTPUT_ISO="${OUTPUT_ISO:-$OUT/ChimeraVM-Linux-arm64.iso}"
VOLID="${VOLID:-CHIMERAVM_ARM64}"
ESP_LABEL="${ESP_LABEL:-CHIMERA_EFI}"
WORKDIR="$(mktemp -d /tmp/chimeravm_iso.XXXXXX)"
trap 'find "$WORKDIR" -depth -delete' EXIT

if [ ! -f "$INPUT_EFI" ]; then
  echo "[ERROR] Missing UEFI binary: $INPUT_EFI" >&2
  exit 1
fi

EFI_BYTES=$(stat -c%s "$INPUT_EFI")
EFI_MB=$(( (EFI_BYTES + 1048575) / 1048576 ))

FINAL_ESP_MB="${ESP_MB:-$((EFI_MB+1))}"
[ "$FINAL_ESP_MB" -ge 5 ] || FINAL_ESP_MB=5
if (( FINAL_ESP_MB > 9 || FINAL_ESP_MB*1048576 < EFI_BYTES+524288 )); then
  echo "ESP must fit the payload with headroom and keep ISO below 10 MiB" >&2
  exit 1
fi
ESP_IMG="$WORKDIR/efiboot.img"
echo "==> Building ${FINAL_ESP_MB} MiB FAT16 EFI System Partition (BOOTAA64.EFI = ${EFI_BYTES} bytes)..."
truncate -s "${FINAL_ESP_MB}M" "$ESP_IMG"
mkfs.fat -F 16 -S 512 -s 2 -i 20261220 -n "$ESP_LABEL" "$ESP_IMG" >/dev/null
mmd -i "$ESP_IMG" ::/EFI ::/EFI/BOOT
mcopy -i "$ESP_IMG" "$INPUT_EFI" ::/EFI/BOOT/BOOTAA64.EFI

# Optional short ASCII usage file at ISO root
README_TXT="$WORKDIR/README.TXT"
cat > "$README_TXT" <<'EOF'
ChimeraVM-Linux Universal x86_64 VM Appliance (ARM64 UEFI)
==========================================================
Boot this ISO directly as a CD/DVD (or flash to a USB stick) on:
  - VMware Fusion (Apple Silicon ARM64)
  - Parallels Desktop (Apple Silicon ARM64)
  - QEMU ARM64 HVF / TCG with EDK2 UEFI
  - Real ARM64 UEFI hardware

Attach any x86_64 Windows/Linux disk image or install ISO alongside it.
Optional kernel cmdline flags:
  chimeravm_cpus=N        vCPU count (default: all online CPUs, max 16)
  chimeravm_t2=0|1        Enable/disable Tier-2 optimizing JIT
  chimeravm_pt=B:D.F      Opt-in host PCI device MMIO passthrough
  chimeravm_svga3=0|1     SVGA3 (15ad:0406) auto-detect (default 1; falls
                          back cleanly to DRM /dev/fb0 if 15ad:0406 is absent;
                          pass chimeravm_svga3=0 to force DRM)
  chimeravm_disk=/dev/X   Explicit x86_64 guest disk device
  chimeravm_net=IFNAME    Explicit host network interface

Startup Boot Picker: Enter boots now. Esc stops the countdown. S opens EFI Shell.
EOF

echo "==> Checking ESP contents with mdir..."
mdir -i "$ESP_IMG" ::/EFI/BOOT
ESP_CHECK_EFI="$WORKDIR/esp_bootaa64.check"
mcopy -i "$ESP_IMG" ::/EFI/BOOT/BOOTAA64.EFI "$ESP_CHECK_EFI"
SRC_SHA="$(sha256sum "$INPUT_EFI" | awk '{print $1}')"
ESP_SHA="$(sha256sum "$ESP_CHECK_EFI" | awk '{print $1}')"
if [ "$SRC_SHA" != "$ESP_SHA" ]; then
  echo "[ERROR] SHA-256 mismatch inside efiboot.img: src=$SRC_SHA esp=$ESP_SHA" >&2
  exit 1
fi
rm -f "$ESP_CHECK_EFI"

python3 - "$ESP_IMG" "$README_TXT" "$OUTPUT_ISO" "$VOLID" <<'PYEOF'
import os
import struct
import sys

SECTOR = 2048
esp_path, readme_path, out_path, volid = sys.argv[1:5]
volid = volid.upper()[:32]

esp_data = open(esp_path, "rb").read()
readme_data = open(readme_path, "rb").read()

assert len(esp_data) % SECTOR == 0, "efiboot.img must be 2048-byte aligned"

def both16(v):
    return struct.pack("<H", v) + struct.pack(">H", v)

def both32(v):
    return struct.pack("<I", v) + struct.pack(">I", v)

def pad_sec(b):
    rem = len(b) % SECTOR
    return b + (b"\x00" * (SECTOR - rem) if rem else b"")

def sectors_of(n):
    return (n + SECTOR - 1) // SECTOR

# Deterministic ISO9660 recording date: 2026-12-20 00:00:00 UTC
REC_DATE = bytes([126, 12, 20, 0, 0, 0, 0])
PVD_DATE = b"2026122000000000\x00"

def make_dir_record(extent_lba, data_len, is_dir, ident):
    flags = 0x02 if is_dir else 0x00
    pad = b"\x00" if (len(ident) % 2 == 0) else b""
    rec_len = 33 + len(ident) + len(pad)
    hdr = struct.pack(
        "<BB",
        rec_len,
        0,  # extended attribute length
    )
    body = (
        both32(extent_lba)
        + both32(data_len)
        + REC_DATE
        + struct.pack("<BBB", flags, 0, 0)  # flags, file unit, interleave
        + both16(1)  # volume sequence number
        + struct.pack("<B", len(ident))
        + ident
        + pad
    )
    rec = hdr + body
    assert len(rec) == rec_len
    return rec

def pack_dir_records(entries):
    out = bytearray()
    for rec in entries:
        cur_off = len(out) % SECTOR
        if cur_off + len(rec) > SECTOR:
            out.extend(b"\x00" * (SECTOR - cur_off))
        out.extend(rec)
    return pad_sec(bytes(out))

# Fixed layout:
#   0..15  : System area (hybrid MBR 0xEF at LBA0)
#   16     : Primary Volume Descriptor (PVD)
#   17     : El Torito Boot Record Volume Descriptor (BRVD)
#   18     : Volume Descriptor Set Terminator
#   19     : El Torito Boot Catalog
#   20     : Type L Path Table (LE)
#   21     : Type M Path Table (BE)
#   22     : Root dir "/"
#   23     : Dir "/BOOT"
#   24     : README.TXT
#   64     : shared ESP
PVD_LBA = 16
BRVD_LBA = 17
TERM_LBA = 18
CAT_LBA = 19
PTL_LBA = 20
PTM_LBA = 21
ROOT_LBA = 22
BOOT_DIR_LBA = 23
README_LBA = 24
ESP_LBA = 64
assert README_LBA + sectors_of(len(readme_data)) <= ESP_LBA

TOTAL_SECTORS = ESP_LBA + sectors_of(len(esp_data))

# Build Path Tables (entries MUST be sorted by level, then parent index, then name)
# 1: root (\x00), parent 1
# 2: BOOT, parent 1
def build_path_table(endian):
    fmt = ("<BBIH" if endian == "<" else ">BBIH")
    rows = [
        (b"\x00", ROOT_LBA, 1),
        (b"BOOT", BOOT_DIR_LBA, 1),
    ]
    buf = bytearray()
    for name, lba, parent in rows:
        buf.extend(struct.pack(fmt, len(name), 0, lba, parent))
        buf.extend(name)
        if len(name) % 2 == 1:
            buf.append(0)
    return bytes(buf)

pt_l = build_path_table("<")
pt_m = build_path_table(">")
assert len(pt_l) <= SECTOR and len(pt_m) <= SECTOR

# Build Directory Sectors
root_dir = pack_dir_records([
    make_dir_record(ROOT_LBA, SECTOR, True, b"\x00"),
    make_dir_record(ROOT_LBA, SECTOR, True, b"\x01"),
    make_dir_record(BOOT_DIR_LBA, SECTOR, True, b"BOOT"),
    make_dir_record(README_LBA, len(readme_data), False, b"README.TXT;1"),
])
boot_dir = pack_dir_records([
    make_dir_record(BOOT_DIR_LBA, SECTOR, True, b"\x00"),
    make_dir_record(ROOT_LBA, SECTOR, True, b"\x01"),
    make_dir_record(ESP_LBA, len(esp_data), False, b"EFIBOOT.IMG;1"),
])
assert len(root_dir) == SECTOR
assert len(boot_dir) == SECTOR

# Primary Volume Descriptor
pvd = bytearray(SECTOR)
pvd[0] = 0x01
pvd[1:6] = b"CD001"
pvd[6] = 0x01
pvd[8:40] = b"CHIMERAVM ARM64".ljust(32, b" ")
pvd[40:72] = volid.encode("ascii").ljust(32, b" ")
pvd[80:88] = both32(TOTAL_SECTORS)
pvd[120:124] = both16(1)
pvd[124:128] = both16(1)
pvd[128:132] = both16(SECTOR)
pvd[132:140] = both32(len(pt_l))
pvd[140:144] = struct.pack("<I", PTL_LBA)
pvd[148:152] = struct.pack(">I", PTM_LBA)
root_rec = make_dir_record(ROOT_LBA, SECTOR, True, b"\x00")
assert len(root_rec) == 34
pvd[156:190] = root_rec
pvd[190:318] = b" ".ljust(128, b" ")
pvd[318:446] = b"CHIMERAVM".ljust(128, b" ")
pvd[446:574] = b"CHIMERAVM BUILD_ISO".ljust(128, b" ")
pvd[574:702] = b"CHIMERAVM-LINUX ARM64 UEFI".ljust(128, b" ")
pvd[702:739] = b" ".ljust(37, b" ")
pvd[739:776] = b" ".ljust(37, b" ")
pvd[776:813] = b" ".ljust(37, b" ")
pvd[813:830] = PVD_DATE
pvd[830:847] = PVD_DATE
pvd[847:864] = b"0000000000000000\x00"
pvd[864:881] = b"0000000000000000\x00"
pvd[881] = 0x01

# El Torito Boot Record Volume Descriptor
brvd = bytearray(SECTOR)
brvd[0] = 0x00
brvd[1:6] = b"CD001"
brvd[6] = 0x01
brvd[7:39] = b"EL TORITO SPECIFICATION".ljust(32, b"\x00")
brvd[71:75] = struct.pack("<I", CAT_LBA)

# Volume Descriptor Set Terminator
term = bytearray(SECTOR)
term[0] = 0xFF
term[1:6] = b"CD001"
term[6] = 0x01

# El Torito Boot Catalog (EFI Platform ID = 0xEF, No Emulation)
val = bytearray(32)
val[0] = 0x01  # Header ID
val[1] = 0xEF  # Platform ID: EFI
val[2:4] = b"\x00\x00"
val[4:28] = b"ChimeraVM".ljust(24, b"\x00")
val[28:30] = b"\x00\x00"  # checksum placeholder
val[30] = 0x55
val[31] = 0xAA
words = struct.unpack("<16H", val)
cksum = (-sum(words)) & 0xFFFF
val[28:30] = struct.pack("<H", cksum)
assert (sum(struct.unpack("<16H", val)) & 0xFFFF) == 0

esp_vsectors = len(esp_data) // 512
# El Torito Sector Count is uint16 of 512-byte virtual sectors.
# Per UEFI/xorriso convention, images >= 65536 virtual sectors (32 MiB) store 0
# so UEFI firmware derives the FAT partition size from the FAT BPB.
cat_sector_count = esp_vsectors if esp_vsectors <= 0xFFFF else 0
default_entry = bytearray(32)
default_entry[0] = 0x88  # Bootable
default_entry[1] = 0x00  # No emulation
default_entry[2:4] = b"\x00\x00"  # Load segment
default_entry[4] = 0x00  # System type
default_entry[5] = 0x00
default_entry[6:8] = struct.pack("<H", cat_sector_count)
default_entry[8:12] = struct.pack("<I", ESP_LBA)

catalog = pad_sec(bytes(val) + bytes(default_entry))

# System Area (sectors 0..15) with Hybrid MBR containing EFI System Partition (0xEF)
# so raw USB flashing (dd to USB stick) boots directly on real ARM64 UEFI hardware.
sys_area = bytearray(16 * SECTOR)
esp_lba512 = ESP_LBA * 4
esp_cnt512 = len(esp_data) // 512
# MBR partition entry 1 at offset 446:
#   status=0x00, CHS start=0xFE/0xFF/0xFF, type=0xEF (EFI System),
#   CHS end=0xFE/0xFF/0xFF, start LBA, sector count
struct.pack_into(
    "<BBBBBBBBII",
    sys_area,
    446,
    0x00,
    0xFE, 0xFF, 0xFF,
    0xEF,
    0xFE, 0xFF, 0xFF,
    esp_lba512,
    esp_cnt512,
)
sys_area[510] = 0x55
sys_area[511] = 0xAA

# Write final ISO sequentially
os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
with open(out_path, "wb") as f:
    f.write(sys_area)          # 0..15
    f.write(pvd)               # 16
    f.write(brvd)              # 17
    f.write(term)              # 18
    f.write(catalog)           # 19
    f.write(pad_sec(pt_l))     # 20
    f.write(pad_sec(pt_m))     # 21
    f.write(root_dir)          # 22
    f.write(boot_dir)          # 23
    f.write(pad_sec(readme_data))  # 24
    cur_lba = README_LBA + sectors_of(len(readme_data))
    f.write(b"\x00" * ((ESP_LBA - cur_lba) * SECTOR))
    f.write(esp_data)          # 64..

final_size = os.path.getsize(out_path)
assert final_size == TOTAL_SECTORS * SECTOR, f"Size mismatch: {final_size} vs {TOTAL_SECTORS * SECTOR}"
print(f"[ISO] Wrote {out_path} ({final_size} bytes, {TOTAL_SECTORS} sectors)")
print(f"[ISO] ESP LBA={ESP_LBA} (512B LBA={esp_lba512}, {esp_cnt512} vsectors, catalog SectorCount={cat_sector_count})")
PYEOF

echo "==> Verifying ISO9660 / El Torito / Hybrid MBR / FAT16 ESP integrity..."
python3 - "$OUTPUT_ISO" "$INPUT_EFI" <<'VERIFYPY'
import hashlib, os, subprocess
import struct
import sys

iso_path, efi_path = sys.argv[1:3]
SECTOR = 2048
src_sha = hashlib.sha256(open(efi_path, "rb").read()).hexdigest()
src_len = len(open(efi_path, "rb").read())

with open(iso_path, "rb") as f:
    # 1. Hybrid MBR check (LBA 0)
    mbr = f.read(512)
    assert mbr[510:512] == b"\x55\xaa", "MBR signature missing"
    p_status, _, _, _, p_type, _, _, _, p_lba512, p_cnt512 = struct.unpack_from("<BBBBBBBBII", mbr, 446)
    print(f"[VERIFY] MBR part1: type=0x{p_type:02X} start_lba512={p_lba512} sectors512={p_cnt512} ({p_cnt512 * 512 // 1048576} MiB)")

    # 2. ISO9660 PVD (sector 16)
    f.seek(16 * SECTOR)
    pvd = f.read(SECTOR)
    assert pvd[0] == 1 and pvd[1:6] == b"CD001" and pvd[6] == 1, "Invalid PVD"
    vol_id = pvd[40:72].decode("ascii", errors="replace").strip()
    vol_space = struct.unpack_from("<I", pvd, 80)[0]
    root_lba = struct.unpack_from("<I", pvd, 156 + 2)[0]
    root_len = struct.unpack_from("<I", pvd, 156 + 10)[0]
    print(f"[VERIFY] PVD: CD001 OK | VOLID='{vol_id}' | sectors={vol_space} ({vol_space * SECTOR} bytes)")

    # 3. El Torito Boot Record Volume Descriptor (sector 17)
    f.seek(17 * SECTOR)
    brvd = f.read(SECTOR)
    assert brvd[0] == 0 and brvd[1:6] == b"CD001", "Invalid BRVD"
    spec = brvd[7:39].rstrip(b"\x00").decode("ascii", errors="replace")
    assert spec == "EL TORITO SPECIFICATION", f"Bad El Torito spec string: {spec!r}"
    cat_lba = struct.unpack_from("<I", brvd, 71)[0]
    print(f"[VERIFY] BRVD: '{spec}' | boot_catalog_lba={cat_lba}")

    # 4. Terminator (sector 18)
    f.seek(18 * SECTOR)
    term = f.read(SECTOR)
    assert term[0] == 0xFF and term[1:6] == b"CD001", "Invalid VD terminator"

    # 5. El Torito Boot Catalog
    f.seek(cat_lba * SECTOR)
    cat = f.read(SECTOR)
    val = cat[0:32]
    assert val[0] == 0x01, f"Bad Validation Entry header: {val[0]}"
    assert val[1] == 0xEF, f"Expected EFI platform ID 0xEF, got 0x{val[1]:02X}"
    assert val[30:32] == b"\x55\xaa", "Validation Entry 55AA missing"
    assert (sum(struct.unpack("<16H", val)) & 0xFFFF) == 0, "Validation Entry checksum invalid"
    ent = cat[32:64]
    boot_ind, media_type = ent[0], ent[1]
    sec_cnt = struct.unpack_from("<H", ent, 6)[0]
    load_rba = struct.unpack_from("<I", ent, 8)[0]
    assert boot_ind == 0x88, f"Boot indicator not 0x88: 0x{boot_ind:02X}"
    assert media_type == 0x00, f"Expected no-emul (0x00), got 0x{media_type:02X}"
    print(f"[VERIFY] El Torito Catalog: platform=0xEF (EFI) checksum=OK boot=0x88 no-emul load_rba={load_rba} sec_cnt={sec_cnt}")

    # 6. Verify MBR 0xEF points to same ESP (if hybrid MBR used)
    if p_type == 0xEF:
        assert p_lba512 == load_rba * 4, f"MBR start_lba512 ({p_lba512}) != load_rba*4 ({load_rba*4})"

    # 7. Verify embedded FAT16 ESP boot sector at load_rba
    f.seek(load_rba * SECTOR)
    vbr = f.read(512)
    assert vbr[510:512] == b"\x55\xaa", "ESP FAT boot sector signature 0x55AA missing"
    fs_type32 = vbr[82:90].decode("ascii", errors="replace").strip()
    fs_type16 = vbr[54:62].decode("ascii", errors="replace").strip()
    bps = struct.unpack_from("<H", vbr, 11)[0]
    tot16 = struct.unpack_from("<H", vbr, 19)[0]
    tot32 = struct.unpack_from("<I", vbr, 32)[0]
    tot = tot32 if tot16 == 0 else tot16
    fs_name = fs_type32 if "FAT32" in fs_type32 else fs_type16
    assert "FAT" in fs_name, f"Unexpected ESP FS type: {fs_type16!r} / {fs_type32!r}"
    print(f"[VERIFY] ESP FAT: sig=0x55AA type='{fs_name}' bps={bps} total_sectors={tot} ({tot * bps // 1048576} MiB)")

    # 8. Verify single ESP extent and extract its EFI payload for SHA-256
    def read_dir(lba, length):
        f.seek(lba * SECTOR)
        data = f.read(length)
        pos = 0
        out = {}
        while pos < len(data):
            rlen = data[pos]
            if rlen == 0:
                pos = ((pos // SECTOR) + 1) * SECTOR
                continue
            ext_lba = struct.unpack_from("<I", data, pos + 2)[0]
            ext_len = struct.unpack_from("<I", data, pos + 10)[0]
            flags = data[pos + 25]
            ilen = data[pos + 32]
            ident = data[pos + 33:pos + 33 + ilen]
            if ident not in (b"\x00", b"\x01"):
                name = ident.decode("ascii", errors="replace").split(";")[0].upper()
                out[name] = (ext_lba, ext_len, bool(flags & 2))
            pos += rlen
        return out

    d_root = read_dir(root_lba, root_len)
    assert set(d_root) == {"BOOT","README.TXT"}
    assert read_dir(*d_root["BOOT"][:2]) == {"EFIBOOT.IMG": (64,tot*512,False)}
    assert load_rba == 64 and p_type == 0xef and p_cnt512 == tot == sec_cnt
    assert vol_space * SECTOR == 131072 + tot*512 == os.path.getsize(iso_path) < 10485760
    reserved, fats, entries = struct.unpack_from("<HBH",vbr,14)
    fat = struct.unpack_from("<H",vbr,22)[0]
    clusters = (tot-reserved-fats*fat-(entries+15)//16)//vbr[13]
    assert bps == 512 and vbr[13]==2 and fs_type16=="FAT16" and 4085 <= clusters <= 65524
    print("[VERIFY] FAT16 clusters",clusters)
    payload = subprocess.check_output(["mtype","-i",iso_path+"@@131072","::/EFI/BOOT/BOOTAA64.EFI"])
    assert len(payload)==src_len and hashlib.sha256(payload).hexdigest()==src_sha
    print("[VERIFY] ALL CHECKS PASSED")
VERIFYPY

ls -lh "$OUTPUT_ISO"
