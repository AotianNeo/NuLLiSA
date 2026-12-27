#!/usr/bin/env bash
set -euo pipefail
VER=$(cat /ws/kernel/VERSION)
WS_QEMU="${WS_QEMU:-/ws_qemu}"
QEMU_BIN="${QEMU_BIN:-/out/qemu_el1_build/qemu-system-x86_64}"
PICKER_BIN="${PICKER_BIN:-/out/nullisa-picker}"
EFI_PICKER_BIN="${EFI_PICKER_BIN:-/out/NullisaPicker.efi}"

test -x "$QEMU_BIN" || { echo "Missing $QEMU_BIN (run scripts/build_qemu_el1.sh first)" >&2; exit 1; }
test -x "$PICKER_BIN" || { echo "Missing $PICKER_BIN (run scripts/build_picker.sh first)" >&2; exit 1; }
test -f "$EFI_PICKER_BIN" || { echo "Missing $EFI_PICKER_BIN (run scripts/build_efi_picker.sh first)" >&2; exit 1; }
test "$(stat -c%s /ws/firmware/ovmf_code.fd)" = 3653632
test "$(stat -c%s /ws/firmware/ovmf_vars.fd)" = 540672
test "$(stat -c%s /ws/firmware/seabios.bin)" = 262144

ROOTFS=$(mktemp -d /tmp/initramfs_root.XXXXXX)
trap 'rm -rf "$ROOTFS"' EXIT
mkdir -p "$ROOTFS"/{bin,sbin,lib,usr/lib,usr/share/qemu,usr/share/nullisa,dev,proc,sys,tmp,mnt,etc}

cp /ws/scripts/aot_init.sh "$ROOTFS/aot_init.sh"

# Firmware images (stored uncompressed so kernel EFI_ZBOOT ZSTD compresses everything uniformly with 0ms runtime unzip)
cp /ws/firmware/ovmf_code.fd "$ROOTFS/usr/share/nullisa/ovmf_code.fd"
cp /ws/firmware/ovmf_vars.fd "$ROOTFS/usr/share/nullisa/ovmf_vars.fd"
cp /ws/firmware/seabios.bin  "$ROOTFS/usr/share/nullisa/seabios.bin"
cp "$EFI_PICKER_BIN"         "$ROOTFS/usr/share/nullisa/NullisaPicker.efi"
if [ -f /ws/firmware/shellx64.efi ]; then
  cp /ws/firmware/shellx64.efi "$ROOTFS/usr/share/nullisa/shellx64.efi"
fi

# QEMU pc-bios ROMs (BIOS, VGA, ramfb legacy VGA ROM, PXE/EFI NIC ROMs, VAPIC, LinuxBoot)
for rom in bios-256k.bin bios.bin kvmvapic.bin linuxboot_dma.bin linuxboot.bin \
           vgabios-stdvga.bin vgabios-bochs-display.bin vgabios-vmware.bin vgabios-ramfb.bin \
           efi-e1000.rom efi-e1000e.rom efi-virtio.rom pxe-e1000.rom; do
  if [ -f "$WS_QEMU/pc-bios/$rom" ]; then
    cp "$WS_QEMU/pc-bios/$rom" "$ROOTFS/usr/share/qemu/$rom"
  fi
done
# Also ensure seabios.bin / vgabios from ChimeraVM firmware are present as fallback
[ -f "$ROOTFS/usr/share/qemu/vgabios-stdvga.bin" ] || cp /ws/firmware/vgabios-stdvga.bin "$ROOTFS/usr/share/qemu/"
[ -f "$ROOTFS/usr/share/qemu/vgabios-bochs-display.bin" ] || cp /ws/firmware/vgabios-bochs.bin "$ROOTFS/usr/share/qemu/vgabios-bochs-display.bin"

# Install QEMU-EL1 binary + required Alpine musl shared libraries
cp "$QEMU_BIN" "$ROOTFS/bin/qemu-system-x86_64"
strip --strip-all "$ROOTFS/bin/qemu-system-x86_64"
chmod 755 "$ROOTFS/bin/qemu-system-x86_64"

cp -L /lib/ld-musl-aarch64.so.1 "$ROOTFS/lib/"
for lib in $(ldd "$QEMU_BIN" | awk '/=> \//{print $3}' | sort -u); do
  if [ -f "$lib" ]; then
    cp -L "$lib" "$ROOTFS/usr/lib/"
  fi
done
if [ -d /usr/share/alsa ]; then
  cp -a /usr/share/alsa "$ROOTFS/usr/share/alsa"
fi
cat > "$ROOTFS/etc/passwd" <<'PASSWD'
root:x:0:0:root:/root:/bin/sh
PASSWD
cat > "$ROOTFS/etc/group" <<'GROUP'
root:x:0:
audio:x:18:root
GROUP

# Install lightweight Apple-style Boot Picker
cp "$PICKER_BIN" "$ROOTFS/bin/nullisa-picker"
chmod 755 "$ROOTFS/bin/nullisa-picker"

# Bake AOT ABI stamp from libEngine_el1.a build
if [ -r /out/el1_engine/obj/engine.stamp ]; then
  printf '0x%s\n' "$(cat /out/el1_engine/obj/engine.stamp)" > "$ROOTFS/etc/aot_stamp"
  chmod 644 "$ROOTFS/etc/aot_stamp"
fi

# Busybox & standard symlinks
cp /bin/busybox.static "$ROOTFS/bin/busybox"
chmod 755 "$ROOTFS/bin/busybox"
for app in $(/bin/busybox.static --list); do
  [ -e "$ROOTFS/bin/$app" ] || ln -s busybox "$ROOTFS/bin/$app"
done

# Minimal udhcpc script so host NIC gets IP/DNS for QEMU user-mode (SLIRP) networking
cat > "$ROOTFS/sbin/udhcpc.script" <<'DHCP'
#!/bin/busybox sh
case "$1" in
  bound|renew)
    [ -n "${ip:-}" ] && ip addr flush dev "$interface" 2>/dev/null || true
    [ -n "${ip:-}" ] && ip addr add "$ip/${mask:-24}" dev "$interface" 2>/dev/null || true
    if [ -n "${router:-}" ]; then
      ip route del default 2>/dev/null || true
      for r in $router; do
        ip route add default via "$r" dev "$interface" 2>/dev/null && break
      done
    fi
    if [ -n "${dns:-}" ]; then
      : > /etc/resolv.conf
      for d in $dns; do echo "nameserver $d" >> /etc/resolv.conf; done
    fi
    ;;
esac
DHCP
chmod 755 "$ROOTFS/sbin/udhcpc.script"

mknod -m 600 "$ROOTFS/dev/console" c 5 1
mknod -m 666 "$ROOTFS/dev/null" c 1 3

cat > "$ROOTFS/init" <<'INITSH'
#!/bin/busybox sh
export PATH=/bin:/sbin
export LD_LIBRARY_PATH=/lib:/usr/lib
export TMPDIR=/tmp
mount -t proc proc /proc
mount -t sysfs sysfs /sys
mount -t devtmpfs devtmpfs /dev
mkdir -p /dev/pts /dev/shm /tmp /var/tmp /mnt
mount -t devpts devpts /dev/pts 2>/dev/null || true
mount -t tmpfs tmpfs /dev/shm 2>/dev/null || true
if [ -d /sys/firmware/efi/efivars ]; then
  mount -t efivarfs efivarfs /sys/firmware/efi/efivars 2>/dev/null || true
fi
if [ -c /dev/console ]; then
  exec </dev/console >/dev/console 2>&1
fi

show_storage() {
  echo "[INIT] Detected block/optical devices:"
  FOUND_ANY=0
  for b in /sys/block/*; do
    [ -d "$b" ] || continue
    name="${b##*/}"
    case "$name" in loop*|ram*|zram*) continue ;; esac
    FOUND_ANY=1
    sectors=0
    [ -r "$b/size" ] && sectors="$(cat "$b/size" 2>/dev/null || echo 0)"
    mib=$((sectors / 2048))
    model=""; vendor=""
    [ -r "$b/device/model" ] && model="$(tr -s ' ' < "$b/device/model" 2>/dev/null || true)"
    [ -r "$b/device/vendor" ] && vendor="$(tr -s ' ' < "$b/device/vendor" 2>/dev/null || true)"
    [ -b "/dev/$name" ] && printf "  /dev/%-10s %6d MiB  %s %s\n" "$name" "$mib" "$vendor" "$model"
  done
  [ "$FOUND_ANY" -eq 0 ] && echo "  (none)"
}

echo "============================================================"
echo "  NuLLiSA QEMU-EL1 x86_64 Appliance"
echo "  $(uname -r) $(uname -m) | cpus=$(nproc 2>/dev/null || echo 1)"
echo "  clock=$(date -u '+%Y-%m-%d %H:%M:%S UTC') rtc=$(ls /dev/rtc* 2>/dev/null | tr '\n' ' ')"
echo "============================================================"
dmesg | grep -iE 'rtc|efi:|tad|pl031' | head -n 12 || true

# Fast-path wait for /dev/chimeravm and primary storage (10ms steps)
WAITED=0
while [ "$WAITED" -lt 300 ]; do
  if [ -c /dev/chimeravm ]; then
    BLK_COUNT=0
    HAS_GUEST=0
    for b in /sys/block/sd* /sys/block/nvme* /sys/block/vd* /sys/block/sr*; do
      [ -d "$b" ] || continue
      name="${b##*/}"
      [ -b "/dev/$name" ] || continue
      BLK_COUNT=$((BLK_COUNT + 1))
      case "$name" in
        vd*|nvme*) HAS_GUEST=1 ;;
        sd*)
          sz="$(cat "$b/size" 2>/dev/null || echo 0)"
          [ "$sz" -gt 2097152 ] 2>/dev/null && HAS_GUEST=1
          ;;
      esac
    done
    if [ "$HAS_GUEST" -eq 1 ] || [ "$WAITED" -ge 80 ]; then
      break
    fi
  fi
  usleep 10000
  WAITED=$((WAITED + 1))
done

# Parse kernel cmdline options first so chimeravm_net=none suppresses host DHCP
REQ_CPUS=""
REQ_RAM_MB=""
REQ_FW=""
REQ_DISK=""
REQ_AUTO=0
REQ_VGA="std"
REQ_SVGA3=1
REQ_EFI_PICKER=1
REQ_HANDOFF=""
REQ_RES=""
REQ_QMP=0
REQ_HTTP=0
REQ_NO_AUDIO=0
REQ_HDA_PT=1
REQ_NET_PT=1
REQ_AHCI_PT=1
REQ_NVME_PT=1
REQ_E1000_PT=1
REQ_XHCI_PT=0
REQ_NET="user"
REQ_T2=1
REQ_HV=""
REQ_CPU_MODEL="Haswell,vendor=GenuineIntel,-x2apic,-hle,-rtm,-invpcid,-tsc-deadline,+avx2,+fma,+bmi1,+bmi2,+f16c,+movbe,+aes,+pclmulqdq,+popcnt,+rdrand,+rdseed,+adx,+sha-ni,+vaes,+avx-vnni,+fsgsbase,+abm,+erms,+fsrm,+arch-capabilities,+rdctl-no,+ibrs-all,+skip-l1dfl-vmentry,+ssb-no,+mds-no,+pschange-mc-no,+taa-no,+bhi-no,+pbrsb-no,+gds-no,+rfds-no,+its-no"
for tok in $(cat /proc/cmdline 2>/dev/null); do
  case "$tok" in
    CHIMERA_AOT=*|CHIMERA_AOT_MAX_MB=*|CHIMERA_RESERVE_CPU0=*|LC_HVDBT*=*) export "$tok" ;;
    chimeravm_cpus=*)   REQ_CPUS="${tok#*=}" ;;
    chimeravm_ram_mb=*) REQ_RAM_MB="${tok#*=}" ;;
    chimeravm_fw=*)     REQ_FW="${tok#*=}" ;;
    chimeravm_disk=*)   REQ_DISK="${tok#*=}" ;;
    chimeravm_auto=1)   REQ_AUTO=1 ;;
    chimeravm_vga=*)    REQ_VGA="${tok#*=}" ;;
    chimeravm_svga3=*)  REQ_SVGA3="${tok#*=}" ;;
    chimeravm_efi_picker=*) REQ_EFI_PICKER="${tok#*=}" ;;
    chimeravm_handoff=*) REQ_HANDOFF="${tok#*=}" ;;
    chimeravm_res=*)    REQ_RES="${tok#*=}" ;;
    chimeravm_qmp=1)    REQ_QMP=1 ;;
    chimeravm_net=*)    REQ_NET="${tok#*=}" ;;
    chimeravm_t2=*)     REQ_T2="${tok#*=}" ;;
    chimeravm_hv=*)     REQ_HV="${tok#*=}" ;;
    chimeravm_no_audio=1) REQ_NO_AUDIO=1 ;;
    chimeravm_hda_pt=*) REQ_HDA_PT="${tok#*=}" ;;
    chimeravm_net_pt=*) REQ_NET_PT="${tok#*=}" ;;
    chimeravm_ahci_pt=*) REQ_AHCI_PT="${tok#*=}" ;;
    chimeravm_nvme_pt=*) REQ_NVME_PT="${tok#*=}" ;;
    chimeravm_e1000_pt=*) REQ_E1000_PT="${tok#*=}" ;;
    chimeravm_xhci_pt=*) REQ_XHCI_PT="${tok#*=}" ;;
    chimeravm_cpu=*)    REQ_CPU_MODEL="${tok#*=}" ;;
  esac
done

# Optional ESP automation/debug config (load BEFORE host DHCP so VMXNET3-PT vs QMP is known)
mkdir -p /tmp/esp_cfg
for espdev in /dev/sda1 /dev/vda1 /dev/nvme0n1p1; do
  [ -b "$espdev" ] || continue
  if mount -t vfat -o ro "$espdev" /tmp/esp_cfg 2>/dev/null; then
    if [ -r /tmp/esp_cfg/nullisa_auto.conf ]; then
      echo "[INIT] Loading /nullisa_auto.conf from $espdev"
      . /tmp/esp_cfg/nullisa_auto.conf
    fi
    umount /tmp/esp_cfg 2>/dev/null || true
    break
  fi
done
rmdir /tmp/esp_cfg 2>/dev/null || true

# Kick off async 4MiB-buffered AOT cache staging immediately so it overlaps with network/RAM/picker setup
. /aot_init.sh
aot_start

find_pci_vid_did() {
  for p in /sys/bus/pci/devices/*; do
    [ -r "$p/vendor" ] && [ -r "$p/device" ] || continue
    v="$(cat "$p/vendor" 2>/dev/null || true)"
    d="$(cat "$p/device" 2>/dev/null || true)"
    if [ "$v" = "$1" ] && [ "$d" = "$2" ]; then
      echo "${p##*/}"
      return 0
    fi
  done
  return 1
}

find_hda_bdf() {
  for p in /sys/bus/pci/devices/*; do
    [ -r "$p/class" ] || continue
    c="$(cat "$p/class" 2>/dev/null || true)"
    if [ "$c" = "0x040300" ]; then
      echo "${p##*/}"
      return 0
    fi
  done
  return 1
}

find_ahci_pt_bdf() {
  p="/sys/bus/pci/devices/0000:00:11.0"
  if [ -r "$p/vendor" ] && [ -r "$p/device" ]; then
    v="$(cat "$p/vendor" 2>/dev/null || true)"
    d="$(cat "$p/device" 2>/dev/null || true)"
    if [ "$v" = "0x15ad" ] && [ "$d" = "0x07e0" ]; then
      echo "0000:00:11.0"
      return 0
    fi
  fi
  return 1
}

is_ahci_pt_dev() {
  bname="${1#/dev/}"
  [ -L "/sys/block/$bname" ] || return 1
  rp="$(readlink -f "/sys/block/$bname" 2>/dev/null || true)"
  case "$rp" in
    *"/0000:00:11.0/"*) return 0 ;;
  esac
  return 1
}

find_nvme_pt_bdf() {
  for p in /sys/bus/pci/devices/*; do
    [ -r "$p/class" ] || continue
    c="$(cat "$p/class" 2>/dev/null || true)"
    [ "$c" = "0x010802" ] || continue
    bdf="${p##*/}"
    # Never unbind an NVMe controller hosting our 128 MiB ESP boot disk
    esp_hit=0
    for b in /sys/block/nvme*; do
      [ -L "$b" ] || continue
      rp="$(readlink -f "$b" 2>/dev/null || true)"
      case "$rp" in
        *"/$bdf/"*)
          sz="$(cat "$b/size" 2>/dev/null || echo 0)"
          [ "$sz" -ge 131072 ] && [ "$sz" -le 2097152 ] 2>/dev/null && esp_hit=1
          ;;
      esac
    done
    [ "$esp_hit" -eq 0 ] && { echo "$bdf"; return 0; }
  done
  return 1
}

is_nvme_pt_dev() {
  [ -n "${NVME_PT_BDF:-}" ] || return 1
  bname="${1#/dev/}"
  [ -L "/sys/block/$bname" ] || return 1
  rp="$(readlink -f "/sys/block/$bname" 2>/dev/null || true)"
  case "$rp" in
    *"/$NVME_PT_BDF/"*) return 0 ;;
  esac
  return 1
}

find_e1000_pt_bdf() {
  for p in /sys/bus/pci/devices/*; do
    [ -r "$p/vendor" ] && [ -r "$p/device" ] || continue
    v="$(cat "$p/vendor" 2>/dev/null || true)"
    d="$(cat "$p/device" 2>/dev/null || true)"
    if [ "$v" = "0x8086" ]; then
      case "$d" in
        0x10d3|0x100f|0x100e) echo "${p##*/}"; return 0 ;;
      esac
    fi
  done
  return 1
}

find_xhci_pt_bdf() {
  for p in /sys/bus/pci/devices/*; do
    [ -r "$p/class" ] || continue
    c="$(cat "$p/class" 2>/dev/null || true)"
    if [ "$c" = "0x0c0330" ]; then
      echo "${p##*/}"
      return 0
    fi
  done
  return 1
}

# Bring up host networking in background only when QEMU will NOT take over host NIC
HOST_VMXNET3_BDF="$(find_pci_vid_did 0x15ad 0x07b0 || true)"
HOST_E1000_BDF="$(find_e1000_pt_bdf || true)"
WILL_USE_NET_PT=0
if [ "$REQ_NET" != "none" ]; then
  if [ -n "$HOST_VMXNET3_BDF" ] && { [ "$REQ_NET" = "vmxnet3-pt" ] || { [ "$REQ_NET_PT" = "1" ] && [ "$REQ_QMP" -eq 0 ] && [ "$REQ_HTTP" -eq 0 ]; }; }; then
    WILL_USE_NET_PT=1
  elif [ -n "$HOST_E1000_BDF" ] && { [ "$REQ_NET" = "e1000-pt" ] || { [ "$REQ_NET_PT" = "1" ] && [ "$REQ_E1000_PT" = "1" ] && [ "$REQ_QMP" -eq 0 ] && [ "$REQ_HTTP" -eq 0 ]; }; }; then
    WILL_USE_NET_PT=1
  fi
fi
if [ "$REQ_NET" != "none" ] && [ "$WILL_USE_NET_PT" -eq 0 ]; then
  (
    ip link set dev lo up 2>/dev/null || true
    for n in /sys/class/net/*; do
      [ -d "$n" ] || continue
      nic="${n##*/}"
      [ "$nic" = "lo" ] && continue
      ip link set dev "$nic" up 2>/dev/null || true
      udhcpc -b -q -i "$nic" -s /sbin/udhcpc.script >/dev/null 2>&1 || true
      IP_NOW="$(ip -4 addr show dev "$nic" 2>/dev/null | sed -n 's/.*inet \([0-9.]*\).*/\1/p' | head -n 1)"
      [ -n "$IP_NOW" ] && echo "[NET] $nic ip=$IP_NOW"
      break
    done
  ) &
fi

# If a specific boot disk was requested (e.g., USB drive), wait up to 8s for enumeration
if [ -n "$REQ_DISK" ]; then
  W=0
  while [ ! -b "$REQ_DISK" ] && [ "$W" -lt 80 ]; do
    usleep 100000
    W=$((W + 1))
  done
fi

if [ "$REQ_HTTP" -eq 1 ]; then
  busybox httpd -p 8080 -h /tmp 2>/dev/null || true
fi

HOST_CPUS=$(nproc 2>/dev/null || echo 1)
if [ -n "$REQ_CPUS" ]; then
  CPUS="$REQ_CPUS"
elif [ "$HOST_CPUS" -ge 4 ] && [ "${CHIMERA_RESERVE_CPU0:-1}" != "0" ]; then
  CPUS=$((HOST_CPUS - 1))
else
  CPUS="$HOST_CPUS"
fi
[ "$CPUS" -gt 16 ] 2>/dev/null && CPUS=16
[ "$CPUS" -lt 1 ] 2>/dev/null && CPUS=1

CMA_MB=$(/bin/nullisa-picker --ram-mb 2>/dev/null || echo 0)
RAM_MB="${REQ_RAM_MB:-$CMA_MB}"
if [ -n "$CMA_MB" ] && [ "$CMA_MB" -gt 0 ] 2>/dev/null; then
  if [ -z "$RAM_MB" ] || [ "$RAM_MB" -le 0 ] 2>/dev/null || [ "$RAM_MB" -gt "$CMA_MB" ] 2>/dev/null; then
    RAM_MB="$CMA_MB"
  fi
fi
[ -z "$RAM_MB" ] || [ "$RAM_MB" -le 0 ] 2>/dev/null && RAM_MB=1024

echo 0 > /proc/sys/kernel/ctrl-alt-del 2>/dev/null || true
export LC_HVDBT=1
export LC_HVDBT_T2_STATS=1
if [ "$REQ_T2" = "0" ]; then
  export LC_HVDBT_NO_T2=1
fi

# Stage UEFI Boot Picker + bundled full EFI Shell virtual FAT directory
mkdir -p /tmp/efi_picker/EFI/BOOT /tmp/efi_picker/EFI/NULLISA
cp /usr/share/nullisa/NullisaPicker.efi /tmp/efi_picker/EFI/BOOT/BOOTX64.EFI
printf 'NULLISA_PICKER\n' > /tmp/efi_picker/EFI/NULLISA/PICKER.TAG
if [ -f /usr/share/nullisa/shellx64.efi ]; then
  cp /usr/share/nullisa/shellx64.efi /tmp/efi_picker/EFI/NULLISA/SHELLX64.EFI
  mkdir -p /tmp/efi_shell/EFI/BOOT
  cp /usr/share/nullisa/shellx64.efi /tmp/efi_shell/EFI/BOOT/BOOTX64.EFI
fi

HAS_DISP=0
if [ -c /dev/dri/card0 ] || [ -c /dev/dri/card1 ] || [ -c /dev/fb0 ]; then
  HAS_DISP=1
fi
if [ "$HAS_DISP" -eq 0 ]; then
  REQ_AUTO=1
fi
if [ -z "$REQ_HV" ]; then
  REQ_HV=1
fi
if [ "$REQ_HV" = "1" ]; then
  case "$REQ_CPU_MODEL" in
    *hv-relaxed*) ;;
    *) REQ_CPU_MODEL="${REQ_CPU_MODEL},hv-relaxed,hv-vapic,hv-spinlocks=0x7f,hv-time,hv-vpindex,hv-runtime,hv-synic,hv-stimer,hv-stimer-direct,hv-tlbflush,hv-ipi,hv-frequencies" ;;
  esac
fi

find_svga3_bdf() {
  for p in /sys/bus/pci/devices/*; do
    [ -r "$p/vendor" ] && [ -r "$p/device" ] || continue
    v="$(cat "$p/vendor" 2>/dev/null || true)"
    d="$(cat "$p/device" 2>/dev/null || true)"
    if [ "$v" = "0x15ad" ] && [ "$d" = "0x0406" ]; then
      echo "${p##*/}"
      return 0
    fi
  done
  return 1
}

rebind_svga3_vmwgfx() {
  bdf="$(find_svga3_bdf || true)"
  [ -n "$bdf" ] || return 0
  if [ ! -e "/sys/bus/pci/devices/$bdf/driver" ]; then
    echo "[INIT] Rebinding vmwgfx on $bdf for Boot Picker..."
    if [ -w /sys/bus/pci/drivers/vmwgfx/bind ]; then
      echo "$bdf" > /sys/bus/pci/drivers/vmwgfx/bind 2>/dev/null || true
    elif [ -w /sys/bus/pci/drivers_probe ]; then
      echo "$bdf" > /sys/bus/pci/drivers_probe 2>/dev/null || true
    fi
    W=0
    while [ ! -c /dev/dri/card0 ] && [ "$W" -lt 30 ]; do
      usleep 50000
      W=$((W + 1))
    done
  fi
}

preload_sig() {
  (
    . "$1" 2>/dev/null || exit 1
    printf '%s|%s|%s|%s|%s|%s\n' \
      "${PICKER_ACTION:-}" "${PICKER_FW:-}" "${PICKER_DISK:-}" \
      "${PICKER_IS_USB:-}" "${PICKER_OPTICAL:-}" "${PICKER_CDROM:-}"
  )
}

blk_ro_opt() {
  bname="${1#/dev/}"
  if [ "$(cat "/sys/block/$bname/ro" 2>/dev/null || echo 0)" = "1" ]; then
    echo ",readonly=on"
  fi
}

launch_qemu_from_env() {
  ENV_FILE="$1"
  UEFI_PICKER_MODE="$2"
  (
    . "$ENV_FILE"

    # Match VGA/SVGA resolution to host DRM display
    DISP_W="${PICKER_DISP_W:-0}"
    DISP_H="${PICKER_DISP_H:-0}"
    if [ -n "$REQ_RES" ]; then
      DISP_W="${REQ_RES%x*}"
      DISP_H="${REQ_RES#*x}"
    fi
    if [ "$DISP_W" -le 0 ] 2>/dev/null || [ "$DISP_H" -le 0 ] 2>/dev/null; then
      DISP_W=1280
      DISP_H=800
    fi
    [ "$DISP_W" -lt 800 ] && DISP_W=800
    [ "$DISP_H" -lt 600 ] && DISP_H=600
    [ "$DISP_W" -gt 1920 ] && DISP_W=1920
    [ "$DISP_H" -gt 1200 ] && DISP_H=1200
    DISP_W=$(((DISP_W / 8) * 8))

    IS_Q35=0
    if [ "$UEFI_PICKER_MODE" -eq 1 ] || [ "$PICKER_ACTION" = "shell" ] || [ "$PICKER_FW" = "ovmf" ]; then
      IS_Q35=1
    fi

    SVGA3_BDF="$(find_svga3_bdf || true)"
    USE_SVGA3_PT=0
    if [ "$HAS_DISP" -eq 1 ] && [ "$IS_Q35" -eq 1 ] && [ "$REQ_SVGA3" = "1" ] && [ -n "$SVGA3_BDF" ]; then
      USE_SVGA3_PT=1
    fi

    HDA_BDF="$(find_hda_bdf || true)"
    USE_HDA_PT=0
    if [ "$HAS_DISP" -eq 1 ] && [ "$REQ_NO_AUDIO" -eq 0 ] && [ "$REQ_HDA_PT" = "1" ] && [ -n "$HDA_BDF" ]; then
      USE_HDA_PT=1
    fi

    VMXNET3_BDF="$(find_pci_vid_did 0x15ad 0x07b0 || true)"
    USE_VMXNET3_PT=0
    if [ "$REQ_NET" != "none" ] && [ -n "$VMXNET3_BDF" ]; then
      if [ "$REQ_NET" = "vmxnet3-pt" ] || { [ "$REQ_NET_PT" = "1" ] && [ "$REQ_QMP" -eq 0 ] && [ "$REQ_HTTP" -eq 0 ]; }; then
        USE_VMXNET3_PT=1
      fi
    fi

    E1000_BDF="$(find_e1000_pt_bdf || true)"
    USE_E1000_PT=0
    if [ "$USE_VMXNET3_PT" -eq 0 ] && [ "$REQ_NET" != "none" ] && [ -n "$E1000_BDF" ]; then
      if [ "$REQ_NET" = "e1000-pt" ] || { [ "$REQ_NET_PT" = "1" ] && [ "$REQ_E1000_PT" = "1" ] && [ "$REQ_QMP" -eq 0 ] && [ "$REQ_HTTP" -eq 0 ]; }; then
        USE_E1000_PT=1
      fi
    fi

    AHCI_PT_BDF="$(find_ahci_pt_bdf || true)"
    USE_AHCI_PT=0
    if [ "$IS_Q35" -eq 1 ] && [ "$REQ_AHCI_PT" = "1" ] && [ -n "$AHCI_PT_BDF" ]; then
      USE_AHCI_PT=1
    fi

    NVME_PT_BDF="$(find_nvme_pt_bdf || true)"
    USE_NVME_PT=0
    if [ "$IS_Q35" -eq 1 ] && [ "$REQ_NVME_PT" = "1" ] && [ -n "$NVME_PT_BDF" ]; then
      USE_NVME_PT=1
    fi

    XHCI_PT_BDF="$(find_xhci_pt_bdf || true)"
    USE_XHCI_PT=0
    if [ "$IS_Q35" -eq 1 ] && [ "$REQ_XHCI_PT" = "1" ] && [ -n "$XHCI_PT_BDF" ]; then
      USE_XHCI_PT=1
    fi

    # Wait for async AOT staging to finish and unmount /dev/sda1 BEFORE unbinding host AHCI!
    if [ "$USE_AHCI_PT" -eq 1 ] && [ -n "${CHIMERA_AOT_STAGE_DONE:-}" ]; then
      W=0
      while [ ! -e "$CHIMERA_AOT_STAGE_DONE" ] && [ "$W" -lt 500 ]; do
        usleep 20000
        W=$((W + 1))
      done
    fi

    set -- \
      -L /usr/share/qemu \
      -accel tcg,thread=multi \
      -cpu "$REQ_CPU_MODEL" \
      -smp "$CPUS" \
      -m "$RAM_MB" \
      -rtc base=localtime,clock=host

    if [ "$HAS_DISP" -eq 1 ]; then
      set -- "$@" \
        -device qemu-xhci,id=xhci \
        -device usb-kbd,bus=xhci.0 \
        -device usb-tablet,bus=xhci.0
    fi

    if [ "$USE_VMXNET3_PT" -eq 1 ]; then
      set -- "$@" -device nullisa-vmxnet3-pt
    elif [ "$USE_E1000_PT" -eq 1 ]; then
      set -- "$@" -device nullisa-e1000-pt
    elif [ "$REQ_NET" != "none" ]; then
      set -- "$@" \
        -netdev user,id=net0 \
        -device e1000e,netdev=net0,romfile=
    fi

    if [ "$USE_AHCI_PT" -eq 1 ]; then
      set -- "$@" -device nullisa-ahci-pt,addr=0x6
    fi

    if [ "$USE_NVME_PT" -eq 1 ]; then
      set -- "$@" -device nullisa-nvme-pt
    fi

    if [ "$USE_XHCI_PT" -eq 1 ]; then
      set -- "$@" -device nullisa-xhci-pt
    fi

    if [ "$HAS_DISP" -eq 0 ]; then
      set -- "$@" -vga none
    elif [ "$USE_SVGA3_PT" -eq 1 ]; then
      export NULLISA_SVGA3_PT=1
      export NULLISA_DISP_W="$DISP_W"
      export NULLISA_DISP_H="$DISP_H"
      if [ "$UEFI_PICKER_MODE" -eq 1 ]; then
        set -- "$@" -vga none -device ramfb,use-legacy-x86-rom=on -device "nullisa-svga3-pt,xres=${DISP_W},yres=${DISP_H}"
      else
        set -- "$@" -vga none -device ramfb -device "nullisa-svga3-pt,xres=${DISP_W},yres=${DISP_H}"
      fi
    elif [ "$REQ_VGA" = "std" ]; then
      unset NULLISA_SVGA3_PT NULLISA_DISP_W NULLISA_DISP_H
      set -- "$@" -vga none -device "VGA,vgamem_mb=16,xres=${DISP_W},yres=${DISP_H},xmax=${DISP_W},ymax=${DISP_H}"
    else
      unset NULLISA_SVGA3_PT NULLISA_DISP_W NULLISA_DISP_H
      set -- "$@" -vga "$REQ_VGA"
    fi

    if [ "$REQ_QMP" -eq 1 ]; then
      set -- "$@" -qmp tcp:0.0.0.0:4444,server=on,wait=off
    fi

    if [ "$HAS_DISP" -eq 1 ]; then
      export NULLISA_DISPLAY=1
      set -- "$@" -display none -serial stdio
    else
      export NULLISA_DISPLAY=0
      set -- "$@" -display none -serial stdio -monitor none
    fi

    if [ "$USE_HDA_PT" -eq 1 ]; then
      set -- "$@" -device nullisa-hda-pt
    elif [ "$HAS_DISP" -eq 1 ] && [ "$REQ_NO_AUDIO" -eq 0 ] && [ -c /dev/snd/pcmC0D0p ]; then
      set -- "$@" -audiodev alsa,id=snd0,out.dev=plughw:0,,0,in.dev=plughw:0,,0,out.frequency=48000,in.frequency=48000,out.period-length=10000,out.buffer-length=40000,out.try-poll=on -device ich9-intel-hda -device hda-duplex,audiodev=snd0
    fi

    if [ "$IS_Q35" -eq 1 ]; then
      cp /usr/share/nullisa/ovmf_vars.fd /tmp/ovmf_vars_run.fd
      if [ "$UEFI_PICKER_MODE" -eq 1 ]; then
        export NULLISA_DUAL_FW_BIOS="/usr/share/nullisa/seabios.bin"
        if [ -n "$REQ_HANDOFF" ]; then
          export NULLISA_INIT_HANDOFF="$REQ_HANDOFF"
        else
          unset NULLISA_INIT_HANDOFF
        fi
        set -- -M q35,hpet=off,vmport=on \
          -boot menu=on,splash-time=0 \
          -drive if=pflash,format=raw,readonly=on,file=/usr/share/nullisa/ovmf_code.fd \
          -drive if=pflash,format=raw,file=/tmp/ovmf_vars_run.fd \
          "$@"
      else
        unset NULLISA_DUAL_FW_BIOS NULLISA_INIT_HANDOFF
        set -- -M q35,hpet=off,vmport=on \
          -drive if=pflash,format=raw,readonly=on,file=/usr/share/nullisa/ovmf_code.fd \
          -drive if=pflash,format=raw,file=/tmp/ovmf_vars_run.fd \
          "$@"
      fi
    else
      unset NULLISA_DUAL_FW_BIOS NULLISA_INIT_HANDOFF
      set -- -M pc \
        -bios /usr/share/nullisa/seabios.bin \
        "$@"
    fi

    SATA_SLOT=0
    next_ide_bus() {
      if [ "$IS_Q35" -eq 1 ]; then
        if [ "$SATA_SLOT" -lt 6 ]; then
          IDE_BUS_ARG=",bus=ide.${SATA_SLOT},unit=0"
          SATA_SLOT=$((SATA_SLOT + 1))
          return 0
        fi
      else
        if [ "$SATA_SLOT" -lt 4 ]; then
          IDE_BUS_ARG=",bus=ide.$((SATA_SLOT / 2)),unit=$((SATA_SLOT % 2))"
          SATA_SLOT=$((SATA_SLOT + 1))
          return 0
        fi
      fi
      return 1
    }

    if [ "$UEFI_PICKER_MODE" -eq 1 ]; then
      if next_ide_bus; then
        set -- "$@" \
          -drive id=nullisapicker,if=none,format=raw,file=fat:rw:/tmp/efi_picker \
          -device "ide-hd,drive=nullisapicker${IDE_BUS_ARG},bootindex=1"
      fi
    elif [ "$PICKER_ACTION" = "shell" ] && [ -d /tmp/efi_shell ]; then
      if next_ide_bus; then
        set -- "$@" \
          -drive id=efishell,if=none,format=raw,file=fat:rw:/tmp/efi_shell \
          -device "ide-hd,drive=efishell${IDE_BUS_ARG},bootindex=1"
      fi
    fi

    if [ -n "${PICKER_DISK:-}" ] && [ -b "$PICKER_DISK" ]; then
      if [ "$USE_AHCI_PT" -eq 1 ] && [ "${PICKER_IS_USB:-0}" -eq 0 ] && is_ahci_pt_dev "$PICKER_DISK"; then
        : # Passed through natively via nullisa-ahci-pt (0000:00:11.0)
      elif [ "$USE_NVME_PT" -eq 1 ] && [ "${PICKER_IS_USB:-0}" -eq 0 ] && is_nvme_pt_dev "$PICKER_DISK"; then
        : # Passed through natively via nullisa-nvme-pt
      else
        BOOT_ARG=""
        RO_OPT="$(blk_ro_opt "$PICKER_DISK")"
        [ "$UEFI_PICKER_MODE" -eq 0 ] && [ "$PICKER_ACTION" = "boot" ] && [ "${PICKER_OPTICAL:-0}" -eq 0 ] && BOOT_ARG=",bootindex=1"
        if [ "${PICKER_IS_USB:-0}" -eq 1 ]; then
          set -- "$@" \
            -drive "id=bootdisk,if=none,format=raw,cache=writeback${RO_OPT},file=$PICKER_DISK" \
            -device "usb-storage,bus=xhci.0,drive=bootdisk,removable=on${BOOT_ARG}"
        elif next_ide_bus; then
          set -- "$@" \
            -drive "id=bootdisk,if=none,format=raw,cache=writeback${RO_OPT},file=$PICKER_DISK" \
            -device "ide-hd,drive=bootdisk${IDE_BUS_ARG}${BOOT_ARG}"
        else
          set -- "$@" \
            -drive "id=bootdisk,if=none,format=raw,cache=writeback${RO_OPT},file=$PICKER_DISK" \
            -device "usb-storage,bus=xhci.0,drive=bootdisk,removable=on${BOOT_ARG}"
        fi
      fi
    fi

    if [ -n "${PICKER_CDROM:-}" ] && [ -b "$PICKER_CDROM" ]; then
      if [ "$USE_AHCI_PT" -eq 1 ] && is_ahci_pt_dev "$PICKER_CDROM"; then
        : # Passed through natively via nullisa-ahci-pt (0000:00:11.0)
      else
        CD_BOOT=""
        [ "$UEFI_PICKER_MODE" -eq 0 ] && [ "$PICKER_ACTION" = "boot" ] && [ "${PICKER_OPTICAL:-0}" -eq 1 ] && CD_BOOT=",bootindex=1"
        if next_ide_bus; then
          set -- "$@" \
            -drive "id=cdrom0,if=none,format=raw,readonly=on,file=$PICKER_CDROM" \
            -device "ide-cd,drive=cdrom0${IDE_BUS_ARG}${CD_BOOT}"
        fi
      fi
    fi

    EX_IDX=0
    for item in ${PICKER_EXTRA_DISKS:-}; do
      dev="${item%:*}"
      is_usb="${item#*:}"
      [ -b "$dev" ] || continue
      if [ "$USE_AHCI_PT" -eq 1 ] && [ "$is_usb" != "1" ] && is_ahci_pt_dev "$dev"; then
        continue # Passed through natively via nullisa-ahci-pt (0000:00:11.0)
      fi
      if [ "$USE_NVME_PT" -eq 1 ] && [ "$is_usb" != "1" ] && is_nvme_pt_dev "$dev"; then
        continue # Passed through natively via nullisa-nvme-pt
      fi
      EX_IDX=$((EX_IDX + 1))
      RO_OPT="$(blk_ro_opt "$dev")"
      if [ "$is_usb" = "1" ]; then
        set -- "$@" \
          -drive "id=ex${EX_IDX},if=none,format=raw,cache=writeback${RO_OPT},file=$dev" \
          -device "usb-storage,bus=xhci.0,drive=ex${EX_IDX},removable=on"
      elif next_ide_bus; then
        set -- "$@" \
          -drive "id=ex${EX_IDX},if=none,format=raw,cache=writeback${RO_OPT},file=$dev" \
          -device "ide-hd,drive=ex${EX_IDX}${IDE_BUS_ARG}"
      else
        set -- "$@" \
          -drive "id=ex${EX_IDX},if=none,format=raw,cache=writeback${RO_OPT},file=$dev" \
          -device "usb-storage,bus=xhci.0,drive=ex${EX_IDX},removable=on"
      fi
    done

    if [ "$UEFI_PICKER_MODE" -eq 1 ]; then
      echo "[INIT] Direct-launching QEMU-EL1 (UEFI Boot Picker + Dual-FW OVMF<->SeaBIOS) @ $(cut -d' ' -f1 /proc/uptime)s: ram=${RAM_MB}M smp=$CPUS/$HOST_CPUS disp=${DISP_W}x${DISP_H} pt=[svga3=$USE_SVGA3_PT hda=$USE_HDA_PT vmxnet3=$USE_VMXNET3_PT e1000=$USE_E1000_PT ahci=$USE_AHCI_PT nvme=$USE_NVME_PT xhci=$USE_XHCI_PT] disk=${PICKER_DISK:-none} cd=${PICKER_CDROM:-none} extra='${PICKER_EXTRA_DISKS:-}' hv=$REQ_HV net=$REQ_NET t2=$REQ_T2"
    else
      echo "[INIT] Launching QEMU-EL1 @ $(cut -d' ' -f1 /proc/uptime)s: action=$PICKER_ACTION fw=$PICKER_FW ram=${RAM_MB}M smp=$CPUS/$HOST_CPUS disk=${PICKER_DISK:-none} disp=$HAS_DISP pt=[svga3=$USE_SVGA3_PT hda=$USE_HDA_PT vmxnet3=$USE_VMXNET3_PT e1000=$USE_E1000_PT ahci=$USE_AHCI_PT nvme=$USE_NVME_PT xhci=$USE_XHCI_PT] hv=$REQ_HV net=$REQ_NET t2=$REQ_T2"
    fi

    if [ "$HOST_CPUS" -gt "$CPUS" ] && [ "${CHIMERA_RESERVE_CPU0:-1}" != "0" ] && command -v taskset >/dev/null 2>&1; then
      exec taskset -c 0 /bin/qemu-system-x86_64 "$@"
    else
      exec /bin/qemu-system-x86_64 "$@"
    fi
  )
}

PICKER_FIRST=1
RC=0
while :; do
  USE_UEFI_PICKER=0
  if [ "$HAS_DISP" -eq 1 ] && [ "$REQ_EFI_PICKER" = "1" ]; then
    if [ "$PICKER_FIRST" -eq 0 ] || { [ -z "$REQ_FW" ] && [ -z "$REQ_DISK" ] && [ "$REQ_AUTO" -eq 0 ]; }; then
      USE_UEFI_PICKER=1
    fi
  fi

  if [ "$USE_UEFI_PICKER" -eq 1 ]; then
    PICKER_FIRST=0
    rm -f /tmp/picker.env
    /bin/nullisa-picker --dump-default /tmp/picker.env --cpus "$CPUS" 2>/dev/null || : > /tmp/picker.env
    launch_qemu_from_env /tmp/picker.env 1
    RC=$?
  else
    P_ARGS="--out /tmp/picker.env --cpus $CPUS"
    if [ "$PICKER_FIRST" -eq 1 ]; then
      PICKER_FIRST=0
      [ -n "$REQ_FW" ]   && P_ARGS="$P_ARGS --fw $REQ_FW"
      [ -n "$REQ_DISK" ] && P_ARGS="$P_ARGS --disk $REQ_DISK"
      [ "$REQ_AUTO" -eq 1 ] && P_ARGS="$P_ARGS --auto"
    fi
    /bin/nullisa-picker $P_ARGS
    PRC=$?
    if [ "$PRC" -eq 80 ] || [ "$PRC" -eq 81 ]; then
      RC="$PRC"
      break
    fi
    [ -r /tmp/picker.env ] || { RC=1; break; }
    W=0
    while [ -n "${CHIMERA_AOT_STAGE_DONE:-}" ] && [ ! -e "$CHIMERA_AOT_STAGE_DONE" ] && [ "$W" -lt 60 ]; do
      usleep 50000
      W=$((W + 1))
    done
    launch_qemu_from_env /tmp/picker.env 0
    RC=$?
  fi
  echo "[INIT] qemu-system-x86_64 exited rc=$RC"

  case "$RC" in
    84)
      echo "[INIT] Rescanning host storage and reopening UEFI Boot Picker..."
      continue
      ;;
    0)
      RC=80
      break
      ;;
    *)
      break
      ;;
  esac
done

if [ "$RC" = 80 ] || [ "$RC" = 81 ]; then
  aot_save_esp || echo "[AOT] persistence skipped"
  sync
  if [ "$RC" = 80 ]; then poweroff -f; else reboot -f; fi
fi

for v in /sys/class/vtconsole/vtcon*/bind; do
  [ -w "$v" ] && echo 1 > "$v" 2>/dev/null || true
done
if [ -c /dev/tty0 ]; then
  printf '\033c' > /dev/tty0 2>/dev/null || true
fi

print_rescue_banner() {
  echo ""
  echo "============================================================"
  echo "[INIT] NuLLiSA QEMU-EL1 exited (rc=$RC) -> Rescue Shell"
  echo "  Run /init to reopen Boot Picker, or launch /bin/qemu-system-x86_64 manually."
  echo "============================================================"
  show_storage
}
print_rescue_banner
[ -c /dev/tty0 ] && print_rescue_banner >/dev/tty0 2>&1 || true
export PS1='nullisa-rescue# '
if [ -c /dev/tty0 ]; then
  ( while true; do /bin/sh -i </dev/tty0 >/dev/tty0 2>&1 || sleep 5; done ) &
fi
while true; do
  /bin/sh -i </dev/console >/dev/console 2>&1 || sleep 5
done
INITSH
chmod 755 "$ROOTFS/init"

(cd "$ROOTFS" && find . -print0 | cpio --null -ov --format=newc 2>/dev/null > /out/initramfs.cpio)
ls -lh /out/initramfs.cpio

cd "/src/linux-${VER}"
if ! grep -q chimera_private_cma kernel/dma/contiguous.c; then
    patch -p1 < /ws/kernel/chimera_cma.patch
fi
if ! grep -q chimera_asid_split arch/arm64/mm/context.c; then
    patch -p1 < /ws/kernel/chimera_zero_tlbi.patch
fi
sed -i 's/ | TCR_MTE_FLAGS//' arch/arm64/mm/proc.S
cp /ws/kmod/bm_svga_port.h /ws/kmod/bm_ram_map.h /ws/kmod/chimera_limits.h /ws/kmod/chimeravm_el1.h /ws/kmod/chimeravm_el1_main.c /ws/kmod/chimeravm_tramp.S drivers/misc/chimeravm/
if ! grep -q '^config CHIMERAVM_EL1$' drivers/misc/Kconfig; then
    printf '\nconfig CHIMERAVM_EL1\n\tbool "ChimeraVM EL1 monitor"\n\tdepends on ARM64\n\tdefault y\n' >> drivers/misc/Kconfig
fi
sed -i 's/^obj-y += chimeravm\/$/obj-$(CONFIG_CHIMERAVM_EL1) += chimeravm\//' drivers/misc/Makefile
KCONFIG_ALLCONFIG=/ws/kernel/config.fragment make -j"$(nproc)" ARCH=arm64 alldefconfig
while read -r option; do
    grep -qxF "$option" .config || { echo "Missing $option" >&2; exit 1; }
done < <(grep -E '^CONFIG_.*=(y|[0-9]+)$' /ws/kernel/config.fragment)
make -j"$(nproc)" ARCH=arm64 Image
image=arch/arm64/boot/Image
if grep -qx CONFIG_EFI_ZBOOT=y .config; then
    make -j"$(nproc)" ARCH=arm64 vmlinuz.efi
    image=arch/arm64/boot/vmlinuz.efi
fi
actual=$(stat -c%s "$image")
echo "EFI bytes $actual ($((actual / 1024)) KiB)"
test "$actual" -lt 33554432
test -s drivers/misc/chimeravm/built-in.a
cp "$image" "/out/BOOTAA64.$([ "${SVGA3:-1}" = 0 ] && echo nosvga3 || echo svga3).EFI"
if [ "${SVGA3:-1}" = 1 ]; then cp "$image" /out/BOOTAA64.EFI; fi
ls -lh /out/BOOTAA64.EFI
