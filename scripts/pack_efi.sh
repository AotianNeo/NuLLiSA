#!/usr/bin/env bash
set -euo pipefail
VER=$(cat /ws/kernel/VERSION)
ROOTFS=$(mktemp -d /tmp/initramfs_root.XXXXXX)
mkdir -p "$ROOTFS"/{bin,sbin,dev,proc,sys,tmp,mnt,etc,usr/share/nullisa}
cp /ws/scripts/aot_init.sh "$ROOTFS/aot_init.sh"
if [ -f /ws/firmware/shellx64.efi ]; then
  gzip -9 -c /ws/firmware/shellx64.efi > "$ROOTFS/usr/share/nullisa/shellx64.efi.gz"
  chmod 644 "$ROOTFS/usr/share/nullisa/shellx64.efi.gz"
fi
test "$(stat -c%s /ws/firmware/ovmf_code.fd)" = 3653632
test "$(stat -c%s /ws/firmware/seabios.bin)" = 262144
for image in ovmf_code.fd seabios.bin vgabios-bochs.bin vgabios-stdvga.bin; do
  gzip -9 -c "/ws/firmware/$image" > "$ROOTFS/usr/share/nullisa/$image.gz"
  chmod 644 "$ROOTFS/usr/share/nullisa/$image.gz"
done
if [ -f /ws/firmware/ovmf_vars.fd ]; then
  gzip -9 -c /ws/firmware/ovmf_vars.fd > "$ROOTFS/usr/share/nullisa/ovmf_vars.fd.gz"
  chmod 644 "$ROOTFS/usr/share/nullisa/ovmf_vars.fd.gz"
fi
cp /out/chimeravm-vmm "$ROOTFS/bin/chimeravm-vmm"
strip --strip-all "$ROOTFS/bin/chimeravm-vmm"
chmod 755 "$ROOTFS/bin/chimeravm-vmm"
if /out/chimeravm-vmm --print-aot-stamp > "$ROOTFS/etc/aot_stamp" 2>/dev/null; then
  chmod 644 "$ROOTFS/etc/aot_stamp"
else
  rm -f "$ROOTFS/etc/aot_stamp"
fi
cp /bin/busybox.static "$ROOTFS/bin/busybox"
chmod 755 "$ROOTFS/bin/busybox"
for app in $(/bin/busybox.static --list); do
  [ -e "$ROOTFS/bin/$app" ] || ln -s busybox "$ROOTFS/bin/$app"
done
mknod -m 600 "$ROOTFS/dev/console" c 5 1
mknod -m 666 "$ROOTFS/dev/null" c 1 3
cat > "$ROOTFS/init" <<'INITSH'
#!/bin/busybox sh
export PATH=/bin:/sbin
mount -t proc proc /proc
mount -t sysfs sysfs /sys
mount -t devtmpfs devtmpfs /dev
mkdir -p /dev/pts /tmp /mnt
mount -t devpts devpts /dev/pts 2>/dev/null || true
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
    case "$name" in
      loop*|ram*|zram*) continue ;;
    esac
    FOUND_ANY=1
    sectors=0
    [ -r "$b/size" ] && sectors="$(cat "$b/size" 2>/dev/null || echo 0)"
    mib=$((sectors / 2048))
    model=""
    vendor=""
    [ -r "$b/device/model" ] && model="$(tr -s ' ' < "$b/device/model" 2>/dev/null || true)"
    [ -r "$b/device/vendor" ] && vendor="$(tr -s ' ' < "$b/device/vendor" 2>/dev/null || true)"
    if [ -b "/dev/$name" ]; then
      printf "  /dev/%-10s %6d MiB  %s %s\n" "$name" "$mib" "$vendor" "$model"
    fi
  done
  if [ "$FOUND_ANY" -eq 0 ]; then
    echo "  (none)"
  fi
}

echo "============================================================"
echo "  ChimeraVM-Linux Universal x86_64 VM Appliance"
echo "  $(uname -r) $(uname -m) | cpus=$(nproc 2>/dev/null || echo 1)"
echo "============================================================"

# Fast-path device settle: 10ms steps, exit immediately once /dev/chimeravm
# and a bootable block/optical device exist (Boot Picker polls hotplug every 500ms).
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
        sr*|vd*|nvme*) HAS_GUEST=1 ;;
        sd*)
          sz="$(cat "$b/size" 2>/dev/null || echo 0)"
          [ "$sz" != "262144" ] && HAS_GUEST=1
          ;;
      esac
    done
    if [ "$HAS_GUEST" -eq 1 ] || [ "$BLK_COUNT" -ge 2 ] || { [ "$BLK_COUNT" -ge 1 ] && [ "$WAITED" -ge 80 ]; }; then
      break
    fi
  fi
  usleep 10000
  WAITED=$((WAITED + 1))
done

# Translate chimeravm_* kernel cmdline arguments into VMM CLI flags
set --
[ "@SVGA@" = 0 ] && set -- --no-svga3-pt
[ "@XHCI@" = 1 ] && set -- "$@" --xhci-pt
for tok in $(cat /proc/cmdline 2>/dev/null); do
  case "$tok" in
    CHIMERA_AOT=*|CHIMERA_AOT_MAX_MB=*) export "$tok" ;;
    CHIMERA_BATT_MOCK=*) export CHIMERA_BATT_MOCK="${tok#*=}" ;;
    chimeravm_fw=native|chimeravm_fw=ovmf|chimeravm_fw=ovmf-shell|chimeravm_fw=seabios) set -- "$@" "--fw=${tok#*=}" ;;
    chimeravm_fw=*) echo "Invalid firmware selection $tok" >&2; exit 2 ;;
    chimeravm_fw_debug=*) export CHIMERA_FW_DEBUG="${tok#*=}" ;;
    chimeravm_cpus=*) set -- "$@" --cpus "${tok#chimeravm_cpus=}" ;;
    chimeravm_avx2=0) set -- "$@" --no-avx2 ;;
    chimeravm_avx2=1) set -- "$@" --avx2 ;;
    chimeravm_hugepage=0) set -- "$@" --no-hugepage ;;
    chimeravm_hugepage=1) set -- "$@" --hugepage ;;
    chimeravm_t2=1)   set -- "$@" --t2 ;;
    chimeravm_t2=0)   set -- "$@" --no-t2 ;;
    chimeravm_pt=*)   set -- "$@" --pt-bdf "${tok#chimeravm_pt=}" ;;
    chimeravm_disk=*)  set -- "$@" --disk "${tok#chimeravm_disk=}" ;;
    chimeravm_net=*)   set -- "$@" --net "${tok#chimeravm_net=}" ;;
    chimeravm_hda_pt=0) set -- "$@" --no-hda-pt ;;
    chimeravm_hda_pt=1) set -- "$@" --hda-pt ;;
    chimeravm_nvme_pt=0) set -- "$@" --no-nvme-pt ;;
    chimeravm_vmxnet3_pt=0) set -- "$@" --no-vmxnet3-pt ;;
    chimeravm_xhci_pt=0) set -- "$@" --no-xhci-pt ;;
    chimeravm_e1000_pt=0) set -- "$@" --no-e1000-pt ;;
    chimeravm_nvme_pt=1) set -- "$@" --nvme-pt ;;
    chimeravm_vmxnet3_pt=1) set -- "$@" --vmxnet3-pt ;;
    chimeravm_xhci_pt=1) set -- "$@" --xhci-pt ;;
    chimeravm_e1000_pt=1) set -- "$@" --e1000-pt ;;
    chimeravm_storage=auto|chimeravm_storage=ide|chimeravm_storage=ahci) set -- "$@" "--storage=${tok#*=}" ;;
    chimeravm_ahci_pt=0) set -- "$@" --no-ahci-pt ;;
    chimeravm_ahci_pt=1) set -- "$@" --ahci-pt ;;
    chimeravm_svga3=1) set -- "$@" --svga3-pt ;;
    chimeravm_svga3=0) set -- "$@" --no-svga3-pt ;;
  esac
done

rebind_pci_devices() {
  for p in /sys/bus/pci/devices/*; do
    [ -r "$p/class" ] || continue
    cls="$(cat "$p/class" 2>/dev/null || true)"
    case "$cls" in
      0x03*|0x0108*|0x0c03*|0x0106*|0x0200*|0x0403*)
        if [ ! -e "$p/driver" ]; then
          bdf="${p##*/}"
          ven="$(cat "$p/vendor" 2>/dev/null || true)"
          dev="$(cat "$p/device" 2>/dev/null || true)"
          if [ "$ven" = "0x15ad" ] && [ "$dev" = "0x0406" ] && [ -w /sys/bus/pci/drivers/vmwgfx/bind ]; then
            echo "[INIT] rebinding $bdf to vmwgfx..."
            echo "$bdf" > /sys/bus/pci/drivers/vmwgfx/bind 2>/dev/null || true
          fi
          if [ ! -e "$p/driver" ] && [ -w /sys/bus/pci/drivers_probe ]; then
            echo "[INIT] probing driver for $bdf..."
            echo "$bdf" > /sys/bus/pci/drivers_probe 2>/dev/null || true
          fi
        fi
        ;;
    esac
  done
  FBW=0
  while [ ! -c /dev/dri/card0 ] && [ ! -c /dev/dri/card1 ] && [ ! -c /dev/fb0 ] && [ "$FBW" -lt 30 ]; do
    usleep 100000
    FBW=$((FBW + 1))
  done
  for b in /sys/class/graphics/fb*/blank; do
    [ -w "$b" ] && echo 0 > "$b" 2>/dev/null || true
  done
}

echo 0 > /proc/sys/kernel/ctrl-alt-del 2>/dev/null || true
. /aot_init.sh
aot_start
while :; do
  echo "[INIT] Launching /bin/chimeravm-vmm $*"
  if [ "$#" -gt 0 ]; then
    /bin/chimeravm-vmm "$@"
  else
    /bin/chimeravm-vmm
  fi
  RC=$?
  case "$RC" in
    82) rebind_pci_devices; set -- "$@" --fw=ovmf ;;
    83) rebind_pci_devices; set -- "$@" --fw=seabios ;;
    *) break ;;
  esac
done
if [ "$RC" = 80 ] || [ "$RC" = 81 ]; then
  aot_save_esp || echo "[AOT] persistence skipped"
  sync
  if [ "$RC" = 80 ]; then poweroff -f; else reboot -f; fi
fi

print_rescue_banner() {
  echo ""
  echo "============================================================"
  echo "[INIT] chimeravm-vmm exited (rc=$RC) -> Rescue Shell"
  echo "  Attach an x86_64 disk/ISO and run: /bin/chimeravm-vmm [--disk /dev/sdX]"
  echo "  Optional flags: --cpus N | --t2 | --no-t2 | --pt-bdf B:D.F | --svga3-pt | --net IF"
  echo "============================================================"
  show_storage
}

reset_rescue_display() {
  # Re-probe detached display, storage, Ethernet and audio devices.
  rebind_pci_devices
  for v in /sys/class/vtconsole/vtcon*/bind; do
    [ -w "$v" ] && echo 1 > "$v" 2>/dev/null || true
  done
  if [ -c /dev/tty0 ]; then
    printf '\033c' > /dev/tty0 2>/dev/null || true
  fi
}

reset_rescue_display
print_rescue_banner
if [ -c /dev/tty0 ]; then
  print_rescue_banner >/dev/tty0 2>&1 || true
fi
export PS1='chimeravm-rescue# '
if [ -c /dev/tty0 ]; then
  (
    while true; do
      /bin/sh -i </dev/tty0 >/dev/tty0 2>&1 || sleep 5
    done
  ) &
fi
while true; do
  /bin/sh -i </dev/console >/dev/console 2>&1 || sleep 5
done
INITSH
sed -i "s/@SVGA@/${SVGA3:-1}/; s/@XHCI@/${XHCI_PT:-0}/" "$ROOTFS/init"
chmod 755 "$ROOTFS/init"

(cd "$ROOTFS" && find . -print0 | cpio --null -ov --format=newc 2>/dev/null > /out/initramfs.cpio)
ls -lh /out/initramfs.cpio

cd "/src/linux-${VER}"
if ! grep -q chimera_private_cma kernel/dma/contiguous.c; then
    patch -p1 < /ws/kernel/chimera_cma.patch
fi
if ! grep -q 'du->vkms.timer.base' drivers/gpu/drm/vmwgfx/vmwgfx_vkms.c; then
    patch -p1 < /ws/kernel/vmwgfx_vkms_unbind.patch
fi
mkdir -p drivers/misc/chimeravm
sync_if_changed() {
    if [ ! -f "$2" ] || ! cmp -s "$1" "$2"; then
        cp "$1" "$2"
    fi
}
sync_if_changed /ws/kmod/Kbuild.builtin drivers/misc/chimeravm/Makefile
for kmod_file in bm_svga_port.h bm_ram_map.h chimera_limits.h chimeravm_el1.h chimeravm_el1_main.c chimeravm_tramp.S; do
    sync_if_changed "/ws/kmod/${kmod_file}" "drivers/misc/chimeravm/${kmod_file}"
done
# Migrate the original unconditional built-in to a named configuration.
if ! grep -q '^config CHIMERAVM_EL1$' drivers/misc/Kconfig; then
    printf '\nconfig CHIMERAVM_EL1\n\tbool "ChimeraVM EL1 monitor"\n\tdepends on ARM64\n\tdefault y\n' >> drivers/misc/Kconfig
fi
if grep -q '^obj-y += chimeravm/$' drivers/misc/Makefile; then
    sed -i 's/^obj-y += chimeravm\/$/obj-$(CONFIG_CHIMERAVM_EL1) += chimeravm\//' drivers/misc/Makefile
elif ! grep -q 'chimeravm/' drivers/misc/Makefile; then
    printf '\nobj-$(CONFIG_CHIMERAVM_EL1) += chimeravm/\n' >> drivers/misc/Makefile
fi
JOBS="${JOBS:-$(nproc 2>/dev/null || echo 4)}"
MAKE_ARGS=(ARCH=arm64)
if [ "${USE_CCACHE:-0}" = "1" ] && command -v ccache >/dev/null 2>&1; then
    MAKE_ARGS+=(CC="ccache gcc")
fi
CFG_SHA="$(sha256sum /ws/kernel/config.fragment | awk '{print $1}')"
if [ ! -f .config ] || [ ! -f .chimera_config.sha256 ] || [ "$(cat .chimera_config.sha256)" != "$CFG_SHA" ]; then
    KCONFIG_ALLCONFIG=/ws/kernel/config.fragment make -j"$JOBS" "${MAKE_ARGS[@]}" alldefconfig
    printf '%s\n' "$CFG_SHA" > .chimera_config.sha256
fi
while read -r option; do
    grep -qxF "$option" .config || { echo "Missing $option" >&2; exit 1; }
done < <(grep -E '^CONFIG_.*=(y|[0-9]+)$' /ws/kernel/config.fragment)
make -j"$JOBS" "${MAKE_ARGS[@]}" Image
image=arch/arm64/boot/Image
if grep -qx CONFIG_EFI_ZBOOT=y .config; then
    make -j"$JOBS" "${MAKE_ARGS[@]}" vmlinuz.efi
    image=arch/arm64/boot/vmlinuz.efi
    test "$(stat -c%s "$image")" -lt 10485760
fi
test -s drivers/misc/chimeravm/built-in.a
cp "$image" "/out/BOOTAA64.$([ "${SVGA3:-1}" = 0 ] && echo nosvga3 || echo svga3).EFI"
if [ "${SVGA3:-1}" = 1 ]; then cp "$image" /out/BOOTAA64.EFI; fi
ls -l "$image"
