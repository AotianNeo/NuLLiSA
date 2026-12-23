#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
QEMU="${QEMU:-qemu-system-aarch64}"
DISK="${DISK:?Set DISK=/path/to/guest.qcow2}"
CPUS="${SMP_CPUS:-4}"
T2="${T2:-1}"
EFI_IMG="${EFI_IMG:-$ROOT/build/BOOTAA64.EFI}"
SERIAL="${SERIAL:-$ROOT/build/serial_linux.log}"
SOCK="${SOCK:-/tmp/nullisa_qemu.sock}"
mkdir -p "$(dirname "$SERIAL")"
rm -f "$SOCK"
: > "$SERIAL"

APPEND="console=ttyAMA0,115200 earlycon cma=6144M loglevel=6 chimeravm_cpus=${CPUS} chimeravm_t2=${T2}"

exec "$QEMU" \
  -machine virt,gic-version=3,highmem-ecam=off,highmem-mmio=off,accel=hvf \
  -cpu host \
  -smp "$CPUS" \
  -m 12288 \
  -kernel "$EFI_IMG" \
  -append "$APPEND" \
  -drive if=none,id=hd0,file="$DISK",format=qcow2 \
  -device virtio-blk-pci,drive=hd0 \
  -device virtio-gpu-pci \
  -device qemu-xhci -device usb-kbd -device usb-tablet \
  -netdev user,id=net0 -device virtio-net-pci,netdev=net0 \
  -display none \
  -monitor "unix:$SOCK,server,nowait" \
  -serial "file:$SERIAL"
