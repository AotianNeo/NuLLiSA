#!/bin/bash
# Run from the repository root. The only writable disk is a disposable GPT fixture.
set -euo pipefail
iso="$PWD/build/ChimeraVM-Linux-arm64.iso"
test -s "$iso"
test "$(wc -c < "$iso")" -lt 10485760
work=$(mktemp -d /tmp/chimera-efi.XXXXXX)
trap 'mv "$work" "$HOME/.Trash/"' EXIT
cp tests/test_grub_exit.c "$work/"
cd "$work"
mkdir build
i=0
for name in test_grub_exit return final
do
clang --target=x86_64-pc-win32 -DMODE=$i -Oz -ffreestanding -c test_grub_exit.c -o cm.obj
lld-link /subsystem:efi_application /base:0x1000000 /entry:efi_main /nodefaultlib /out:build/$name.efi cm.obj
python3 -c "f=open('build/$name.efi','ab'); assert f.tell() <= 2048; f.truncate(2048)"
i=$((i+1))
done
python3 - <<'PY'
import uuid,zlib,struct
n=5*1024*2048
with open('build/exit-fixture.img','wb') as f:
 f.truncate(512*n)
 f.seek(446);f.write(struct.pack('<B3xB3xII',0,238,1,n-1));f.seek(510);f.write(b'\x55\xaa')
 tab=struct.pack('<16s16sQQQ',uuid.UUID('c12a7328-f81f-11d2-ba4b-00a0c93ec93b').bytes_le,uuid.uuid4().bytes_le,2048,2048+131072-1,0).ljust(16384,b'\0')
 guid=uuid.uuid4().bytes_le
 for lba,alt,start in [(1,n-1,2),(n-1,1,n-33)]:
  h=bytearray(struct.pack('<8s4I4Q16sQ3I',b'EFI PART',65536,92,0,0,lba,alt,34,n-34,guid,start,128,128,zlib.crc32(tab)))
  struct.pack_into('<I',h,16,zlib.crc32(h));f.seek(512*lba);f.write(h);f.seek(start*512);f.write(tab)
PY
docker run --rm -v "$PWD/build":/out chimeravm-builder:arm64 bash -ec 'cd /out
truncate -s64M fx.fat
mkfs.fat -F32 fx.fat
export MTOOLS_SKIP_CHECK=1
mmd -i fx.fat ::EFI ::EFI/Microsoft ::EFI/Microsoft/Boot ::EFI/BOOT
mcopy -i fx.fat test_grub_exit.efi ::EFI/Microsoft/Boot/bootmgfw.efi
mcopy -i fx.fat return.efi ::EFI/BOOT/bootx64.efi
mcopy -i fx.fat final.efi ::EFI/
dd if=fx.fat of=exit-fixture.img bs=1M seek=1 conv=notrunc'
cp /opt/homebrew/share/qemu/edk2-aarch64-vars.fd vars.fd
qemu-system-aarch64 -machine virt,gic-version=3,accel=tcg -cpu max -smp 2 -m 12288 \
  -drive if=pflash,format=raw,readonly=on,file=/opt/homebrew/share/qemu/edk2-aarch64-code.fd \
  -drive if=pflash,format=raw,file=vars.fd \
  -drive if=none,id=cd0,file="$iso",format=raw,media=cdrom,readonly=on \
  -device virtio-scsi-pci \
  -device scsi-cd,drive=cd0,bootindex=1 \
  -drive if=none,id=hd0,file=build/exit-fixture.img,format=raw,snapshot=on \
  -device virtio-blk-pci,drive=hd0 \
  -device virtio-gpu-pci \
  -device qemu-xhci \
  -device usb-kbd -display none -monitor none -serial unix:serial,server=on,wait=on &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; wait "$pid" || true; mv "$work" "$HOME/.Trash/"' EXIT
python3 - <<'PYTEST'
import socket,time
s=socket.socket(socket.AF_UNIX);s.settimeout(80)
for i in range(100):
 try:s.connect('serial');break
 except OSError:time.sleep(.1)
import sys
f=sys.stdout.buffer
log=bytearray()
def expect(msg,send=b''):
 b=b''
 while msg not in b:
  a=s.recv(4096)
  if not a:raise EOFError()
  f.write(a);b+=a;log.extend(a)
 time.sleep(.25);s.sendall(send)
for key in (b'2',b'1',b's'):
 expect(b'Returned from EFI application',key)
expect(b'Shell>',b'ver\rmap\rbcfg boot dump\rexit\r')
expect(b'redrawing Boot Picker',b'3')
expect(b'ExitBootServices() CALLED')
assert log.count(b'[STORAGE-PROBE] picker reset pt=0 mode=0') >= 4
assert b'Handed off' not in log and b'locking STORAGE_AHCI' not in log
assert b'ExitBootServices() CALLED' in log
assert log.count(b'BS->Exit(handle=') == 2
assert log.count(b'EFI image returned (status=0x0)') == 1
assert b'Command failed' not in log
assert b'QEMU CD-ROM' in log and b'BootOrder   BootNext=' in log
assert b'Loading efi/final.efi' in log
time.sleep(.5)
PYTEST
echo "QEMU PASS"
