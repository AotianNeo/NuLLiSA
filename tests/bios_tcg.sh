#!/bin/bash
# Run after pack_efi.sh in the repository root. Host needs pycdlib and QEMU.
set -euo pipefail
mkdir -p build/csm-check
work=$(mktemp -d "$PWD/build/csm-check/fixture.XXXXXX")
pid=
cleanup() {
    if [ -n "$pid" ]; then kill "$pid" 2>/dev/null || true; wait "$pid" || true; fi
    rm -f "$work"/{Image,disk,live,retry,exit,boot,boot.o,cdboot,cd.iso}
    rmdir "$work"
}
trap cleanup EXIT
builder() {
    docker run --rm -i -v chimeravm-ksrc:/src:ro -v "$PWD":/ws:ro -v "$PWD/build":/out:ro \
        -v "$work":/out/csm-check -w /out/csm-check chimeravm-builder:arm64 bash -e
}
builder <<'BUILD'
clang -target x86_64-none-elf -c /ws/tests/bios.S -o boot.o
ld.lld -Ttext=0x7c00 --oformat=binary boot.o -o boot
cp boot disk
truncate -s 16M disk
for variant in live retry; do
    clang -D${variant^^} -target x86_64-none-elf -c /ws/tests/bios.S -o boot.o
    ld.lld -Ttext=0x7c00 --oformat=binary boot.o -o "$variant"
    truncate -s 16M "$variant"
done
cp disk exit
printf '\315\030' |dd of=exit conv=notrunc status=none
cp /src/linux-*/arch/arm64/boot/Image .
BUILD
(cd "$work"; python3 /dev/stdin < ../../../tests/bios_iso.py)
builder <<'UNIT'
bash /ws/tests/bios_unit.sh
UNIT
for media in disk cd exit live retry; do
    log="build/csm-check/$media.log"
    args=(-drive "file=$work/$media,format=raw,if=virtio,snapshot=on")
    marker=JIT64-RSDP-MADT8-OK
    if [ "$media" = cd ]; then
        args=(-drive "if=none,id=cd0,file=$work/cd.iso,format=raw,media=cdrom,readonly=on" -device virtio-scsi-pci -device scsi-cd,drive=cd0)
    elif [ "$media" = exit ]; then
        marker='focus Legacy BIOS .*Returned from Legacy BIOS'
    fi
    : >"$log"
    qemu-system-aarch64 -machine virt,gic-version=3,accel=tcg -cpu max -smp 8 -m 12288 \
        -kernel "$work/Image" -append 'console=ttyAMA0 cma=6144M loglevel=4' -display none \
        -serial "file:$log" -monitor none -device virtio-gpu-pci "${args[@]}" -no-reboot &
    pid=$!
    for i in {1..160}; do
        if grep -aqE "$marker|Kernel panic|unsupported instruction" "$log"; then break; fi
        kill -0 "$pid"
        sleep 1
    done
    sleep 1
    kill "$pid"
    wait "$pid" || true
    pid=
    case $media in
        live) grep -a 'port 0x1f6 .*live switch to STORAGE_IDE' "$log" ;;
        retry) grep -a 'starting STORAGE_IDE retry=1' "$log" ;;
        disk|cd) grep -a 'off=0x4 write.*locking STORAGE_AHCI' "$log"
                 grep -a 'bios_vga=1' "$log" ;;
    esac
    grep -aE "$marker" "$log"
    if grep -aiE 'Oops|Kernel panic|SIGILL|ESP PRELOAD FAILED|unsupported instruction' "$log"; then exit 1; fi
    if [ "$media" = exit ]; then
        grep -a 'INT 18 -> Boot Picker' "$log"
    else
        grep -a 'LONG64 rip=' "$log"
        grep -a 'Launching x64 BIOS .*cpus=8' "$log"
    fi
done
