#!/bin/bash
set -euo pipefail
work=$(mktemp -d "$PWD/build/s3.XXXXXX")
log="$PWD/build/s3-wake.log"
serial=(-serial "file:$log")
wake_ms=500
vector='wake32=0x6000'
if [[ ${SERIAL64:-0} == 1 ]]; then
    log="$PWD/build/s3-serial64.log"
    serial=(-chardev "socket,id=tty,path=$work/tty,server=on,wait=off,logfile=$log" -serial chardev:tty)
    wake_ms=0
    vector='wake32=0x0 wake64=0x7'
fi
pid=
cleanup() {
    if [[ -n "$pid" ]]; then kill "$pid" 2>/dev/null || true; wait "$pid" || true; fi
    mv "$work" "$HOME/.Trash/"
}
trap cleanup EXIT
docker run --rm -i -e S3_64="${SERIAL64:-0}" -v chimeravm-ksrc:/src:ro -v "$PWD":/ws:ro -v "$work":/test -w /test chimeravm-builder:arm64 bash -e <<'BUILD'
clang -DS3 -DS3_64="$S3_64" -target x86_64-none-elf -c /ws/tests/bios.S -o boot.o
ld.lld -Ttext=0x7c00 --oformat=binary boot.o -o disk
truncate -s16M disk
cp /src/linux-*/arch/arm64/boot/Image .
BUILD
: >"$log"
qemu-system-aarch64 -machine virt,gic-version=3,accel=tcg -cpu max -smp 8 -m 12288 \
    -kernel "$work/Image" -append "console=ttyAMA0 cma=6144M loglevel=4 chimeravm_s3_autowake_ms=$wake_ms chimeravm_kern_hlt=${HLT:-1}" \
    -display none "${serial[@]}" -monitor none -device virtio-gpu-pci \
    -drive "file=$work/disk,format=raw,if=virtio,snapshot=on" -no-reboot &
pid=$!
for i in {1..140}; do
    if grep -aqE 'Kernel panic|resume failed|unsupported instruction' "$log"; then exit 1; fi
    if grep -aq 'S3-RESUME-LM-OK' "$log" && grep -aqE '\[HLT-KERN\] (kern=[1-9]|kern=0 el0=[1-9])' "$log"; then break; fi
    if [[ $wake_ms == 0 ]] && grep -aq 'Suspended wake32' "$log"; then
        printf w | nc -w 1 -U "$work/tty" >/dev/null
        wake_ms=-1
    fi
    kill -0 "$pid"
    sleep 1
done
grep -a "Suspended $vector" "$log"
grep -a 'Resumed -> LM .*pm1_sts=0x8100' "$log"
grep -a 'S3-RESUME-LM-OK' "$log"
grep -aE '\[HLT-KERN\] (kern=[1-9]|kern=0 el0=[1-9])' "$log" | tail -1
