#!/bin/bash
# Run in chimeravm-builder:arm64 with /ws and /out mounted.
set -eu
cd /ws
cc=(clang --target=aarch64-none-elf -march=armv8.5-a+crc)
if [ "${USE_CCACHE:-0}" = "1" ] && command -v ccache >/dev/null 2>&1; then
    cc=(ccache "${cc[@]}")
fi
"${cc[@]}" -O3 -ffreestanding -fno-stack-protector -mgeneral-regs-only -ffixed-x18 \
    -Ivendor_hh/CEngine/include -Ivendor_hh/include -Wall -Wextra -Werror \
    -c vendor_hh/Monitor/monitor.c -o /out/monitor.o
"${cc[@]}" -c vendor_hh/Monitor/vectors.s -o /out/vectors.o
ld.lld -T vmm/monitor.ld /out/monitor.o /out/vectors.o "$(gcc -print-libgcc-file-name)" -o /out/monitor.elf
python3 - <<'PY'
import subprocess
from pathlib import Path
path = Path('/out/monitor.elf')
data = path.read_bytes()
names = ['mon_init','mon_vectors','mon_enter_guest','stub_base']
symbols = {}
for row in subprocess.check_output(['nm',path],text=True).splitlines():
    fields = row.split()
    if len(fields)==3 and fields[2] in names:
        symbols[fields[2]] = int(fields[0],16)
assert all(name in symbols for name in names)
with Path('vmm/monitor_blob.c').open('w') as f:
    print('// Generated from ChimeraVM-Linux/build/monitor.elf',file=f)
    print('#include <stdint.h>',file=f)
    print('static const unsigned char g_monitor_elf[%d] = {' % len(data),file=f)
    for i in range(0,len(data),16):
        print('    '+', '.join('0x%02x' % b for b in data[i:i+16])+',',file=f)
    print('};',file=f)
    print('const unsigned char *bm_monitor_elf_ptr(void) { return g_monitor_elf; }',file=f)
    print('long bm_monitor_elf_size(void) { return %dL; }' % len(data),file=f)
    for name in names:
        print('const uint64_t engine_sym_%s = 0x%016xULL;' % (name,symbols[name]),file=f)
PY
