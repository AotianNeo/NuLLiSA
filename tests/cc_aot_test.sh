#!/usr/bin/env bash
set -euo pipefail
cd /ws
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
stamp=$(/out/chimeravm-vmm --print-aot-stamp)
[[ $stamp =~ ^0x[0-9a-f]{16}$ ]]
# Exercise the real input selector on a private copy, never edit the checkout.
mkdir -p "$tmp"/{scripts,vendor_hh/Monitor,vmm}
cp scripts/build_vmm.sh "$tmp/scripts/"
cp -r vendor_hh/CEngine vendor_hh/include "$tmp/vendor_hh/"
cp vendor_hh/Monitor/{monitor.c,vectors.s} "$tmp/vendor_hh/Monitor/"
cp vmm/bm_uefi_x64.c "$tmp/vmm/"
query() { bash "$tmp/scripts/build_vmm.sh" --print-aot-stamp; }
[[ $(query) == "$stamp" ]]
echo '// device change' >> "$tmp/vmm/bm_uefi_x64.c"
[[ $(query) == "$stamp" ]]
echo '// ABI change' >> "$tmp/vendor_hh/CEngine/include/engine_abi.h"
changed=$(query)
[[ $changed =~ ^0x[0-9a-f]{16}$ && $changed != "$stamp" ]]
echo "PASS stamp $stamp unchanged by device edit, ABI edit gives $changed"

. scripts/aot_init.sh
aot_stamp /out/chimeravm-vmm
[[ $stamp == "$(/out/chimeravm-vmm --print-aot-stamp)" ]]
for reply in 'exit 1' 'echo 0x1234567890abcdeg'; do
    printf '#!/bin/sh\n%s\n' "$reply" > "$tmp/old"
    chmod +x "$tmp/old"
    aot_stamp "$tmp/old"
    [[ $stamp == "0x$(sha256sum "$tmp/old" | cut -c1-16)" ]]
done
unset CHIMERA_AOT_MAX_MB
aot_budget
[[ $mb == 104 ]]
for i in 1 2 104 256 257 512 832; do
    CHIMERA_AOT_MAX_MB=$i aot_budget
    [[ $mb == "$i" ]]
done
for i in '' 0 00 01 833 999 1000 1m -1 +2 ' 5' '5 ' '2*2'; do
    CHIMERA_AOT_MAX_MB=$i aot_budget
    [[ $mb == 104 ]]
done
echo 'PASS legacy/malformed stamp fallback, default 104 MiB, 1..832 and invalid overrides'

clang -O2 -march=armv8.5-a+crc -ffixed-x18 -pthread -D_GNU_SOURCE \
    -Ivmm/linux_compat -Ivendor_hh/CEngine/include -Ivendor_hh/CEngine \
    -Ivendor_hh/CEngine/third_party/{zydis,box64} -Ivmm -Ikmod \
    -include vmm/linux_compat/linux_pthread_compat.h -DZYDIS_STATIC_BUILD -DZYCORE_STATIC_BUILD \
    -Wno-format tests/cc_aot_test.c /out/vmm_obj/{emit_*,x86_decode,z_*,tier2,aot_cache,tr_profile,latency}.o \
    -lm -o "$tmp/cc_aot"
timeout 120 "$tmp/cc_aot" "$tmp/cache"
timeout 120 "$tmp/cc_aot" --dense
