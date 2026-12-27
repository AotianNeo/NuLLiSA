#!/usr/bin/env bash
set -euo pipefail
WS=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
OUT="${OUT_DIR:-/out/el1_engine}"
OBJ="$OUT/obj"
mkdir -p "$OBJ"

stamp=$(cd "$WS/vendor_hh" && export LC_ALL=C &&
  find CEngine Monitor/monitor.c Monitor/vectors.s -type f \
    \( -name '*.c' -o -name '*.h' -o -name '*.s' \) -print0 |
    sort -z | xargs -0 sha256sum | sha256sum | cut -c1-16)

if [[ ! -f "$OBJ/engine.stamp" || $(<"$OBJ/engine.stamp") != "$stamp" ]]; then
  FORCE=1
  rm -f "$OBJ/engine.stamp"
fi

CC="${CC:-clang}"
AR="${AR:-ar}"
CFLAGS=(
  "-DCHIMERA_AOT_ABI_STAMP=0x${stamp}ULL"
  -O3 -march=armv8.5-a+crc -pthread -D_GNU_SOURCE
  -I"$WS/vmm/linux_compat"
  -I"$WS/vendor_hh/CEngine/include"
  -I"$WS/vendor_hh/CEngine"
  -I"$WS/vendor_hh/CEngine/third_party/zydis"
  -I"$WS/vendor_hh/CEngine/third_party/box64"
  -I"$WS/kmod"
  -I"$WS/vmm"
  -I"$WS/el1_engine"
  -include "$WS/vmm/linux_compat/linux_pthread_compat.h"
  -DBM_SVGA3_QEMU_EL1
  -DZYDIS_STATIC_BUILD -DZYCORE_STATIC_BUILD
  -Wno-unused-function -Wno-unused-parameter -Wno-sign-compare -Wno-format
)

echo "==> Compiling CEngine objects for libEngine_el1.a..."
for src in translate x86_decode emit_int emit_sse emit_x87 emit_ext tier2 aot_cache tr_profile latency api_atomics; do
  if [ "${FORCE:-0}" = "1" ] || [ ! -f "$OBJ/${src}.o" ] || [ "$WS/vendor_hh/CEngine/${src}.c" -nt "$OBJ/${src}.o" ]; then
    "$CC" "${CFLAGS[@]}" -c "$WS/vendor_hh/CEngine/${src}.c" -o "$OBJ/${src}.o"
  fi
done

echo "==> Compiling Zydis..."
for src in $(find "$WS/vendor_hh/CEngine/third_party/zydis" -name '*.c' | sort); do
  b=$(basename "$src" .c)
  if [ "${FORCE:-0}" = "1" ] || [ ! -f "$OBJ/z_${b}.o" ]; then
    "$CC" "${CFLAGS[@]}" -c "$src" -o "$OBJ/z_${b}.o"
  fi
done

echo "==> Compiling monitor_blob.c, PCI passthrough backends, and el1_engine.c..."
if [ "${FORCE:-0}" = "1" ] || [ ! -f "$OBJ/monitor_blob.o" ] || [ "$WS/vmm/monitor_blob.c" -nt "$OBJ/monitor_blob.o" ]; then
  "$CC" "${CFLAGS[@]}" -c "$WS/vmm/monitor_blob.c" -o "$OBJ/monitor_blob.o"
fi
for pt_src in bm_svga3_pt bm_hda_pt bm_shadow_pt bm_vmxnet3_pt bm_ahci_pt bm_nvme_pt bm_xhci_pt bm_e1000_pt; do
  "$CC" "${CFLAGS[@]}" -c "$WS/vmm/${pt_src}.c" -o "$OBJ/${pt_src}.o"
done
"$CC" "${CFLAGS[@]}" -Wall -Wextra -Werror -Wformat -Wsign-compare -c "$WS/el1_engine/el1_engine.c" -o "$OBJ/el1_engine.o"

echo "==> Archiving $OUT/libEngine_el1.a..."
rm -f "$OUT/libEngine_el1.a"
"$AR" rcs "$OUT/libEngine_el1.a" "$OBJ/"*.o
echo "$stamp" > "$OBJ/engine.stamp"
ls -lh "$OUT/libEngine_el1.a"
