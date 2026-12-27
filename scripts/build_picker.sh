#!/usr/bin/env bash
set -euo pipefail
WS=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
OUT="${OUT_DIR:-/out}"
CC="${CC:-clang}"
mkdir -p "$OUT"
"$CC" -static -O2 -Wall -Wextra -Werror \
  -I"$WS/vmm" -I"$WS/kmod" -I/usr/include/libdrm \
  "$WS/vmm/nullisa_picker.c" -lm -o "$OUT/nullisa-picker"
strip --strip-all "$OUT/nullisa-picker"
ls -lh "$OUT/nullisa-picker"
