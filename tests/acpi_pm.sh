#!/bin/bash
# Inside chimeravm-builder:arm64 with iasl installed. Keep generated AML
# checked in so normal firmware builds do not require ACPICA.
set -euo pipefail
cd /ws
tmp=$(mktemp -d)
iasl -p "$tmp/power" vmm/power.asl
python3 - "$tmp/power.aml" "${1:-}" <<'PY'
import sys
from pathlib import Path
aml = Path(sys.argv[1]).read_bytes()[36:]
source = Path("vmm/power_aml.inc")
if sys.argv[2] == "--generate":
    source.write_text("".join("    "+", ".join(f"0x{x:02x}" for x in aml[i:i+12])+",\n"
                              for i in range(0,len(aml),12)))
assert bytes(int(tok,0) for tok in source.read_text().split(",") if tok.strip()) == aml
PY
cd "$tmp"
for name in acpi_s3 acpi_pm_test linux_power_test; do
    clang -O2 -ffunction-sections -fdata-sections -Wl,--gc-sections -D_GNU_SOURCE \
        -I/ws/vmm/linux_compat -I/ws/vendor_hh/CEngine/include -I/ws/vendor_hh/CEngine \
        -I/ws/kmod -I/ws/vmm -Wall -Wextra -Werror "/ws/tests/$name.c" -lm -o "$name"
    "./$name"
done
for name in bios uefi; do
    iasl -d "$name.aml"
    iasl -p "roundtrip-$name" "$name.dsl"
done
