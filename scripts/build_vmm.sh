#!/usr/bin/env bash
set -euo pipefail
WS=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# Relative names and a stable sort keep the stamp independent of checkout path,
# mtimes and VMM/device code. Include the decoder and EL1 stub sources.
stamp=$(cd "$WS/vendor_hh" && export LC_ALL=C &&
  find CEngine include/translator.h Monitor/monitor.c Monitor/vectors.s -type f \
    \( -name '*.c' -o -name '*.h' -o -name '*.s' \) -print0 |
    sort -z | xargs -0 sha256sum | sha256sum | cut -c1-16)
if [[ ${1:-} == --print-aot-stamp ]]; then
  echo "0x$stamp"
  exit 0
fi
OUT=/out
mkdir -p "$OUT/vmm_obj"

# A changed header must also rebuild cached objects before labeling the binary.
if [[ ! -f "$OUT/vmm_obj/engine.stamp" || $(<"$OUT/vmm_obj/engine.stamp") != "$stamp" ]]; then
  FORCE=1
  rm -f "$OUT/vmm_obj/engine.stamp"
fi
CC=(clang)
LINK_CC="${LINK_CC:-clang}"
if [ "${USE_CCACHE:-0}" = "1" ] && command -v ccache >/dev/null 2>&1; then
  CC=(ccache clang)
fi
CFLAGS=(
  "-DCHIMERA_AOT_ABI_STAMP=0x${stamp}ULL"
  -O2 -march=armv8.5-a+crc -ffixed-x18 -pthread -D_GNU_SOURCE
  -I"$WS/vmm/linux_compat"
  -I/usr/include/libdrm
  -I"$WS/vendor_hh/CEngine/include"
  -I"$WS/vendor_hh/CEngine"
  -I"$WS/vendor_hh/CEngine/third_party/zydis"
  -I"$WS/vendor_hh/CEngine/third_party/box64"
  -I"$WS/vmm"
  -I"$WS/kmod"
  -include "$WS/vmm/linux_compat/linux_pthread_compat.h"
  -DZYDIS_STATIC_BUILD -DZYCORE_STATIC_BUILD
  -Wno-unused-function -Wno-unused-parameter -Wno-sign-compare -Wno-format
)

if [ "${HDA_CAPTURE:-0}" = "1" ]; then
  CFLAGS+=(-DHDA_CAPTURE)
fi
if [ "${AVSYNC_PROBE:-0}" = "1" ]; then
  CFLAGS+=(-DCHIMERA_AVSYNC_PROBE=1)
fi

echo "==> Compiling CEngine (with real pthread + tier2.c + aot_cache.c)..."
for src in translate x86_decode emit_int emit_sse emit_x87 emit_ext tier2 aot_cache tr_profile latency; do
  if [ "${FORCE:-0}" = "1" ] || [ ! -f "$OUT/vmm_obj/${src}.o" ] || [ "$WS/vendor_hh/CEngine/${src}.c" -nt "$OUT/vmm_obj/${src}.o" ]; then
    "${CC[@]}" "${CFLAGS[@]}" -c "$WS/vendor_hh/CEngine/${src}.c" -o "$OUT/vmm_obj/${src}.o"
  fi
done

echo "==> Compiling Zydis..."
for src in $(find "$WS/vendor_hh/CEngine/third_party/zydis" -name '*.c' | sort); do
  b=$(basename "$src" .c)
  if [ "${FORCE:-0}" = "1" ] || [ ! -f "$OUT/vmm_obj/z_${b}.o" ]; then
    "${CC[@]}" "${CFLAGS[@]}" -c "$src" -o "$OUT/vmm_obj/z_${b}.o"
  fi
done

if [ ! -f "$WS/vmm/monitor_blob.c" ]; then
  echo "==> Generating monitor_blob.c..."
  bash "$WS/scripts/build_monitor.sh"
fi

echo "==> Compiling vmm/*.c..."
for src in chimeravm_vmm linux_backends bm_pci_msi bm_shadow_pt bm_nvme_pt bm_vmxnet3_pt bm_xhci_pt bm_pc bm_ide bm_ahci bm_ahci_pt bm_e1000 bm_e1000_pt bm_uhci bm_hda_alsa bm_hda_pt bm_uefi_x64 bm_bios_csm bm_smp bm_pci_pt bm_svga3_pt bm_vmware_bd bm_fw_exec bm_pflash bm_piix4 bm_fwcfg bm_acpi_loader bm_bochs_vga monitor_blob; do
  extra=()
  if [[ "$src" = bm_shadow_pt || "$src" = bm_nvme_pt || "$src" = bm_vmxnet3_pt || "$src" = bm_xhci_pt || "$src" = bm_pc || "$src" = bm_uefi_x64 || "$src" = chimeravm_vmm || "$src" = linux_backends || "$src" = bm_hda_alsa || "$src" = bm_ahci_pt || "$src" = bm_e1000_pt || "$src" = bm_hda_pt || "$src" = bm_bios_csm || "$src" = bm_ide ||
        "$src" = bm_fw_exec || "$src" = bm_pflash || "$src" = bm_piix4 || "$src" = bm_fwcfg ||
        "$src" = bm_acpi_loader || "$src" = bm_bochs_vga ]]; then
    extra=(-Wall -Wextra -Werror -Wformat -Wsign-compare -Wunused-function -Wunused-parameter)
  fi
  "${CC[@]}" "${CFLAGS[@]}" "${extra[@]}" -c "$WS/vmm/${src}.c" -o "$OUT/vmm_obj/${src}.o"
done

echo "==> Linking static chimeravm-vmm..."
"$LINK_CC" -static -pthread -O2 "$OUT/vmm_obj/"*.o -lm -o "$OUT/chimeravm-vmm"
echo "$stamp" > "$OUT/vmm_obj/engine.stamp"
ls -lh "$OUT/chimeravm-vmm"
file "$OUT/chimeravm-vmm" 2>/dev/null || true
