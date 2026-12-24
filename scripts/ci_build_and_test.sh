#!/usr/bin/env bash
# End-to-end NuLLiSA build, integrity verification, and ARM64 unit test runner.
# Runs inside chimeravm-builder:arm64 with /ws, /out, /src, /cache/kernel, /ccache mounted.
set -euo pipefail

cleanup_ownership() {
  if [ -n "${HOST_UID:-}" ] && [ -n "${HOST_GID:-}" ]; then
    chown -R "${HOST_UID}:${HOST_GID}" \
      /cache/kernel /src /ccache /out /ws/vmm/monitor_blob.c 2>/dev/null || true
  fi
}
trap cleanup_ownership EXIT

if [ "${USE_CCACHE:-0}" = "1" ] && command -v ccache >/dev/null 2>&1; then
  ccache -z
fi

t0=$(date +%s)
echo "::group::1. Prepare Linux kernel tree"
bash /ws/scripts/prepare_kernel.sh
echo "::endgroup::"
t1=$(date +%s)

echo "::group::2. Build EL1 Monitor (monitor.elf + monitor_blob.c)"
bash /ws/scripts/build_monitor.sh
echo "::endgroup::"
t2=$(date +%s)

echo "::group::3. Build VMM (CEngine + Zydis + vmm/*.c)"
bash /ws/scripts/build_vmm.sh
echo "::endgroup::"
t3=$(date +%s)

echo "::group::4. Pack BOOTAA64.nosvga3.EFI (SVGA3=0)"
SVGA3=0 bash /ws/scripts/pack_efi.sh
echo "::endgroup::"
t4=$(date +%s)

echo "::group::5. Pack BOOTAA64.svga3.EFI & BOOTAA64.EFI (SVGA3=1)"
bash /ws/scripts/pack_efi.sh
echo "::endgroup::"
t5=$(date +%s)

echo "::group::6. Build & Verify Hybrid ISO (< 10 MiB)"
bash /ws/scripts/build_iso.sh
echo "::endgroup::"
t6=$(date +%s)

echo "::group::7. Verify Artifact Integrity & Sub-10 MiB Budget"
python3 - <<'PY'
import hashlib, os, struct

LIMIT = 10 * 1024 * 1024
artifacts = [
    "/out/BOOTAA64.EFI",
    "/out/BOOTAA64.svga3.EFI",
    "/out/BOOTAA64.nosvga3.EFI",
    "/out/ChimeraVM-Linux-arm64.iso",
]
rows = []
for path in artifacts:
    assert os.path.isfile(path), f"Missing artifact: {path}"
    data = open(path, "rb").read()
    size = len(data)
    assert 0 < size < LIMIT, f"{path} size {size} exceeds {LIMIT}"
    if path.endswith(".EFI"):
        assert data[:2] == b"MZ", f"{path} missing PE MZ signature"
        pe_off = struct.unpack_from("<I", data, 0x3C)[0]
        assert data[pe_off:pe_off + 4] == b"PE\x00\x00", f"{path} missing PE header"
        machine = struct.unpack_from("<H", data, pe_off + 4)[0]
        assert machine == 0xAA64, f"{path} unexpected PE machine 0x{machine:04x}"
    sha = hashlib.sha256(data).hexdigest()
    rows.append((os.path.basename(path), size, sha))
    print(f"[ARTIFACT OK] {os.path.basename(path):30s} {size:9d} B ({size / 1048576:.2f} MiB)  sha256={sha}")

with open("/out/SHA256SUMS.txt", "w") as f:
    for name, _, sha in rows:
        f.write(f"{sha}  {name}\n")
PY
echo "::endgroup::"

echo "::group::8. Run Native ARM64 Unit & Regression Suites"
PASS_LIST=/out/test_results.tsv
: > "$PASS_LIST"

run_suite() {
  local name="$1"
  shift
  local s0 s1
  s0=$(date +%s)
  echo "--- Running suite: ${name} ---"
  "$@"
  s1=$(date +%s)
  printf "%s\tPASS\t%ds\n" "$name" "$((s1 - s0))" >> "$PASS_LIST"
  echo "--- PASS: ${name} ($((s1 - s0))s) ---"
}

cd /ws
run_suite "ide_unit" bash -ec "clang -O2 -Wall -Wextra -Werror -I/ws/vmm /ws/tests/ide_unit.c /ws/vmm/bm_ide.c -o /tmp/ide_unit && timeout 10 /tmp/ide_unit"
run_suite "uefi_picker" bash /ws/tests/uefi_picker.sh
run_suite "mmio_store_test" sh /ws/tests/mmio_store_test.sh
run_suite "monitor_flood" bash /ws/tests/monitor_flood.sh
run_suite "tsc_aux_test" sh /ws/tests/tsc_aux_test.sh
run_suite "tss_busy_test" sh /ws/tests/tss_busy_test.sh
run_suite "svga3_sync" bash /ws/tests/svga3_sync.sh
run_suite "uhci_latency" bash /ws/tests/uhci_latency.sh
run_suite "ahci_pt_msi" bash /ws/tests/ahci_pt_msi.sh
run_suite "hda_pt" bash /ws/tests/hda_pt.sh
run_suite "nvme_pt" bash /ws/tests/nvme_pt.sh
run_suite "vmxnet3_pt" bash /ws/tests/vmxnet3_pt.sh
run_suite "xhci_pt" bash /ws/tests/xhci_pt.sh
run_suite "idle_slots" bash /ws/tests/idle_slots.sh
run_suite "wave3_eviction" bash /ws/tests/wave3_eviction.sh
run_suite "wave3b" bash /ws/tests/wave3b.sh
run_suite "wave4a" bash /ws/tests/wave4a.sh
run_suite "vm3d_vsync" bash /ws/tests/vm3d_vsync.sh
run_suite "arch_caps_test" bash /ws/tests/arch_caps_test.sh
run_suite "cc_aot_test" bash /ws/tests/cc_aot_test.sh
run_suite "cpu_topo_test" bash /ws/tests/cpu_topo_test.sh
run_suite "io_fastpath_test" bash /ws/tests/io_fastpath_test.sh
run_suite "smc_fine_test" bash /ws/tests/smc_fine_test.sh
run_suite "fwcfg_pflash_test" bash /ws/tests/fwcfg_pflash_test.sh
run_suite "piix4_acpi_test" bash /ws/tests/piix4_acpi_test.sh
run_suite "fw_exec_real_test" bash /ws/tests/fw_exec_real_test.sh
echo "::endgroup::"
t7=$(date +%s)

echo "::group::9. Compiler Cache Statistics & Timings"
if [ "${USE_CCACHE:-0}" = "1" ] && command -v ccache >/dev/null 2>&1; then
  ccache -s | tee /out/ccache_stats.txt
fi
cat > /out/timings.tsv <<EOF
prepare_kernel	$((t1 - t0))s
build_monitor	$((t2 - t1))s
build_vmm	$((t3 - t2))s
pack_efi_nosvga3	$((t4 - t3))s
pack_efi_svga3	$((t5 - t4))s
build_iso	$((t6 - t5))s
unit_tests	$((t7 - t6))s
total_in_container	$((t7 - t0))s
EOF
cat /out/timings.tsv
echo "::endgroup::"
