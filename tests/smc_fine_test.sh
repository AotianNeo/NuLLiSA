#!/usr/bin/env bash
set -euo pipefail
cd /ws
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
# Exercise the production EL1 decoders, masks, validation and store dispatch.
# Only hardware services (walk, FP save, hostcall, return stack) are simulated.
sed -n '
  /^static void smc_store(/,/^}/p
  /^\/\/ ---- ARM load and store decode/,/^static void arm_finish(/{ /^static void arm_finish(/!p; }
  /^static u64 arm_address(/,/^}/p
  /^static bool decode_pt_wide_store(/,/^}/p
  /^static bool smc_may_overlap(/,/^static void handle_data_abort(/{ /^static void handle_data_abort(/!p; }
' vendor_hh/Monitor/monitor.c > "$tmp/smc_monitor.inc"
clang -O2 -march=armv8.5-a+crc -ffixed-x18 -pthread -D_GNU_SOURCE \
    -I"$tmp" -Ivmm/linux_compat -Ivendor_hh/CEngine/include -Ivendor_hh/CEngine \
    -Ivendor_hh/CEngine/third_party/{zydis,box64} -Ivmm -Ikmod \
    -include vmm/linux_compat/linux_pthread_compat.h -DZYDIS_STATIC_BUILD -DZYCORE_STATIC_BUILD \
    -Wall -Wextra -Werror -Wno-format -Wno-unused-parameter -Wno-unused-function -Wno-sign-compare \
    tests/smc_fine_test.c /out/vmm_obj/{emit_*,x86_decode,z_*,tier2,aot_cache,tr_profile,latency}.o \
    -lm -o "$tmp/smc_fine"
timeout 90 "$tmp/smc_fine"
