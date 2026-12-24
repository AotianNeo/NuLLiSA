#!/bin/bash
set -euo pipefail
cd /ws
# Build separately so each fixture exercises the actual private device state.
for device in SVGA UHCI AHCI; do
    flags=(-Wall -Wextra -Werror)
    if [[ $device == SVGA ]]; then flags=(-Wno-format); fi
    clang -O2 -pthread -D_GNU_SOURCE -D"TEST_$device" "${flags[@]}" \
        -ffunction-sections -fdata-sections -Wl,--gc-sections \
        -Ivmm/linux_compat -I/usr/include/libdrm -Ivendor_hh/CEngine/include \
        -Ivendor_hh/CEngine -Ivmm -Ikmod tests/io_fastpath_test.c -o /tmp/io_fastpath_test
    timeout 15 /tmp/io_fastpath_test
done
