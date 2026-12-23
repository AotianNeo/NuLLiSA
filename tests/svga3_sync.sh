#!/bin/bash
set -eu
cd /ws
clang -O2 -pthread -D_GNU_SOURCE -Wno-format -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -Ivmm/linux_compat -I/usr/include/libdrm -Ivendor_hh/CEngine/include -Ivendor_hh/CEngine \
    -Ivmm -Ikmod tests/svga3_sync.c -o /tmp/svga3_sync
/tmp/svga3_sync
