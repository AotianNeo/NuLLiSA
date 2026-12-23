#!/bin/bash
set -eu
cd /ws
clang -O2 -pthread -D_GNU_SOURCE -Wall -Wextra -Werror -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -Ivmm/linux_compat -I/usr/include/libdrm -Ivendor_hh/CEngine/include -Ivendor_hh/CEngine \
    -Ivmm -Ikmod tests/nvme_pt.c vmm/bm_pci_msi.c -Wformat -Wsign-compare -Wunused-function -Wunused-parameter -o /tmp/nvme_pt
/tmp/nvme_pt
