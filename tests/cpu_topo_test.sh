#!/bin/bash
set -euo pipefail
cd /ws
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
clang -O2 -march=armv8.5-a+crc -ffixed-x18 -pthread -D_GNU_SOURCE -Wall -Wextra -Werror \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -Ivmm/linux_compat -I/usr/include/libdrm -Ivendor_hh/CEngine/include -Ivendor_hh/CEngine \
    -Ivmm -Ikmod tests/cpu_topo_test.c vmm/bm_pci_msi.c \
    -Wl,--wrap=sysconf,--wrap=fopen,--wrap=opendir,--wrap=pthread_setaffinity_np \
    -lm -o "$tmp/topo"
cd "$tmp"
mkdir -p irq/41/chimeravm_pt irq/42/other
echo 5 >irq/41/smp_affinity_list
echo 3 >irq/42/smp_affinity_list
./topo 2>affinity.log || { cat affinity.log >&2; exit 1; }
grep -q 'oversubscribed' affinity.log
test "$(cat irq/41/smp_affinity_list)" = 0
test "$(cat irq/42/smp_affinity_list)" = 3
echo 'Passthrough IRQ affinity fixture PASS'
