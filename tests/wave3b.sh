#!/bin/bash
set -euo pipefail
cd /ws
clang -D_GNU_SOURCE -O2 -Ivmm -Wall -Wextra -Werror tests/wave3b.c vmm/bm_pci_msi.c -pthread -o /tmp/msi
/tmp/msi
python3 tests/wave3b.py
sed s/wave3_eviction.c/wave3b_decode.c/ tests/wave3_eviction.sh | bash
bash tests/wave3.sh
