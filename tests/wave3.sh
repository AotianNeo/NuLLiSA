#!/bin/bash
set -euo pipefail
cd /ws
clang -O2 -ffunction-sections -fdata-sections -Wl,--gc-sections -D_GNU_SOURCE -Ivmm/linux_compat -Ivendor_hh/CEngine/include -Ivendor_hh/CEngine -Ikmod -Ivmm -Wall -Wextra -Werror tests/wave3_msr.c -lm -o /tmp/msr
/tmp/msr
python3 tests/wave3_hc.py
bash tests/wave3_eviction.sh
