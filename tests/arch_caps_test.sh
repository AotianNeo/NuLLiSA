#!/bin/bash
set -euo pipefail
cd /ws
clang -O2 -ffunction-sections -fdata-sections -Wl,--gc-sections -D_GNU_SOURCE \
    -Ivmm/linux_compat -Ivendor_hh/CEngine/include -Ivendor_hh/CEngine -Ikmod -Ivmm \
    -Wall -Wextra -Werror tests/arch_caps_test.c -lm -o /tmp/arch_caps_test
env -u CHIMERA_ARCH_CAPS /tmp/arch_caps_test on
CHIMERA_ARCH_CAPS=0 /tmp/arch_caps_test off
CHIMERA_ARCH_CAPS=1 /tmp/arch_caps_test on
