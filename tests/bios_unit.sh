#!/bin/sh
set -eu
cd /out/csm-check
clang -O2 -Wall -Wextra -Werror -I/ws/vmm -I/ws/vendor_hh/CEngine/third_party/zydis /ws/tests/bios_unit.c /out/vmm_obj/z_Zydis.o -o /tmp/unit
timeout 10 /tmp/unit
clang -O2 -Wall -Wextra -Werror -I/ws/vmm /ws/tests/ide_unit.c /ws/vmm/bm_ide.c -o /tmp/ide_unit
timeout 10 /tmp/ide_unit
