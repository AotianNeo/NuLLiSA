#!/bin/bash
set -eu
mkdir -p "$HOME/.Trash"
trash=$(mktemp -d "$HOME/.Trash/picker.XXXXXX")
trap 'mv /tmp/codex_uefi_picker_vars /tmp/codex_uefi_picker_test{,.c} "$trash/"' EXIT
cp /ws/tests/uefi_picker.c /tmp/codex_uefi_picker_test.c
clang -O2 -ffunction-sections -fdata-sections -Wl,--gc-sections -D_GNU_SOURCE -I/ws/vmm/linux_compat -I/ws/vendor_hh/CEngine/include -I/ws/vendor_hh/CEngine -I/ws/kmod -I/ws/vmm -Wall -Wextra -Werror /tmp/codex_uefi_picker_test.c -lm -o /tmp/codex_uefi_picker_test
/tmp/codex_uefi_picker_test
