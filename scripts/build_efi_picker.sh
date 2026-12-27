#!/usr/bin/env bash
set -euo pipefail
mkdir -p /out
clang -target x86_64-unknown-windows \
  -ffreestanding -fno-stack-protector -mno-stack-arg-probe -mno-red-zone \
  -fshort-wchar -O2 -Wall -Wextra -Wno-unused-parameter \
  -c /ws/efi_picker/nullisa_efi_picker.c -o /out/nullisa_efi_picker.o
lld-link /subsystem:efi_application /nodefaultlib /entry:efi_main \
  /out:/out/NullisaPicker.efi /out/nullisa_efi_picker.o
ls -lh /out/NullisaPicker.efi
