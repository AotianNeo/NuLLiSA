#!/bin/sh
set -eu
cd "$(dirname "$0")"
zig cc -target x86_64-windows-gnu -O2 -Wall -Wextra probe.c -ld3d11 -ldxgi -ldxguid -ldwmapi -lwinmm -lgdi32 -luser32 -o "${1:-win_display_hz_probe.exe}"
