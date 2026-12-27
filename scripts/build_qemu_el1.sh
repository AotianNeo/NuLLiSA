#!/usr/bin/env bash
set -euo pipefail
WS_CHIMERA="${WS_CHIMERA:-/ws}"
WS_QEMU="${WS_QEMU:-/ws_qemu}"
BUILD_DIR="${QEMU_BUILD_DIR:-/out/qemu_el1_build}"

# 1) Rebuild monitor_blob (if needed), libEngine_el1.a, and nullisa-picker
bash "$WS_CHIMERA/el1_engine/build_el1_engine.sh"
bash "$WS_CHIMERA/scripts/build_picker.sh"

# 2) Configure & build slimmed ARM64 Linux qemu-system-x86_64 with EL1 backend
if [ "${FORCE_RECONFIG:-0}" = "1" ] || [ ! -f "$BUILD_DIR/build.ninja" ]; then
  rm -rf "$BUILD_DIR"
  mkdir -p "$BUILD_DIR"
  cd "$BUILD_DIR"
  "$WS_QEMU/configure" \
    --cc=clang \
    --target-list=x86_64-softmmu \
    --enable-tcg \
    --enable-slirp \
    --disable-kvm \
    --disable-docs \
    --disable-gtk \
    --disable-sdl \
    --disable-vnc \
    --disable-curses \
    --disable-spice \
    --disable-opengl \
    --disable-virglrenderer \
    --disable-capstone \
    --disable-libdw \
    --disable-bzip2 \
    --disable-zstd \
    --disable-debug-info \
    --disable-user \
    --disable-linux-user \
    --disable-bsd-user \
    --disable-guest-agent \
    --disable-tools \
    --disable-qom-cast-debug \
    --disable-werror \
    --extra-cflags="-O3 -march=armv8.5-a+crc" \
    -Doptimization=3 \
    -Dhvdbt_engine="$WS_CHIMERA"
fi

ninja -C "$BUILD_DIR" -j"$(nproc)" qemu-system-x86_64
ls -lh "$BUILD_DIR/qemu-system-x86_64"
ldd "$BUILD_DIR/qemu-system-x86_64" || true
