#!/usr/bin/env bash
# Prepare the QEMU-EL1 source tree at ${WS_QEMU:-/ws_qemu} by sparsely fetching
# Source/vendor/qemu at qemu/BASE_COMMIT, applying qemu/qemu-el1.patch, and
# overlaying qemu/overlay/. Safe to re-run on a cached tree.
set -euo pipefail

WS="${WS:-/ws}"
WS_QEMU="${WS_QEMU:-/ws_qemu}"
QEMU_CACHE="${QEMU_CACHE:-/cache/qemu}"
BASE_REPO="$(tr -d '[:space:]' < "$WS/qemu/BASE_REPO")"
BASE_COMMIT="$(tr -d '[:space:]' < "$WS/qemu/BASE_COMMIT")"
PATCH_FILE="$WS/qemu/qemu-el1.patch"
OVERLAY_DIR="$WS/qemu/overlay"

PATCH_SHA="$(sha256sum "$PATCH_FILE" | awk '{print $1}')"
STAMP="${BASE_COMMIT}:${PATCH_SHA}"
STAMP_FILE="$WS_QEMU/.nullisa_qemu_stamp"

if [ -f "$STAMP_FILE" ] && [ "$(cat "$STAMP_FILE")" = "$STAMP" ] && [ -f "$WS_QEMU/configure" ]; then
  echo "==> Reusing patched QEMU tree at $WS_QEMU (${BASE_COMMIT:0:8})"
else
  mkdir -p "$QEMU_CACHE"
  BARE_DIR="$QEMU_CACHE/base_repo"
  if [ ! -d "$BARE_DIR/.git" ]; then
    echo "==> Sparsely cloning $BASE_REPO @ ${BASE_COMMIT:0:12}..."
    rm -rf "$BARE_DIR"
    git init "$BARE_DIR"
    git -C "$BARE_DIR" remote add origin "$BASE_REPO"
    git -C "$BARE_DIR" config core.sparseCheckout true
    printf 'Source/vendor/qemu/\n' > "$BARE_DIR/.git/info/sparse-checkout"
  fi
  if ! git -C "$BARE_DIR" cat-file -e "${BASE_COMMIT}^{commit}" 2>/dev/null; then
    echo "==> Fetching base commit ${BASE_COMMIT:0:12} (blobless partial clone)..."
    git -C "$BARE_DIR" fetch --depth=1 --filter=blob:none origin "$BASE_COMMIT"
  fi
  git -C "$BARE_DIR" checkout --force "$BASE_COMMIT"

  echo "==> Syncing clean base QEMU tree to $WS_QEMU..."
  mkdir -p "$WS_QEMU"
  rsync -a --delete "$BARE_DIR/Source/vendor/qemu/" "$WS_QEMU/"

  echo "==> Applying qemu/qemu-el1.patch..."
  patch -d "$WS_QEMU" -p1 < "$PATCH_FILE"
  printf '%s\n' "$STAMP" > "$STAMP_FILE"
fi

echo "==> Syncing qemu/overlay/ into $WS_QEMU..."
rsync -a "$OVERLAY_DIR/" "$WS_QEMU/"
echo "==> QEMU-EL1 source tree ready: $WS_QEMU"
