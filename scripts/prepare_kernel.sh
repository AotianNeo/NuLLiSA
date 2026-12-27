#!/usr/bin/env bash
# Prepare a clean upstream Linux kernel tree at /src/linux-${VER} with NuLLiSA patches and kmod/.
# Safe to re-run on an existing (cached) kernel build tree: preserves object timestamps.
set -euo pipefail

WS="${WS:-/ws}"
SRC_DIR="${SRC_DIR:-/src}"
TARBALL_DIR="${TARBALL_DIR:-/cache/kernel}"
VER="$(cat "$WS/kernel/VERSION")"
TARBALL="$TARBALL_DIR/linux-${VER}.tar.xz"
KDIR="$SRC_DIR/linux-${VER}"
MAJOR="${VER%%.*}"
KERNEL_URL="${KERNEL_URL:-https://cdn.kernel.org/pub/linux/kernel/v${MAJOR}.x/linux-${VER}.tar.xz}"

mkdir -p "$SRC_DIR" "$TARBALL_DIR"

if [ ! -f "$KDIR/Makefile" ]; then
  if [ ! -s "$TARBALL" ]; then
    echo "==> Downloading Linux ${VER} from ${KERNEL_URL}..."
    tmp="${TARBALL}.tmp.$$"
    curl -fL --retry 3 --retry-delay 2 -o "$tmp" "$KERNEL_URL"
    mv "$tmp" "$TARBALL"
  else
    echo "==> Using cached kernel tarball: $TARBALL"
  fi
  echo "==> Extracting Linux ${VER} into ${SRC_DIR}..."
  tar -xf "$TARBALL" -C "$SRC_DIR"
else
  echo "==> Reusing existing kernel tree: $KDIR"
fi

cd "$KDIR"

if ! grep -q 'chimera_private_cma' kernel/dma/contiguous.c; then
  echo "==> Applying kernel/chimera_cma.patch..."
  patch -p1 < "$WS/kernel/chimera_cma.patch"
fi

if ! grep -q 'chimera_asid_split' arch/arm64/mm/context.c; then
  echo "==> Applying kernel/chimera_zero_tlbi.patch..."
  patch -p1 < "$WS/kernel/chimera_zero_tlbi.patch"
fi
sed -i 's/ | TCR_MTE_FLAGS//' arch/arm64/mm/proc.S

if ! grep -q 'du->vkms.timer.base' drivers/gpu/drm/vmwgfx/vmwgfx_vkms.c; then
  echo "==> Applying kernel/vmwgfx_vkms_unbind.patch..."
  patch -p1 < "$WS/kernel/vmwgfx_vkms_unbind.patch"
fi

mkdir -p drivers/misc/chimeravm
sync_if_changed() {
  local src="$1" dst="$2"
  if [ ! -f "$dst" ] || ! cmp -s "$src" "$dst"; then
    cp "$src" "$dst"
  fi
}

sync_if_changed "$WS/kmod/Kbuild.builtin" drivers/misc/chimeravm/Makefile
for f in bm_svga_port.h bm_ram_map.h chimera_limits.h chimeravm_el1.h chimeravm_el1_main.c chimeravm_tramp.S; do
  sync_if_changed "$WS/kmod/$f" "drivers/misc/chimeravm/$f"
done

if ! grep -q '^config CHIMERAVM_EL1$' drivers/misc/Kconfig; then
  printf '\nconfig CHIMERAVM_EL1\n\tbool "ChimeraVM EL1 monitor"\n\tdepends on ARM64\n\tdefault y\n' >> drivers/misc/Kconfig
fi

if grep -q '^obj-y += chimeravm/$' drivers/misc/Makefile; then
  sed -i 's/^obj-y += chimeravm\/$/obj-$(CONFIG_CHIMERAVM_EL1) += chimeravm\//' drivers/misc/Makefile
elif ! grep -q 'chimeravm/' drivers/misc/Makefile; then
  printf '\nobj-$(CONFIG_CHIMERAVM_EL1) += chimeravm/\n' >> drivers/misc/Makefile
fi

echo "==> Kernel tree ready: $KDIR"
