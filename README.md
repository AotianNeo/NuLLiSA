<p align="center">
  <img src="docs/nullisa-banner.svg" alt="NuLLiSA Banner" width="100%" />
</p>

<div align="center">

**Self-Contained ARM64 UEFI Appliance for Native-Grade x86_64 UEFI & Legacy BIOS Virtualization (QEMU-EL1)**

<p>
  <a href="https://github.com/AotianNeo/NuLLiSA/releases/latest"><img src="https://img.shields.io/github/v/release/AotianNeo/NuLLiSA?style=flat-square&labelColor=181C23&color=FF4F00" alt="Latest Release" /></a>
  <a href="https://github.com/AotianNeo/NuLLiSA/actions/workflows/ci.yml"><img src="https://img.shields.io/github/actions/workflow/status/AotianNeo/NuLLiSA/ci.yml?style=flat-square&labelColor=181C23" alt="CI" /></a>
  <img src="https://img.shields.io/badge/license-MIT%20%2F%20GPL--2.0-0B0D11?style=flat-square&labelColor=181C23" alt="License" />
  <img src="https://img.shields.io/badge/arch-ARM64%20%E2%86%92%20x86__64-FF4F00?style=flat-square&labelColor=181C23" alt="Arch" />
  <img src="https://img.shields.io/badge/engine-QEMU--EL1%20%2B%20CEngine-0B0D11?style=flat-square&labelColor=181C23" alt="Engine" />
  <img src="https://img.shields.io/badge/firmware-OVMF%20%E2%86%94%20SeaBIOS%20Hot--Switch-0B0D11?style=flat-square&labelColor=181C23" alt="Firmware" />
  <img src="https://img.shields.io/badge/passthrough-SVGA3%20%7C%20HDA%20%7C%20VMXNET3%20%7C%20AHCI-38BDF8?style=flat-square&labelColor=181C23" alt="Passthrough" />
</p>

</div>

---

## Overview

**NuLLiSA** packages a stripped ARM64 Linux 6.12 kernel (`EFI_ZBOOT`), a custom ARM64 EL1 hypervisor monitor (`kmod/`), a two-tier x86_64-to-ARM64 dynamic binary translator (`vendor_hh/CEngine` + `el1_engine/`), a slimmed **QEMU-EL1** Q35 VMM (`qemu/`), and an in-guest graphical UEFI Boot Picker (`efi_picker/NullisaPicker.efi`) into a single self-contained **`BOOTAA64.EFI` (~14 MiB) / Hybrid ISO (~16 MiB)**.

Boot it on **VMware Fusion (Apple Silicon)**, **Parallels Desktop**, **QEMU HVF/TCG**, or **bare-metal ARM64 UEFI hardware**, attach any x86_64 disk or installer ISO/USB (Windows 10/11, Linux, Ventoy, PE), and run unmodified x86_64 operating systems with hardware 3D graphics, audio, 10 Gbps networking, and SATA AHCI passthrough.

```text
+------------------------------------------------------------------------+
|  Guest x86_64 OS (Windows 11/10 · Linux · Ventoy · PE · UEFI / MBR)    |
+------------------------------------------------------------------------+
|  efi_picker/  In-Guest UEFI Boot Picker (NullisaPicker.efi)            |
|  firmware/    OVMF (UEFI) <-> SeaBIOS (Legacy BIOS) Hot-Switch + Shell |
+------------------------------------------------------------------------+
|  qemu/        Slimmed QEMU-EL1 (Q35 · USB HID Tablet · DRM/SVGA3)      |
|               Direct Shadow-DMA PT: SVGA3 · HDA · VMXNET3 · AHCI       |
+------------------------------------------------------------------------+
|  el1_engine/  QEMU<->EL1 Bridge · Async AOT Cache · VMPort Backdoor    |
|  vendor_hh/   Two-Tier x86_64->ARM64 JIT (CEngine) + EL1 Monitor       |
+------------------------------------------------------------------------+
|  kmod/        ARM64 EL1 Trampoline · Zero-TLBI ASID Split · CMA MMU    |
+------------------------------------------------------------------------+
|  ARM64 UEFI Host (Apple Silicon Fusion / Parallels / QEMU / Bare Metal)|
+------------------------------------------------------------------------+
```

## Boot Picker

<p align="center">
  <img src="docs/boot-picker.png" alt="NuLLiSA Graphical UEFI Boot Picker" width="760" />
</p>

<p align="center">
  <sub>In-guest graphical UEFI boot picker (<code>NullisaPicker.efi</code>) with full USB HID Tablet mouse &amp; keyboard navigation, multi-disk &amp; USB drive auto-discovery (UEFI GPT + Legacy MBR), OVMF &lt;-&gt; SeaBIOS single-process hot-switch, built-in EDK2 EFI Shell 2.2, and outer UEFI handoff.</sub>
</p>

## Key Capabilities

- **QEMU-EL1 Architecture** — Full QEMU Q35 chipset, ACPI, USB HID, NVMe/AHCI/IDE, and PCIe compatibility accelerated by the native ARM64 EL1 monitor (`kmod/`) and two-tier `CEngine` DBT (`el1_engine/` + `vendor_hh/`), achieving native-grade Windows 11/10 responsiveness.
- **Fast Cold Boot (~7s to Boot Picker)** — Zero-copy `dd bs=4M` AOT staging, asynchronous background `xxHash64` AOT cache verification, cold-clean CMA demand-page skip (eliminating multi-second pre-OVMF 14 GiB Stage-2 zeroing stalls), zero-TLBI 15-bit ASID split (`chimera_zero_tlbi.patch`), and `splash-time=0` direct boot into `NullisaPicker.efi`.
- **Single-Process OVMF <-> SeaBIOS Dual-Firmware Hot-Switch** — `nullisa-fwswitch` swaps firmware ROM/PAM/memory layout in-place inside the running QEMU process so selecting a Legacy BIOS/MBR volume from the UEFI Boot Picker (or returning from SeaBIOS to UEFI) requires zero process restart.
- **4-Way Direct PCI Shadow-DMA Passthrough** — Automatic probe & passthrough for:
  - **VMware SVGA3 (`15ad:0406`)**: Unmodified guest WDDM/D3D11 + 120 Hz rational VSync with EL1 SVGA2 port fast-path and automatic DRM `/dev/fb0` fallback.
  - **Intel HDA (`15ad:1977`)**: Direct PCI audio with ALSA fallback.
  - **VMXNET3 (`15ad:07b0`)**: 10 Gbps virtual NIC passthrough (plus E1000 / SLIRP fallback).
  - **AHCI SATA**: Direct SATA controller passthrough (plus opt-in NVMe / xHCI passthrough).
- **Reliable Mouse & VMware Tools Bridge** — Full `0x5658`/`0x5659` (RPCI/TCLO/HB) backdoor forwarding for unmodified WHQL VMware Tools (HiDPI dynamic resize, clipboard, HGFS, DnD), while cleanly intercepting `vmmouse` probes (`cmd 39/40/41`) and normalizing both `EV_ABS` and `EV_REL` input onto the active USB HID Tablet (`usb-tablet`).
- **Self-Contained Hybrid UEFI ISO & Rescue Shell** — Single-copy ISO9660 + El Torito (`0xEF`) + Hybrid MBR (`0xEF`) + FAT16 ESP, with dual-output (`tty0` + serial) rescue console on exit.

## Quick Start

### Prebuilt Release Images

Download the latest hybrid ISO (`NuLLiSA-v*-arm64.iso`), standalone `BOOTAA64.EFI`, and `SHA256SUMS.txt` from [**GitHub Releases**](https://github.com/AotianNeo/NuLLiSA/releases/latest).

### 1. Build Environment (Docker ARM64)

```bash
docker build -t chimeravm-builder:arm64 -f scripts/Dockerfile.builder .
```

### 2. Build Kernel, Monitor, QEMU-EL1, UEFI Picker, `BOOTAA64.EFI` & Hybrid ISO

```bash
docker run --rm --privileged \
  -v chimeravm-ksrc:/src \
  -v chimeravm-qemu:/ws_qemu \
  -v chimeravm-kcache:/cache/kernel \
  -v chimeravm-qcache:/cache/qemu \
  -v "$PWD":/ws \
  -v "$PWD/build":/out \
  chimeravm-builder:arm64 bash -ec '
    bash /ws/scripts/prepare_kernel.sh
    bash /ws/scripts/build_monitor.sh
    bash /ws/scripts/prepare_qemu.sh
    bash /ws/scripts/build_qemu_el1.sh
    bash /ws/scripts/build_efi_picker.sh
    bash /ws/scripts/pack_efi.sh
    bash /ws/scripts/build_iso.sh
  '
```

Outputs in `build/`: `BOOTAA64.EFI` (~14 MiB), `NullisaPicker.efi` (~144 KiB), and `ChimeraVM-Linux-arm64.iso` (~16 MiB).

### 3. Boot

- **VMware Fusion / Parallels (Apple Silicon)**: Create an ARM64 EFI VM (`>= 12 GiB` RAM, 8–16 vCPUs), mount `build/ChimeraVM-Linux-arm64.iso` as CD/DVD (or place `BOOTAA64.EFI` at `/EFI/BOOT/BOOTAA64.EFI` on an ESP), and attach your x86_64 disk or USB drive.
- **QEMU HVF (macOS Apple Silicon)**:
  ```bash
  DISK=/path/to/x86_64_guest.qcow2 bash scripts/run_qemu_linux.sh
  ```
- **Bare-Metal ARM64 UEFI (USB)**:
  ```bash
  sudo dd if=build/ChimeraVM-Linux-arm64.iso of=/dev/rdiskN bs=4m status=progress && sync
  ```

## Kernel Command-Line Options

| Parameter | Default | Description |
| --- | --- | --- |
| `chimeravm_cpus=N` | online CPUs | Guest vCPU count (max `16`, clamped to online CPUs) |
| `chimeravm_t2=0\|1` | `1` | Toggle Tier-2 optimizing JIT |
| `chimeravm_svga3=0\|1` | `1` | Auto-probe SVGA3 passthrough (`0` forces DRM `/dev/fb0`) |
| `chimeravm_hda_pt=0\|1` | `1` | Direct HDA audio passthrough (falls back to ALSA) |
| `chimeravm_vmxnet3_pt=0\|1` | `1` | Direct VMXNET3 10 Gbps NIC passthrough |
| `chimeravm_e1000_pt=0\|1` | `0` | Direct Intel 82574L NIC passthrough |
| `chimeravm_ahci_pt=0\|1` | `1` | Direct AHCI SATA controller passthrough |
| `chimeravm_nvme_pt=0\|1` | `0` | Opt-in direct NVMe controller passthrough (`15ad:07f0`) |
| `chimeravm_xhci_pt=0\|1` | `0` | Opt-in direct xHCI USB 3.x passthrough (`15ad:077a`) |
| `chimeravm_disk=/dev/XXX` | auto | Explicit x86_64 guest block device |

> Direct PCI DMA passthrough runs without IOMMU isolation and is intended for trusted guest workloads.

## Repository Layout

```text
├── docs/        # Banner and visual assets
├── efi_picker/  # In-guest UEFI Boot Picker (NullisaPicker.efi)
├── el1_engine/  # QEMU-EL1 accelerator bridge, AOT/VMPort integration
├── firmware/    # OVMF (CODE + VARS), SeaBIOS, VGA BIOS, EDK2 EFI Shell 2.2
├── kernel/      # Linux 6.12 config fragment & CMA / Zero-TLBI / vmwgfx patches
├── kmod/        # ARM64 EL1 hypervisor trampoline & device driver (GPL-2.0)
├── qemu/        # QEMU-EL1 unified patch & nullisa-*-pt / fwswitch / drm overlay
├── scripts/     # Docker builder, kernel/QEMU prep, EFI/ISO packaging, CI runner
├── tests/       # Unit, instruction, UEFI/CSM, and passthrough regression suites
├── vendor_hh/   # Two-tier x86_64->ARM64 DBT (CEngine) & EL1 Monitor
└── vmm/         # Shared PCI shadow-DMA PT backends, fallback picker & legacy VMM
```

## License

- Core userspace components, scripts, and tests: **MIT License** — see [LICENSE](LICENSE).
- Linux kernel module (`kmod/`): **GPL-2.0** (compatible with the Linux kernel).
- QEMU patches & device overlay (`qemu/`): **GPL-2.0-or-later** (compatible with upstream QEMU).
- Third-party components retain their original licenses: Zydis (MIT), box64 emitter headers (MIT), TianoCore EDK2 OVMF & UEFI Shell (BSD-2-Clause-Patent), SeaBIOS (LGPL-3.0), DejaVu / Bitstream Vera fonts ([`vmm/LICENSE_DEJAVU`](vmm/LICENSE_DEJAVU)).
