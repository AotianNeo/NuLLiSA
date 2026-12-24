<p align="center">
  <img src="docs/nullisa-banner.svg" alt="NuLLiSA Banner" width="100%" />
</p>

<div align="center">

**Sub-10 MiB Bare-Metal ARM64 Appliance for Native-Grade x86_64 UEFI & Legacy BIOS Virtualization**

<p>
  <a href="https://github.com/AotianNeo/NuLLiSA/releases/latest"><img src="https://img.shields.io/github/v/release/AotianNeo/NuLLiSA?style=flat-square&labelColor=181C23&color=FF4F00" alt="Latest Release" /></a>
  <a href="https://github.com/AotianNeo/NuLLiSA/actions/workflows/ci.yml"><img src="https://github.com/AotianNeo/NuLLiSA/actions/workflows/ci.yml/badge.svg" alt="CI" /></a>
  <img src="https://img.shields.io/badge/license-MIT%20%2F%20GPL--2.0-0B0D11?style=flat-square&labelColor=181C23" alt="License" />
  <img src="https://img.shields.io/badge/arch-ARM64%20%E2%86%92%20x86__64-FF4F00?style=flat-square&labelColor=181C23" alt="Arch" />
  <img src="https://img.shields.io/badge/ISO-%3C%2010%20MiB-0B0D11?style=flat-square&labelColor=181C23" alt="Footprint" />
  <img src="https://img.shields.io/badge/firmware-UEFI%20%2B%20BIOS%20CSM-0B0D11?style=flat-square&labelColor=181C23" alt="Firmware" />
  <img src="https://img.shields.io/badge/passthrough-SVGA3%20%7C%20HDA%20%7C%20NVMe%20%7C%20VMXNET3%20%7C%20xHCI-38BDF8?style=flat-square&labelColor=181C23" alt="Passthrough" />
</p>

</div>

---

## Overview

**NuLLiSA** packages a stripped ARM64 Linux 6.12 kernel, a custom EL1 monitor module (`kmod/`), a two-tier x86_64-to-ARM64 dynamic binary translator (`vendor_hh/CEngine`), and a standalone userspace VMM (`vmm/`) into a single **< 10 MiB hybrid UEFI bootable ISO / `BOOTAA64.EFI`**.

Boot it on **VMware Fusion (Apple Silicon)**, **Parallels Desktop**, **QEMU HVF/TCG**, or **bare-metal ARM64 UEFI hardware**, attach any x86_64 disk or installer ISO, and run unmodified x86_64 operating systems (including Windows 10 with hardware D3D11 via SVGA3 passthrough).

```text
+-------------------------------------------------------------------+
|  Guest x86_64 OS (Windows / Linux / UEFI / Experimental BIOS CSM) |
+-------------------------------------------------------------------+
|  vmm/        UEFI Firmware · Boot Picker · EFI Shell · ACPI · I/O |
|              Direct Shadow-DMA PT: SVGA3 · HDA · AHCI · NVMe      |
|              VMXNET3 · 82574L · xHCI (USB 3.x)                    |
+-------------------------------------------------------------------+
|  vendor_hh/  Two-Tier x86_64→ARM64 JIT (CEngine) + EL1 Monitor    |
+-------------------------------------------------------------------+
|  kmod/       EL1 Trampoline · Fast IO/IRQ Dispatch · CMA MMU      |
+-------------------------------------------------------------------+
|  ARM64 UEFI Host (Apple Silicon Fusion / Parallels / QEMU / Bare) |
+-------------------------------------------------------------------+
```

## Boot Picker

<p align="center">
  <img src="docs/boot-picker.png" alt="NuLLiSA Graphical UEFI Boot Picker" width="760" />
</p>

<p align="center">
  <sub>Graphical UEFI boot picker with mouse &amp; keyboard navigation, multi-disk &amp; USB drive auto-discovery (UEFI + Legacy MBR), live hotplug rescan, NVRAM default selection (<code>Ctrl+Click</code>), auto-boot countdown, built-in EFI Shell, and outer UEFI handoff.</sub>
</p>

## Capabilities

- **Sub-10 MiB Self-Contained Image** — Single-copy hybrid ISO9660 + El Torito (`0xEF`) + Hybrid MBR (`0xEF`) + FAT16 ESP; write directly to USB or boot as virtual CD-ROM.
- **EL1 Two-Tier SMP JIT** — Multi-vCPU (up to 16 cores) x86_64 binary translation with ring-evicted translation cache, AOT cache, AVX2/BMI2/SSSE3/x87 emission, and EL1 fast-path I/O & IRQ handling.
- **Direct PCI Shadow-DMA Passthrough** — Automatic probe & passthrough for VMware SVGA3 (`15ad:0406`, full D3D11/120 Hz rational VSync with zero guest driver patching), Intel HDA (`15ad:1977`, warm-silence stream keepalive eliminating pause/seek AudioQueue stalls), AHCI, NVMe (`15ad:07f0`), VMXNET3 10 Gbps NIC (`15ad:07b0`), Intel 82574L NIC, and opt-in xHCI USB 3.x (`15ad:077a`, activated on `ExitBootServices` handoff) with automatic software fallback.
- **VMware Backdoor Bridge** — Transparent `0x5658`/`0x5659` (RPCI/TCLO/HB) forwarding supporting unmodified WHQL VMware Tools (HGFS, clipboard, dynamic HiDPI display resize, DnD).
- **Graphical Boot Picker, Full EDK2 EFI Shell 2.2 & BIOS CSM** — Mouse/keyboard UEFI volume picker with multi-disk & USB flash drive discovery (GPT/MBR/superfloppy ESP + Legacy USB MBR, automatic AHCI port handoff keeping the primary disk attached on Port 3), live hotplug rescan, persistent guest NVRAM (`bcfg` / `dmpstore` / `shutdown /r /fw`), official full-profile TianoCore EDK2 UEFI Shell 2.2 (`firmware/shellx64.efi`, with HII/UnicodeCollation/DevicePath/PciRootBridgeIo and nested `LoadImage`/`StartImage`/`Exit` returning to Boot Picker), and experimental 16/32-bit Legacy BIOS CSM (`INT 10h/13h/15h/1Ah`) with automatic AHCI/IDE handoff.
- **Rescue Console** — Automatic GPU/console rebind and dual-output (`tty0` + serial) rescue shell on fatal error or missing boot media.

## Quick Start

### Prebuilt Release Images

Download the latest sub-10 MiB hybrid ISO (`NuLLiSA-v*-arm64.iso`), standalone `BOOTAA64.EFI`, and `SHA256SUMS.txt` from [**GitHub Releases**](https://github.com/AotianNeo/NuLLiSA/releases/latest).

### 1. Build Environment (Docker ARM64)

```bash
docker build -t chimeravm-builder:arm64 -f scripts/Dockerfile.builder .
```

Fetch Linux kernel `6.12.123` (matching `kernel/VERSION`) and prepare the kernel source volume (`chimeravm-ksrc`) with `kernel/chimera_cma.patch`, `kernel/vmwgfx_vkms_unbind.patch`, `kernel/config.fragment`, and `kmod/` integrated.

### 2. Prepare Kernel, Build Monitor/VMM/EFI & Hybrid ISO

```bash
docker run --rm --privileged \
  -v chimeravm-ksrc:/src \
  -v "$PWD":/ws \
  -v "$PWD/build":/out \
  chimeravm-builder:arm64 bash -ec '
    bash /ws/scripts/prepare_kernel.sh
    bash /ws/scripts/build_monitor.sh
    bash /ws/scripts/build_vmm.sh
    SVGA3=0 bash /ws/scripts/pack_efi.sh
    bash /ws/scripts/pack_efi.sh
    bash /ws/scripts/build_iso.sh
  '
```

Outputs in `build/`: `BOOTAA64.EFI`, `BOOTAA64.nosvga3.EFI`, and `ChimeraVM-Linux-arm64.iso` (each `< 10 MiB`).

### 3. Boot

- **VMware Fusion / Parallels (Apple Silicon)**: Create an ARM64 EFI VM (`>= 12 GiB` RAM, up to 8–16 vCPUs), mount `build/ChimeraVM-Linux-arm64.iso` as CD/DVD boot device, and attach your x86_64 disk (e.g., `sata0:1`).
  - *Optional Fusion `.vmx` low-latency A/V tuning* (for built-in speakers / wired audio only — eliminates Fusion's default ~95 ms CoreAudio queue buffering; **omit `sound.buffer*` when using Bluetooth headsets** so CoreAudio A2DP jitter does not cause underrun crackling):
    ```ini
    mks.alwaysMaxFramerate = "TRUE"
    # Built-in speakers / wired audio only (remove for Bluetooth):
    sound.bufferIdealMS = "20"
    sound.bufferTotalMS = "60"
    ```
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
| `chimeravm_cpus=N` | `8` | Guest vCPU count (max `16`, clamped to online CPUs) |
| `chimeravm_t2=0\|1` | `1` | Toggle Tier-2 optimizing JIT |
| `chimeravm_svga3=0\|1` | `1` | Auto-probe SVGA3 passthrough (`0` forces DRM `/dev/fb0`) |
| `chimeravm_hda_pt=0\|1` | `1` | Direct HDA audio passthrough (falls back to ALSA) |
| `chimeravm_e1000_pt=0\|1` | `1` | Direct 82574L NIC passthrough |
| `chimeravm_vmxnet3_pt=0\|1` | `1` | Direct VMXNET3 10 Gbps NIC passthrough |
| `chimeravm_ahci_pt=0\|1` | `1` | Direct AHCI passthrough after `ExitBootServices` |
| `chimeravm_nvme_pt=0\|1` | `1` | Direct NVMe controller passthrough (`15ad:07f0`) |
| `chimeravm_xhci_pt=0\|1` | `0` | Opt-in xHCI USB 3.x passthrough after `ExitBootServices` (falls back to virtual UHCI) |
| `chimeravm_storage=auto\|ahci\|ide` | `auto` | Storage controller handoff mode |
| `chimeravm_disk=/dev/XXX` | auto | Explicit x86_64 guest block device |

> Direct PCI DMA passthrough runs without IOMMU isolation and is intended for trusted guest workloads.

## Repository Layout

```text
├── docs/        # Banner and visual assets
├── firmware/    # Official TianoCore EDK2 UEFI Shell 2.2 full profile (shellx64.efi)
├── kernel/      # Linux 6.12 config fragment & kernel patches
├── kmod/        # ARM64 EL1 hypervisor trampoline & device driver (GPL-2.0)
├── scripts/     # Docker builder, monitor/VMM/EFI/ISO packaging scripts
├── tests/       # Unit, instruction, UEFI/CSM, and passthrough regression suites
├── vendor_hh/   # Two-tier x86_64→ARM64 DBT (CEngine) & EL1 Monitor
└── vmm/         # Userspace VMM, UEFI/Shell/Boot Picker, BIOS CSM, device backends
```

## License

- Core userspace VMM, scripts, and tests: **MIT License** — see [LICENSE](LICENSE).
- Linux kernel module (`kmod/`): **GPL-2.0** (compatible with the Linux kernel).
- Third-party components retain their original licenses: Zydis (MIT), box64 emitter headers (MIT), TianoCore EDK2 UEFI Shell (`firmware/shellx64.efi`, BSD-2-Clause-Patent), DejaVu / Bitstream Vera fonts ([`vmm/LICENSE_DEJAVU`](vmm/LICENSE_DEJAVU)).
