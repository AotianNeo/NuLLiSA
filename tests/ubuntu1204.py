"""Check the ordered serial evidence from real Ubuntu 12.04.5 optical runs.
Usage: python3 tests/ubuntu1204.py dual.log serial.log bios.log default.log
"""
import re
import sys
from pathlib import Path


def check(path, patterns):
    log = Path(path).read_bytes().decode("utf-8", errors="replace").replace("\r", "")
    if re.search(r"FATAL STOP|Kernel panic|Segmentation fault|SIPI trampoline failed", log):
        raise SystemExit(f"{path} contains a boot failure")
    pos = 0
    for pattern in patterns:
        match = re.search(pattern, log[pos:])
        if not match:
            raise SystemExit(f"{path} lacks {pattern!r} after byte {pos}")
        pos += match.end()
    print(f"{path} milestone sequence PASS")


if __name__ == "__main__":
    dual, serial, bios, default = sys.argv[1:]
    cd = r"OPEN: (?:\[IN-EV\][^\n]*\n)?cdrom/efi/boot/grubx64\.efi \(831352 B\)"
    returned = r"Returned from EFI application \(status=0x0\)"
    ebs = r"ExitBootServices\(\) CALLED"
    check(dual, [r"Windows Boot Manager", r"UEFI x64 \(CD/DVD\)", cd, returned,
                 cd, returned, r"Loading efi/microsoft/boot/bootmgfw\.efi", ebs])
    kernel = [r"Linux version 3\.13\.0-32", r"ACPI: APIC", r"IOAPIC\[0\]",
              r"AP1 SIPI->LM", r"AP2 SIPI->LM", r"AP3 SIPI->LM",
              r"Total of 4 processors activated", r"ATAPI: ChimeraVM Virtual DVD-ROM",
              r"sr0: scsi3-mmc", r"squashfs: version"]
    check(serial, [cd, ebs, r"EFI32\] LONG64"] + kernel)
    check(bios, [r"CSM\] boot .*DL=e0", r"boot:", r"CSM\] LONG64"] + kernel)
    check(default, [cd, ebs, r"EFI32\] LONG64", r"ap=1111", r"G-AHCI.*r/w=[1-9]"])
    print("Inspect screenshots and live mounts separately for userspace acceptance.")
