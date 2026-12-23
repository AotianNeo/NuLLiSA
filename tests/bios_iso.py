"""Create a no-emulation x86 El Torito fixture from the linked bios.S."""
from pathlib import Path
import pycdlib

boot = Path("boot").read_bytes()
assert len(boot) == 1024 and boot[510:512] == b"\x55\xaa"
Path("cdboot").write_bytes(boot[:512].ljust(2048, b"\0") + boot[512:].ljust(2048, b"\0"))
iso = pycdlib.PyCdlib()
iso.new(vol_ident="CSM_TEST")
iso.add_file("cdboot", iso_path="/BOOT.BIN;1")
iso.add_eltorito("/BOOT.BIN;1", boot_load_size=1)
iso.write("cd.iso")
iso.close()
