"""Make the engine's calibration hex file from a calibrated Distribute.vhd.

The stock firmware keeps board calibration as the PHASE_CORRECTION constant
in src/Distribute.vhd (256 integers, added to every streamed phase). The
Focal Point Engine adds the same values from its calibration RAM, loaded
from a hex file at build time.

  python3 model/cal_from_vhd.py quartus_full/src/Distribute.vhd quartus_full/cal_board1.hex
"""
import re
import sys


def main(vhd, out):
    text = open(vhd).read()
    m = re.search(r"constant\s+PHASE_CORRECTION\s*:\s*T_PHASE_CORRECTION\s*:=\s*\(([^)]*)\)", text)
    if not m:
        sys.exit("PHASE_CORRECTION constant not found")
    vals = [int(v) for v in m.group(1).replace("\n", " ").split(",") if v.strip()]
    if len(vals) != 256:
        sys.exit(f"expected 256 values, found {len(vals)}")
    with open(out, "w") as f:
        f.writelines(f"{v % 32:02x}\n" for v in vals)
    nz = sum(v % 32 != 0 for v in vals)
    print(f"wrote {out}: 256 values, {nz} non-zero")


if __name__ == "__main__":
    main(*sys.argv[1:3])
