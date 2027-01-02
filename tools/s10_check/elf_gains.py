#!/usr/bin/env python3
"""Check an unstripped, installed candidate using GNU objdump, without running it."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys

from check import GAINS


def inspect(binary, mode):
    data = binary.read_bytes()
    if data[:6] != b"\x7fELF\x02\x01":
        raise ValueError("Expected a little-endian 64-bit ELF")
    listing = subprocess.check_output(
        ["objdump", "-h", "-t", "-C", "-w", str(binary.resolve())], text=True)
    lines = [line.split() for line in listing.splitlines() if line.strip()]
    result = {"sha256": hashlib.sha256(data).hexdigest(), "expected": mode, "passed": True}
    for name, values in zip(("kp", "kd"), GAINS[mode]):
        symbol = "s10_gains::" + name
        matches = [row for row in lines if row[-1] == symbol and "O" in row]
        if len(matches) != 1 or int(matches[0][-2], 16) != 16:
            raise ValueError(f"Expected one 16-byte {symbol} in the unstripped candidate")
        obj = matches[0]
        # Address is virtual. Translate via the enclosing section's VMA and file offset.
        section, = [row for row in lines if len(row) >= 7 and row[0].isdigit()
                    and row[1] == obj[-3]]
        offset = int(obj[0], 16) - int(section[3], 16)
        if offset < 0 or offset + 16 > int(section[2], 16) or "CONTENTS" not in " ".join(section):
            raise ValueError(f"{symbol} is outside the stored section")
        start = int(section[5], 16) + offset
        raw = data[start:start + 16]
        result[name] = struct.unpack("<4f", raw)
        result["passed"] &= raw == struct.pack("<4f", *values)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--expect", required=True, choices=GAINS)
    parser.add_argument("path", type=Path, help="colcon workspace root or rl_deploy executable")
    args = parser.parse_args()
    path = args.path
    if path.is_dir():
        path = path / "install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy"
    report = inspect(path, args.expect)
    print(json.dumps(report, indent=2))
    sys.exit(0 if report["passed"] else 1)
