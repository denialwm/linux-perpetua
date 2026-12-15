#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Extract PDX234 mode data from a local XQ-DQ72 67.2.A.3.178 library."""
import argparse
import hashlib
import struct
from pathlib import Path

SOURCE = "768f19d85801984f151cf75d5d083a8615653112c7e5e785e8edca8cdfee71fd"


def table(data, offset):
    count, address = struct.unpack_from("<QQ", data, offset)
    # The second load segment's virtual address differs from its file offset.
    if address >= 0x1f4af8:
        address -= 0x1000
    entries = list(struct.iter_unpack("<III", data[address:address + 12 * count]))
    if entries.pop() != (0, 0, 0xf0000000):
        raise ValueError("missing terminator")
    for reg, value, op in entries:
        if op != 0xffff0000 or reg in (0x100, 0x103, 0x104, 0x601):
            raise ValueError("unexpected sensor command")
    return [(reg, value) for reg, value, op in entries]


def focus(data):
    """BU24532 commands. An empty command waits for ready. Skip gyro trims."""
    for op, flags, reg, value in struct.iter_unpack("<4I", data[0x74934:0x74934 + 400]):
        if flags or op not in (2, 3, 5, 7):
            raise ValueError("unexpected actuator command")
        if op != 7:
            yield struct.pack(">HHB", reg, value, 0 if op == 5 else op - 1)


def mode(data, main):
    base = 0x1e3d88 if main else 0x1d0998
    rows = table(data, 0x1ed220 if main else 0x1d9e30)
    overrides = {}
    if main:
        rows.extend(table(data, 0x1ed220 + 16 * 24))
        # Reduce output rate and start at unity gain with headroom.
        overrides[0x30b] = 4
        for reg, val in ((0x342, 27968), (0x340, 3240), (0x202, 1600), (0x204, 0)):
            overrides[reg] = val >> 8
            overrides[reg + 1] = val & 255
    for group in range(3):
        for reg, value in table(data, base + 0x968 + 16 * group):
            rows.append((reg, overrides.get(reg, value)))

    # Sensor writes followed by the subset to read back in standby.
    checks = [0x136, 0x137, 0x111, 0x112, 0x113, 0x114, 0x30b, 0x30d, 0x30e, 0x30f]
    if main:
        checks.extend([*range(0x340, 0x350), 0x900, 0x901, *range(0x202, 0x206)])
    else:
        checks.extend([*range(0x340, 0x344), *range(0x34c, 0x350), 0x900, 0x901])
    values = dict(rows)
    rows.extend((reg, values[reg]) for reg in checks)
    blob = b"".join(struct.pack(">HB", *row) for row in rows)
    if main:
        blob += b"".join(focus(data))
    return blob


def additional_mode(data, tele):
    if tele:
        sequence, params = 0x1d0438, 0x1c6fa0
        checks = [0x124, 0x125, 0xb12, 0xb13, 0xb14, 0x155, 0x156, 0x157,
                  0x15a, 0x15b, 0x178, 0x179, 0x17a, 0x17b, 0x14d, 0x14e,
                  0x14f, 0x149]
    else:
        sequence, params = 0x1e3828, 0x1da390
        checks = [0x136, 0x137, 0x112, 0x113, 0x114, *range(0x340, 0x344),
                  *range(0x34c, 0x350), *range(0x202, 0x206)]
    checks.extend([0x306, 0x307, 0x30e, 0x30f])
    rows = table(data, sequence) + table(data, params + 0x968)
    if len(rows) != (1439 if tele else 111):
        raise ValueError("unexpected mode length")
    values = dict(rows)
    rows.extend((reg, values[reg]) for reg in checks)
    return b"".join(struct.pack(">HB", *row) for row in rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("libcammw", type=Path)
    parser.add_argument("firmware_root", type=Path)
    args = parser.parse_args()
    data = args.libcammw.read_bytes()
    if hashlib.sha256(data).hexdigest() != SOURCE:
        parser.error("unsupported libcammw.so")
    directory = args.firmware_root / "sony/pdx234"
    directory.mkdir(parents=True, exist_ok=True)
    for sensor in ("imx563", "imx888", "imx650", "imx663"):
        if sensor in ("imx650", "imx663"):
            blob = additional_mode(data, sensor == "imx650")
        else:
            blob = mode(data, sensor == "imx888")
        path = directory / (sensor + ".bin")
        path.write_bytes(blob)
        print(hashlib.sha256(blob).hexdigest(), path)


if __name__ == "__main__":
    main()
