#!/usr/bin/env python3
# SPDX-License-Identifier: Unlicense
"""Writes the partition table for a 2 MB board with two firmware slots.

The format is ESP-IDF's: 32-byte entries, then an MD5 of them.
"""
import hashlib
import struct
import sys

APP, DATA = 0, 1
TABLE = [
    # name, type, subtype, offset, size
    ("nvs", DATA, 0x02, 0x9000, 0x4000),
    ("otadata", DATA, 0x00, 0xD000, 0x2000),
    ("phy_init", DATA, 0x01, 0xF000, 0x1000),
    ("ota_0", APP, 0x10, 0x10000, 0xF0000),
    ("ota_1", APP, 0x11, 0x100000, 0xF0000),
    # the learned holdover table is in the last two sectors
    ("store", DATA, 0x40, 0x1F0000, 0x10000),
]


def build():
    out = b""
    for name, kind, sub, offset, size in TABLE:
        out += struct.pack("<2sBBII16sI", b"\xaa\x50", kind, sub, offset, size, name.encode(), 0)
    out += b"\xeb\xeb" + b"\xff" * 14 + hashlib.md5(out).digest()
    return out.ljust(0xC00, b"\xff")


if __name__ == "__main__":
    with open(sys.argv[1], "wb") as f:
        f.write(build())
