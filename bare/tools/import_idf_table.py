#!/usr/bin/env python3
# SPDX-License-Identifier: Unlicense
"""Turns the TCXO table the ESP-IDF firmware learned into a flash image for
the bare firmware.

    esptool read-flash 0x9000 0x6000 nvs.bin
    nvs_tool.py -d minimal -f json nvs.bin > nvs.json
    import_idf_table.py nvs.json table.bin
    esptool write-flash 0x1FE000 table.bin

The old table has one value per half degree; each goes into both quarter
degree bins it covered, to be refined as the clock runs.
"""
import argparse
import base64
import json
import struct
import zlib

OLD_BINS = 250
OLD_MAGIC = 0x54435832
NEW_MAGIC = 0x314C4254
PPT_PER_PPM = 1_000_000


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("nvs_json")
    ap.add_argument("out")
    ap.add_argument("--seq", type=int, default=1000,
                    help="must exceed the sequence number of any copy on the board")
    a = ap.parse_args()

    entries = json.load(open(a.nvs_json))
    blobs = [e for e in entries
             if e.get("namespace") == "tcxo" and e.get("key") == "state"
             and e.get("state") == "Written" and isinstance(e.get("data"), str)]
    if len(blobs) != 1:
        raise SystemExit("expected one tcxo/state blob, found %d" % len(blobs))
    raw = base64.b64decode(blobs[0]["data"])
    fmt = "<I%df%dHfI" % (OLD_BINS, OLD_BINS)
    if len(raw) != struct.calcsize(fmt):
        raise SystemExit("blob is %d bytes, expected %d" % (len(raw), struct.calcsize(fmt)))
    f = struct.unpack(fmt, raw)
    if f[0] != OLD_MAGIC:
        raise SystemExit("unknown layout %08x" % f[0])
    ppm, n = f[1:1 + OLD_BINS], f[1 + OLD_BINS:1 + 2 * OLD_BINS]
    gppm, gn = f[-2], f[-1]

    bins, counts = [], []
    for p, c in zip(ppm, n):
        bins += [round(p * PPT_PER_PPM)] * 2
        counts += [c] * 2
    payload = struct.pack("<%di%dHiI" % (2 * OLD_BINS, 2 * OLD_BINS),
                          *bins, *counts, round(gppm * PPT_PER_PPM), gn)
    image = struct.pack("<IIII", NEW_MAGIC, a.seq, len(payload), zlib.crc32(payload)) + payload
    open(a.out, "wb").write(image)

    print("global %+.4f ppm over %d samples" % (gppm, gn))
    for i, (p, c) in enumerate(zip(ppm, n)):
        if c:
            print("%6.1f C  %+.4f ppm  n=%d" % (i / 2 - 40, p, c))


if __name__ == "__main__":
    main()
