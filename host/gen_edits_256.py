#!/usr/bin/env python3
"""
gen_edits_256.py — Generate a 256-record edits.bin for the C-1 v2 wide-demo.

Each record is a distinct (x, y, n, mask) tuple where:
  x ∈ {10, 16, 22, 28}                          (LutCodec pin-friendly columns)
  y ∈ {2,3,4,5,6,7,8,9,10,11,12,13,14,16,17,18,19,21}  (LAB_Y_CE6)
  n ∈ {0,2,4,...,30}                            (even N values)
  mask = i ⊕ 0xABCD                             (distinguishable bit pattern)

Total valid tuple space: 4 × 18 × 16 = 1,152.  We use the first 256 in
row-major (x_idx, y_idx, n_idx) order so the records exactly match
LutCodec's flat indexing and lc_init will whitelist all of them.

Output: edits.bin with 16-byte header + 256 × 8-byte records = 2,064 bytes.
Format mirrors sw/stage2_loader/main.c struct edits_hdr / struct edit_rec
plus the CRC-32/ISO-HDLC computed over [version | n_records | records].
"""

import binascii
import struct
import sys

PIN_X = [10, 16, 22, 28]
LAB_Y = [2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 18, 19, 21]
N_VALUES = list(range(0, 32, 2))  # 0,2,...,30

EDITS_MAGIC = 0x54494445   # little-endian on disk = 'E','D','I','T'
EDITS_VERSION = 1
N_RECORDS = 256


def main(out_path: str) -> None:
    records = []
    idx = 0
    for x in PIN_X:
        for y in LAB_Y:
            for n in N_VALUES:
                if idx >= N_RECORDS:
                    break
                mask = (idx ^ 0xABCD) & 0xFFFF
                records.append((x, y, n, mask))
                idx += 1
            if idx >= N_RECORDS:
                break
        if idx >= N_RECORDS:
            break

    assert len(records) == N_RECORDS, f"got {len(records)} records, expected {N_RECORDS}"

    # Pack records: each is 4 × uint16 little-endian
    records_bytes = b"".join(struct.pack("<HHHH", x, y, n, m) for x, y, n, m in records)

    # CRC payload is [version | n_records] + [records] (exclude magic + crc field itself)
    crc_payload = struct.pack("<II", EDITS_VERSION, N_RECORDS) + records_bytes
    crc = binascii.crc32(crc_payload) & 0xFFFFFFFF

    # Full file: magic | version | n_records | crc | records
    out = struct.pack("<IIII", EDITS_MAGIC, EDITS_VERSION, N_RECORDS, crc) + records_bytes

    with open(out_path, "wb") as f:
        f.write(out)

    print(f"[gen_edits_256] wrote {out_path}")
    print(f"  size            : {len(out)} B (= 16 hdr + {N_RECORDS} * 8)")
    print(f"  magic           : 0x{EDITS_MAGIC:08x}")
    print(f"  version         : {EDITS_VERSION}")
    print(f"  n_records       : {N_RECORDS}")
    print(f"  crc32           : 0x{crc:08x}")
    print(f"  first record    : x={records[0][0]} y={records[0][1]} n={records[0][2]} mask=0x{records[0][3]:04x}")
    print(f"  last record     : x={records[-1][0]} y={records[-1][1]} n={records[-1][2]} mask=0x{records[-1][3]:04x}")


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "edits256.bin"
    main(out)
