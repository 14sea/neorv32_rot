#!/usr/bin/env python3
"""
rot_tamper.py — Tamper test for the Phase 4 RoT enforcement.

Overwrites one sector of a single SD slot with a bit-flipped copy of
the local file, WITHOUT updating the LBA-0 header hash. Next boot_sd
run should trigger stage2's [MISMATCH] halt on the tampered slot.

Default target: DTB slot (smallest, rewrites in a fraction of a second).
Use --slot image|dtb|initrd to pick another. Re-run sd_pack.py to
restore a clean blob.
"""
import argparse, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sd_layout as L
from sd_proto import get_session, multi_seg_write, BAUD_CANDIDATES

SLOTS = {
    "image":  ("Image",                 L.IMG_LBA, L.IMG_MAX_SEC),
    "dtb":    ("neorv32_ax301.dtb",     L.DTB_LBA, L.DTB_MAX_SEC),
    "initrd": ("neo_initramfs.cpio.gz", L.IRD_LBA, L.IRD_MAX_SEC),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--slot", choices=SLOTS.keys(), default="dtb")
    ap.add_argument("--offset", type=lambda s: int(s, 0), default=16,
                    help="byte offset in the file to flip (default 16)")
    ap.add_argument("--skip-program", action="store_true")
    ap.add_argument("--baud", type=int, default=BAUD_CANDIDATES[0])
    ap.add_argument("--persistent", action="store_true")
    ap.add_argument("--locked", action="store_true",
                    help="BOOT_MODE_SELECT=2 build (stage2 baked into bitstream)")
    args = ap.parse_args()

    base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    stage2 = os.path.join(base, "output", "stage2_loader.bin")

    fname, lba, cap = SLOTS[args.slot]
    path = os.path.join(base, "output", fname)
    with open(path, "rb") as f:
        data = bytearray(f.read())
    if args.offset >= len(data):
        print(f"[!] offset {args.offset} beyond file size {len(data)}")
        sys.exit(1)
    before = data[args.offset]
    data[args.offset] ^= 0xFF
    print(f"[*] Flipping {args.slot}[{args.offset}]: "
          f"0x{before:02x} -> 0x{data[args.offset]:02x}")

    padded = L.pad_sector(bytes(data))
    used_sec = len(padded) // L.SECTOR
    if used_sec > cap:
        print(f"[!] {args.slot} overflows slot ({used_sec} > {cap})")
        sys.exit(1)

    ser = get_session(base, args.port, stage2,
                      skip_program=args.skip_program,
                      target_baud=args.baud,
                      persistent=args.persistent,
                      locked=args.locked)
    # Only rewrite the slot, LEAVE THE HEADER ALONE so the on-card hash
    # still reflects the pristine file.
    multi_seg_write(ser, [(lba, padded)])
    ser.close()
    print(f"=== TAMPER WRITTEN to {args.slot} slot @ LBA {lba} ===")
    print("Next boot_sd should print [MISMATCH] on this slot and halt.")
    print("Run host/sd_pack.py to restore a clean blob.")


if __name__ == "__main__":
    main()
