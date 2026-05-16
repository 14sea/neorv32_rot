#!/usr/bin/env python3
"""
sd_pack.py — Pack Linux Image+DTB+initramfs into a fixed-slot SD blob
and write it via stage2's multi-segment write mode 'W'.

Layout (see sd_layout.py):
  LBA 0            : header (magic + sizes + LBAs + layout_version)
  LBA 1..4000      : Image  reserved slot
  LBA 4001..4008   : DTB    reserved slot
  LBA 4009..8008   : initrd reserved slot

Fixed LBAs let sd_update.py later rewrite just the initrd slot without
disturbing the kernel, even after Image changes size.
"""
import argparse, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sd_layout as L
from sd_proto import get_session, multi_seg_write, BAUD_CANDIDATES


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--kernel", default=None)
    ap.add_argument("--dtb", default=None)
    ap.add_argument("--initrd", default=None)
    ap.add_argument("--tpu-rbf", default=None,
                    help="Path to neorv32_tpu.rbf to embed at LBA 8009 "
                         "for stage2 mode 't' (TPU bitstream verify + "
                         "EPCS staging). Default: output/tpu.rbf if "
                         "present, otherwise omit TPU slot.")
    ap.add_argument("--edits", default=None,
                    help="Path to edits.bin (built by host/gen_edits.py) "
                         "to embed at the layout-v4 edits slot for "
                         "stage2 mode 'g' (Phase 8 LUT mask editor). "
                         "Default: output/edits.bin if present, otherwise "
                         "omit edits slot (mode 'g' will refuse).")
    ap.add_argument("--skip-program", action="store_true")
    ap.add_argument("--baud", type=int, default=BAUD_CANDIDATES[0],
                    help=f"target UART baud (default {BAUD_CANDIDATES[0]})")
    ap.add_argument("--persistent", action="store_true",
                    help="attach to already-running stage2 (skip program/upload)")
    ap.add_argument("--locked", action="store_true",
                    help="BOOT_MODE_SELECT=2 build: stage2 is in bitstream, "
                         "skip bootloader handshake + stage2 upload")
    args = ap.parse_args()

    base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    stage2 = os.path.join(base, "output", "stage2_loader.bin")
    kernel = args.kernel or os.path.join(base, "output", "Image")
    dtb    = args.dtb    or os.path.join(base, "output", "neorv32_ax301.dtb")
    initrd = args.initrd or os.path.join(base, "output", "neo_initramfs.cpio.gz")
    tpu_rbf = args.tpu_rbf
    if tpu_rbf is None:
        candidate = os.path.join(base, "output", "tpu.rbf")
        if os.path.exists(candidate):
            tpu_rbf = candidate
    edits_p = args.edits
    if edits_p is None:
        candidate = os.path.join(base, "output", "edits.bin")
        if os.path.exists(candidate):
            edits_p = candidate

    with open(kernel, "rb") as f: image_d = f.read()
    with open(dtb,    "rb") as f: dtb_d = f.read()
    with open(initrd, "rb") as f: ird_d = f.read()
    if tpu_rbf:
        with open(tpu_rbf, "rb") as f: tpu_d = f.read()
    else:
        tpu_d = b""
    if edits_p:
        with open(edits_p, "rb") as f: edits_d = f.read()
    else:
        edits_d = b""

    img_pad = L.pad_sector(image_d)
    dtb_pad = L.pad_sector(dtb_d)
    ird_pad = L.pad_sector(ird_d)
    tpu_pad = L.pad_sector(tpu_d) if tpu_d else b""
    edits_pad = L.pad_sector(edits_d) if edits_d else b""

    # Slot size checks (don't silently overflow the next slot!)
    checks = [
        ("Image",  len(img_pad) // L.SECTOR, L.IMG_MAX_SEC),
        ("DTB",    len(dtb_pad) // L.SECTOR, L.DTB_MAX_SEC),
        ("initrd", len(ird_pad) // L.SECTOR, L.IRD_MAX_SEC),
    ]
    if tpu_d:
        checks.append(("TPU",  len(tpu_pad) // L.SECTOR, L.TPU_MAX_SEC))
    if edits_d:
        checks.append(("edits", len(edits_pad) // L.SECTOR, L.EDITS_MAX_SEC))
    print(f"[0] Image {len(image_d):,}B  DTB {len(dtb_d):,}B  "
          f"initrd {len(ird_d):,}B"
          + (f"  TPU.rbf {len(tpu_d):,}B" if tpu_d else "  TPU=omitted")
          + (f"  edits.bin {len(edits_d):,}B" if edits_d else "  edits=omitted"))
    for name, used, cap in checks:
        print(f"[0] {name:6s}: {used}/{cap} sectors "
              f"({100*used/cap:.1f}% of slot)")
        if used > cap:
            print(f"[!] {name} overflows its {cap}-sector slot. "
                  f"Bump {name.upper()}_MAX_SEC in sd_layout.py and "
                  f"rebuild stage2 layout.")
            sys.exit(1)

    img_h = L.sha256_for_card(image_d)
    dtb_h = L.sha256_for_card(dtb_d)
    ird_h = L.sha256_for_card(ird_d)
    tpu_h = L.sha256_for_card(tpu_d) if tpu_d else b"\x00" * 32
    # Echo hashes in the same format stage2 prints, for easy diff
    def _fmt(h):
        import struct as _s
        return " ".join(f"0x{w:08x}" for w in _s.unpack("<8I", h))
    print(f"[0] IMAGE  sha256={_fmt(img_h)}")
    print(f"[0] DTB    sha256={_fmt(dtb_h)}")
    print(f"[0] INITRD sha256={_fmt(ird_h)}")
    if tpu_d:
        print(f"[0] TPU    sha256={_fmt(tpu_h)}")

    header = L.build_header(len(image_d), len(dtb_d), len(ird_d),
                            img_h, dtb_h, ird_h,
                            tpu_sz=len(tpu_d), tpu_hash=tpu_h,
                            edits_sz=len(edits_d))

    segments = [
        (L.HDR_LBA, header),
        (L.IMG_LBA, img_pad),
        (L.DTB_LBA, dtb_pad),
        (L.IRD_LBA, ird_pad),
    ]
    if tpu_d:
        segments.append((L.TPU_LBA, tpu_pad))
    if edits_d:
        segments.append((L.EDITS_LBA, edits_pad))
    total_sec = sum(len(d) // L.SECTOR for _, d in segments)
    eta = total_sec * 512 * 10 / 115200
    print(f"[0] Total {total_sec} sectors, UART eta ~{eta:.0f}s")

    ser = get_session(base, args.port, stage2,
                      skip_program=args.skip_program,
                      target_baud=args.baud,
                      persistent=args.persistent,
                      locked=args.locked)

    multi_seg_write(ser, segments)
    ser.close()
    print("=== PACK + WRITE OK ===")


if __name__ == "__main__":
    main()
