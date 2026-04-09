#!/usr/bin/env python3
"""
sd_layout.py — Shared SD blob layout constants for sd_pack.py and
sd_update.py. DO NOT change these without bumping LAYOUT_VERSION and
reflashing the full blob with sd_pack.py first.

Layout (512-byte sectors):
  LBA 0            : header (magic + sizes + LBAs + layout_version + hashes)
  LBA 1..4000      : Image  reserved slot (2 MB max)
  LBA 4001..4008   : DTB    reserved slot (4 KB max)
  LBA 4009..8008   : initrd reserved slot (2 MB max)

Fixed LBAs mean `sd_update.py` can rewrite just the initrd slot (and
the header) without shifting anything when the kernel grows.

Header byte layout (LBA 0):
  [0..8)    magic "NEOLNX\\0\\0"
  [8..48)   10 × u32 (image_sz, dtb_sz, initrd_sz, img_lba, dtb_lba,
            ird_lba, layout_version, img_max_sec, dtb_max_sec, ird_max_sec)
  [48..64)  reserved (zero)
  [64..96)  IMAGE  sha256 (8 × u32 LE, numerically matches wb_sha256 H0..H7)
  [96..128) DTB    sha256
  [128..160) INITRD sha256
  [160..512) zero pad

Hash encoding: hashlib.sha256(data).digest() is a 32-byte big-endian
stream (H0 high byte first). `wb_sha256` exposes H0..H7 as 8 × u32 the
kernel reads as native little-endian. To make stage2's u32 compare
trivial, we byte-reverse each 4-byte group before embedding so that
the on-disk bytes, when read little-endian, equal H0..H7 numerically.
"""
import hashlib
import struct

SECTOR        = 512
MAGIC         = b"NEOLNX\x00\x00"
LAYOUT_VERSION = 2          # bumped for hash fields

HASH_OFF      = 64          # sector offset of first hash word
HASH_LEN      = 32          # 8 × u32
HASH_IMG_OFF  = HASH_OFF + 0 * HASH_LEN
HASH_DTB_OFF  = HASH_OFF + 1 * HASH_LEN
HASH_IRD_OFF  = HASH_OFF + 2 * HASH_LEN

HDR_LBA       = 0

IMG_LBA       = 1
IMG_MAX_SEC   = 4000     # 2 MB

DTB_LBA       = IMG_LBA + IMG_MAX_SEC       # 4001
DTB_MAX_SEC   = 8        # 4 KB

IRD_LBA       = DTB_LBA + DTB_MAX_SEC       # 4009
IRD_MAX_SEC   = 4000     # 2 MB

END_LBA       = IRD_LBA + IRD_MAX_SEC       # 8009


def pad_sector(b: bytes) -> bytes:
    r = len(b) % SECTOR
    return b + b"\x00" * ((SECTOR - r) if r else 0)


def sha256_for_card(data: bytes) -> bytes:
    """Return the 32-byte on-card encoding of sha256(data): each H word
    stored little-endian so stage2's `uint32_t *` read equals wb_sha256
    H0..H7 numerically. This is the byte-reverse of hashlib.digest()."""
    digest = hashlib.sha256(data).digest()
    words_be = struct.unpack(">8I", digest)
    return struct.pack("<8I", *words_be)


def build_header(image_sz: int, dtb_sz: int, initrd_sz: int,
                 image_hash: bytes = b"\x00" * 32,
                 dtb_hash:   bytes = b"\x00" * 32,
                 initrd_hash: bytes = b"\x00" * 32) -> bytes:
    """Build the 512-byte LBA-0 header sector. Hashes must each be 32 B,
    already encoded via `sha256_for_card()` (or any 32 B blob)."""
    for name, h in (("image", image_hash), ("dtb", dtb_hash),
                    ("initrd", initrd_hash)):
        if len(h) != HASH_LEN:
            raise ValueError(f"{name}_hash must be {HASH_LEN} B, got {len(h)}")
    hdr = MAGIC + struct.pack(
        "<IIIIIIIIII",
        image_sz, dtb_sz, initrd_sz,
        IMG_LBA, DTB_LBA, IRD_LBA,
        LAYOUT_VERSION,
        IMG_MAX_SEC, DTB_MAX_SEC, IRD_MAX_SEC,
    )
    # Pad to HASH_OFF with zeros, then append the three hash slots
    hdr += b"\x00" * (HASH_OFF - len(hdr))
    hdr += image_hash + dtb_hash + initrd_hash
    return pad_sector(hdr)


def parse_header(buf: bytes) -> dict:
    """Parse a 512-byte header sector. Raises ValueError if malformed."""
    if len(buf) < SECTOR:
        raise ValueError(f"header too short: {len(buf)}")
    if buf[:8] != MAGIC:
        raise ValueError(f"bad magic: {buf[:8]!r}")
    fields = struct.unpack("<IIIIIIIIII", buf[8:8 + 40])
    out = {
        "image_sz":     fields[0],
        "dtb_sz":       fields[1],
        "initrd_sz":    fields[2],
        "image_lba":    fields[3],
        "dtb_lba":      fields[4],
        "initrd_lba":   fields[5],
        "layout_version": fields[6],
        "image_max_sec":  fields[7],
        "dtb_max_sec":    fields[8],
        "initrd_max_sec": fields[9],
    }
    # Hash slots only present in layout_version >= 2
    if out["layout_version"] >= 2 and len(buf) >= HASH_OFF + 3 * HASH_LEN:
        out["image_hash"]  = bytes(buf[HASH_IMG_OFF:HASH_IMG_OFF + HASH_LEN])
        out["dtb_hash"]    = bytes(buf[HASH_DTB_OFF:HASH_DTB_OFF + HASH_LEN])
        out["initrd_hash"] = bytes(buf[HASH_IRD_OFF:HASH_IRD_OFF + HASH_LEN])
    return out


def verify_layout(h: dict) -> None:
    """Assert the header matches the current layout constants. Raise
    ValueError with a user-friendly message if not."""
    if h["layout_version"] != LAYOUT_VERSION:
        raise ValueError(
            f"layout_version mismatch: card={h['layout_version']} "
            f"expected={LAYOUT_VERSION}. Run sd_pack.py first.")
    expected = {
        "image_lba":      IMG_LBA,
        "dtb_lba":        DTB_LBA,
        "initrd_lba":     IRD_LBA,
        "image_max_sec":  IMG_MAX_SEC,
        "dtb_max_sec":    DTB_MAX_SEC,
        "initrd_max_sec": IRD_MAX_SEC,
    }
    for k, v in expected.items():
        if h[k] != v:
            raise ValueError(
                f"{k} mismatch: card={h[k]} expected={v}. "
                f"Run sd_pack.py first.")
