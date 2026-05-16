#!/usr/bin/env python3
"""
sd_layout.py — Shared SD blob layout constants for sd_pack.py and
sd_update.py. DO NOT change these without bumping LAYOUT_VERSION and
reflashing the full blob with sd_pack.py first.

Layout (512-byte sectors):
  LBA 0            : header (magic + sizes + LBAs + layout_version + hashes)
  LBA 1..4000      : Image    reserved slot (2 MB max)
  LBA 4001..4008   : DTB      reserved slot (4 KB max)
  LBA 4009..8008   : initrd   reserved slot (2 MB max)
  LBA 8009..8728   : TPU.rbf  reserved slot (368,640 B = 720 sectors max,
                     one EP4CE6 RBF) [layout v3+]
  LBA 8729..8792   : edits.bin reserved slot (32,768 B = 64 sectors max,
                     mode 'g' edit list)         [layout v4+]

Fixed LBAs mean `sd_update.py` can rewrite just the initrd slot (and
the header) without shifting anything when the kernel grows.  The
TPU.rbf slot is read-only from stage2's perspective: stage2 hashes
the bytes against `rot_golden_tpu_bitstream` baked into bitstream
.rodata before staging into EPCS for ALTREMOTE_UPDATE.  The edits.bin
slot is mode-'g'-only (Phase 8) and integrity-gated on-chip via a
CRC-32/ISO-HDLC header (NOT a baked-golden hash — the edit list is
design-time-unknown by definition).

Header byte layout (LBA 0):
  [0..8)    magic "NEOLNX\\0\\0"
  [8..56)   12 × u32 (image_sz, dtb_sz, initrd_sz, img_lba, dtb_lba,
            ird_lba, layout_version, img_max_sec, dtb_max_sec,
            ird_max_sec, tpu_lba, tpu_sz)        [v3 adds tpu_lba+sz]
  [56..64)  edits_lba, edits_sz                   [v4 — was reserved in v3]
  [64..96)  IMAGE  sha256 (8 × u32 LE, numerically matches wb_sha256 H0..H7)
  [96..128) DTB    sha256
  [128..160) INITRD sha256
  [160..192) TPU.rbf sha256                       [v3+; informational —
            stage2 ignores on-card hash and trusts only the BAKED golden]
  [192..512) zero pad
  (edits.bin has NO on-card sha256 slot — its integrity is the
  internal CRC-32 header, validated at mode 'g' entry.)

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
LAYOUT_VERSION = 4          # v4 adds edits.bin slot for mode 'g' (Phase 8)

HASH_OFF      = 64          # sector offset of first hash word
HASH_LEN      = 32          # 8 × u32
HASH_IMG_OFF  = HASH_OFF + 0 * HASH_LEN
HASH_DTB_OFF  = HASH_OFF + 1 * HASH_LEN
HASH_IRD_OFF  = HASH_OFF + 2 * HASH_LEN
HASH_TPU_OFF  = HASH_OFF + 3 * HASH_LEN     # v3+: TPU.rbf hash (informational)

HDR_LBA       = 0

IMG_LBA       = 1
IMG_MAX_SEC   = 4000     # 2 MB

DTB_LBA       = IMG_LBA + IMG_MAX_SEC       # 4001
DTB_MAX_SEC   = 8        # 4 KB

IRD_LBA       = DTB_LBA + DTB_MAX_SEC       # 4009
IRD_MAX_SEC   = 4000     # 2 MB

TPU_LBA       = IRD_LBA + IRD_MAX_SEC       # 8009
TPU_MAX_SEC   = 720      # 368,640 B — one EP4CE6 RBF (368,011 B)

EDITS_LBA     = TPU_LBA + TPU_MAX_SEC       # 8729
EDITS_MAX_SEC = 64       # 32,768 B — plan §Phase 8 says 4–32 KB typical

END_LBA       = EDITS_LBA + EDITS_MAX_SEC   # 8793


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
                 initrd_hash: bytes = b"\x00" * 32,
                 tpu_sz: int = 0,
                 tpu_hash: bytes = b"\x00" * 32,
                 edits_sz: int = 0) -> bytes:
    """Build the 512-byte LBA-0 header sector. Hashes must each be 32 B,
    already encoded via `sha256_for_card()` (or any 32 B blob).

    tpu_sz=0 omits TPU from the layout (legacy 3-payload SD card with v3
    header still has a TPU slot reserved on disk but unused). When
    nonzero, the caller must also supply tpu_hash.

    edits_sz=0 omits the mode-'g' edit list; stage2 mode 'g' will refuse
    to run with edits_sz=0 (`[!] header edits_sz=0`).  No edits_hash is
    stored on-card — integrity is the internal CRC-32 in edits.bin."""
    for name, h in (("image", image_hash), ("dtb", dtb_hash),
                    ("initrd", initrd_hash), ("tpu", tpu_hash)):
        if len(h) != HASH_LEN:
            raise ValueError(f"{name}_hash must be {HASH_LEN} B, got {len(h)}")
    hdr = MAGIC + struct.pack(
        "<IIIIIIIIIIIIII",
        image_sz, dtb_sz, initrd_sz,
        IMG_LBA, DTB_LBA, IRD_LBA,
        LAYOUT_VERSION,
        IMG_MAX_SEC, DTB_MAX_SEC, IRD_MAX_SEC,
        TPU_LBA, tpu_sz,
        EDITS_LBA, edits_sz,
    )
    # struct.pack above is exactly 14×u32 = 56 B → ends at offset 64.
    # If a future field needs zero-pad up to HASH_OFF, restore the pad.
    assert len(hdr) == HASH_OFF, (
        f"header pre-hash length {len(hdr)} != HASH_OFF {HASH_OFF}")
    hdr += image_hash + dtb_hash + initrd_hash + tpu_hash
    return pad_sector(hdr)


def parse_header(buf: bytes) -> dict:
    """Parse a 512-byte header sector. Raises ValueError if malformed."""
    if len(buf) < SECTOR:
        raise ValueError(f"header too short: {len(buf)}")
    if buf[:8] != MAGIC:
        raise ValueError(f"bad magic: {buf[:8]!r}")
    # v3 packs 12 u32; v2 packed 10. Detect by reading first 10 + version,
    # then optionally read the trailing 2 (tpu_lba, tpu_sz).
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
    if out["layout_version"] >= 3:
        tpu_lba, tpu_sz = struct.unpack("<II", buf[48:56])
        out["tpu_lba"] = tpu_lba
        out["tpu_sz"]  = tpu_sz
    if out["layout_version"] >= 4:
        edits_lba, edits_sz = struct.unpack("<II", buf[56:64])
        out["edits_lba"] = edits_lba
        out["edits_sz"]  = edits_sz
    # Hash slots only present in layout_version >= 2
    if out["layout_version"] >= 2 and len(buf) >= HASH_OFF + 3 * HASH_LEN:
        out["image_hash"]  = bytes(buf[HASH_IMG_OFF:HASH_IMG_OFF + HASH_LEN])
        out["dtb_hash"]    = bytes(buf[HASH_DTB_OFF:HASH_DTB_OFF + HASH_LEN])
        out["initrd_hash"] = bytes(buf[HASH_IRD_OFF:HASH_IRD_OFF + HASH_LEN])
    if out["layout_version"] >= 3 and len(buf) >= HASH_TPU_OFF + HASH_LEN:
        out["tpu_hash"] = bytes(buf[HASH_TPU_OFF:HASH_TPU_OFF + HASH_LEN])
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
        "tpu_lba":        TPU_LBA,
        "edits_lba":      EDITS_LBA,
    }
    for k, v in expected.items():
        if h[k] != v:
            raise ValueError(
                f"{k} mismatch: card={h[k]} expected={v}. "
                f"Run sd_pack.py first.")
