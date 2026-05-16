#!/usr/bin/env python3
"""
test_lutcodec_c.py — Phase 7 round-trip gate.

Cross-compiles sw/stage2_loader/{lutcodec,lutcodec_data,crc16}.c for
host x86_64, loads via ctypes, and asserts byte-identity vs the
Python LutCodec reference under three regimes:

  RANDOM (--n N, default 100):
    Random (x,y,n,mask) over the pin-friendly subset.  One edit per
    iteration; C lut_apply_with_canon vs Python LutCodec.write_tt
    + patch_rbf_crc.

  EDGE:
    Explicit corner cases that random sampling underweights —
      * mask ∈ {0x0000, 0xFFFF} for each (x,y,n=0) corner
      * slot-1 wrap boundary: y=3 with n∈{12,14,...,30} (addr_adj=206)
      * other slot-1 wrap: y∈{6,9,12,18,21} with high-N (addr_adj=207)

  COMPOSE:
    Apply 8 distinct edits to the same RBF (C and Python), then patch
    CRC.  Catches dirty-frame bitmap bugs and edit-order independence.

Run:
  EP4CE6_REPO=/home/test/EP4CE6 python3 host/test_lutcodec_c.py
  EP4CE6_REPO=/home/test/EP4CE6 python3 host/test_lutcodec_c.py --n 200
  EP4CE6_REPO=/home/test/EP4CE6 python3 host/test_lutcodec_c.py --skip-random
"""
import argparse
import ctypes
import os
import random
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EP4CE6 = os.environ.get("EP4CE6_REPO", "/home/test/EP4CE6")
PIN_X = [10, 16, 22, 28]
LAB_Y_CE6 = [2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 18, 19, 21]
N_VALUES = list(range(0, 32, 2))
RBF_SIZE = 368011


def build_so(workdir):
    """Compile lutcodec.c + lutcodec_data.c + crc16.c into a shared library."""
    src_dir = os.path.join(REPO, "sw", "stage2_loader")
    subprocess.run(
        [sys.executable, os.path.join(REPO, "host", "gen_lutcodec_data.py"),
         "--ep4ce6", EP4CE6],
        check=True,
    )
    so_path = os.path.join(workdir, "lutcodec.so")
    subprocess.run(
        [
            "gcc", "-O2", "-fPIC", "-shared", "-Wall",
            "-I", src_dir,
            os.path.join(src_dir, "lutcodec.c"),
            os.path.join(src_dir, "lutcodec_data.c"),
            os.path.join(src_dir, "crc16.c"),
            "-o", so_path,
        ],
        check=True,
    )
    return so_path


class LutCodecT(ctypes.Structure):
    _fields_ = [
        ("base_addr", ctypes.c_uint32),
        ("sigma",     ctypes.c_uint8 * 4),
        ("bp",        ctypes.c_uint8),
        ("k_odd",     ctypes.c_uint8),
        ("x",         ctypes.c_uint16),
        ("y",         ctypes.c_uint16),
        ("n",         ctypes.c_uint16),
    ]


def bind(lib):
    lib.lc_init.argtypes = [ctypes.POINTER(LutCodecT),
                            ctypes.c_uint16, ctypes.c_uint16, ctypes.c_uint16]
    lib.lc_init.restype = ctypes.c_int
    lib.lut_apply_mask.argtypes = [ctypes.POINTER(ctypes.c_uint8),
                                   ctypes.POINTER(LutCodecT),
                                   ctypes.c_uint16,
                                   ctypes.POINTER(ctypes.c_uint8)]
    lib.lut_apply_mask.restype = None
    lib.lut_apply_with_canon.argtypes = [
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_uint16, ctypes.c_uint16, ctypes.c_uint16,
        ctypes.c_uint16,
        ctypes.POINTER(ctypes.c_uint8),
    ]
    lib.lut_apply_with_canon.restype = ctypes.c_int
    lib.lc_patch_rbf_crc.argtypes = [ctypes.POINTER(ctypes.c_uint8)]
    lib.lc_patch_rbf_crc.restype = None


def apply_one_py(LutCodec, patch_rbf_crc, baseline, x, y, n, mask):
    return patch_rbf_crc(LutCodec.from_cram_model(x, y, n).write_tt(baseline, mask))


def apply_one_c(lib, baseline, x, y, n, mask):
    c_buf = (ctypes.c_uint8 * RBF_SIZE).from_buffer_copy(baseline)
    st = lib.lut_apply_with_canon(c_buf, x, y, n, mask, None)
    if st != 0:
        return None, st
    lib.lc_patch_rbf_crc(c_buf)
    return bytes(c_buf), 0


def diff_loc(a, b):
    for j in range(min(len(a), len(b))):
        if a[j] != b[j]:
            return j
    return -1


def random_regime(lib, LutCodec, patch_rbf_crc, baseline, n_tuples, seed):
    rng = random.Random(seed)
    passed = 0; failed = []
    for i in range(n_tuples):
        x = rng.choice(PIN_X)
        y = rng.choice(LAB_Y_CE6)
        n = rng.choice(N_VALUES)
        mask = rng.randint(0, 0xFFFF)
        py = apply_one_py(LutCodec, patch_rbf_crc, baseline, x, y, n, mask)
        c, st = apply_one_c(lib, baseline, x, y, n, mask)
        if st != 0:
            failed.append((i, x, y, n, mask, f"lut_apply_with_canon={st}"))
            continue
        if c == py:
            passed += 1
        else:
            j = diff_loc(c, py)
            failed.append((i, x, y, n, mask,
                           f"first diff @ {j}: C=0x{c[j]:02x} P=0x{py[j]:02x}"))
    return passed, failed


def edge_cases():
    """Hand-picked tuples that random sampling underweights."""
    cases = []
    # All-zero and all-one masks for the y=2, n=0 corner of each pin-friendly X.
    for x in PIN_X:
        for mask in (0x0000, 0xFFFF):
            cases.append((x, 2, 0, mask))
    # Slot-1 wrap at y=3 (group=0): wrap fires when 24 + cram_n_delta(n) <= 0.
    # cram_n_delta(12)=-24, so n>=12 wraps.  Cover n=12 and a high n.
    for n in (12, 14, 22, 30):
        cases.append((10, 3, n, 0x1234))
        cases.append((28, 3, n, 0xCAFE))
    # Other slot-1 wrap: y∈{6,9,12,18,21} with 24+group*3+nd<0.
    # For y=6 (group=1), needs nd<-27 → n large enough (cram_n_delta(30)=-46).
    for y in (6, 9, 12, 18, 21):
        cases.append((16, y, 30, 0xABCD))
    # Sparse and dense masks at mid-table position.
    for mask in (0x0001, 0x8000, 0x0101, 0x5555, 0xAAAA):
        cases.append((22, 10, 16, mask))
    return cases


def edge_regime(lib, LutCodec, patch_rbf_crc, baseline):
    passed = 0; failed = []
    for i, (x, y, n, mask) in enumerate(edge_cases()):
        py = apply_one_py(LutCodec, patch_rbf_crc, baseline, x, y, n, mask)
        c, st = apply_one_c(lib, baseline, x, y, n, mask)
        if st != 0:
            failed.append((i, x, y, n, mask, f"lut_apply_with_canon={st}"))
            continue
        if c == py:
            passed += 1
        else:
            j = diff_loc(c, py)
            failed.append((i, x, y, n, mask,
                           f"first diff @ {j}: C=0x{c[j]:02x} P=0x{py[j]:02x}"))
    return passed, failed


def compose_regime(lib, LutCodec, patch_rbf_crc, baseline, seed):
    """Apply 8 distinct edits in one buffer (C and Python) then CRC."""
    rng = random.Random(seed)
    edits = []
    seen = set()
    while len(edits) < 8:
        x = rng.choice(PIN_X); y = rng.choice(LAB_Y_CE6); n = rng.choice(N_VALUES)
        if (x, y, n) in seen: continue
        seen.add((x, y, n))
        edits.append((x, y, n, rng.randint(0, 0xFFFF)))

    # Python: chain write_tt edits then single CRC patch.
    py = bytes(baseline)
    for x, y, n, mask in edits:
        py = LutCodec.from_cram_model(x, y, n).write_tt(py, mask)
    py = patch_rbf_crc(py)

    # C: apply via lut_apply_with_canon (each call lc_init + XOR + dirty
    # bookkeeping) using the dirty bitmap, then lc_patch_rbf_crc_frames.
    c_buf = (ctypes.c_uint8 * RBF_SIZE).from_buffer_copy(baseline)
    DIRTY = ((1727 + 7) // 8)
    dirty = (ctypes.c_uint8 * DIRTY)()
    for x, y, n, mask in edits:
        st = lib.lut_apply_with_canon(c_buf, x, y, n, mask, dirty)
        if st != 0:
            return 0, [(0, x, y, n, mask,
                        f"compose: lut_apply_with_canon={st}")]
    # Use the dirty-frame variant to also exercise that code path.
    lib.lc_patch_rbf_crc_frames = lib.lc_patch_rbf_crc_frames
    lib.lc_patch_rbf_crc_frames.argtypes = [ctypes.POINTER(ctypes.c_uint8),
                                            ctypes.POINTER(ctypes.c_uint8)]
    lib.lc_patch_rbf_crc_frames.restype = None
    lib.lc_patch_rbf_crc_frames(c_buf, dirty)
    c = bytes(c_buf)
    if c == py:
        return 1, []
    j = diff_loc(c, py)
    return 0, [(0, 0, 0, 0, 0,
                f"compose 8 edits: first diff @ {j}: "
                f"C=0x{c[j]:02x} P=0x{py[j]:02x}")]


def report(name, passed, total, failed):
    print(f"  {name:9s} {passed}/{total} byte-identical")
    if failed:
        for f in failed[:5]:
            print(f"    i={f[0]} (x={f[1]},y={f[2]},n={f[3]}) "
                  f"mask=0x{f[4]:04x} — {f[5]}")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--n", type=int, default=100,
                    help="number of random tuples (default 100)")
    ap.add_argument("--seed", type=int, default=20260516)
    ap.add_argument("--skip-random", action="store_true")
    ap.add_argument("--skip-edge", action="store_true")
    ap.add_argument("--skip-compose", action="store_true")
    args = ap.parse_args()

    sys.path.insert(0, os.path.join(EP4CE6, "fuzz"))
    from bitstream import LutCodec, patch_rbf_crc  # noqa: E402

    with tempfile.TemporaryDirectory(prefix="lutcodec_test_") as workdir:
        so_path = build_so(workdir)
        lib = ctypes.CDLL(so_path)
        bind(lib)

        rng = random.Random(args.seed)
        # Pre-patch CRC of the fake baseline so the dirty-frame variant
        # (which only rewrites touched frames) and the full patch_rbf_crc
        # (which rewrites all 1727) yield byte-identical output when the
        # set of touched frames is a subset of all CRAM frames.  Real
        # Quartus RBFs already satisfy this; the random baseline doesn't,
        # so patch it once here.
        baseline = bytes(rng.randint(0, 255) for _ in range(RBF_SIZE))
        baseline = patch_rbf_crc(baseline)

        any_failed = False
        if not args.skip_random:
            p, f = random_regime(lib, LutCodec, patch_rbf_crc, baseline,
                                 args.n, args.seed)
            report("RANDOM", p, args.n, f)
            any_failed |= bool(f)
        if not args.skip_edge:
            cases = edge_cases()
            p, f = edge_regime(lib, LutCodec, patch_rbf_crc, baseline)
            report("EDGE", p, len(cases), f)
            any_failed |= bool(f)
        if not args.skip_compose:
            p, f = compose_regime(lib, LutCodec, patch_rbf_crc, baseline,
                                  args.seed + 1)
            report("COMPOSE", p, 1, f)
            any_failed |= bool(f)

    if any_failed:
        sys.exit(1)
    print("OK — C codec matches Python LutCodec byte-for-byte.")


if __name__ == "__main__":
    main()
