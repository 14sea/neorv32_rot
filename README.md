# NEORV32 Hardware Root of Trust PoC

> This repo is a **hardware Root of Trust fork** of
> [`see_neorv32_run_linux`](https://github.com/14sea/see_neorv32_run_linux)
> — the sibling project that first booted nommu Linux on a NEORV32 soft-core.
> It reuses the same Linux-boot stack and adds a SHA-256 Wishbone peripheral,
> a measured-boot stage2, and bitstream-anchored golden hashes (Phase A CRTM).
> Build flow and known pitfalls live in [`CLAUDE.md`](CLAUDE.md); this file
> is the threat model.

中文版：[`README_zh.md`](README_zh.md)

---

## Threat Model — Scope

The measured-boot RoT layered on top of the NEORV32 Linux SD-boot path
in this repo (`sw/stage2_loader/`, `rtl/wb_sha256.v`, `host/sd_*.py`).

The goal is an *immutable*, physically-anchored CRTM (Core Root of Trust
for Measurement) suitable for an "industrial security gateway / cold
wallet" posture: any change to the boot payload must be **expensive and
physically observable** (JTAG reflash of a new bitstream).

## Trust chain (Phase-A, current)

```
  FPGA bitstream (.rbf on SPI flash, JTAG-protected)
        │       contains:
        │         - NEORV32 core + wb_sha256 peripheral
        │         - stage2 loader .text      (IMEM_INIT_FILE)
        │         - rot_golden_{image,dtb,initrd}[8]  (stage2 .rodata)
        ▼
  BOOT_MODE_SELECT=2  →  CPU executes stage2 directly from IMEM
        │
        ▼
  stage2 reads SD blob → wb_sha256 of each payload in SDRAM
        │
        ├── compare vs rot_golden_*  (baked into bitstream)
        │       mismatch → halt (while(1){})
        │       match    → continue
        ▼
  patch DTB initrd sentinel  → jump to kernel @ 0x40000000
```

The trust anchor is the bitstream itself. `rot_golden.h` is regenerated
by `host/gen_golden.py` before every stage2 build from the current
`output/{Image,neorv32_ax301.dtb,neo_initramfs.cpio.gz}`, so producing
a new authorized build *requires*:

1. stage2 rebuild
2. Quartus recompile  (~10 min on this project)
3. JTAG reflash of the SPI-flash-resident bitstream

There is no runtime path to update the golden hashes — no MMIO register,
no writable memory, no over-the-air update. A compromised userspace
cannot alter them.

## Defended attack surfaces

| # | Attack                                    | Phase when closed | How it's stopped |
|---|-------------------------------------------|-------------------|------------------|
| 1 | Flip bits in a payload on-card            | Phase 3/4         | stage2 hash ≠ golden → halt |
| 2 | Full SD swap to a self-consistent blob    | **Phase A (this)**| golden lives in bitstream, not on SD |
| 3 | UART-inject a replacement stage2          | Phase 5           | `BOOT_MODE_SELECT=2`; no bootloader ROM path |
| 4 | Fall-through to xmodem U-Boot upload      | Phase 5           | dispatcher default → warn, not `mode_uboot()` |
| 5 | Race: patch DTB sentinel then re-hash     | Phase 3           | hash step runs *before* sentinel patch |

### Verified on hardware

- **Clean boot** — `boot_sd.py --locked` → three `[OK]` lines → shell.
- **Byte flip in DTB + `sd_update.py --dtb` (header hash self-consistent
  with modified DTB, the exact scenario that would have fooled Phase 4)**
  → stage2 prints `DTB ... [MISMATCH] golden=0xf6774d5d…` and halts in
  `while(1){}`. Card then restored from `/tmp/dtb.clean` and re-verified
  to boot cleanly.

## Residual risks (explicitly out of scope for Phase A)

1. **JTAG physical access.** Anyone who can attach a USB-Blaster to the
   10-pin header can reflash the SPI flash with an arbitrary bitstream
   (including one whose `rot_golden_*` match a malicious payload). This
   is the classic "evil maid with screwdriver" risk. Mitigation belongs
   to a future phase: `nCONFIG` strap fuse / physical JTAG disable / a
   tamper-evident enclosure. On EP4CE6 there is no one-time-programmable
   fuse to kill JTAG, so any mitigation here is mechanical.

2. **SPI flash reflash without JTAG.** The Cyclone IV EPCS/EPCQ flash
   can also be written via the on-board SPI header. Same class as #1
   (requires physical access, no runtime exposure).

3. **Supply-chain compromise of the toolchain** that produced the
   bitstream — Quartus, xPack GCC, the RTL sources in `neorv32/`. No
   reproducible-build story here yet; the PoC trusts the build host.

4. **Glitching / side channels.** The SHA-256 core is a plain iterative
   implementation, no masking. Voltage / clock glitching the hash-compare
   branch (`any_bad ? halt : continue`) could skip the check. Not
   defended.

5. **SDRAM DMA corruption window.** Between `wb_sha256` finishing the
   last payload and the `jalr` to the kernel, the data sits in SDRAM.
   There is no DMA master in this SoC other than the CPU itself, so the
   window is uninteresting — but adding any DMA peripheral in the
   future reopens it. Treat as a RTL-review invariant.

6. **No rollback protection.** `rot_golden_*` does not carry a version
   number, so an attacker with JTAG can flash an *older* authorized
   bitstream (e.g. one with a known-exploitable kernel). This is the
   same threat class as #1; a future phase could add a monotonic
   counter in SPI flash OTP, but EP4CE6 lacks that primitive.

7. **Initramfs / userspace compromise after boot.** Once the kernel is
   running, the RoT has done its job. Runtime integrity (dm-verity,
   IMA, etc.) is not part of this PoC.

## Phase B — future: signed boot

Phase A fixes the hashes in silicon, which is strong but brittle: every
kernel update is a Quartus recompile. Phase B would replace
`rot_golden_*` with an **Ed25519 public key** in stage2 .rodata, plus a
signature block on the SD header. stage2 would verify the signature
over the three payload hashes, so authorized updates need only a new
SD write (no bitstream rebuild). Trade-offs:

- Pro: decouples release cadence from FPGA rebuild
- Pro: enables field update with a tamper-evident key ceremony
- Con: adds ~3-4k LE for Ed25519 (vs 0 LE for the current baked
  constants, which ride in IMEM .rodata)
- Con: introduces a private-key-custody problem that does not exist
  today

Phase B is not scheduled. Phase A is sufficient for the "cold" deploy
targets (air-gapped gateway, HW wallet reference design) this repo
aims at.

## Tests to re-run after any change to the RoT path

```bash
# 1. Clean boot must still succeed
python3 host/boot_sd.py --locked --baud 115200
# expect: IMAGE/DTB/INITRD all [OK], shell prompt

# 2. Byte-flip attack must still halt
cp output/neorv32_ax301.dtb /tmp/dtb.clean
python3 -c "d=bytearray(open('output/neorv32_ax301.dtb','rb').read()); \
            d[100]^=0xFF; open('output/neorv32_ax301.dtb','wb').write(d)"
python3 host/sd_update.py --locked --dtb --no-initrd --baud 115200
python3 host/boot_sd.py --locked --baud 115200 --no-check
# expect: DTB [MISMATCH] golden=0xf6774d5d... then hang

# 3. Restore
cp /tmp/dtb.clean output/neorv32_ax301.dtb
python3 host/sd_update.py --locked --dtb --no-initrd --baud 115200
```

Any change to `host/gen_golden.py`, `sw/stage2_loader/main.c` hash
compare, or `host/sd_layout.sha256_for_card()` must pass all three.
