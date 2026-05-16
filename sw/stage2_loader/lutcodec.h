/* lutcodec.h — On-chip C port of EP4CE6/fuzz/bitstream.py:LutCodec.
 *
 * Scope: pin-friendly columns X∈{10,16,22,28} × Y∈LAB_Y_CE6 × even N.
 * The 1-input canonicalization layer (canon='a' / neg=False / no
 * 2-input canon) is implicit — Quartus emits these positions with a
 * deterministic canon state that matches the zero-baseline RBF.
 *
 * Track B mode 'g' usage (Phase 8):
 *
 *   lut_codec_t lc;
 *   if (lc_init(&lc, x, y, n) != LC_OK) goto reject;
 *   lut_apply_mask(rbf, &lc, mask, dirty_bitmap);
 *   ...repeat per edit...
 *   lc_patch_rbf_crc_frames(rbf, dirty_bitmap);
 *
 * Semantics of lut_apply_mask(rbf, lc, mask, dirty):
 *   For each set bit b of `mask`, XOR-flip the cell that minterm b
 *   maps to.  Equivalent to Python LutCodec.write_tt(rbf, mask) when
 *   rbf is the zero-baseline RBF (mask=0x0000 Quartus output).
 *   The dirty bitmap (CRC_DIRTY_BITMAP_BYTES bytes) accumulates which
 *   CRAM frames were touched, for later CRC repair.
 */
#ifndef LUTCODEC_H
#define LUTCODEC_H

#include <stdint.h>
#include "lutcodec_data.h"

typedef enum {
    LC_OK = 0,
    LC_ERR_X = 1,       /* X not in pin-friendly whitelist */
    LC_ERR_Y = 2,       /* Y not in LAB_Y_CE6 (CE6 fitter whitelist) */
    LC_ERR_N = 3,       /* N out of range or odd */
} lc_status_t;

/* Compact LE descriptor.  16 cells in this LE share the same bp; we
 * store base_addr (the addr-adj-corrected cram_ctrl_addr at pair=0)
 * + the σ⁻¹ permutation + bp.  lut_apply_mask computes (pair,delta)
 * per set bit via the σ-derived formula. */
typedef struct {
    uint32_t base_addr;   /* cram_ctrl_addr(x,y,0,n) + addr_adj */
    uint8_t  sigma[4];    /* inverse of σ⁻¹ — used to map bit→(pair,delta) */
    uint8_t  bp;          /* 0..7 — same for all 16 cells */
    uint8_t  k_odd;       /* (n/2) & 1 — flips delta */
    uint16_t x, y, n;     /* echoed for caller diagnostics */
} lut_codec_t;

lc_status_t lc_init(lut_codec_t *lc, uint16_t x, uint16_t y, uint16_t n);

/* XOR-apply mask to rbf at the 16 cells of this LE; mark touched CRAM
 * frames in `dirty` (caller-allocated CRC_DIRTY_BITMAP_BYTES).  Pass
 * NULL for `dirty` to skip dirty-tracking (caller then must call
 * lc_patch_rbf_crc(rbf) instead of the per-frame variant). */
void lut_apply_mask(uint8_t *rbf, const lut_codec_t *lc,
                    uint16_t mask, uint8_t *dirty);

/* One-shot helper: lc_init + lut_apply_mask + (no-op) σ⁻¹
 * canonicalization layer.  For pin-friendly X∈{10,16,22,28} the
 * canon-2input asymmetric-mask layer (35-cell transition; plan v2
 * Pitfall #16) is empirically a no-op at Quartus emission, so this
 * wrapper is equivalent to lc_init+lut_apply_mask.  Distinct entry
 * point exists so a future left-edge-X port (X∈{3,4,6,7}) can switch
 * canon application on per-position without changing the call site
 * (plan v2 §Phase 7 spec).  Returns lc_status_t — same codes as
 * lc_init; lut_apply_mask is only invoked when lc_init returned OK. */
lc_status_t lut_apply_with_canon(uint8_t *rbf,
                                 uint16_t x, uint16_t y, uint16_t n,
                                 uint16_t mask, uint8_t *dirty);

#endif /* LUTCODEC_H */
