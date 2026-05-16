/* crc16.h — RBF frame CRC port from EP4CE6/fuzz/bitstream.py.
 *
 * Cyclone IV RBFs are CRC-validated per 210-byte frame: 208 data bytes
 * followed by a 16-bit little-endian CRC (low byte at offset +208).
 * CRAM frames are indices 25..1751 inclusive; frames 0..24 are header
 * (no CRC).  CRC algorithm: CRC-16/IBM, reflected, poly 0x8005 (in
 * reflected form 0xA001), init 0xFE54.
 *
 * lc_patch_rbf_crc() walks all 1727 CRAM frames and rewrites every CRC.
 * lc_patch_rbf_crc_frames() only touches a caller-supplied dirty-frame
 * bitmap — used by mode 'g' (Phase 8) to skip frames untouched by edits.
 *
 * Frame numbering convention matches Python's: CRC_FIRST_CRAM_FRAME=25,
 * CRC_LAST_FRAME=1751, CRC_PREAMBLE=32, frame_size=210.
 */
#ifndef CRC16_H
#define CRC16_H

#include <stdint.h>
#include <stddef.h>

#define CRC_FRAME_SIZE        210u
#define CRC_DATA_SIZE         208u
#define CRC_FIRST_CRAM_FRAME  25u
#define CRC_LAST_FRAME        1751u
#define CRC_PREAMBLE          32u
#define CRC_INIT              0xFE54u
#define CRC_POLY_REFLECTED    0xA001u

#define CRC_NUM_CRAM_FRAMES   (CRC_LAST_FRAME - CRC_FIRST_CRAM_FRAME + 1u)
/* Dirty-frame bitmap size in bytes — one bit per CRAM frame. */
#define CRC_DIRTY_BITMAP_BYTES ((CRC_NUM_CRAM_FRAMES + 7u) / 8u)

/* CRC of a single 208-byte data block. */
uint16_t crc16_rbf_frame(const uint8_t *data);

/* Recompute CRC for every CRAM frame (25..1751) in `rbf`. */
void lc_patch_rbf_crc(uint8_t *rbf);

/* Recompute CRC only for CRAM frames marked dirty in `dirty`. Bit i
 * (where i = frame_idx - CRC_FIRST_CRAM_FRAME) governs frame frame_idx. */
void lc_patch_rbf_crc_frames(uint8_t *rbf, const uint8_t *dirty);

/* Mark the CRAM frame covering byte offset `off` as dirty in `bitmap`.
 * Out-of-range offsets (header / postamble) are a no-op. */
void lc_mark_dirty(uint8_t *bitmap, uint32_t off);

#endif /* CRC16_H */
