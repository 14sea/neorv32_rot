/* crc16.c — RBF per-frame CRC port from EP4CE6/fuzz/bitstream.py.
 * See crc16.h for algorithm constants and Python reference.
 */
#include "crc16.h"

uint16_t crc16_rbf_frame(const uint8_t *data) {
    uint16_t crc = CRC_INIT;
    for (uint32_t i = 0; i < CRC_DATA_SIZE; i++) {
        crc ^= data[i];
        for (int k = 0; k < 8; k++) {
            if (crc & 1u) {
                crc = (crc >> 1) ^ CRC_POLY_REFLECTED;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

void lc_patch_rbf_crc(uint8_t *rbf) {
    for (uint32_t frame = CRC_FIRST_CRAM_FRAME;
         frame <= CRC_LAST_FRAME; frame++) {
        uint32_t s = CRC_PREAMBLE + frame * CRC_FRAME_SIZE;
        uint16_t c = crc16_rbf_frame(rbf + s);
        rbf[s + CRC_DATA_SIZE]     = (uint8_t)(c & 0xFFu);
        rbf[s + CRC_DATA_SIZE + 1] = (uint8_t)((c >> 8) & 0xFFu);
    }
}

void lc_patch_rbf_crc_frames(uint8_t *rbf, const uint8_t *dirty) {
    for (uint32_t frame = CRC_FIRST_CRAM_FRAME;
         frame <= CRC_LAST_FRAME; frame++) {
        uint32_t idx = frame - CRC_FIRST_CRAM_FRAME;
        if (!(dirty[idx >> 3] & (1u << (idx & 7u)))) continue;
        uint32_t s = CRC_PREAMBLE + frame * CRC_FRAME_SIZE;
        uint16_t c = crc16_rbf_frame(rbf + s);
        rbf[s + CRC_DATA_SIZE]     = (uint8_t)(c & 0xFFu);
        rbf[s + CRC_DATA_SIZE + 1] = (uint8_t)((c >> 8) & 0xFFu);
    }
}

void lc_mark_dirty(uint8_t *bitmap, uint32_t off) {
    if (off < CRC_PREAMBLE) return;
    uint32_t rel = off - CRC_PREAMBLE;
    uint32_t frame = rel / CRC_FRAME_SIZE;
    if (frame < CRC_FIRST_CRAM_FRAME || frame > CRC_LAST_FRAME) return;
    uint32_t idx = frame - CRC_FIRST_CRAM_FRAME;
    bitmap[idx >> 3] |= (uint8_t)(1u << (idx & 7u));
}
