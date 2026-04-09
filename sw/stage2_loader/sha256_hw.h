#ifndef SHA256_HW_H
#define SHA256_HW_H
#include <stdint.h>

/* Hash a contiguous memory region using the wb_sha256 hardware peripheral.
 * out_hash receives 8 big-endian u32 words (H0..H7). */
void sha256_hw(const void *data, uint32_t len, uint32_t out_hash[8]);

#endif
