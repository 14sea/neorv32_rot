/* sha256_hw.c — driver for wb_sha256 peripheral at 0xF1000000.
 * HW does compression (66 cyc/block). SW does padding only.
 */
#include <stdint.h>
#include "sha256_hw.h"

#define SHA_BASE 0xF1000000u
#define REG(o)   (*(volatile uint32_t *)(SHA_BASE + (o)))
#define CTRL     REG(0x00)
#define STATUS   REG(0x04)
#define IV(i)    REG(0x08 + ((i)<<2))
#define W(i)     REG(0x28 + ((i)<<2))
#define HH(i)    REG(0x68 + ((i)<<2))

static const uint32_t IV0[8] = {
    0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,
    0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19
};

static void blk(const uint8_t *p) {
    for (int i = 0; i < 16; i++) {
        uint32_t w = ((uint32_t)p[i*4]<<24)|((uint32_t)p[i*4+1]<<16)|
                     ((uint32_t)p[i*4+2]<<8)|p[i*4+3];
        W(i) = w;
    }
    CTRL = 1;
    while (!(STATUS & 2)) { }
}

void sha256_hw(const void *data, uint32_t len, uint32_t out[8])
{
    const uint8_t *p = data;
    uint32_t rem = len;
    uint64_t bits = (uint64_t)len * 8;

    for (int i = 0; i < 8; i++) IV(i) = IV0[i];

    int first = 1;
    while (rem >= 64) {
        if (!first) for (int i = 0; i < 8; i++) IV(i) = HH(i);
        blk(p);
        first = 0;
        p += 64; rem -= 64;
    }

    uint8_t buf[128] = {0};
    for (uint32_t i = 0; i < rem; i++) buf[i] = p[i];
    buf[rem] = 0x80;
    int nblk = (rem < 56) ? 1 : 2;
    int end = nblk * 64;
    for (int i = 0; i < 8; i++)
        buf[end - 1 - i] = (uint8_t)(bits >> (i * 8));

    if (!first) for (int i = 0; i < 8; i++) IV(i) = HH(i);
    blk(buf);
    if (nblk == 2) {
        for (int i = 0; i < 8; i++) IV(i) = HH(i);
        blk(buf + 64);
    }

    for (int i = 0; i < 8; i++) out[i] = HH(i);
}
