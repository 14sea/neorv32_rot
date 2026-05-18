// SPDX-License-Identifier: GPL-2.0+
/*
 * epcs.c — Phase 3 EPCS16 driver (Plan B wrapper silicon-validated
 * 2026-05-18).  Each helper's handshake pattern mirrors a
 * silicon-validated phase in mode_epcs_probe:
 *
 *   epcs_read_status     ← Phase G1/G3 RDSR cycle
 *   epcs_fast_read       ← Phase I6 one-byte-per-op + DC_RESET between
 *   epcs_erase_sector    ← Phase H  (WREN + SEC_ERASE + WIP-poll)
 *   epcs_program_page    ← Phase I  (WREN + PP + STATUS.DV pacing)
 *   epcs_write_image     ← composed erase + program loop
 *
 * Cross-verified 2026-05-18 against openFPGALoader external dump.
 */

#include "epcs.h"
#include <neorv32.h>

#define WB_AM_BASE      0xF2000000UL
#define WB_AM_CTRL      ((volatile uint32_t *)(WB_AM_BASE + 0x00))
#define WB_AM_ADDR      ((volatile uint32_t *)(WB_AM_BASE + 0x04))
#define WB_AM_DATAIN    ((volatile uint32_t *)(WB_AM_BASE + 0x08))
#define WB_AM_STATUS    ((volatile uint32_t *)(WB_AM_BASE + 0x0C))
#define WB_AM_DATAOUT   ((volatile uint32_t *)(WB_AM_BASE + 0x10))
#define WB_AM_ESTAT     ((volatile uint32_t *)(WB_AM_BASE + 0x14))

#define CTRL_WRITE         (1u << 1)
#define CTRL_SEC_ERASE     (1u << 2)
#define CTRL_RD_STATUS     (1u << 3)
#define CTRL_SHIFT_BYTES   (1u << 4)
#define CTRL_WREN          (1u << 5)
#define CTRL_RESET         (1u << 6)
#define CTRL_RDEN_DROP     (1u << 7)
#define CTRL_FAST_READ     (1u << 8)

#define STATUS_BUSY        (1u << 0)
#define STATUS_DV          (1u << 1)
#define STATUS_ILL_ERASE   (1u << 2)
#define STATUS_ILL_WRITE   (1u << 3)

static inline uint32_t am_status(void) { return *WB_AM_STATUS; }

/* Bounded busy-clear wait — caps iter so a hung wrapper does not
 * deadlock the entire firmware. */
static void wait_busy_clear(uint32_t iter_cap)
{
    for (uint32_t wi = 0; wi < iter_cap; wi++) {
        if (!(am_status() & STATUS_BUSY)) return;
    }
}

/* Wait for STATUS.DV_sticky=1.  Returns 1 on assertion, 0 on timeout. */
static int wait_dv(uint32_t iter_cap)
{
    for (uint32_t wi = 0; wi < iter_cap; wi++) {
        if (am_status() & STATUS_DV) return 1;
    }
    return 0;
}

uint8_t epcs_read_status(void)
{
    *WB_AM_CTRL = CTRL_RD_STATUS;
    if (!wait_dv(100000u)) {
        /* DV timeout — return WIP=1 so the caller's poll loop keeps
         * retrying instead of accepting a stale "ready". */
        return 0xFFu;
    }
    uint8_t sr = (uint8_t)(*WB_AM_DATAOUT);
    wait_busy_clear(1000u);
    return sr;
}

/* Poll RDSR.WIP until clear or `iter_cap` cycles elapse.  Returns 0 on
 * clear, -1 on timeout.  Inter-poll spacing matches Phase H3 (~64
 * dead-loop cycles). */
static int poll_wip_clear(uint32_t iter_cap)
{
    for (uint32_t iter = 0; iter < iter_cap; iter++) {
        uint8_t sr = epcs_read_status();
        if (!(sr & EPCS_STATUS_WIP)) return 0;
        for (volatile int d = 0; d < 64; d++) { }
    }
    return -1;
}

void epcs_fast_read(uint32_t addr, uint32_t len, uint8_t *buf)
{
    for (uint32_t i = 0; i < len; i++) {
        *WB_AM_CTRL = CTRL_RESET;
        for (volatile int d = 0; d < 32; d++) { }
        *WB_AM_ADDR = (addr + i) & 0x00FFFFFFu;
        *WB_AM_CTRL = CTRL_FAST_READ;
        if (!wait_dv(1000000u)) {
            buf[i] = 0xFFu;
        } else {
            buf[i] = (uint8_t)(*WB_AM_DATAOUT);
        }
        *WB_AM_CTRL = 0;
        wait_busy_clear(10000u);
    }
}

static void epcs_wren_pulse(void)
{
    *WB_AM_CTRL = CTRL_WREN;
    wait_busy_clear(10000u);
}

int epcs_erase_sector(uint32_t addr)
{
    epcs_wren_pulse();

    *WB_AM_ADDR = addr & 0x00FFFFFFu;
    *WB_AM_CTRL = CTRL_SEC_ERASE;
    wait_busy_clear(10000u);

    int rc = poll_wip_clear(500000u);

    if (am_status() & STATUS_ILL_ERASE) {
        *WB_AM_CTRL = CTRL_RESET;
        wait_busy_clear(1000u);
        return -1;
    }
    if (rc != 0) return -2;

    /* Post-erase verify (4-byte sample at sector start).  Also serves
     * as settling delay before the next op — without this gap the next
     * page program's first byte_valid pulse races with chip-side state
     * recovery, producing deterministic but wrong content on certain
     * sector pairs (empirically sectors 10 and 12 in 0x80000-base
     * writes; silicon-validated 2026-05-19). */
    uint8_t verify[4];
    epcs_fast_read(addr, 4, verify);
    for (int i = 0; i < 4; i++) if (verify[i] != 0xFFu) return -3;
    return 0;
}

int epcs_program_page(uint32_t addr, uint32_t len, const uint8_t *buf)
{
    if (len == 0) return 0;
    if (len > EPCS_PAGE_SIZE) return -1;

    /* Clear any stale flag_data_valid from prior op (e.g. last
     * byte_valid of an earlier WIP-poll cycle).  Without this the
     * first iter's wait_dv could return immediately on stale flag,
     * causing the iter-1 CTRL_SHIFT_BYTES pulse to fire while the
     * wrapper is still mid-CMD-shift (pulse missed by S_PAUSE). */
    *WB_AM_CTRL = CTRL_RESET;
    for (volatile int d = 0; d < 32; d++) { }
    wait_busy_clear(1000u);

    epcs_wren_pulse();

    /* First byte: addr + DATAIN + WRITE level (no SHIFT_BYTES yet). */
    *WB_AM_ADDR   = addr & 0x00FFFFFFu;
    *WB_AM_DATAIN = buf[0];
    *WB_AM_CTRL   = CTRL_WRITE;

    /* Bytes 1..len-1: wait DV (wrapper paused after prior byte) →
     * refill DATAIN → SHIFT_BYTES pulse (DV auto-clears on the pulse).
     * The dead-loop between DATAIN write and CTRL pulse ensures that
     * datain_reg is committed AND tick_cnt in S_PAUSE has reached 3
     * before ctrl_shift_bytes asserts; matches the ~few-µs spacing
     * that Phase I3's uart_puts inserted (which silicon-validated the
     * 8-byte case).  Without the delay, iter 1's pulse arrives within
     * 6-8 sysclks of byte_valid and falls in the tick_cnt<3 window. */
    for (uint32_t i = 1; i < len; i++) {
        if (!wait_dv(1000000u)) {
            *WB_AM_CTRL = 0;
            wait_busy_clear(10000u);
            return -2;
        }
        *WB_AM_DATAIN = buf[i];
        for (volatile int d = 0; d < 8; d++) { }
        *WB_AM_CTRL = CTRL_WRITE | CTRL_SHIFT_BYTES;
    }

    /* Wait for last byte's "shifted in" signal before /CS-high. */
    if (!wait_dv(1000000u)) {
        *WB_AM_CTRL = 0;
        wait_busy_clear(10000u);
        return -2;
    }

    *WB_AM_CTRL = 0;                       /* /CS rises → chip programs */
    wait_busy_clear(10000u);

    int rc = poll_wip_clear(200000u);

    if (am_status() & STATUS_ILL_WRITE) {
        *WB_AM_CTRL = CTRL_RESET;
        wait_busy_clear(1000u);
        return -1;
    }
    if (rc != 0) return -2;

    /* Post-PP verify (4-byte sample at page start).  Like the post-
     * erase verify, this catches deterministic write corruption
     * empirically observed at scale + provides chip-side settling
     * delay before the next op (without it, sectors 10 and 12 of
     * 0x80000-base writes program garbage despite chip-side WIP=0;
     * with it, full 368 KB writes byte-identical to src). */
    uint8_t verify[4];
    uint32_t n = len < 4 ? len : 4;
    epcs_fast_read(addr, n, verify);
    for (uint32_t i = 0; i < n; i++) if (verify[i] != buf[i]) return -3;
    return 0;
}

int epcs_write_image(uint32_t base, const uint8_t *src, uint32_t len)
{
    if (base & (EPCS_SECTOR_SIZE - 1u)) return -1;
    if ((uint64_t)base + (uint64_t)len > (uint64_t)EPCS_TOTAL_BYTES) return -1;
    if (len == 0) return 0;

    uint32_t n_sectors = (len + EPCS_SECTOR_SIZE - 1u) / EPCS_SECTOR_SIZE;
    for (uint32_t s = 0; s < n_sectors; s++) {
        int rc = epcs_erase_sector(base + s * EPCS_SECTOR_SIZE);
        if (rc != 0) return rc;
    }

    uint32_t off = 0;
    while (off < len) {
        uint32_t chunk = EPCS_PAGE_SIZE;
        if (chunk > len - off) chunk = len - off;
        int rc = epcs_program_page(base + off, chunk, src + off);
        if (rc != 0) return rc;
        off += chunk;
    }

    return 0;
}
