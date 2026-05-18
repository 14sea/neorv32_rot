// SPDX-License-Identifier: GPL-2.0+
/*
 * epcs.h — Phase 3 EPCS16 driver for the RoT stage2 loader.
 *
 * Drives the wb_altasmi_parallel wrapper at 0xF2000000 (Plan B silicon).
 * The wrapper is a hand-rolled SPI master against cycloneive_asmiblock
 * primitive — the qmegawiz altasmi_parallel megafunction path was
 * abandoned after wrapper-layer races (NH15+NH16+NH17) and write API
 * stripping; see [[reference-rublock-complexity]] for the reasoning trail.
 *
 * READ/WRITE/ERASE/RDSR all silicon-validated 2026-05-18 via Phase G/H/I
 * in mode_epcs_probe + openFPGALoader external dump cross-verify.  The
 * helpers below mirror those silicon-validated patterns.
 *
 * Wrapper register map (rtl/wb_altasmi_parallel.v):
 *   0x00 CTRL    levels: {write, sec_erase, rd_status, fast_read}
 *                pulses: {shift_bytes, wren, reset, rden_drop}
 *   0x04 ADDR    [23:0]
 *   0x08 DATAIN  [7:0]
 *   0x0C STATUS  {ill_w, ill_e, dv_sticky, busy}
 *   0x10 DATAOUT [7:0] (reading clears dv_sticky)
 *   0x14 ESTAT   [7:0] flash status_out latched (RDSR shadow)
 *
 * Phase 4 epcs_remote_reconfig() lives in remote_update.h — it drives a
 * different IP (wb_altremote_update @ 0xF3000000) and is decoupled here.
 */

#ifndef ROT_EPCS_H
#define ROT_EPCS_H

#include <stdint.h>

#define EPCS_PAGE_SIZE     256u       /* program page */
#define EPCS_SECTOR_SIZE   65536u     /* 64 KB sector (EPCS16 = M25P16) */
#define EPCS_TOTAL_BYTES   0x200000u  /* EPCS16 = 2 MB */

/* TPU image slot — sector-aligned offset within EPCS.  Sector 0
 * (bytes 0..0xFFFF) is reserved for the bitstream that the rublock
 * loads on boot (factory ALINX in current devkit images, or the RoT
 * bitstream in production).  Slot 1 starts at byte 0x80000 (sector 8 =
 * 512 KB), giving room for a ~368 KB TPU.rbf image plus headroom.  See
 * docs/plan.md §Phase 3 for canonical layout. */
#define EPCS_TPU_BASE      0x00080000u

/* SPI status register bit 0 = WIP (Write In Progress, 1 = busy). */
#define EPCS_STATUS_WIP    0x01u

/*
 * Read len bytes from EPCS into buf using FAST_READ (opcode 0x0B +
 * 24-bit addr + 1 dummy byte).  Uses one-byte-per-op with DC_RESET
 * between bytes to dodge the dvalid_reg level-lock race documented
 * in [[reference-rublock-complexity]].  No length cap.
 */
void epcs_fast_read(uint32_t addr, uint32_t len, uint8_t *buf);

/*
 * Read flash status register (RDSR opcode 0x05).  Returns the 8-bit
 * status byte; bit 0 = WIP, bit 1 = WEL.  Returns 0xFF on wrapper DV
 * timeout (caller's WIP check stays "busy", caller will retry).
 */
uint8_t epcs_read_status(void);

/*
 * Erase the 64 KB sector containing addr.  Issues WREN, SEC_ERASE
 * (opcode 0xD8 + 24-bit addr), polls WIP until clear (tSE max ~3 s
 * per EPCS16 spec), then 4-byte verifies the sector start is 0xff.
 * Returns 0 on success, -1 on illegal_erase sticky, -2 on WIP-poll
 * timeout, -3 on post-erase verify mismatch.
 */
int epcs_erase_sector(uint32_t addr);

/*
 * Program up to len bytes (≤ EPCS_PAGE_SIZE) starting at addr.  Caller
 * must ensure (addr & ~(EPCS_PAGE_SIZE-1)) + len-1 stays within the
 * page (the flash wraps within the page silently, which would corrupt
 * data).  After programming, 4-byte readback verifies the page start
 * matches buf.  Returns 0 on success, -1 on illegal_write sticky, -2
 * on WIP-poll or DV timeout, -3 on post-PP verify mismatch.
 *
 * Note: the post-PP verify also serves as required chip-side settling
 * delay before the next op.  Without it, certain sector pairs (sectors
 * 10 and 12 of 0x80000-base writes) deterministically program wrong
 * content despite WIP=0 — silicon-validated 2026-05-19.
 */
int epcs_program_page(uint32_t addr, uint32_t len, const uint8_t *buf);

/*
 * High-level: erase enough sectors then program all bytes of `src`
 * into EPCS starting at `base`.  base MUST be sector-aligned.  Does
 * NOT verify — caller should follow with epcs_fast_read + SHA-256.
 *
 * Returns 0 on full success.  On the first failed sector or page,
 * returns the helper's error code (-1 ill_flag, -2 timeout) without
 * unwinding earlier-erased sectors — the EPCS region is in an
 * inconsistent state on error and caller MUST retry from scratch.
 */
int epcs_write_image(uint32_t base, const uint8_t *src, uint32_t len);

#endif /* ROT_EPCS_H */
