// SPDX-License-Identifier: GPL-2.0+
/*
 * epcs.h — Phase 3 EPCS16 driver for the RoT stage2 loader.
 *
 * Drives the wb_altasmi_parallel wrapper at 0xF2000000 (Phase 2 silicon),
 * which is a thin pass-through to the qmegawiz-generated altasmi_parallel
 * megafunction (EPCS16 / 256 B page / USE_ASMIBLOCK=ON).
 *
 * The wrapper's register map (see rtl/wb_altasmi_parallel.v:14-30):
 *   0x00 CTRL    {read, write, sec_erase, rd_status} (level)
 *                {shift_bytes, wren, reset} (1-cycle pulse)
 *   0x04 ADDR    [23:0]
 *   0x08 DATAIN  [7:0]
 *   0x0C STATUS  {busy, data_valid_sticky, illegal_erase, illegal_write}
 *   0x10 DATAOUT [7:0] (reading clears data_valid)
 *   0x14 ESTAT   [7:0] flash status_out (most-recent RDSR result)
 *
 * Note: Phase 4 epcs_remote_reconfig() is intentionally NOT declared here
 * — it lives in a different IP (wb_altremote_update @ 0xF3000000) and the
 * direct-primitive wrapper for it is currently blocked.  See
 * [[reference-rublock-complexity]] (memory) for the path back to Phase 4.
 */

#ifndef ROT_EPCS_H
#define ROT_EPCS_H

#include <stdint.h>

#define EPCS_PAGE_SIZE     256u      /* program page */
#define EPCS_SECTOR_SIZE   65536u    /* 64 KB sector (EPCS16) */
#define EPCS_TOTAL_BYTES   0x200000u /* EPCS16 = 2 MB */

/* SPI status register bit 0 = WIP (Write In Progress, 1 = busy). */
#define EPCS_STATUS_WIP    0x01u

/*
 * Read len bytes from EPCS starting at addr into buf using FAST_READ
 * (opcode 0x0B + 24-bit addr + 1 dummy byte).  Plain READ (opcode 0x03)
 * is unavailable: the megafunction regen with port_fast_read=PORT_USED
 * caused qmegawiz 21.1 Lite to strip the `read` input port as a mutex.
 * The stage3 do_wait_dummyclk FSM-unlock (epcs_ctrl.v line 383 OR-term)
 * is fast_read-exclusive and the only working path on this silicon.
 * No length cap from the wrapper.
 */
void epcs_fast_read(uint32_t addr, uint32_t len, uint8_t *buf);

/*
 * Read flash status register.  Returns the 8-bit status_out byte.
 * Bit 0 = WIP.  Used after erase/program to poll for completion.
 */
uint8_t epcs_read_status(void);

/*
 * Erase the 64 KB sector containing addr.  Issues WREN then SE-with-
 * address; polls flash status until WIP clears (typical 100-500 ms,
 * max ~3 s per EPCS16 datasheet).  Returns 0 on success, -1 if the
 * wrapper's illegal_erase sticky flag fired (e.g. addr beyond chip).
 */
int epcs_erase_sector(uint32_t addr);

/*
 * Program up to len bytes (≤ EPCS_PAGE_SIZE) starting at addr.
 * Caller must ensure (addr + len) does not cross a page boundary
 * (the flash itself wraps within the page, which would corrupt the
 * write — checked by the wrapper's illegal_write sticky).
 * Issues WREN, sets write level, streams bytes via DATAIN +
 * shift_bytes pulses, then deasserts write and polls until WIP clears
 * (typical 1-3 ms).  Returns 0 on success, -1 on illegal_write.
 */
int epcs_program_page(uint32_t addr, uint32_t len, const uint8_t *buf);

#endif /* ROT_EPCS_H */
