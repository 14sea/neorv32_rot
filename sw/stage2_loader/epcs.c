// SPDX-License-Identifier: GPL-2.0+
/*
 * epcs.c — Phase 3 EPCS16 driver against wb_altasmi_parallel @0xF2000000.
 *
 * Per-byte handshake summary (verified against altasmi_parallel doc +
 * the wrapper RTL):
 *
 *   READ: set ADDR; set CTRL.read=1; for each byte { pulse shift_bytes;
 *         wait STATUS.data_valid; read DATAOUT (clears DV) }; clear
 *         CTRL.read.  The megafunction sends READ opcode + 24-bit addr
 *         on the rising edge of `read`, asserts /CS for the duration,
 *         deasserts /CS on the falling edge of `read`.
 *
 *   WRITE (program page): pulse wren; wait !busy; set ADDR; set
 *         CTRL.write=1; wait !busy; for each byte (≤256) { write
 *         DATAIN; pulse shift_bytes; wait !busy }; clear CTRL.write.
 *         /CS is asserted while write is high; deasserting kicks the
 *         flash to start internal programming.  Poll RDSR.WIP until
 *         clear (typical 1-3 ms).
 *
 *   SECTOR_ERASE: pulse wren; wait !busy; set ADDR; set
 *         CTRL.sec_erase=1; wait !busy; clear CTRL.sec_erase.  Poll
 *         RDSR.WIP until clear (typical 100-500 ms).
 *
 *   READ_STATUS: set CTRL.rd_status=1; wait !busy; read ESTAT; clear
 *         CTRL.rd_status.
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

/* NH9: CTRL.b0 (plain READ) was removed when port_fast_read=PORT_USED
 * was added in the megafunction regen — qmegawiz 21.1 Lite treats
 * read/fast_read as a mutex.  Use CTRL_FAST_READ instead. */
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

static inline void am_ctrl_write(uint32_t levels_plus_pulses)
{
    /* The wrapper's CTRL register is W-only for pulse bits; level bits
     * stay set until firmware writes a CTRL with the bit cleared. */
    *WB_AM_CTRL = levels_plus_pulses;
}

static inline uint32_t am_status(void) { return *WB_AM_STATUS; }

static inline void wait_not_busy(void)
{
    /* Two-phase wait to dodge a 1-cycle race window in altasmi_parallel.
     * The megafunction has 1-cycle register latency from CTRL.read (or
     * write/wren/sec_erase/rd_status) input to busy_wire assertion
     * (epcs_ctrl.v `read_reg` → `read_wire` → `do_read` → `busy_wire`).
     * If NEORV32 issues this STATUS poll's bus_stb at the cycle
     * immediately after the CTRL store completes, the wrapper samples
     * am_busy=0 (stale) and we'd skip the wait entirely — corrupting
     * the subsequent shift_bytes pulse because the megafunction hasn't
     * actually entered the operation yet.  First-phase: bounded spin
     * for busy-rise (cap at 64 iters so degenerate-fast operations
     * don't hang us if busy already came and went).  Second-phase:
     * wait for busy-fall as before. */
    for (int i = 0; i < 64; i++) {
        if (am_status() & STATUS_BUSY) break;
    }
    while (am_status() & STATUS_BUSY) { }
}

static inline void wait_data_valid(void)
{
    while (!(am_status() & STATUS_DV)) { }
}

uint8_t epcs_read_status(void)
{
    am_ctrl_write(CTRL_RD_STATUS);     /* assert rd_status → megafunction cycles RDSR */
    wait_not_busy();
    uint8_t s = (uint8_t)(*WB_AM_ESTAT);
    am_ctrl_write(0);                  /* deassert */
    return s;
}

static void poll_wip_clear(void)
{
    /* Spin until flash WIP bit clears.  No external timeout — caller
     * trusts the chip's datasheet timing.  Worst case: ~3 s for sector
     * erase per EPCS16 spec; at 30 MHz that's ~100 M status reads. */
    while (epcs_read_status() & EPCS_STATUS_WIP) { }
}

int epcs_erase_sector(uint32_t addr)
{
    am_ctrl_write(CTRL_WREN);          /* one-cycle pulse: send WREN command */
    wait_not_busy();

    *WB_AM_ADDR = addr & 0x00FFFFFFu;
    am_ctrl_write(CTRL_SEC_ERASE);     /* assert sec_erase: send SE opcode+addr */
    wait_not_busy();
    am_ctrl_write(0);                  /* deassert → flash starts internal erase */

    poll_wip_clear();

    if (am_status() & STATUS_ILL_ERASE) {
        am_ctrl_write(CTRL_RESET);     /* clear sticky for next op */
        return -1;
    }
    return 0;
}

void epcs_fast_read(uint32_t addr, uint32_t len, uint8_t *buf)
{
    /* FAST_READ path (opcode 0x0B + 24-bit addr + 1 dummy byte).
     * Do NOT wait_not_busy() between CTRL=FAST_READ and the shift-byte
     * loop — busy_wire stays asserted for the entire operation
     * (do_fast_read=1 → busy_wire=1) and would always hang.  The
     * pre-amble (opcode + addr + dummy) runs inside the first
     * SHIFT_BYTES iteration's wait_data_valid window. */
    *WB_AM_ADDR = addr & 0x00FFFFFFu;
    *WB_AM_CTRL = CTRL_FAST_READ;

    for (uint32_t i = 0; i < len; i++) {
        *WB_AM_CTRL = CTRL_FAST_READ | CTRL_SHIFT_BYTES;
        wait_data_valid();
        buf[i] = (uint8_t)(*WB_AM_DATAOUT);
    }

    *WB_AM_CTRL = CTRL_FAST_READ | CTRL_RDEN_DROP;  /* fire end_read_reg */
    wait_not_busy();
    *WB_AM_CTRL = 0;
}

int epcs_program_page(uint32_t addr, uint32_t len, const uint8_t *buf)
{
    if (len == 0) return 0;
    if (len > EPCS_PAGE_SIZE) return -1;

    am_ctrl_write(CTRL_WREN);
    wait_not_busy();

    *WB_AM_ADDR = addr & 0x00FFFFFFu;
    am_ctrl_write(CTRL_WRITE);         /* assert write: send PROGRAM opcode+addr */
    wait_not_busy();

    for (uint32_t i = 0; i < len; i++) {
        *WB_AM_DATAIN = buf[i];
        am_ctrl_write(CTRL_WRITE | CTRL_SHIFT_BYTES);
        wait_not_busy();
    }

    am_ctrl_write(0);                  /* deassert → flash starts programming */

    poll_wip_clear();

    if (am_status() & STATUS_ILL_WRITE) {
        am_ctrl_write(CTRL_RESET);
        return -1;
    }
    return 0;
}
