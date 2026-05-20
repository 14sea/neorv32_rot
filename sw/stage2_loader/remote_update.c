// SPDX-License-Identifier: GPL-2.0+
/*
 * remote_update.c — Megafunction-based remote-reconfig driver.
 *
 * Path B (2026-05-20): switched from direct cycloneive_rublock primitive
 * to altremote_update megafunction.  The megafunction handles field
 * layout, primitive clocking (rublock_clock divider), and the
 * write_param sequencing internally — frees us from the 5-session
 * direct-primitive layout/timing rabbit hole.
 *
 * Wrapper (rtl/wb_altremote_update.v) register map:
 *   0xF3000000 DATA   (R/W) data_in[23:0] write / data_out[28:0] read
 *   0xF3000004 CTRL   (W)   bit-packed control:
 *                            [2:0] = param  (field selector)
 *                            [3]   = write_param pulse
 *                            [4]   = read_param pulse
 *                            [5]   = reset_timer pulse
 *                            [6]   = reconfig pulse (POINT OF NO RETURN)
 *                            [9:8] = read_source
 *   0xF3000008 STATUS (R)   [0] = busy
 *
 * Sequence: write all needed params, then trigger reconfig.
 */
#include "remote_update.h"

static volatile uint32_t * const altru_data   = (volatile uint32_t *)0xF3000000UL;
static volatile uint32_t * const altru_ctrl   = (volatile uint32_t *)0xF3000004UL;
static volatile uint32_t * const altru_status = (volatile uint32_t *)0xF3000008UL;

/* Param values per Intel Remote Update IP User Guide + ALSE app note */
#define PARAM_PAGE_SELECT  0x4u  /* 3'b100 — boot byte address */
#define PARAM_WD_ENABLE    0x3u  /* 3'b011 — watchdog enable (data_in[0]) */
#define PARAM_WD_TIMEOUT   0x2u  /* 3'b010 — watchdog timeout (data_in[11:0]) */
#define PARAM_CD_EARLY     0x1u  /* 3'b001 — early ConfDone check (data_in[0]) */
#define PARAM_RECONFIG_SRC 0x7u  /* 3'b111 — read reconfig source (use read_source=01) */

#define CTRL_WRITE_PARAM   (1u << 3)
#define CTRL_READ_PARAM    (1u << 4)
#define CTRL_RESET_TIMER   (1u << 5)
#define CTRL_RECONFIG      (1u << 6)

/* Megafunction busy can stay high for ~50 cycles per write_param (per
 * Arria 10 IP analog).  Pick a generous polling limit. */
#define BUSY_POLL_ITERS    100000u

static int wait_busy_clear(void)
{
    for (uint32_t i = 0; i < BUSY_POLL_ITERS; i++) {
        if (((*altru_status) & 0x1u) == 0u) return 0;
    }
    return -1;
}

static int write_field(uint32_t param, uint32_t data)
{
    if (wait_busy_clear() < 0) return RR_BUSY;
    *altru_data = data & 0x00FFFFFFu;
    *altru_ctrl = (param & 0x7u) | CTRL_WRITE_PARAM;
    return 0;
}

int epcs_remote_reconfig_ex(uint32_t pgm_sel, uint32_t wd_en,
                            uint32_t wd_tmr)
{
    /* AnF (application-not-factory) is implicit in Cyclone IV: pgm_sel=0
     * means factory boot, pgm_sel != 0 means application — the chip's
     * AS controller derives AnF from the page-select value itself. */

    /* Drain UART TX FIFO so any caller's "triggering reconfig" line
     * finishes before rconfig fires. */
    volatile uint32_t *uart_ctrl = (volatile uint32_t *)0xFFF50000UL;
    while (!(uart_ctrl[0] & (1u << 18))) { /* TX_EMPTY */ }
    for (volatile int i = 0; i < 2000; i++) { }

    /* Refuse if megafunction is busy. */
    if ((*altru_status) & 0x1u) return RR_BUSY;

    /* 1. Page select — 24-bit byte address.  Internally the megafunction
     *    loads data_in[23:2] into the 22-bit page register (chip's silicon
     *    uses 32-bit word alignment; low 2 bits are forced to 0). */
    if (write_field(PARAM_PAGE_SELECT, pgm_sel) < 0) return RR_BUSY;

    /* 2. Watchdog enable — disable for now (Phase 9 enables it). */
    if (write_field(PARAM_WD_ENABLE, wd_en & 0x1u) < 0) return RR_BUSY;

    /* 3. Optional WD timeout (only meaningful if WD_EN=1) */
    if (wd_en) {
        if (write_field(PARAM_WD_TIMEOUT, wd_tmr & 0xFFFu) < 0) return RR_BUSY;
    }

    /* 4. Cd_early check (Altera recommends ON for Cyclone III/IV). */
    if (write_field(PARAM_CD_EARLY, 1u) < 0) return RR_BUSY;

    /* 5. Wait for all writes to complete, then fire reconfig.  Point of
     *    no return — chip reloads from page byte_addr in ~150 ms IF the
     *    target image header validates. */
    if (wait_busy_clear() < 0) return RR_BUSY;
    *altru_ctrl = CTRL_RECONFIG;

    /* Poll busy — if reconfig succeeded the CPU is wiped within ~1 us.
     * If we observe busy go low without rebooting, the chip ignored
     * rconfig (= fallback). */
    for (uint32_t i = 0; i < 500000u; i++) {
        if (((*altru_status) & 0x1u) == 0u) {
            /* busy cleared without reboot — chip stayed alive */
            return RR_FALLBACK;
        }
    }
    return RR_TIMEOUT;
}

int epcs_remote_reconfig(uint32_t pgm_sel)
{
    return epcs_remote_reconfig_ex(pgm_sel, 0u, 0u);
}
