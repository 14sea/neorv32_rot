// SPDX-License-Identifier: GPL-2.0+
/*
 * remote_update.c — Phase 4 EPCS remote-update trigger + Audit #9
 * fallback detect.  See remote_update.h for protocol notes.
 */
#include "remote_update.h"

/* Wrapper FSM (rtl/wb_altremote_update.v) finishes its 29-bit shift +
 * rconfig pulse + 16-cycle hold in ~51 clk at 50 MHz (~1 us).  If the
 * chip honours rconfig the CPU is wiped within microseconds of the
 * pulse, so the polling loop below NEVER observes done_sticky in the
 * success path.  If done_sticky comes back high we know the rconfig
 * pulse fired but the chip stayed alive — that's the fallback signal
 * Audit #9 wants surfaced to the caller. */
#define RR_POLL_ITERS  500000u  /* worst-case ~50 ms on a small RV32 core */

int epcs_remote_reconfig(uint32_t pgm_sel)
{
    /* Drain UART TX FIFO so the caller's "triggering reconfig" line
     * finishes before rconfig fires.  Same idiom as mode_set_baud. */
    volatile uint32_t *uart_ctrl = (volatile uint32_t *)0xFFF50000UL;
    while (!(uart_ctrl[0] & (1u << 18))) { /* TX_EMPTY */ }
    for (volatile int i = 0; i < 2000; i++) { }

    volatile uint32_t *altru_data   = (volatile uint32_t *)0xF3000000UL;
    volatile uint32_t *altru_cmd    = (volatile uint32_t *)0xF3000004UL;
    volatile uint32_t *altru_status = (volatile uint32_t *)0xF3000008UL;

    /* Refuse to trigger if FSM is already busy. */
    if ((*altru_status) & 0x1u) return RR_BUSY;

    /* WD_EN=0, WD_TMR=0, AP_CONFIG_SEL=0 — payload is just PGM_SEL. */
    altru_data[0] = pgm_sel & 0x00FFFFFFu;
    /* SHIFT_IN_AND_RECONFIG: FSM shifts 29 bits in then pulses rconfig.
     * Point of no return — FPGA reloads from new page in ~150 ms IF the
     * chip is in REMOTE mode and the target image is valid. */
    altru_cmd[0]  = 0x1u;

    /* Poll STATUS for done_sticky.  Observing it means the FSM finished
     * but the chip ignored rconfig — Audit #9 fallback path. */
    for (uint32_t i = 0; i < RR_POLL_ITERS; i++) {
        if ((*altru_status) & 0x2u) return RR_FALLBACK;
    }
    return RR_TIMEOUT;
}
