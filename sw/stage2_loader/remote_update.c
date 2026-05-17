// SPDX-License-Identifier: GPL-2.0+
/*
 * remote_update.c — Phase 4 EPCS remote-update trigger.
 * See remote_update.h for protocol notes.
 */
#include "remote_update.h"

void epcs_remote_reconfig(uint32_t pgm_sel)
{
    /* Drain UART TX FIFO so the caller's "triggering reconfig" line
     * finishes before rconfig fires.  Same idiom as mode_set_baud. */
    volatile uint32_t *uart_ctrl = (volatile uint32_t *)0xFFF50000UL;
    while (!(uart_ctrl[0] & (1u << 18))) { /* TX_EMPTY */ }
    for (volatile int i = 0; i < 2000; i++) { }

    /* WD_EN=0, WD_TMR=0, AP_CONFIG_SEL=0 — payload is just PGM_SEL. */
    volatile uint32_t *altru_data = (volatile uint32_t *)0xF3000000UL;
    volatile uint32_t *altru_cmd  = (volatile uint32_t *)0xF3000004UL;

    altru_data[0] = pgm_sel & 0x00FFFFFFu;
    /* SHIFT_IN_AND_RECONFIG: FSM shifts 29 bits in then pulses rconfig.
     * Point of no return — FPGA reloads from new page in ~150 ms. */
    altru_cmd[0]  = 0x1u;

    while (1) { __asm__ volatile ("nop"); }
}
