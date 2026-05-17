// SPDX-License-Identifier: GPL-2.0+
/*
 * remote_update.h — Phase 4 firmware interface to wb_altremote_update.
 *
 * Drives the wb_altremote_update wrapper at 0xF3000000 (Phase 2 silicon),
 * which is a 29-bit-shift-register FSM around the cycloneive_rublock
 * primitive — direct-primitive path because the altremote_update
 * megafunction strips write_param/data_in in 21.1 Lite REMOTE mode even
 * with SUPPORT_WRITE_CHECK="1" (re-confirmed empirically 2026-05-17).
 *
 * Register map (from rtl/wb_altremote_update.v):
 *   0xF3000000 DATA   (R/W) 29-bit shift payload (write side)
 *   0xF3000004 CMD    (W)   b0=SHIFT_IN_AND_RECONFIG, b1=SHIFT_OUT_CAPTURE,
 *                            b2=RECONFIG_ONLY, b3=RESET_TIMER
 *   0xF3000008 STATUS (R)   b0=busy, b1=done_sticky, b5..2=state
 *
 * 29-bit payload layout (LSB-first per Cyclone IV Handbook Vol 1 Ch 8):
 *   [23:0]  PGM_SEL (boot byte address)
 *   [24]    WD_EN   (0 = watchdog disabled)
 *   [27:25] WD_TMR  (timeout select; ignored when WD_EN=0)
 *   [28]    AP_CONFIG_SEL (0 = factory boot next, 1 = application)
 */
#ifndef ROT_REMOTE_UPDATE_H
#define ROT_REMOTE_UPDATE_H

#include <stdint.h>

/*
 * Trigger a remote-update reconfig to the given EPCS byte address with
 * WD_EN=0 and AP_CONFIG_SEL=0.  Does not return — the FPGA reloads its
 * configuration from the target page within ~150 ms.
 *
 * Caller should print any final diagnostics BEFORE calling this; the
 * function drains the UART TX FIFO immediately on entry, but no further
 * output is guaranteed after the SHIFT_IN_AND_RECONFIG trigger.
 *
 * If the FSM fails to accept the trigger (busy gate) the function hangs
 * in an infinite NOP loop rather than returning.
 */
void epcs_remote_reconfig(uint32_t pgm_sel) __attribute__((noreturn));

#endif
