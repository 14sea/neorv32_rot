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

/* Audit #9 (2026-05-19): epcs_remote_reconfig is no longer __noreturn__.
 * In the success path the chip reboots within ~1 us of the rconfig pulse
 * and the function never returns; in the fallback path (chip ignores
 * rconfig because it is not in REMOTE mode or the target image's header
 * fails AS validation) the wrapper FSM completes normally and the
 * function returns RR_FALLBACK so callers can print a diagnostic and
 * stay in RoT instead of hanging in a noreturn nop loop. */
enum {
    RR_FALLBACK = -1,  /* FSM completed, chip stayed alive */
    RR_BUSY     = -2,  /* FSM was busy at trigger time */
    RR_TIMEOUT  = -3   /* FSM neither completed nor caused reboot */
};

int epcs_remote_reconfig(uint32_t pgm_sel);

/* Audit #8 (2026-05-19): full-parameterized variant exposing WD_EN /
 * WD_TMR / AP_CONFIG_SEL.  mode_g uses this with AP_CONFIG_SEL=1 so the
 * chip honours pgm_sel; mode_r keeps the old defaults (factory boot)
 * via the bare epcs_remote_reconfig wrapper. */
int epcs_remote_reconfig_ex(uint32_t pgm_sel, uint32_t wd_en,
                            uint32_t wd_tmr, uint32_t ap_config_sel);

#endif
