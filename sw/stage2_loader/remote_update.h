// SPDX-License-Identifier: GPL-2.0+
/*
 * remote_update.h — Phase 4 firmware interface to wb_altremote_update.
 *
 * Drives the wb_altremote_update wrapper at 0xF3000000 — Path B
 * (megafunction-based) since 2026-05-20.
 *
 * Background: prior direct-primitive wrapper bypassed the altremote_update
 * megafunction because we believed Lite 21.1 strips write_param/data_in.
 * Re-tested 2026-05-20 via Verilog-instantiation + quartus_map elaborate
 * — IP elaborates fully with all I/O alive (199 LE, 35 input / 30 output
 * pins).  Empirical refutation of "Lite strips" memory.  Switched to
 * megafunction-based wrapper to eliminate 5 sessions of direct-primitive
 * layout/timing debugging.
 *
 * Wrapper register map (rtl/wb_altremote_update.v):
 *   0xF3000000 DATA   (R/W) data_in[23:0] write / data_out[28:0] read
 *   0xF3000004 CTRL   (W)   [2:0]=param, [3]=write_param, [4]=read_param,
 *                            [5]=reset_timer, [6]=reconfig, [9:8]=read_source
 *   0xF3000008 STATUS (R)   [0]=busy
 *
 * Field params:
 *   3'b100 = Page Select   (24-bit byte address; chip uses [23:2])
 *   3'b011 = WD enable     (data_in[0])
 *   3'b010 = WD timeout    (data_in[11:0])
 *   3'b001 = Cd_early      (data_in[0])
 *   3'b111 = Reconfig src  (read with read_source=01)
 *
 * AnF (application-not-factory) is IMPLICIT in Cyclone IV/10 LP — pgm_sel=0
 * means factory boot, pgm_sel != 0 means application.  No separate write.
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
