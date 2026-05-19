// wb_altremote_update.v — Wishbone (NEORV32 XBUS) wrapper around the
// Cyclone IV E remote-update block (cycloneive_rublock primitive),
// implementing the 29-bit shift-register handshake described in the
// Cyclone IV Device Handbook (Vol 1, Ch 8 "Remote System Upgrade").
//
// We bypass the altremote_update megafunction entirely — its Lite-
// Edition qmegawiz silent generator strips write_param/data_in for
// Cyclone IV E in REMOTE mode, leaving no way to set PGM_SEL from the
// running image.  The underlying rublock primitive supports the full
// (write + read + reconfig) interface; we drive it directly with a
// small shift FSM.
//
// 29-bit shift-register layout (LSB-first per Cyclone IV handbook):
//   bits  0..23 = boot byte address (PGM_SEL[23:0])
//   bit      24 = WD_EN  (watchdog enable; 0 = disabled)
//   bits 25..27 = WD_TMR[2:0] (watchdog timeout selector — ignored when WD_EN=0)
//   bit      28 = AP_CONFIG_SEL (0 = factory boot next, 1 = application)
// Firmware writes the full 29-bit value to DATA before kicking SHIFT.
// For Phase 2 bring-up we hard-disable the watchdog (bit 24 = 0).
//
// Base: 0xF3000000.  1 MB decode (xbus_adr[31:20] == 12'hF30).
//
// Register map (byte offsets, 32-bit accesses):
//   0x00  DATA    (R/W)  [28:0] shift-register payload
//                  Reading after SHIFT_OUT_CAPTURE returns the captured
//                  rublock state.
//   0x04  CMD     (W)
//                  b0 = SHIFT_IN_AND_RECONFIG : load DATA, shift it
//                       into rublock (29 cycles), pulse rconfig — FPGA
//                       reloads from the new boot page (~150 ms).
//                  b1 = SHIFT_OUT_CAPTURE     : capture current rublock
//                       state, shift 29 bits into DATA over 29 cycles.
//                  b2 = RECONFIG_ONLY         : pulse rconfig using
//                       whatever rublock currently holds (post-POR
//                       this is the factory image — useful for testing).
//                  b3 = RESET_TIMER           : pulse rsttimer
//                       (watchdog clear; cheap when WD_EN=0).
//                  b4 = SHIFT_IN_ONLY         : load DATA, shift it
//                       into rublock (29 cycles), but DO NOT pulse
//                       rconfig.  Diagnostic to verify the rublock
//                       register retains writes — pair with
//                       SHIFT_OUT_CAPTURE to read back.
//                  CMD writes are level-edge: any high bit triggers
//                  the corresponding action.  STATUS.busy gates new
//                  triggers.
//   0x08  STATUS  (R)
//                  b0 = busy (FSM running)
//                  b1 = done_sticky (last op completed; clears on read)
//                  b4..0 = state[3:0] (debug)

module wb_altremote_update (
    input         clk,
    input         rst_n,

    input  [31:0] xbus_adr,
    input  [31:0] xbus_dat_w,
    input  [3:0]  xbus_sel,
    input         xbus_we,
    input         xbus_stb,
    input         xbus_cyc,
    output reg [31:0] xbus_dat_r,
    output reg    xbus_ack,
    output        xbus_err
);
    assign xbus_err = 1'b0;

    wire in_range = (xbus_adr[31:20] == 12'hF30);
    wire [7:0] off = xbus_adr[7:0];

    // ── rublock primitive I/O ─────────────────────────────────────────
    reg  ru_shiftnld;  // 1 = shift, 0 = load/update
    reg  ru_captnupdt; // 1 = capture (read), 0 = update (write)
    reg  ru_regin;     // serial in
    reg  ru_rsttimer;  // watchdog clear
    reg  ru_rconfig;   // pulse → FPGA reloads
    wire ru_regout;    // serial out

    cycloneive_rublock u_ru (
        .clk       (clk),
        .shiftnld  (ru_shiftnld),
        .captnupdt (ru_captnupdt),
        .regin     (ru_regin),
        .rsttimer  (ru_rsttimer),
        .rconfig   (ru_rconfig),
        .regout    (ru_regout)
    );

    // ── User register: 29-bit shift payload (write side) ────────────
    reg [28:0] data_reg;
    // FSM-owned readback register: holds shift-out capture result.
    // Reading DATA returns this so the FSM and bus block don't both
    // drive the same net (avoids Quartus error 10028).
    reg [28:0] capture_reg;

    // ── FSM ──────────────────────────────────────────────────────────
    localparam S_IDLE       = 4'd0;
    localparam S_LOAD_PRE   = 4'd1;  // capt=0, shiftnld=0 for one clk (latch in)
    localparam S_SHIFT_IN   = 4'd2;  // shiftnld=1, regin = data_reg LSB, 29 cycles
    localparam S_LOAD_POST  = 4'd3;  // shiftnld=0 for one clk (update PGM_SEL)
    localparam S_RECONFIG   = 4'd4;  // rconfig=1 for one clk (point of no return)
    localparam S_CAP_PRE    = 4'd5;  // capt=1, shiftnld=0 for one clk (capture)
    localparam S_SHIFT_OUT  = 4'd6;  // capt=1, shiftnld=1, shift 29 cycles
    localparam S_TIMER_RST  = 4'd7;  // rsttimer=1 for one clk
    localparam S_DONE       = 4'd8;

    reg [3:0]  state;
    reg [4:0]  bit_cnt;       // 0..28 (need 5 bits for value 29)
    reg [28:0] shift_buf;     // local shift register (mirror)
    reg        done_sticky;
    reg        status_read_req;

    wire busy = (state != S_IDLE) && (state != S_DONE);

    // Trigger latches (so single MMIO write into CMD can start one op)
    reg trig_shift_in;
    reg trig_shift_out;
    reg trig_reconfig;
    reg trig_rsttimer;
    reg trig_shift_in_only;  /* 2026-05-19 diagnostic */

    // NH12 (2026-05-17 silicon): the bus block clears trig_* one cycle
    // after CMD write, but S_LOAD_POST reads them ~31 cycles later — so
    // SHIFT_IN_AND_RECONFIG never actually pulsed rconfig.  This flop
    // latches the "auto-fire reconfig after shift" intent at S_IDLE
    // entry so it survives the SHIFT_IN window.
    reg auto_reconfig;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= S_IDLE;
            bit_cnt         <= 5'd0;
            shift_buf       <= 29'd0;
            capture_reg     <= 29'd0;
            done_sticky     <= 1'b0;
            auto_reconfig   <= 1'b0;
            ru_shiftnld     <= 1'b0;
            ru_captnupdt    <= 1'b0;
            ru_regin        <= 1'b0;
            ru_rsttimer     <= 1'b0;
            ru_rconfig      <= 1'b0;
        end else begin
            // defaults each cycle
            ru_shiftnld  <= 1'b0;
            ru_captnupdt <= 1'b0;
            ru_regin     <= 1'b0;
            ru_rsttimer  <= 1'b0;
            ru_rconfig   <= 1'b0;

            // clear done on STATUS read
            if (status_read_req) done_sticky <= 1'b0;

            case (state)
                S_IDLE: begin
                    bit_cnt <= 5'd0;
                    if (trig_shift_in) begin
                        shift_buf     <= data_reg;
                        // NH12: latch the "fire reconfig after shift" intent.
                        // CMD.b0 alone is documented as SHIFT_IN_AND_RECONFIG,
                        // so this is unconditional in the shift_in branch.
                        auto_reconfig <= 1'b1;
                        state         <= S_LOAD_PRE;
                    end else if (trig_shift_in_only) begin
                        /* 2026-05-19 diagnostic: shift in but don't reconfig. */
                        shift_buf     <= data_reg;
                        auto_reconfig <= 1'b0;
                        state         <= S_LOAD_PRE;
                    end else if (trig_shift_out) begin
                        state <= S_CAP_PRE;
                    end else if (trig_reconfig) begin
                        auto_reconfig <= 1'b0;
                        state <= S_RECONFIG;
                    end else if (trig_rsttimer) begin
                        state <= S_TIMER_RST;
                    end
                end

                S_LOAD_PRE: begin
                    // one cycle of shiftnld=0, capt=0 → prepare write
                    ru_shiftnld  <= 1'b0;
                    ru_captnupdt <= 1'b0;
                    state <= S_SHIFT_IN;
                end

                S_SHIFT_IN: begin
                    ru_shiftnld  <= 1'b1;
                    ru_captnupdt <= 1'b0;
                    ru_regin     <= shift_buf[0];
                    shift_buf    <= {1'b0, shift_buf[28:1]};
                    if (bit_cnt == 5'd28) begin
                        bit_cnt <= 5'd0;
                        state   <= S_LOAD_POST;
                    end else begin
                        bit_cnt <= bit_cnt + 5'd1;
                    end
                end

                S_LOAD_POST: begin
                    // shiftnld=0, capt=0 → register loaded into PGM_SEL
                    ru_shiftnld  <= 1'b0;
                    ru_captnupdt <= 1'b0;
                    // NH12: use the latched intent instead of the
                    // long-since-cleared bus-side trig_* signals.
                    if (auto_reconfig) begin
                        auto_reconfig <= 1'b0;
                        state         <= S_RECONFIG;
                    end else begin
                        state <= S_DONE;
                    end
                end

                S_RECONFIG: begin
                    // NH11 (2026-05-17 silicon): the original 1-cycle pulse
                    // (~20 ns @ 50 MHz) is below the Cyclone IV E rublock
                    // rconfig min pulse width (~250 ns).  Hold HIGH for 16
                    // sysclk cycles = 320 ns to clear the spec with margin.
                    // bit_cnt is already 0 when we enter this state via
                    // either S_LOAD_POST or S_IDLE (RECONFIG_ONLY path).
                    ru_rconfig <= 1'b1;
                    if (bit_cnt == 5'd15) begin
                        bit_cnt <= 5'd0;
                        state   <= S_DONE;
                    end else begin
                        bit_cnt <= bit_cnt + 5'd1;
                    end
                end

                S_CAP_PRE: begin
                    // capt=1, shiftnld=0 for one clk → snapshot PGM_SEL
                    ru_shiftnld  <= 1'b0;
                    ru_captnupdt <= 1'b1;
                    state <= S_SHIFT_OUT;
                end

                S_SHIFT_OUT: begin
                    ru_shiftnld  <= 1'b1;
                    ru_captnupdt <= 1'b1;
                    shift_buf <= {ru_regout, shift_buf[28:1]};
                    if (bit_cnt == 5'd28) begin
                        bit_cnt     <= 5'd0;
                        capture_reg <= {ru_regout, shift_buf[28:1]};
                        state       <= S_DONE;
                    end else begin
                        bit_cnt <= bit_cnt + 5'd1;
                    end
                end

                S_TIMER_RST: begin
                    ru_rsttimer <= 1'b1;
                    state <= S_DONE;
                end

                S_DONE: begin
                    done_sticky <= 1'b1;
                    state       <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    // ── Wishbone bus transaction ─────────────────────────────────────
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xbus_ack            <= 1'b0;
            xbus_dat_r          <= 32'd0;
            data_reg            <= 29'd0;
            trig_shift_in       <= 1'b0;
            trig_shift_out      <= 1'b0;
            trig_reconfig       <= 1'b0;
            trig_rsttimer       <= 1'b0;
            trig_shift_in_only  <= 1'b0;
            status_read_req     <= 1'b0;
        end else begin
            xbus_ack            <= 1'b0;
            // Auto-clear triggers (consumed by FSM on next IDLE check)
            trig_shift_in       <= 1'b0;
            trig_shift_out      <= 1'b0;
            trig_reconfig       <= 1'b0;
            trig_rsttimer       <= 1'b0;
            trig_shift_in_only  <= 1'b0;
            status_read_req     <= 1'b0;

            if (xbus_cyc && xbus_stb && in_range && !xbus_ack) begin
                xbus_ack <= 1'b1;
                if (xbus_we) begin
                    case (off)
                        8'h00: data_reg <= xbus_dat_w[28:0];
                        8'h04: begin
                            // Only accept new trigger when idle
                            if (!busy) begin
                                trig_shift_in      <= xbus_dat_w[0];
                                trig_shift_out     <= xbus_dat_w[1];
                                trig_reconfig      <= xbus_dat_w[2];
                                trig_rsttimer      <= xbus_dat_w[3];
                                trig_shift_in_only <= xbus_dat_w[4];
                            end
                        end
                        default: ;
                    endcase
                end else begin
                    case (off)
                        8'h00: xbus_dat_r <= {3'd0, capture_reg};
                        8'h08: begin
                            xbus_dat_r       <= {27'd0, state, done_sticky, busy};
                            status_read_req  <= 1'b1;
                        end
                        default: xbus_dat_r <= 32'd0;
                    endcase
                end
            end
        end
    end

endmodule
