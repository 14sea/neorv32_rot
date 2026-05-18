// wb_altasmi_parallel.v — Plan B hand-rolled SPI master against the
// cycloneive_asmiblock primitive.  Preserves the MMIO interface
// previously exposed over the altasmi_parallel megafunction wrapper,
// so firmware (mode_epcs_probe Phase E one-byte-per-op) does not
// need to change.
//
// Why: the altasmi_parallel megafunction has internal pipeline timing
// races (read_data_reg / dvalid_reg / read_add_reg gated by different
// stage_cntr conditions) that make external MMIO sampling unreliable.
// NH15+NH16-fw+NH17 wrapper iterations validated three useful
// primitives (byte-0 dummy lock; per-byte event from read_add_reg
// edge; ctrl_reset stretcher) but each fix traded one race for
// another — wrapper-layer patch budget exhausted in Quartus 21.1 Lite.
//
// Plan B: skip the megafunction.  Directly instantiate
// cycloneive_asmiblock (5-port primitive: dclkin / scein / oe / sdoin
// / data0out — Quartus 21.1 Lite Cyclone IV E, cycloneive_atoms.v
// line 7017) and roll our own SPI master.  altasmi's own
// instantiation at epcs_ctrl.v line 422 (sd3) confirms this primitive
// is silicon-validated for AS-pin access (NH15 byte-0=0xff dummy
// proved data round-trips through the pins).
//
// First-round scope: READ path only (fast_read 0x0B opcode), with the
// existing NH15 1-deep dataout slot for firmware back-pressure.
// Write/erase paths are stubbed (illegal_* flags wired to 0) and will
// be added in a later round once the read path is silicon-validated.
//
// Base: 0xF2000000.  1 MB decode window (xbus_adr[31:20] == 12'hF20).
//
// Register map (unchanged from the megafunction wrapper):
//   0x00  CTRL    (W)  b1=write (level — IGNORED first round)
//                      b2=sector_erase (level — IGNORED first round)
//                      b3=read_status  (level — IGNORED first round; returns 0)
//                      b4=shift_bytes  (1-cycle pulse — IGNORED; reads
//                                        are now SCK-paced internally)
//                      b5=wren         (1-cycle pulse — IGNORED first round)
//                      b6=reset        (1-cycle pulse — aborts current op,
//                                        clears sticky flags + dataout slot)
//                      b7=rden_drop    (1-cycle pulse — IGNORED; CTRL=0
//                                        is now the canonical termination)
//                      b8=fast_read    (level — starts a FAST_READ op;
//                                        clearing it terminates the op
//                                        per NH10 auto-terminate semantics)
//                  (R)  reads back the level bits in matching positions
//   0x04  ADDR    (R/W) [23:0]   24-bit byte address for FAST_READ
//   0x08  DATAIN  (R/W) [7:0]    write-data scratch (IGNORED first round)
//   0x0C  STATUS  (R)   b0=busy   (any FSM state != IDLE)
//                       b1=data_valid_sticky (latched_dataout has a fresh byte)
//                       b2=illegal_erase_sticky (tied to 0 first round)
//                       b3=illegal_write_sticky (tied to 0 first round)
//   0x10  DATAOUT (R)   [7:0]    latched SPI receive byte (reading clears DV)
//   0x14  ESTAT   (R)   [7:0]    tied to 0 (no RDSR path first round)
//   0x18  RADDR   (R)   [23:0]   internal byte-progress counter for diagnostics:
//                                  starts at ADDR on op entry, increments by 1
//                                  per data byte successfully shifted in.

module wb_altasmi_parallel (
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

    wire in_range = (xbus_adr[31:20] == 12'hF20);
    wire [7:0] off = xbus_adr[7:0];

    // ── MMIO-visible control registers ────────────────────────────────
    reg ctrl_write;       // unused first round
    reg ctrl_sec_erase;   // unused first round
    reg ctrl_rd_status;   // unused first round
    reg ctrl_shift_bytes; // unused first round (auto-clear)
    reg ctrl_wren;        // unused first round (auto-clear)
    reg ctrl_reset;       // 1-cycle pulse: abort + clear (auto-clear)
    reg ctrl_rden_drop;   // unused first round (auto-clear)
    reg ctrl_fast_read;   // LEVEL: 1 starts/sustains FAST_READ op
    reg [23:0] addr_reg;
    reg [7:0]  datain_reg;

    reg dataout_read_req; // pulsed when firmware reads DATAOUT

    // ── SPI clock divider ─────────────────────────────────────────────
    // 4-cycle period: SCK = sysclk/4 = 12.5 MHz @ 50 MHz.  Phase
    // (within one period):
    //   cnt=0: SCK low.  MOSI just changed (assigned at prior sck_fall).
    //   cnt=1: SCK low.
    //   cnt=2: SCK high.  Stable mid-high — sample MISO here.
    //   cnt=3: SCK high.  Falling edge events.
    // sck_q is the output to the asmiblock.

    reg [1:0]  sck_div_cnt;
    reg        sck_q;
    reg        sck_active;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sck_div_cnt <= 2'd0;
            sck_q       <= 1'b0;
        end else if (!sck_active) begin
            sck_div_cnt <= 2'd0;
            sck_q       <= 1'b0;
        end else begin
            sck_div_cnt <= sck_div_cnt + 2'd1;
            if      (sck_div_cnt == 2'd1) sck_q <= 1'b1; // rising into cnt=2
            else if (sck_div_cnt == 2'd3) sck_q <= 1'b0; // falling into cnt=0
        end
    end

    // sample_pulse: 1-cycle pulse during cnt==2 (mid SCK-high); MISO
    // has had cnt 0+1 (40 ns) since the chip's prior falling edge to
    // propagate to miso_in.
    // fall_pulse: 1-cycle pulse during cnt==3 (SCK still high; we
    // schedule changes that take effect at cnt==0 of next period,
    // which is the physical SCK falling edge).
    wire sample_pulse = sck_active && (sck_div_cnt == 2'd2);
    wire fall_pulse   = sck_active && (sck_div_cnt == 2'd3);

    // ── SPI master FSM ────────────────────────────────────────────────
    localparam [2:0]
        S_IDLE  = 3'd0,
        S_PRE   = 3'd1,  // CS-to-SCK setup hold
        S_LOAD  = 3'd2,  // 1-cycle byte reload between bytes
        S_SHIFT = 3'd3,  // 8-bit shift in/out
        S_PAUSE = 3'd4,  // post-data-byte stall; CS held low
        S_TAIL  = 3'd5;  // CS-high recovery before going idle

    localparam [2:0]
        P_CMD = 3'd0,
        P_A2  = 3'd1,
        P_A1  = 3'd2,
        P_A0  = 3'd3,
        P_DUM = 3'd4,
        P_DAT = 3'd5;

    reg [2:0] state;
    reg [2:0] phase;
    reg [7:0] mosi_shift;
    reg [7:0] miso_shift;
    reg [2:0] bit_cnt;
    reg [3:0] tick_cnt;       // generic counter for PRE/TAIL hold
    reg       byte_valid;     // 1-cycle pulse when DAT byte completes
    reg [23:0] raddr_q;       // diag byte-progress counter

    wire op_busy = (state != S_IDLE);

    function [2:0] next_phase;
        input [2:0] cur;
        case (cur)
            P_CMD: next_phase = P_A2;
            P_A2:  next_phase = P_A1;
            P_A1:  next_phase = P_A0;
            P_A0:  next_phase = P_DUM;
            P_DUM: next_phase = P_DAT;
            P_DAT: next_phase = P_DAT;
            default: next_phase = P_DAT;
        endcase
    endfunction

    function [7:0] phase_load;
        input [2:0] p;
        input [23:0] a;
        case (p)
            P_CMD: phase_load = 8'h0B;
            P_A2:  phase_load = a[23:16];
            P_A1:  phase_load = a[15:8];
            P_A0:  phase_load = a[7:0];
            P_DUM: phase_load = 8'h00;
            P_DAT: phase_load = 8'h00;
            default: phase_load = 8'h00;
        endcase
    endfunction

    // Outputs to the asmiblock primitive.
    reg cs_n_q;
    reg mosi_q;
    // Plan B v3 (2026-05-18): explicit (* keep *) on miso_in to test
    // whether Info 17011 "WYSIWYG SPI primitive miso_in converted to
    // equivalent logic" in Plan B v1+v2 was caused by Quartus optimizing
    // away the asmiblock primitive's data0out path.  altasmi-based
    // builds don't trigger 17011; hand-rolled v1+v2 do and produce
    // all-0xff reads.  This attribute forces Quartus to preserve the
    // wire as a real net rather than fold it into combinational logic.
    (* keep = 1, noprune *) wire miso_in;

    // oe MUST be tied to a constant 1'b0 for the asmiblock primitive to
    // be preserved by Quartus 21.1 Lite as a hardware cell rather than
    // "converted to equivalent logic" (Info 17010/17011).  altasmi's
    // megafunction does the same (`oe_wire = 1'b0` in epcs_ctrl.v line
    // 1799).  Dynamically toggling oe drops the synthesis route to the
    // dedicated AS pins, leaving MISO floating high (silicon evidence:
    // 2026-05-18 Plan B v1 — all bytes 0xff at every address; fit.rpt
    // showed AS-pin map intact but synthesis info reported the
    // conversion).  CS-line semantics (active deselect when idle) are
    // already handled by `cs_n_q` driving scein high in S_IDLE/S_TAIL.
    wire oe_const = 1'b0;

    // Forward-declared so FSM can read it for the resume-decision in S_PAUSE
    reg flag_data_valid;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            phase       <= P_CMD;
            mosi_shift  <= 8'h00;
            miso_shift  <= 8'h00;
            bit_cnt     <= 3'd0;
            tick_cnt    <= 4'd0;
            byte_valid  <= 1'b0;
            raddr_q     <= 24'd0;
            cs_n_q      <= 1'b1;
            mosi_q      <= 1'b0;
            sck_active  <= 1'b0;
        end else begin
            byte_valid <= 1'b0; // default 1-cycle pulse low

            if (ctrl_reset) begin
                state      <= S_IDLE;
                phase      <= P_CMD;
                mosi_shift <= 8'h00;
                miso_shift <= 8'h00;
                bit_cnt    <= 3'd0;
                tick_cnt   <= 4'd0;
                raddr_q    <= 24'd0;
                cs_n_q     <= 1'b1;
                mosi_q     <= 1'b0;
                sck_active <= 1'b0;
            end else begin
                case (state)
                    // -----------------------------------------------------
                    S_IDLE: begin
                        cs_n_q     <= 1'b1;
                        mosi_q     <= 1'b0;
                        sck_active <= 1'b0;
                        if (ctrl_fast_read) begin
                            phase    <= P_CMD;
                            raddr_q  <= addr_reg;
                            tick_cnt <= 4'd0;
                            cs_n_q   <= 1'b0;
                            state    <= S_PRE;
                        end
                    end

                    // -----------------------------------------------------
                    S_PRE: begin
                        // CS-to-SCK setup: 4 sysclks (80 ns) before
                        // first SCK rising edge.
                        if (tick_cnt == 4'd3) begin
                            tick_cnt   <= 4'd0;
                            mosi_shift <= 8'h0B;
                            mosi_q     <= 1'b0;          // MSB of 0x0B = 0
                            bit_cnt    <= 3'd0;
                            sck_active <= 1'b1;
                            state      <= S_SHIFT;
                        end else tick_cnt <= tick_cnt + 4'd1;
                    end

                    // -----------------------------------------------------
                    S_LOAD: begin
                        // Reload between bytes.  phase has already been
                        // advanced (in S_SHIFT) by the time we land here.
                        mosi_shift <= phase_load(phase, addr_reg);
                        mosi_q     <= phase_load(phase, addr_reg) >> 7;
                        bit_cnt    <= 3'd0;
                        sck_active <= 1'b1;
                        state      <= S_SHIFT;
                    end

                    // -----------------------------------------------------
                    S_SHIFT: begin
                        // Sample MISO mid-high (sample_pulse, cnt==2).
                        if (sample_pulse) begin
                            miso_shift <= {miso_shift[6:0], miso_in};
                        end

                        // Schedule MOSI change / phase advance at
                        // fall_pulse (cnt==3 → cnt==0 transition is the
                        // physical SCK falling edge).
                        if (fall_pulse) begin
                            if (bit_cnt == 3'd7) begin
                                // Byte complete.
                                bit_cnt <= 3'd0;
                                if (phase == P_DAT) begin
                                    byte_valid <= 1'b1;
                                    raddr_q    <= raddr_q + 24'd1;
                                    sck_active <= 1'b0;
                                    tick_cnt   <= 4'd0; // settle counter for S_PAUSE
                                    state      <= S_PAUSE;
                                end else begin
                                    phase      <= next_phase(phase);
                                    sck_active <= 1'b0;
                                    state      <= S_LOAD;
                                end
                            end else begin
                                bit_cnt    <= bit_cnt + 3'd1;
                                mosi_shift <= {mosi_shift[6:0], 1'b0};
                                mosi_q     <= mosi_shift[6];
                            end
                        end
                    end

                    // -----------------------------------------------------
                    S_PAUSE: begin
                        // CS held low (cs_n_q already 0); SCK stopped.
                        // tick_cnt was reset to 0 at entry; let it count
                        // up so the slot-loader can latch flag_data_valid
                        // (2 NBA cycles after byte_valid pulses) before
                        // we sample the resume condition.  3 cycles is
                        // a safe margin.
                        if (tick_cnt != 4'd3) tick_cnt <= tick_cnt + 4'd1;
                        else if (!ctrl_fast_read) begin
                            state    <= S_TAIL;
                            tick_cnt <= 4'd0;
                        end else if (!flag_data_valid) begin
                            // Slot consumed by firmware → resume next byte.
                            state <= S_LOAD;
                        end
                    end

                    // -----------------------------------------------------
                    S_TAIL: begin
                        sck_active <= 1'b0;
                        cs_n_q     <= 1'b1;
                        if (tick_cnt == 4'd3) begin
                            tick_cnt <= 4'd0;
                            state    <= S_IDLE;
                        end else tick_cnt <= tick_cnt + 4'd1;
                    end

                    default: state <= S_IDLE;
                endcase
            end
        end
    end

    // ── 1-deep dataout slot (NH15 pattern preserved) ──────────────────
    reg flag_illegal_erase;  // tied to 0 first round
    reg flag_illegal_write;  // tied to 0 first round
    reg [7:0] latched_dataout;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            flag_illegal_erase <= 1'b0;
            flag_illegal_write <= 1'b0;
            flag_data_valid    <= 1'b0;
            latched_dataout    <= 8'd0;
        end else begin
            // illegal_* never asserted first round (write path stubbed).
            if (byte_valid && !flag_data_valid) begin
                flag_data_valid <= 1'b1;
                latched_dataout <= miso_shift;
            end else if (dataout_read_req) begin
                flag_data_valid <= 1'b0;
            end
            if (ctrl_reset) begin
                flag_illegal_erase <= 1'b0;
                flag_illegal_write <= 1'b0;
                flag_data_valid    <= 1'b0;
            end
        end
    end

    // ── Wishbone transaction ──────────────────────────────────────────
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xbus_ack         <= 1'b0;
            xbus_dat_r       <= 32'd0;
            ctrl_write       <= 1'b0;
            ctrl_sec_erase   <= 1'b0;
            ctrl_rd_status   <= 1'b0;
            ctrl_shift_bytes <= 1'b0;
            ctrl_wren        <= 1'b0;
            ctrl_reset       <= 1'b0;
            ctrl_rden_drop   <= 1'b0;
            ctrl_fast_read   <= 1'b0;
            addr_reg         <= 24'd0;
            datain_reg       <= 8'd0;
            dataout_read_req <= 1'b0;
        end else begin
            xbus_ack         <= 1'b0;
            ctrl_shift_bytes <= 1'b0;
            ctrl_wren        <= 1'b0;
            ctrl_reset       <= 1'b0;
            ctrl_rden_drop   <= 1'b0;
            dataout_read_req <= 1'b0;

            if (xbus_cyc && xbus_stb && in_range && !xbus_ack) begin
                xbus_ack <= 1'b1;
                if (xbus_we) begin
                    case (off)
                        8'h00: begin
                            ctrl_write       <= xbus_dat_w[1];
                            ctrl_sec_erase   <= xbus_dat_w[2];
                            ctrl_rd_status   <= xbus_dat_w[3];
                            ctrl_shift_bytes <= xbus_dat_w[4];
                            ctrl_wren        <= xbus_dat_w[5];
                            ctrl_reset       <= xbus_dat_w[6];
                            ctrl_rden_drop   <= xbus_dat_w[7];
                            ctrl_fast_read   <= xbus_dat_w[8];
                        end
                        8'h04: addr_reg   <= xbus_dat_w[23:0];
                        8'h08: datain_reg <= xbus_dat_w[7:0];
                        default: ;
                    endcase
                end else begin
                    case (off)
                        8'h00: xbus_dat_r <= {23'd0, ctrl_fast_read, 3'd0,
                                              ctrl_rd_status, ctrl_sec_erase,
                                              ctrl_write, 1'b0};
                        8'h04: xbus_dat_r <= {8'd0, addr_reg};
                        8'h08: xbus_dat_r <= {24'd0, datain_reg};
                        8'h0C: xbus_dat_r <= {28'd0, flag_illegal_write, flag_illegal_erase,
                                              flag_data_valid, op_busy};
                        8'h10: begin
                            xbus_dat_r       <= {24'd0, latched_dataout};
                            dataout_read_req <= 1'b1;
                        end
                        8'h14: xbus_dat_r <= 32'd0;          // ESTAT n/a first round
                        8'h18: xbus_dat_r <= {8'd0, raddr_q};
                        default: xbus_dat_r <= 32'd0;
                    endcase
                end
            end
        end
    end

    // ── Cycloneive ASMIBLOCK primitive ────────────────────────────────
    // 5-port single-bit SPI to dedicated AS pins
    // (cycloneive_atoms.v line 7017).  oe=0 → user logic drives DCLK
    // / nCSO / ASDO; data0out reads DATA0 (MISO).
    (* preserve, noprune *) cycloneive_asmiblock u_asmi (
        .dclkin   (sck_q),
        .scein    (cs_n_q),
        .oe       (oe_const),
        .sdoin    (mosi_q),
        .data0out (miso_in)
    );

endmodule
