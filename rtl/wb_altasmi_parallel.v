// wb_altasmi_parallel.v — thin Wishbone (NEORV32 XBUS) wrapper around the
// Altera altasmi_parallel megafunction.  Drives the dedicated AS pins
// (DCLK / nCSO / ASDO / DATA0) via USE_ASMIBLOCK=ON — no QSF pin
// assignments needed.
//
// Base: 0xF2000000.  1 MB decode window (xbus_adr[31:20] == 12'hF20).
//
// "Thin" model: MMIO exposes altasmi's raw control inputs and outputs;
// firmware (Phase 3 epcs.c) drives the per-byte handshake.  Bits in CTRL
// are split into LEVEL (read/write/sec_erase/rd_status — held until
// firmware clears) and PULSE (shift_bytes/wren/reset — auto-clear after
// one cycle).
//
// Register map (byte offsets, 32-bit accesses):
//   0x00  CTRL    (W)  b0=reserved (NH9: removed — port_fast_read=PORT_USED
//                                    causes qmegawiz 21.1 Lite to strip the
//                                    `read` input port from the megafunction
//                                    as a fast_read/read mutex.  Use b8.)
//                      b1=write   (level)
//                      b2=sector_erase (level)
//                      b3=read_status  (level)
//                      b4=shift_bytes  (1-cycle pulse)
//                      b5=wren         (1-cycle pulse)
//                      b6=reset        (1-cycle pulse; clears sticky flags)
//                      b7=rden_drop    (1-cycle pulse; drops rden to 0 for
//                                        one cycle to fire end_read_reg —
//                                        firmware pulses after last byte
//                                        of a read to terminate operation)
//                      b8=fast_read    (level — opcode 0x0B + 24-bit addr +
//                                        1 dummy byte; uses the stage3
//                                        do_wait_dummyclk FSM-unlock that
//                                        plain READ lacks — see comment at
//                                        epcs_ctrl.v line 383 OR-term)
//                  (R)  reads back the 4 level bits in matching positions
//   0x04  ADDR    (R/W) [23:0]   altasmi.addr
//   0x08  DATAIN  (R/W) [7:0]    altasmi.datain
//   0x0C  STATUS  (R)   b0=busy
//                       b1=data_valid_sticky (clears on DATAOUT read or reset)
//                       b2=illegal_erase_sticky (clears on reset)
//                       b3=illegal_write_sticky (clears on reset)
//   0x10  DATAOUT (R)   [7:0]    latched altasmi.dataout (reading clears DV)
//   0x14  ESTAT   (R)   [7:0]    altasmi.status_out (latest read_status result)
//   0x18  RADDR   (R)   [23:0]   altasmi.read_address (live read-address
//                                counter; primary purpose: prevent
//                                synthesis pruning of read_add_cntr →
//                                end_read_reg; secondary purpose: runtime
//                                diagnostic of READ progress)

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

    // ── Control registers ─────────────────────────────────────────────
    reg ctrl_write;
    reg ctrl_sec_erase;
    reg ctrl_rd_status;
    reg ctrl_shift_bytes;
    reg ctrl_wren;
    reg ctrl_reset;
    reg ctrl_rden_drop;
    reg ctrl_fast_read;
    reg [23:0] addr_reg;
    reg [7:0]  datain_reg;

    // ── altasmi outputs ───────────────────────────────────────────────
    wire        am_busy;
    wire        am_data_valid;
    wire [7:0]  am_dataout;
    wire [7:0]  am_status_out;
    wire        am_illegal_erase;
    wire        am_illegal_write;
    wire [23:0] am_read_addr;       // NH7 fix: must be connected so Quartus
                                    // doesn't prune read_add_cntr →
                                    // end_read_reg.  Surfaced over MMIO 0x18.

    // ── Power-on reset stretcher (NH6 fix) ────────────────────────────
    // altasmi_parallel spec: reset must be asserted ≥250 ns at power-up
    // to initialize the megafunction (FIFO counters, internal FSM).
    // Without this, am_data_valid is level-held high during pre-amble on
    // READ-class opcodes — exactly the symptom captured by patch 0010's
    // diagnostic STATUS-trace (Phase A RDSR works, Phase B READ hangs at
    // pre-amble with STATUS=0x03 across 10M poll iters).
    //
    // Stretch the megafunction's reset for 31 cycles after rst_n
    // deasserts (= 620 ns @ 50 MHz, 2.5× the spec minimum), then OR
    // with a firmware-issued soft-reset pulse so firmware can still
    // request a soft-reset on demand.
    reg [4:0] am_por_cnt;
    wire am_por_done = &am_por_cnt;  // saturates at 5'b11111
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)             am_por_cnt <= 5'd0;
        else if (!am_por_done)  am_por_cnt <= am_por_cnt + 5'd1;
    end

    // NH13 (2026-05-17 silicon): the original `am_reset_in = ctrl_reset
    // | ~am_por_done` left firmware-issued ctrl_reset as a 1-cycle pulse
    // (~20 ns @ 50 MHz), well below the megafunction's 250 ns reset
    // spec.  Effect: the megafunction's internal read_add_cntr (lpm_counter)
    // did NOT actually reset on CTRL.b6 writes, so consecutive
    // FAST_READs in the same boot returned non-deterministic bytes
    // (counter state leaked across operations).  Stretch the firmware-
    // issued pulse to 16 cycles (= 320 ns @ 50 MHz) via a small load-
    // -and-count-down counter; sticky flag clearing logic still triggers
    // on the 1-cycle ctrl_reset (idempotent for multiple cycles, harmless).
    reg [4:0] ctrl_reset_cnt;
    wire ctrl_reset_active = |ctrl_reset_cnt;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                 ctrl_reset_cnt <= 5'd0;
        else if (ctrl_reset)        ctrl_reset_cnt <= 5'd16;
        else if (ctrl_reset_active) ctrl_reset_cnt <= ctrl_reset_cnt - 5'd1;
    end
    wire am_reset_in = ctrl_reset_active | ~am_por_done;

    // Generated by qmegawiz from rtl/ip/epcs_ctrl.v (altasmi_parallel
    // wrapper, EPCS16, Cyclone IV E, USE_ASMIBLOCK=ON — drives the
    // dedicated AS pins DCLK/nCSO/ASDO/DATA0 automatically).
    // NH8 v3: firmware-controlled rden via CTRL.b7 pulse.
    //
    // History: NH8 v1 (rden=~dataout_read_req) preserved end_read_reg
    // at synthesis but never fired it at runtime — the rden-drop
    // window misaligned with data_valid_wire pulses.  NH8 v2 (rden=0)
    // fired end_read_reg too aggressively — FSM aborted before
    // shifting any data byte.  Trace evidence: B1 STATUS=0x00 right
    // after CTRL=READ (busy never even asserted; the operation
    // exited immediately).
    //
    // Correct semantics: hold rden=1 while bytes are being shifted,
    // drop rden=0 for one cycle AFTER the final byte's data_valid
    // pulse to signal "this was the last byte → terminate read."
    //
    // Default am_rden=1.  Two termination paths, both supported:
    //   (a) Firmware pulses CTRL.b7=1 (single-cycle RDEN_DROP).  Race-prone:
    //       the rden=0 pulse must align with the megafunction's single-cycle
    //       data_valid_wire pulse for end_read_reg to fire.  Empirically
    //       unreliable on NH9 (C4 TIMEOUT 3/3 reproducible).
    //   (b) NH10 AUTO-TERMINATE: when firmware clears the FAST_READ level
    //       bit (CTRL=0) while the megafunction is still busy, the wrapper
    //       HOLDS am_rden=0 until busy drops.  end_read_reg gets unlimited
    //       cycles to align with the data_valid_wire pulse — termination
    //       always completes within one shift cycle (~150 sysclks).
    //   Firmware API: just write CTRL=0 then wait_not_busy().  The b7 pulse
    //   is retained for back-compat but is now redundant.
    wire am_rden = ~ctrl_rden_drop & ~(am_busy & ~ctrl_fast_read);

    epcs_ctrl u_am (
        .clkin         (clk),
        .reset         (am_reset_in),
        .addr          (addr_reg),
        .datain        (datain_reg),
        .rden          (am_rden),
        .fast_read     (ctrl_fast_read),
        .write         (ctrl_write),
        .sector_erase  (ctrl_sec_erase),
        .read_status   (ctrl_rd_status),
        .shift_bytes   (ctrl_shift_bytes),
        .wren          (ctrl_wren),
        .busy          (am_busy),
        .data_valid    (am_data_valid),
        .dataout       (am_dataout),
        .status_out    (am_status_out),
        .illegal_erase (am_illegal_erase),
        .illegal_write (am_illegal_write),
        .read_address  (am_read_addr)
    );

    // ── NH17: per-byte event detector (am_read_addr edge) ────────────
    // Replaces am_data_valid as the latch trigger.  am_data_valid is
    // LEVEL-LOCKED by the megafunction's dvalid_reg (epcs_ctrl.v line
    // 745: sets on first end_read_byte, cleared only by end_op_wire),
    // so NH16-fw's "firmware-side discard phantom byte" failed —
    // post-clear re-latch fires immediately with the stale am_dataout
    // because the level-locked am_data_valid is still high before the
    // next real end_read_byte event.
    //
    // am_read_addr = megafunction's read_add_reg (epcs_ctrl.v line
    // 1807), enabled by (end_read_byte & end_one_cyc_pos &
    // ~end_operation) per line 1159 → updates exactly ONCE per byte
    // during a read op.  Detecting transitions of this 24-bit value
    // gives a clean per-byte strobe to replace level-locked DV.
    //
    // Clocking: read_add_reg is on negedge clkin_wire (line 992-994);
    // wrapper samples on posedge clk → 10 ns of clock-edge margin at
    // 50 MHz, single sync flop is sufficient.  No metastability
    // concern (same clock domain, opposite edges).
    //
    // 24-bit compare (not LSB-only): read_add_cntr increments multiple
    // times between end_read_byte events (cnt_en=1 always, clk_en gates
    // on data_valid_wire which is also level-locked), so the captured
    // am_read_addr can jump by N>1 per event.  LSB-only would miss
    // events where the jump happens to keep LSB unchanged.
    //
    // Reset alignment: clear on ctrl_reset (NH13 wrapper trigger that
    // stretches am_reset_in to 16 cycles) so wrapper-side baseline
    // matches megafunction's read_add_reg=0 post-reset.
    reg [23:0] am_read_addr_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)          am_read_addr_d <= 24'd0;
        else if (ctrl_reset) am_read_addr_d <= 24'd0;
        else                 am_read_addr_d <= am_read_addr;
    end
    wire am_byte_event = (am_read_addr != am_read_addr_d);

    // ── Sticky flags + dataout latch ──────────────────────────────────
    reg flag_illegal_erase;
    reg flag_illegal_write;
    reg flag_data_valid;
    reg [7:0] latched_dataout;
    reg       dataout_read_req;  // pulsed when firmware reads DATAOUT

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            flag_illegal_erase <= 1'b0;
            flag_illegal_write <= 1'b0;
            flag_data_valid    <= 1'b0;
            latched_dataout    <= 8'd0;
        end else begin
            if (am_illegal_erase) flag_illegal_erase <= 1'b1;
            if (am_illegal_write) flag_illegal_write <= 1'b1;
            // NH15 (2026-05-17 night): only load latched_dataout when the
            // slot is empty (flag_data_valid=0).  Previous behavior loaded
            // on EVERY am_data_valid pulse, so during a FAST_READ the
            // megafunction's free-running gen_cntr produced ~Mbyte/s of DV
            // pulses that overwrote latched_dataout faster than firmware's
            // MMIO polling could consume it — firmware ended up reading a
            // non-deterministic byte (whichever happened to be the most
            // recent overwrite at the cycle DATAOUT was read).  Root cause
            // of Phase C/D non-deterministic-bytes finding (NH14 capture
            // 646e1719 — bytes vary per bitstream rebuild AND per intra-
            // boot consecutive read).
            //
            // With this gate, the slot is a 1-deep FIFO: first DV pulse
            // captures the byte, subsequent DV pulses are dropped, firmware
            // reads DATAOUT to consume (dataout_read_req clears flag), and
            // the very next DV pulse can load the next byte.  Paired
            // firmware change: ONE CTRL=FAST_READ per byte (relying on
            // NH10 auto-terminate after each), with addr incremented per
            // byte — Phase E in mode_epcs_probe.
            //
            // For burst reads (>1 byte per op), the slot's 1-deep depth
            // still loses any bytes that arrive while the slot is full —
            // intentional, since for multi-byte bursts firmware can't keep
            // up anyway.  Phase 9-class redesign would add a wrapper FIFO
            // + length counter; out of scope for this iteration.
            //
            // NH17 (2026-05-17 night session 2): replace am_data_valid
            // (level-locked) with am_byte_event (per-byte pulse derived
            // from am_read_addr edge detect above).  See block header for
            // rationale.  NH16-fw refuted "firmware-side phantom discard"
            // because re-latch fires before next real byte under level-
            // lock; NH17 RTL fix delays re-latch until next end_read_byte
            // event.  Combined with the existing !flag_data_valid gate,
            // this gives a per-byte 1-deep FIFO instead of a
            // per-DV-pulse 1-deep FIFO.
            if (am_byte_event && !flag_data_valid) begin
                flag_data_valid <= 1'b1;
                latched_dataout <= am_dataout;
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

    // ── Bus transaction ───────────────────────────────────────────────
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
            // auto-clear pulse bits + read-req strobe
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
                                              flag_data_valid, am_busy};
                        8'h10: begin
                            xbus_dat_r       <= {24'd0, latched_dataout};
                            dataout_read_req <= 1'b1;
                        end
                        8'h14: xbus_dat_r <= {24'd0, am_status_out};
                        8'h18: xbus_dat_r <= {8'd0, am_read_addr};
                        default: xbus_dat_r <= 32'd0;
                    endcase
                end
            end
        end
    end

endmodule
