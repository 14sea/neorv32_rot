// wb_altremote_update.v — Wishbone (NEORV32 XBUS) wrapper around the
// Cyclone IV E remote-update megafunction (altremote_update IP).
//
// 2026-05-20 REWRITE: switched from direct cycloneive_rublock primitive
// to megafunction.  Prior wrapper bypassed the megafunction because we
// thought 21.1 Lite's qmegawiz silent generator strips write_param/data_in
// — re-tested 2026-05-20 by elaborating altremote_update directly via
// Verilog-instantiation path through quartus_map, which auto-generates a
// fully-functional `rmtupdt_ik21` containing all the field decoders, the
// rublock_clock divider (`! (clock | idle_write_wait)`), and the correct
// param/data_in interface.  The "Lite strips" hypothesis is REFUTED.
//
// Why switch: 5 sessions of direct-primitive layout debugging failed —
// every 29-bit payload encoding (byte / word / Arria-LSB-AnF / no-AnF)
// caused chip fall-back to factory.  Empirical: 4 layout hypotheses
// tested via mode X parametric reconfig on 2026-05-20, all returned to
// page-0 RoT.  Inferred either chip primitive's actual layout is more
// complex than 29 flat bits OR the wrapper's 50 MHz clocking violates
// the primitive's timing.  The megafunction handles both correctly.
//
// IP parameters (matches our 24-bit EPCS / Cyclone IV E):
//   config_device_addr_width = 24     (24-bit byte address)
//   in_data_width            = 24
//   out_data_width           = 29
//   operation_mode           = "REMOTE"
//   is_epcq                  = "false"  (EPCS, not EPCQ)
//   support_write_check      = "1"     (need write_param/data_in)
//   intended_device_family   = "Cyclone IV E"
//
// Base: 0xF3000000.  1 MB decode (xbus_adr[31:20] == 12'hF30).
//
// Register map (byte offsets, 32-bit accesses):
//   0x00  DATA    (R/W) write side: data_in[23:0] for next write_param
//                       read side : data_out[28:0] from last read_param
//   0x04  CTRL    (W)   packed control word; writing triggers actions:
//                       [2:0]  = param[2:0] (field selector)
//                       [3]    = pulse write_param this cycle
//                       [4]    = pulse read_param this cycle
//                       [5]    = pulse reset_timer this cycle
//                       [6]    = pulse reconfig this cycle (POINT OF NO RETURN)
//                       [9:8]  = read_source[1:0] (for read_param)
//                       Pulses are gated by !busy.
//   0x08  STATUS  (R)   [0] = busy (from megafunction)
//
// Param values (Cyclone IV / Cyclone 10 LP per Intel docs + ALSE app note):
//   3'b100 = Page Select   (24-bit byte address; chip uses high 22 bits)
//   3'b011 = Watchdog Enable (data_in[0])
//   3'b010 = Watchdog Timeout (12 bits)
//   3'b001 = Early ConfDone Check / Cd_early (data_in[0])
//   3'b111 = Read reconfig source (use with read_source=01)
//
// Firmware sequence to boot application slot 1 (byte 0x80000):
//   1. wait busy=0
//   2. DATA = 0x80000;                  CTRL = (100 << 0) | (1 << 3)  // write page
//   3. wait busy=0
//   4. DATA = 0x000000;                 CTRL = (011 << 0) | (1 << 3)  // WD disable
//   5. wait busy=0
//   6. DATA = 0x000001;                 CTRL = (001 << 0) | (1 << 3)  // Cd_early
//   7. wait busy=0
//   8. CTRL = (1 << 6)                                                 // reconfig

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

    // ── Megafunction signals ──────────────────────────────────────────
    reg  [23:0] data_in;
    wire [28:0] data_out;
    reg  [2:0]  param;
    reg  [1:0]  read_source;
    reg         write_param;
    reg         read_param;
    reg         reconfig;
    reg         reset_timer;
    wire        busy;

    altremote_update #(
        .config_device_addr_width(24),
        .in_data_width(24),
        .out_data_width(29),
        .operation_mode("REMOTE"),
        .lpm_type("altremote_update"),
        .support_write_check("1"),
        .check_app_pof("false"),
        .is_epcq("false"),
        .intended_device_family("Cyclone IV E")
    ) u_ru (
        .clock(clk),
        .reset(~rst_n),
        .reconfig(reconfig),
        .reset_timer(reset_timer),
        .write_param(write_param),
        .read_param(read_param),
        .param(param),
        .data_in(data_in),
        .read_source(read_source),
        .data_out(data_out),
        .busy(busy)
    );

    // ── Wishbone bus transaction ─────────────────────────────────────
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xbus_ack    <= 1'b0;
            xbus_dat_r  <= 32'd0;
            data_in     <= 24'd0;
            param       <= 3'd0;
            read_source <= 2'd0;
            write_param <= 1'b0;
            read_param  <= 1'b0;
            reconfig    <= 1'b0;
            reset_timer <= 1'b0;
        end else begin
            xbus_ack    <= 1'b0;
            // Auto-clear single-cycle pulses (megafunction needs only 1 cycle assertion)
            write_param <= 1'b0;
            read_param  <= 1'b0;
            reconfig    <= 1'b0;
            reset_timer <= 1'b0;

            if (xbus_cyc && xbus_stb && in_range && !xbus_ack) begin
                xbus_ack <= 1'b1;
                if (xbus_we) begin
                    case (off)
                        8'h00: data_in <= xbus_dat_w[23:0];
                        8'h04: begin
                            param       <= xbus_dat_w[2:0];
                            read_source <= xbus_dat_w[9:8];
                            if (!busy) begin
                                write_param <= xbus_dat_w[3];
                                read_param  <= xbus_dat_w[4];
                                reset_timer <= xbus_dat_w[5];
                                reconfig    <= xbus_dat_w[6];
                            end
                        end
                        default: ;
                    endcase
                end else begin
                    case (off)
                        8'h00: xbus_dat_r <= {3'd0, data_out};
                        8'h08: xbus_dat_r <= {31'd0, busy};
                        default: xbus_dat_r <= 32'd0;
                    endcase
                end
            end
        end
    end

endmodule
