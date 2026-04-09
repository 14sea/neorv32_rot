// wb_sha256.v — Wishbone (NEORV32 XBUS) bridge for sha256_core.
//
// Base: 0xF1000000. Address decode on xbus_adr[31:20] == 12'hF10 → 1 MB window.
// Only ACKs when in_range; otherwise stays quiet so another peripheral can claim.
//
// Register map (byte offsets, 32-bit words):
//   0x00  CTRL   (W) bit0 = start pulse (auto-clear)
//   0x04  STATUS (R) bit0 = busy, bit1 = done_sticky (clear-on-read)
//   0x08  IV0   .. 0x24  IV7    (R/W)  seed / previous hash for chaining
//   0x28  W0    .. 0x64  W15    (W)    512-bit message block
//   0x68  H0    .. 0x84  H7     (R)    hash result
//
// Usage:
//   1. Write IV0..IV7 (SHA-256 defaults for first block, or previous H for chained).
//   2. Write W0..W15 (message block, already padded).
//   3. Write CTRL = 1 to start.
//   4. Poll STATUS until bit1 (done) set.
//   5. Read H0..H7.

module wb_sha256 (
    input         clk,
    input         rst_n,

    // NEORV32 XBUS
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

    // 1 MB decode window at 0xF1000000
    wire in_range = (xbus_adr[31:20] == 12'hF10);
    wire [7:0] off = xbus_adr[7:0];  // 256 B map is enough (0x00..0x84)

    // ── IV registers (R/W) ─────────────────────────────────────────────────
    reg [31:0] iv_reg [0:7];

    // ── Core I/O ───────────────────────────────────────────────────────────
    reg          core_w_load;
    reg [3:0]    core_w_addr;
    reg [31:0]   core_w_data;
    reg          core_start;
    wire         core_done;
    wire [255:0] core_hash;

    wire [255:0] iv_cat = {iv_reg[0], iv_reg[1], iv_reg[2], iv_reg[3],
                           iv_reg[4], iv_reg[5], iv_reg[6], iv_reg[7]};

    sha256_core u_core (
        .clk(clk), .rst_n(rst_n),
        .w_load(core_w_load), .w_addr(core_w_addr), .w_data(core_w_data),
        .iv_in(iv_cat),
        .start(core_start), .done(core_done),
        .hash_out(core_hash)
    );

    // ── Busy / done tracking (single driver; status-read clears via req) ───
    reg busy;
    reg done_sticky;
    reg status_read_req;  // pulsed by bus block when STATUS is read
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0;
            done_sticky <= 1'b0;
        end else begin
            if (core_start)  busy <= 1'b1;
            if (core_done) begin
                busy <= 1'b0;
                done_sticky <= 1'b1;
            end else if (status_read_req) begin
                done_sticky <= 1'b0;
            end
        end
    end

    // ── Hash output slicing (off 0x68..0x84 → H0..H7) ─────────────────────
    wire [2:0] h_idx = (off - 8'h68) >> 2;
    reg [31:0] h_mux;
    always @(*) begin
        case (h_idx)
            3'd0: h_mux = core_hash[255:224];  // H0
            3'd1: h_mux = core_hash[223:192];
            3'd2: h_mux = core_hash[191:160];
            3'd3: h_mux = core_hash[159:128];
            3'd4: h_mux = core_hash[127: 96];
            3'd5: h_mux = core_hash[ 95: 64];
            3'd6: h_mux = core_hash[ 63: 32];
            3'd7: h_mux = core_hash[ 31:  0];
        endcase
    end

    // ── Bus transaction ────────────────────────────────────────────────────
    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xbus_ack    <= 1'b0;
            xbus_dat_r  <= 32'd0;
            core_w_load <= 1'b0;
            core_w_addr <= 4'd0;
            core_w_data <= 32'd0;
            core_start  <= 1'b0;
            status_read_req <= 1'b0;
            for (i = 0; i < 8; i = i + 1)
                iv_reg[i] <= 32'd0;
        end else begin
            xbus_ack        <= 1'b0;
            core_w_load     <= 1'b0;
            core_start      <= 1'b0;
            status_read_req <= 1'b0;

            if (xbus_cyc && xbus_stb && in_range && !xbus_ack) begin
                xbus_ack <= 1'b1;

                if (xbus_we) begin
                    // Writes
                    if (off == 8'h00) begin
                        core_start <= xbus_dat_w[0];
                    end else if (off >= 8'h08 && off <= 8'h24) begin
                        iv_reg[(off - 8'h08) >> 2] <= xbus_dat_w;  // 0x08→idx0
                    end else if (off >= 8'h28 && off <= 8'h64) begin
                        core_w_load <= 1'b1;
                        core_w_addr <= (off - 8'h28) >> 2;
                        core_w_data <= xbus_dat_w;
                    end
                end else begin
                    // Reads
                    if (off == 8'h04) begin
                        xbus_dat_r <= {30'd0, done_sticky, busy};
                        status_read_req <= 1'b1;  // clear-on-read (handled in tracking block)
                    end else if (off >= 8'h08 && off <= 8'h24) begin
                        xbus_dat_r <= iv_reg[(off - 8'h08) >> 2];
                    end else if (off >= 8'h68 && off <= 8'h84) begin
                        xbus_dat_r <= h_mux;
                    end else begin
                        xbus_dat_r <= 32'd0;
                    end
                end
            end
        end
    end

endmodule
