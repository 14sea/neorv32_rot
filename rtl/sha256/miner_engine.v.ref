/*
 * Copyright (c) 2026
 *
 * Licensed under the MIT License.
 * See LICENSE file in the project root for full license information.
 */

// miner_engine.v — UART FSM + SHA256d orchestration
//
// CMD 0x01 HASH_ONCE:
//   Host → FPGA: AA 55 01 + header[80]
//   FPGA → Host: hash[32]                       (big-endian, H0 MSB first)
//
// CMD 0x02 HASH_SCAN:
//   Host → FPGA: AA 55 02 + header[76] + nonce_start[4] + nonce_count[4]
//   FPGA → Host: best_nonce[4] + best_hash[32]
//   Scans nonces nonce_start .. nonce_start+nonce_count-1 (big-endian on wire).
//   block1 midstate is computed once; only block2+SHA2 repeat per nonce.
//   Returns the nonce whose SHA256d is smallest (best PoW).
//
// SHA256d chain:
//   Block1  header[0..63]           + SHA256_IV → midstate
//   Block2  header[64..75] + nonce  + midstate  → hash1
//   SHA2    hash1 + padding         + SHA256_IV → final_hash

`timescale 1ns / 1ps

module miner_engine (
    input  wire        clk,
    input  wire        rst_n,
    // UART
    input  wire [7:0]  rx_data,
    input  wire        rx_valid,
    output reg  [7:0]  tx_data,
    output reg         tx_start,
    input  wire        tx_busy,
    // SHA-256 core interface
    output reg         sha_w_load,
    output reg  [3:0]  sha_w_addr,
    output reg  [31:0] sha_w_data,
    output reg  [255:0] sha_iv_in,
    output reg         sha_start,
    input  wire        sha_done,
    input  wire [255:0] sha_hash_out,
    // LED
    output reg  [3:0]  status_led
);

    // ── SHA-256 initial hash value ───────────────────────────────────────────
    localparam [255:0] SHA256_IV =
        {32'h6a09e667, 32'hbb67ae85, 32'h3c6ef372, 32'ha54ff53a,
         32'h510e527f, 32'h9b05688c, 32'h1f83d9ab, 32'h5be0cd19};

    // ── State encoding (5-bit) ───────────────────────────────────────────────
    localparam [4:0]
        S_IDLE         = 5'd0,
        S_SYNC1        = 5'd1,
        S_CMD          = 5'd2,
        // HASH_ONCE
        S_HO_RECV      = 5'd3,
        S_HO_LOAD_B1   = 5'd4,
        S_HO_WAIT_B1   = 5'd5,
        S_HO_LOAD_B2   = 5'd6,
        S_HO_WAIT_B2   = 5'd7,
        S_HO_LOAD_SHA2 = 5'd8,
        S_HO_WAIT_SHA2 = 5'd9,
        S_HO_SEND      = 5'd10,
        S_HO_SEND_WAIT = 5'd11,
        // HASH_SCAN
        S_HS_RECV      = 5'd12,
        S_HS_LOAD_MS   = 5'd13,
        S_HS_WAIT_MS   = 5'd14,
        S_HS_LOAD_B2   = 5'd15,
        S_HS_WAIT_B2   = 5'd16,
        S_HS_LOAD_S2   = 5'd17,
        S_HS_WAIT_S2   = 5'd18,
        S_HS_SEND      = 5'd19,
        S_HS_SEND_WAIT = 5'd20;

    reg [4:0] state;

    // ── Buffers ──────────────────────────────────────────────────────────────
    reg [7:0]   header_buf [0:79];  // 80-byte header (reused for both cmds)
    reg [255:0] midstate;
    reg [255:0] hash1;
    reg [255:0] final_hash;

    // ── Counters ─────────────────────────────────────────────────────────────
    reg [6:0]  byte_cnt;    // 0..83 (HASH_SCAN recv: 76+4+4)
    reg [3:0]  load_cnt;    // 0..15 for W loading
    reg [5:0]  send_cnt;    // 0..35 (HASH_SCAN: nonce4 + hash32)

    // ── HASH_SCAN registers ──────────────────────────────────────────────────
    reg [31:0]  hs_nonce;        // current nonce (used directly as W[3])
    reg [31:0]  hs_nonce_count;  // remaining nonces to scan
    reg [31:0]  hs_best_nonce;
    reg [255:0] hs_best_hash;    // lowest hash seen so far

    // ── W word builders ──────────────────────────────────────────────────────

    // Block1 (shared): W[k] = header_buf[k*4 .. k*4+3]
    wire [5:0]  hdr_base = {load_cnt, 2'b00};
    wire [31:0] hdr_word = {header_buf[hdr_base],
                             header_buf[hdr_base+6'd1],
                             header_buf[hdr_base+6'd2],
                             header_buf[hdr_base+6'd3]};

    // HASH_ONCE block2: header[64..79] + SHA-256 padding (640-bit message)
    function [31:0] block2_word;
        input [3:0] idx;
        case (idx)
            4'd0:    block2_word = {header_buf[64], header_buf[65], header_buf[66], header_buf[67]};
            4'd1:    block2_word = {header_buf[68], header_buf[69], header_buf[70], header_buf[71]};
            4'd2:    block2_word = {header_buf[72], header_buf[73], header_buf[74], header_buf[75]};
            4'd3:    block2_word = {header_buf[76], header_buf[77], header_buf[78], header_buf[79]};
            4'd4:    block2_word = 32'h80000000;
            4'd15:   block2_word = 32'h00000280;  // 640 bits
            default: block2_word = 32'h00000000;
        endcase
    endfunction

    // HASH_SCAN block2: header[64..75] + hs_nonce + SHA-256 padding
    function [31:0] hs_block2_word;
        input [3:0]  idx;
        input [31:0] nonce;
        case (idx)
            4'd0:    hs_block2_word = {header_buf[64], header_buf[65], header_buf[66], header_buf[67]};
            4'd1:    hs_block2_word = {header_buf[68], header_buf[69], header_buf[70], header_buf[71]};
            4'd2:    hs_block2_word = {header_buf[72], header_buf[73], header_buf[74], header_buf[75]};
            4'd3:    hs_block2_word = nonce;
            4'd4:    hs_block2_word = 32'h80000000;
            4'd15:   hs_block2_word = 32'h00000280;  // 640 bits
            default: hs_block2_word = 32'h00000000;
        endcase
    endfunction

    // SHA2 block: hash1 as 8 words + padding (256-bit message)
    function [31:0] sha2_word;
        input [3:0]   idx;
        input [255:0] h1;
        case (idx)
            4'd0:    sha2_word = h1[255:224];
            4'd1:    sha2_word = h1[223:192];
            4'd2:    sha2_word = h1[191:160];
            4'd3:    sha2_word = h1[159:128];
            4'd4:    sha2_word = h1[127: 96];
            4'd5:    sha2_word = h1[ 95: 64];
            4'd6:    sha2_word = h1[ 63: 32];
            4'd7:    sha2_word = h1[ 31:  0];
            4'd8:    sha2_word = 32'h80000000;
            4'd15:   sha2_word = 32'h00000100;  // 256 bits
            default: sha2_word = 32'h00000000;
        endcase
    endfunction

    // ── Main FSM ─────────────────────────────────────────────────────────────
    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            tx_data        <= 8'd0;
            tx_start       <= 1'b0;
            sha_w_load     <= 1'b0;
            sha_w_addr     <= 4'd0;
            sha_w_data     <= 32'd0;
            sha_iv_in      <= 256'd0;
            sha_start      <= 1'b0;
            status_led     <= 4'b0001;
            byte_cnt       <= 7'd0;
            load_cnt       <= 4'd0;
            send_cnt       <= 6'd0;
            midstate       <= 256'd0;
            hash1          <= 256'd0;
            final_hash     <= 256'd0;
            hs_nonce       <= 32'd0;
            hs_nonce_count <= 32'd0;
            hs_best_nonce  <= 32'd0;
            hs_best_hash   <= {256{1'b1}};
            for (i = 0; i < 80; i = i + 1)
                header_buf[i] <= 8'd0;
        end else begin
            // Defaults
            tx_start   <= 1'b0;
            sha_w_load <= 1'b0;
            sha_start  <= 1'b0;

            case (state)

            // ─── IDLE / SYNC / CMD ────────────────────────────────────────
            S_IDLE: begin
                status_led <= 4'b0001;
                if (rx_valid && rx_data == 8'hAA)
                    state <= S_SYNC1;
            end

            S_SYNC1: begin
                if (rx_valid)
                    state <= (rx_data == 8'h55) ? S_CMD : S_IDLE;
            end

            S_CMD: begin
                if (rx_valid) begin
                    case (rx_data)
                        8'h01: begin byte_cnt <= 7'd0; state <= S_HO_RECV; end
                        8'h02: begin byte_cnt <= 7'd0; state <= S_HS_RECV; end
                        default: state <= S_IDLE;
                    endcase
                end
            end

            // ─── HASH_ONCE: receive 80-byte header ───────────────────────
            S_HO_RECV: begin
                status_led <= 4'b0010;
                if (rx_valid) begin
                    header_buf[byte_cnt] <= rx_data;
                    if (byte_cnt == 7'd79) begin
                        load_cnt <= 4'd0;
                        state    <= S_HO_LOAD_B1;
                    end else begin
                        byte_cnt <= byte_cnt + 7'd1;
                    end
                end
            end

            // ─── HASH_ONCE: block1 W[0..15] from header[0..63] ──────────
            S_HO_LOAD_B1: begin
                status_led <= 4'b0100;
                sha_w_load <= 1'b1;
                sha_w_addr <= load_cnt;
                sha_w_data <= hdr_word;
                if (load_cnt == 4'd15) begin
                    sha_iv_in <= SHA256_IV;
                    sha_start <= 1'b1;
                    state     <= S_HO_WAIT_B1;
                end else begin
                    load_cnt <= load_cnt + 4'd1;
                end
            end

            S_HO_WAIT_B1: begin
                if (sha_done) begin
                    midstate <= sha_hash_out;
                    load_cnt <= 4'd0;
                    state    <= S_HO_LOAD_B2;
                end
            end

            // ─── HASH_ONCE: block2 W (header tail + padding) ─────────────
            S_HO_LOAD_B2: begin
                sha_w_load <= 1'b1;
                sha_w_addr <= load_cnt;
                sha_w_data <= block2_word(load_cnt);
                if (load_cnt == 4'd15) begin
                    sha_iv_in <= midstate;
                    sha_start <= 1'b1;
                    state     <= S_HO_WAIT_B2;
                end else begin
                    load_cnt <= load_cnt + 4'd1;
                end
            end

            S_HO_WAIT_B2: begin
                if (sha_done) begin
                    hash1    <= sha_hash_out;
                    load_cnt <= 4'd0;
                    state    <= S_HO_LOAD_SHA2;
                end
            end

            // ─── HASH_ONCE: SHA2 block (hash1 + padding) ─────────────────
            S_HO_LOAD_SHA2: begin
                sha_w_load <= 1'b1;
                sha_w_addr <= load_cnt;
                sha_w_data <= sha2_word(load_cnt, hash1);
                if (load_cnt == 4'd15) begin
                    sha_iv_in <= SHA256_IV;
                    sha_start <= 1'b1;
                    state     <= S_HO_WAIT_SHA2;
                end else begin
                    load_cnt <= load_cnt + 4'd1;
                end
            end

            S_HO_WAIT_SHA2: begin
                if (sha_done) begin
                    final_hash <= sha_hash_out;
                    send_cnt   <= 6'd0;
                    state      <= S_HO_SEND;
                end
            end

            // ─── HASH_ONCE: send 32-byte result (big-endian) ─────────────
            // Two-phase to handle 1-cycle tx_busy lag (see Known Pitfalls).
            S_HO_SEND: begin
                status_led <= 4'b1000;
                if (!tx_busy) begin
                    tx_data  <= final_hash[255 - send_cnt*8 -: 8];
                    tx_start <= 1'b1;
                    state    <= S_HO_SEND_WAIT;
                end
            end

            S_HO_SEND_WAIT: begin
                status_led <= 4'b1000;
                if (tx_busy) begin
                    if (send_cnt == 6'd31) begin
                        state <= S_IDLE;
                    end else begin
                        send_cnt <= send_cnt + 6'd1;
                        state    <= S_HO_SEND;
                    end
                end
            end

            // ─── HASH_SCAN: receive 84 bytes ─────────────────────────────
            // [0..75]  header (version + prev + merkle + time + bits)
            // [76..79] nonce_start big-endian → used directly as W[3]
            // [80..83] nonce_count big-endian
            S_HS_RECV: begin
                status_led <= 4'b0011;
                if (rx_valid) begin
                    if (byte_cnt < 7'd76) begin
                        header_buf[byte_cnt] <= rx_data;
                    end else if (byte_cnt == 7'd76) begin
                        hs_nonce[31:24] <= rx_data;
                    end else if (byte_cnt == 7'd77) begin
                        hs_nonce[23:16] <= rx_data;
                    end else if (byte_cnt == 7'd78) begin
                        hs_nonce[15:8]  <= rx_data;
                    end else if (byte_cnt == 7'd79) begin
                        hs_nonce[7:0]   <= rx_data;
                    end else if (byte_cnt == 7'd80) begin
                        hs_nonce_count[31:24] <= rx_data;
                    end else if (byte_cnt == 7'd81) begin
                        hs_nonce_count[23:16] <= rx_data;
                    end else if (byte_cnt == 7'd82) begin
                        hs_nonce_count[15:8]  <= rx_data;
                    end else begin  // byte_cnt == 83
                        hs_nonce_count[7:0]   <= rx_data;
                    end

                    if (byte_cnt == 7'd83) begin
                        load_cnt     <= 4'd0;
                        hs_best_hash <= {256{1'b1}};
                        state        <= S_HS_LOAD_MS;
                    end else begin
                        byte_cnt <= byte_cnt + 7'd1;
                    end
                end
            end

            // ─── HASH_SCAN: compute midstate (block1) once ───────────────
            S_HS_LOAD_MS: begin
                status_led <= 4'b0100;
                sha_w_load <= 1'b1;
                sha_w_addr <= load_cnt;
                sha_w_data <= hdr_word;  // header_buf[load_cnt*4..+3], indices 0..63
                if (load_cnt == 4'd15) begin
                    sha_iv_in <= SHA256_IV;
                    sha_start <= 1'b1;
                    state     <= S_HS_WAIT_MS;
                end else begin
                    load_cnt <= load_cnt + 4'd1;
                end
            end

            S_HS_WAIT_MS: begin
                if (sha_done) begin
                    midstate <= sha_hash_out;
                    load_cnt <= 4'd0;
                    state    <= S_HS_LOAD_B2;
                end
            end

            // ─── HASH_SCAN: block2 with current nonce ────────────────────
            S_HS_LOAD_B2: begin
                status_led <= 4'b0110;
                sha_w_load <= 1'b1;
                sha_w_addr <= load_cnt;
                sha_w_data <= hs_block2_word(load_cnt, hs_nonce);
                if (load_cnt == 4'd15) begin
                    sha_iv_in <= midstate;
                    sha_start <= 1'b1;
                    state     <= S_HS_WAIT_B2;
                end else begin
                    load_cnt <= load_cnt + 4'd1;
                end
            end

            S_HS_WAIT_B2: begin
                if (sha_done) begin
                    hash1    <= sha_hash_out;
                    load_cnt <= 4'd0;
                    state    <= S_HS_LOAD_S2;
                end
            end

            // ─── HASH_SCAN: SHA2 double-hash ─────────────────────────────
            S_HS_LOAD_S2: begin
                sha_w_load <= 1'b1;
                sha_w_addr <= load_cnt;
                sha_w_data <= sha2_word(load_cnt, hash1);
                if (load_cnt == 4'd15) begin
                    sha_iv_in <= SHA256_IV;
                    sha_start <= 1'b1;
                    state     <= S_HS_WAIT_S2;
                end else begin
                    load_cnt <= load_cnt + 4'd1;
                end
            end

            S_HS_WAIT_S2: begin
                if (sha_done) begin
                    // Keep best (lowest) hash
                    if (sha_hash_out < hs_best_hash) begin
                        hs_best_hash  <= sha_hash_out;
                        hs_best_nonce <= hs_nonce;
                    end
                    if (hs_nonce_count == 32'd1) begin
                        // Last nonce — send result
                        send_cnt <= 6'd0;
                        state    <= S_HS_SEND;
                    end else begin
                        hs_nonce_count <= hs_nonce_count - 32'd1;
                        hs_nonce       <= hs_nonce + 32'd1;
                        load_cnt       <= 4'd0;
                        state          <= S_HS_LOAD_B2;
                    end
                end
            end

            // ─── HASH_SCAN: send 36 bytes = best_nonce[4] + best_hash[32] ─
            // Byte 0..3:  best_nonce big-endian
            // Byte 4..35: best_hash  big-endian (H0 MSB first)
            S_HS_SEND: begin
                status_led <= 4'b1000;
                if (!tx_busy) begin
                    if (send_cnt < 6'd4)
                        tx_data <= hs_best_nonce[31 - send_cnt*8 -: 8];
                    else
                        tx_data <= hs_best_hash[255 - (send_cnt - 6'd4)*8 -: 8];
                    tx_start <= 1'b1;
                    state    <= S_HS_SEND_WAIT;
                end
            end

            S_HS_SEND_WAIT: begin
                status_led <= 4'b1000;
                if (tx_busy) begin
                    if (send_cnt == 6'd35) begin
                        state <= S_IDLE;
                    end else begin
                        send_cnt <= send_cnt + 6'd1;
                        state    <= S_HS_SEND;
                    end
                end
            end

            default: state <= S_IDLE;
            endcase
        end
    end

endmodule
