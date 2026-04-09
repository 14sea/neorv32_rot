/*
 * Copyright (c) 2026
 *
 * Licensed under the MIT License.
 * See LICENSE file in the project root for full license information.
 */

// sha256_core.v — Iterative SHA-256 compression engine
//
// Computes:  hash_out = iv_in + compress(iv_in, W[0..15])
//
// Timing:
//   - Load W[0..15] via w_load/w_addr/w_data while !active
//   - Assert start (may coincide with last w_load on w_addr=15)
//   - done pulses HIGH for 1 cycle exactly 66 cycles after start
//   - hash_out is valid when done=1 and holds until next start
//
// Resource estimate: ~2900 LEs, 0 M9K, 0 multipliers

`timescale 1ns / 1ps

module sha256_core (
    input  wire         clk,
    input  wire         rst_n,

    // W block loading (call before start, 1 word per cycle)
    input  wire         w_load,
    input  wire [3:0]   w_addr,
    input  wire [31:0]  w_data,

    // IV chaining: hash_out = iv_in + compress(iv_in, block)
    // Use SHA256_IV for first block; use previous hash_out for chained blocks.
    input  wire [255:0] iv_in,

    // Control
    input  wire         start,    // 1-cycle pulse to begin 64 rounds
    output reg          done,     // 1-cycle pulse when hash_out is valid

    // Result (big-endian: [255:224]=H0, [31:0]=H7)
    output reg  [255:0] hash_out
);

    // ── SHA-256 initial hash values ─────────────────────────────────────────
    localparam [255:0] SHA256_IV_DEFAULT =
        {32'h6a09e667, 32'hbb67ae85, 32'h3c6ef372, 32'ha54ff53a,
         32'h510e527f, 32'h9b05688c, 32'h1f83d9ab, 32'h5be0cd19};

    // ── State registers ─────────────────────────────────────────────────────
    reg [31:0]  W [0:15];       // message schedule ring buffer
    reg [31:0]  a, b, c, d, e, f, g, h;  // working variables
    reg [255:0] iv_save;        // captured IV for finalize
    reg         active;
    reg [6:0]   round_cnt;      // 0..64

    // ── Ring-buffer index helpers (4-bit, auto-wrap mod 16) ─────────────────
    wire [3:0] widx   = round_cnt[3:0];
    wire [3:0] widx1  = widx + 4'd1;
    wire [3:0] widx9  = widx + 4'd9;
    wire [3:0] widx14 = widx + 4'd14;

    // ── SHA-256 utility functions ────────────────────────────────────────────
    function [31:0] rotr;
        input [31:0] x;
        input [4:0]  n;
        rotr = (x >> n) | (x << (32 - n));
    endfunction

    // Message-schedule σ functions
    function [31:0] lsig0;
        input [31:0] x;
        lsig0 = rotr(x, 7) ^ rotr(x, 18) ^ (x >> 3);
    endfunction

    function [31:0] lsig1;
        input [31:0] x;
        lsig1 = rotr(x, 17) ^ rotr(x, 19) ^ (x >> 10);
    endfunction

    // ── Message schedule ────────────────────────────────────────────────────
    wire [31:0] new_w = lsig1(W[widx14]) + W[widx9] + lsig0(W[widx1]) + W[widx];
    wire [31:0] w_t   = (round_cnt < 7'd16) ? W[widx] : new_w;

    // ── Compression round wires ─────────────────────────────────────────────
    wire [31:0] sig0_a  = rotr(a,  2) ^ rotr(a, 13) ^ rotr(a, 22);
    wire [31:0] sig1_e  = rotr(e,  6) ^ rotr(e, 11) ^ rotr(e, 25);
    wire [31:0] ch_efg  = (e & f) ^ (~e & g);
    wire [31:0] maj_abc = (a & b) ^ (a & c) ^ (b & c);

    // Round constant K[t] — combinational lookup
    reg [31:0] K_t;
    always @(*) begin
        case (round_cnt)
            7'd0:  K_t = 32'h428a2f98;  7'd1:  K_t = 32'h71374491;
            7'd2:  K_t = 32'hb5c0fbcf;  7'd3:  K_t = 32'he9b5dba5;
            7'd4:  K_t = 32'h3956c25b;  7'd5:  K_t = 32'h59f111f1;
            7'd6:  K_t = 32'h923f82a4;  7'd7:  K_t = 32'hab1c5ed5;
            7'd8:  K_t = 32'hd807aa98;  7'd9:  K_t = 32'h12835b01;
            7'd10: K_t = 32'h243185be;  7'd11: K_t = 32'h550c7dc3;
            7'd12: K_t = 32'h72be5d74;  7'd13: K_t = 32'h80deb1fe;
            7'd14: K_t = 32'h9bdc06a7;  7'd15: K_t = 32'hc19bf174;
            7'd16: K_t = 32'he49b69c1;  7'd17: K_t = 32'hefbe4786;
            7'd18: K_t = 32'h0fc19dc6;  7'd19: K_t = 32'h240ca1cc;
            7'd20: K_t = 32'h2de92c6f;  7'd21: K_t = 32'h4a7484aa;
            7'd22: K_t = 32'h5cb0a9dc;  7'd23: K_t = 32'h76f988da;
            7'd24: K_t = 32'h983e5152;  7'd25: K_t = 32'ha831c66d;
            7'd26: K_t = 32'hb00327c8;  7'd27: K_t = 32'hbf597fc7;
            7'd28: K_t = 32'hc6e00bf3;  7'd29: K_t = 32'hd5a79147;
            7'd30: K_t = 32'h06ca6351;  7'd31: K_t = 32'h14292967;
            7'd32: K_t = 32'h27b70a85;  7'd33: K_t = 32'h2e1b2138;
            7'd34: K_t = 32'h4d2c6dfc;  7'd35: K_t = 32'h53380d13;
            7'd36: K_t = 32'h650a7354;  7'd37: K_t = 32'h766a0abb;
            7'd38: K_t = 32'h81c2c92e;  7'd39: K_t = 32'h92722c85;
            7'd40: K_t = 32'ha2bfe8a1;  7'd41: K_t = 32'ha81a664b;
            7'd42: K_t = 32'hc24b8b70;  7'd43: K_t = 32'hc76c51a3;
            7'd44: K_t = 32'hd192e819;  7'd45: K_t = 32'hd6990624;
            7'd46: K_t = 32'hf40e3585;  7'd47: K_t = 32'h106aa070;
            7'd48: K_t = 32'h19a4c116;  7'd49: K_t = 32'h1e376c08;
            7'd50: K_t = 32'h2748774c;  7'd51: K_t = 32'h34b0bcb5;
            7'd52: K_t = 32'h391c0cb3;  7'd53: K_t = 32'h4ed8aa4a;
            7'd54: K_t = 32'h5b9cca4f;  7'd55: K_t = 32'h682e6ff3;
            7'd56: K_t = 32'h748f82ee;  7'd57: K_t = 32'h78a5636f;
            7'd58: K_t = 32'h84c87814;  7'd59: K_t = 32'h8cc70208;
            7'd60: K_t = 32'h90befffa;  7'd61: K_t = 32'ha4506ceb;
            7'd62: K_t = 32'hbef9a3f7;  7'd63: K_t = 32'hc67178f2;
            default: K_t = 32'h0;
        endcase
    end

    wire [31:0] T1 = h + sig1_e + ch_efg + K_t + w_t;
    wire [31:0] T2 = sig0_a + maj_abc;

    // ── Main FSM ────────────────────────────────────────────────────────────
    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active    <= 1'b0;
            round_cnt <= 7'd0;
            done      <= 1'b0;
            hash_out  <= 256'd0;
            iv_save   <= 256'd0;
            a <= 32'd0; b <= 32'd0; c <= 32'd0; d <= 32'd0;
            e <= 32'd0; f <= 32'd0; g <= 32'd0; h <= 32'd0;
            for (i = 0; i < 16; i = i + 1)
                W[i] <= 32'd0;
        end else begin
            done <= 1'b0;  // default: not done

            // W loading (allowed while idle; caller must not load while active)
            if (w_load)
                W[w_addr] <= w_data;

            if (start && !active) begin
                // Capture IV and initialise working variables
                iv_save <= iv_in;
                a <= iv_in[255:224];  // H0
                b <= iv_in[223:192];  // H1
                c <= iv_in[191:160];  // H2
                d <= iv_in[159:128];  // H3
                e <= iv_in[127: 96];  // H4
                f <= iv_in[ 95: 64];  // H5
                g <= iv_in[ 63: 32];  // H6
                h <= iv_in[ 31:  0];  // H7
                active    <= 1'b1;
                round_cnt <= 7'd0;

            end else if (active) begin
                if (round_cnt < 7'd64) begin
                    // ── SHA-256 round ──
                    h <= g;
                    g <= f;
                    f <= e;
                    e <= d + T1;
                    d <= c;
                    c <= b;
                    b <= a;
                    a <= T1 + T2;
                    // Update ring buffer for schedule expansion
                    if (round_cnt >= 7'd16)
                        W[widx] <= new_w;
                    round_cnt <= round_cnt + 7'd1;

                end else begin
                    // ── Finalize: hash_out = IV + [a..h] ──
                    hash_out[255:224] <= iv_save[255:224] + a;
                    hash_out[223:192] <= iv_save[223:192] + b;
                    hash_out[191:160] <= iv_save[191:160] + c;
                    hash_out[159:128] <= iv_save[159:128] + d;
                    hash_out[127: 96] <= iv_save[127: 96] + e;
                    hash_out[ 95: 64] <= iv_save[ 95: 64] + f;
                    hash_out[ 63: 32] <= iv_save[ 63: 32] + g;
                    hash_out[ 31:  0] <= iv_save[ 31:  0] + h;
                    done   <= 1'b1;
                    active <= 1'b0;
                end
            end
        end
    end

endmodule
