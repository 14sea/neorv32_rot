// sha256_probe_top.v — minimal top for Quartus resource probe.
// Drives sha256_core from an internal LFSR and XOR-reduces hash_out to a pin,
// so nothing can be optimised away. Only clk/rst_n/led are real I/O.

`timescale 1ns / 1ps

module sha256_probe_top (
    input  wire clk,
    input  wire rst_n,
    output wire led
);
    reg [31:0] lfsr;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) lfsr <= 32'h1;
        else        lfsr <= {lfsr[30:0], lfsr[31]^lfsr[21]^lfsr[1]^lfsr[0]};

    reg [5:0] cyc;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) cyc <= 0;
        else        cyc <= cyc + 1;

    wire        w_load = (cyc < 16);
    wire [3:0]  w_addr = cyc[3:0];
    wire [31:0] w_data = lfsr;
    wire        start  = (cyc == 16);

    wire [255:0] hash_out;
    wire         done;

    sha256_core u_core (
        .clk(clk), .rst_n(rst_n),
        .w_load(w_load), .w_addr(w_addr), .w_data(w_data),
        .iv_in({32'h6a09e667,32'hbb67ae85,32'h3c6ef372,32'ha54ff53a,
                32'h510e527f,32'h9b05688c,32'h1f83d9ab,32'h5be0cd19}),
        .start(start), .done(done),
        .hash_out(hash_out)
    );

    // XOR-reduce to one pin so synth keeps everything
    assign led = ^hash_out ^ done;
endmodule
