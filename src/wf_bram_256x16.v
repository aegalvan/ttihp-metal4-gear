/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * Xilinx Vivado BRAM behavioral/synthesizable wrapper matching the exact
 * 1-cycle synchronous read/write and active-high bit-mask semantics of the
 * IHP SG13CMOS5L RM_IHPSG13_1P_256x16_c2_bm_bist macro.
 * Used only when SYNTH_FPGA is defined (e.g., Zybo Z7-10 builds).
 */

`default_nettype none

module wf_bram_256x16 (
    input  wire        A_CLK,
    input  wire        A_MEN,
    input  wire        A_WEN,
    input  wire        A_REN,
    input  wire [7:0]  A_ADDR,
    input  wire [15:0] A_DIN,
    input  wire        A_DLY,
    output reg  [15:0] A_DOUT,
    input  wire [15:0] A_BM,
    input  wire        A_BIST_CLK,
    input  wire        A_BIST_EN,
    input  wire        A_BIST_MEN,
    input  wire        A_BIST_WEN,
    input  wire        A_BIST_REN,
    input  wire [7:0]  A_BIST_ADDR,
    input  wire [15:0] A_BIST_DIN,
    input  wire [15:0] A_BIST_BM
);

    reg [15:0] mem [0:255];
    integer i;

    always @(posedge A_CLK) begin
        if (A_MEN) begin
            if (A_WEN) begin
                for (i = 0; i < 16; i = i + 1) begin
                    if (A_BM[i]) begin
                        mem[A_ADDR][i] <= A_DIN[i];
                        if (A_REN) begin
                            A_DOUT[i] <= A_DIN[i];
                        end
                    end else if (A_REN) begin
                        A_DOUT[i] <= mem[A_ADDR][i];
                    end
                end
            end else if (A_REN) begin
                A_DOUT <= mem[A_ADDR];
            end
        end
    end

    wire _unused = &{
        A_DLY, A_BIST_CLK, A_BIST_EN, A_BIST_MEN, A_BIST_WEN,
        A_BIST_REN, A_BIST_ADDR, A_BIST_DIN, A_BIST_BM, 1'b0
    };

endmodule

`default_nettype wire
