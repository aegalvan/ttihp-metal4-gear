/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * crc32_prog_reg.v — Configuration and 32-bit shift-register storage for the
 * programmable 1..32-bit GF(2) CRC / LFSR engine.
 */

`default_nettype none

module crc32_prog_reg (
    input  wire        clk,
    input  wire        rst_n,

    // CSR write interface from pe_core
    input  wire        csr_wr_cfg_i,
    input  wire        csr_wr_poly_lo_i,
    input  wire        csr_wr_poly_hi_i,
    input  wire        csr_wr_val_lo_i,
    input  wire        csr_wr_val_hi_i,
    input  wire        csr_wr_xor_lo_i,
    input  wire        csr_wr_xor_hi_i,
    input  wire [15:0] csr_wdata_i,

    // Synchronous reset and single-bit step from PRL-Codec / SYS.CRC_RST
    input  wire        crc_rst_i,
    input  wire        step_en_i,
    input  wire [31:0] next_val_i,
    input  wire [31:0] width_mask_i,

    output reg  [8:0]  cfg_q,
    output reg  [31:0] poly_q,
    output reg  [31:0] val_q,
    output reg  [31:0] xor_out_q
);

    always @(posedge clk) begin
        if (!rst_n) begin
            cfg_q     <= 9'h007; // default 8-bit
            poly_q    <= 32'h00000007;
            val_q     <= 32'h00000000;
            xor_out_q <= 32'h00000000;
        end else begin
            if (csr_wr_cfg_i)     cfg_q            <= csr_wdata_i[8:0];
            if (csr_wr_poly_lo_i) poly_q[15:0]     <= csr_wdata_i;
            if (csr_wr_poly_hi_i) poly_q[31:16]    <= csr_wdata_i;
            if (csr_wr_xor_lo_i)  xor_out_q[15:0]  <= csr_wdata_i;
            if (csr_wr_xor_hi_i)  xor_out_q[31:16] <= csr_wdata_i;

            if (crc_rst_i) begin
                val_q <= 32'h00000000;
            end else if (csr_wr_val_lo_i) begin
                val_q[15:0] <= csr_wdata_i & width_mask_i[15:0];
            end else if (csr_wr_val_hi_i) begin
                val_q[31:16] <= csr_wdata_i & width_mask_i[31:16];
            end else if (step_en_i) begin
                val_q <= next_val_i;
            end
        end
    end

endmodule

`default_nettype wire
