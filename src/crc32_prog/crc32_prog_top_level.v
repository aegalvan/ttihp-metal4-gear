/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * crc32_prog_top_level.v — Programmable 1..32-bit GF(2) CRC/LFSR unit.
 */

`default_nettype none

module crc32_prog_top_level (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        csr_wr_cfg_i,
    input  wire        csr_wr_poly_lo_i,
    input  wire        csr_wr_poly_hi_i,
    input  wire        csr_wr_val_lo_i,
    input  wire        csr_wr_val_hi_i,
    input  wire        csr_wr_xor_lo_i,
    input  wire        csr_wr_xor_hi_i,
    input  wire [15:0] csr_wdata_i,

    input  wire        crc_rst_i,
    input  wire        step_en_i,
    input  wire        step_bit_i,

    output wire [8:0]  cfg_o,
    output wire [31:0] poly_o,
    output wire [31:0] xor_out_o,
    output wire [31:0] crc_final_o,
    output wire        crc_ok_o
);

    wire [31:0] val_q;
    wire [31:0] width_mask;
    wire [31:0] next_val;

    crc32_prog_ctrl u_ctrl (
        .cfg_i        (cfg_o),
        .poly_i       (poly_o),
        .val_i        (val_q),
        .xor_out_i    (xor_out_o),
        .step_bit_i   (step_bit_i),
        .width_mask_o (width_mask),
        .next_val_o   (next_val),
        .crc_final_o  (crc_final_o),
        .crc_ok_o     (crc_ok_o)
    );

    crc32_prog_reg u_reg (
        .clk              (clk),
        .rst_n            (rst_n),
        .csr_wr_cfg_i     (csr_wr_cfg_i),
        .csr_wr_poly_lo_i (csr_wr_poly_lo_i),
        .csr_wr_poly_hi_i (csr_wr_poly_hi_i),
        .csr_wr_val_lo_i  (csr_wr_val_lo_i),
        .csr_wr_val_hi_i  (csr_wr_val_hi_i),
        .csr_wr_xor_lo_i  (csr_wr_xor_lo_i),
        .csr_wr_xor_hi_i  (csr_wr_xor_hi_i),
        .csr_wdata_i      (csr_wdata_i),
        .crc_rst_i        (crc_rst_i),
        .step_en_i        (step_en_i),
        .next_val_i       (next_val),
        .width_mask_i     (width_mask),
        .cfg_q            (cfg_o),
        .poly_q           (poly_o),
        .val_q            (val_q),
        .xor_out_q        (xor_out_o)
    );

endmodule

`default_nettype wire
