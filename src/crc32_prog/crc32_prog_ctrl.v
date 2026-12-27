/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * crc32_prog_ctrl.v — Combinational GF(2) single-bit step and finalization
 * supporting arbitrary width 1..32, reflected/unreflected mode, and XOR out.
 */

`default_nettype none

module crc32_prog_ctrl (
    input  wire [8:0]  cfg_i,
    input  wire [31:0] poly_i,
    input  wire [31:0] val_i,
    input  wire [31:0] xor_out_i,
    input  wire        step_bit_i,

    output wire [31:0] width_mask_o,
    output reg  [31:0] next_val_o,
    output reg  [31:0] crc_final_o,
    output wire        crc_ok_o
);

    wire [4:0] width_m1 = cfg_i[4:0];
    wire [5:0] width    = {1'b0, width_m1} + 6'd1;
    wire       ref_in   = cfg_i[5];
    wire       ref_out  = cfg_i[6];
    wire       inv_out  = cfg_i[7];

    // Mask of lowest `width` bits (avoid 32-bit shift edge case when width==32)
    assign width_mask_o = (width_m1 == 5'd31) ? 32'hFFFFFFFF : ((32'd1 << width) - 32'd1);

    function [31:0] bitrev_w;
        input [31:0] x;
        input [5:0]  w;
        reg   [31:0] rev;
        integer i;
        begin
            for (i = 0; i < 32; i = i + 1) begin
                rev[i] = x[31 - i];
            end
            bitrev_w = rev >> (6'd32 - w);
        end
    endfunction

    wire [31:0] poly_masked = poly_i & width_mask_o;
    wire [31:0] rpoly       = bitrev_w(poly_masked, width);
    wire [31:0] val_masked  = val_i & width_mask_o;

    reg        fb;
    reg [31:0] fin_pre;

    always @(*) begin
        if (ref_in) begin
            fb         = val_masked[0] ^ step_bit_i;
            next_val_o = (val_masked >> 1) ^ (fb ? rpoly : 32'd0);
        end else begin
            fb         = val_masked[width_m1] ^ step_bit_i;
            next_val_o = ((val_masked << 1) & width_mask_o) ^ (fb ? poly_masked : 32'd0);
        end

        fin_pre = (ref_out != ref_in) ? bitrev_w(val_masked, width) : val_masked;
        if (inv_out) begin
            crc_final_o = (fin_pre ^ width_mask_o) & width_mask_o;
        end else begin
            crc_final_o = (fin_pre ^ (xor_out_i & width_mask_o)) & width_mask_o;
        end
    end

    assign crc_ok_o = (crc_final_o == 32'd0);

    wire _unused = &{cfg_i[8], 1'b0};

endmodule

`default_nettype wire
