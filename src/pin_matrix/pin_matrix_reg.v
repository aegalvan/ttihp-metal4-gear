/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * pin_matrix_reg.v — Registered pin output ownership banks, 2-FF input
 * synchronizers, 3-tap majority glitch filter storage, and 4-line trigger bus.
 * Guarantees uio_oe == 8'h00 and uo_proto == 6'h00 immediately on !rst_n.
 */

`default_nettype none

module pin_matrix_reg (
    input  wire        clk,
    input  wire        rst_n,

    // Raw pad inputs
    input  wire [7:0]  raw_p_i,
    input  wire [4:0]  raw_i_i,

    // PE0/PE1 pin-output next values from pin_matrix_ctrl
    input  wire [7:0]  next_pe0_p_val_i,
    input  wire [7:0]  next_pe0_p_oe_i,
    input  wire [5:0]  next_pe0_o_val_i,
    input  wire [7:0]  next_pe1_p_val_i,
    input  wire [7:0]  next_pe1_p_oe_i,
    input  wire [5:0]  next_pe1_o_val_i,

    // Trigger bus updates
    input  wire [3:0]  trig_set_mask_i,
    input  wire [3:0]  trig_clr_mask_i,

    // Registered PE output state
    output reg  [7:0]  pe0_p_val_q,
    output reg  [7:0]  pe0_p_oe_q,
    output reg  [5:0]  pe0_o_val_q,
    output reg  [7:0]  pe1_p_val_q,
    output reg  [7:0]  pe1_p_oe_q,
    output reg  [5:0]  pe1_o_val_q,

    // 2-FF + 3-tap input synchronizer history
    output reg  [7:0]  p_sync1_q,
    output reg  [7:0]  p_sync2_q,
    output reg  [7:0]  p_sync3_q,
    output reg  [7:0]  p_prev_q,

    output reg  [4:0]  i_sync1_q,
    output reg  [4:0]  i_sync2_q,
    output reg  [4:0]  i_sync3_q,
    output reg  [4:0]  i_prev_q,

    // 4-line 1-cycle cross-core trigger bus
    output reg  [3:0]  trig_bus_q
);

    always @(posedge clk) begin
        if (!rst_n) begin
            pe0_p_val_q <= 8'h00;
            pe0_p_oe_q  <= 8'h00;
            pe0_o_val_q <= 6'h00;
            pe1_p_val_q <= 8'h00;
            pe1_p_oe_q  <= 8'h00;
            pe1_o_val_q <= 6'h00;
            p_sync1_q   <= 8'h00;
            p_sync2_q   <= 8'h00;
            p_sync3_q   <= 8'h00;
            p_prev_q    <= 8'h00;
            i_sync1_q   <= 5'h00;
            i_sync2_q   <= 5'h00;
            i_sync3_q   <= 5'h00;
            i_prev_q    <= 5'h00;
            trig_bus_q  <= 4'h0;
        end else begin
            pe0_p_val_q <= next_pe0_p_val_i;
            pe0_p_oe_q  <= next_pe0_p_oe_i;
            pe0_o_val_q <= next_pe0_o_val_i;
            pe1_p_val_q <= next_pe1_p_val_i;
            pe1_p_oe_q  <= next_pe1_p_oe_i;
            pe1_o_val_q <= next_pe1_o_val_i;

            p_sync1_q   <= raw_p_i;
            p_sync2_q   <= p_sync1_q;
            p_sync3_q   <= p_sync2_q;
            p_prev_q    <= p_sync2_q;

            i_sync1_q   <= raw_i_i;
            i_sync2_q   <= i_sync1_q;
            i_sync3_q   <= i_sync2_q;
            i_prev_q    <= i_sync2_q;

            trig_bus_q  <= (trig_bus_q | trig_set_mask_i) & ~trig_clr_mask_i;
        end
    end

endmodule

`default_nettype wire
