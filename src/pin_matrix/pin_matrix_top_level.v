/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * pin_matrix_top_level.v — Atomic Pin Matrix, input conditioning, pattern
 * matcher, and 4-line 1-cycle cross-core trigger bus.
 */

`default_nettype none

module pin_matrix_top_level (
    input  wire        clk,
    input  wire        rst_n,

    input  wire [7:0]  raw_p_i,
    input  wire [4:0]  raw_i_i,
    input  wire        sync_bypass_i,
    input  wire        glitch_filt_i,

    input  wire [13:0] pe0_own_mask_i,
    input  wire [13:0] pe1_own_mask_i,

    input  wire        pe0_pin_wr_i,
    input  wire [1:0]  pe0_pin_grp_i,
    input  wire [3:0]  pe0_pin_mask4_i,
    input  wire [3:0]  pe0_pin_val4_i,
    input  wire        pe0_pin_oe_i,
    input  wire        pe0_dl_wr_i,
    input  wire [1:0]  pe0_dl_grp_i,
    input  wire [3:0]  pe0_dl_mask4_i,
    input  wire [3:0]  pe0_dl_val4_i,
    input  wire        pe0_dl_oe_i,
    input  wire        pe0_tx_drv_en_i,
    input  wire [3:0]  pe0_tx0_pin_i,
    input  wire        pe0_tx0_val_i,
    input  wire        pe0_tx0_oe_i,
    input  wire        pe0_tx1_en_i,
    input  wire [3:0]  pe0_tx1_pin_i,
    input  wire        pe0_tx1_val_i,
    input  wire        pe0_tx1_oe_i,

    input  wire        pe1_pin_wr_i,
    input  wire [1:0]  pe1_pin_grp_i,
    input  wire [3:0]  pe1_pin_mask4_i,
    input  wire [3:0]  pe1_pin_val4_i,
    input  wire        pe1_pin_oe_i,
    input  wire        pe1_dl_wr_i,
    input  wire [1:0]  pe1_dl_grp_i,
    input  wire [3:0]  pe1_dl_mask4_i,
    input  wire [3:0]  pe1_dl_val4_i,
    input  wire        pe1_dl_oe_i,
    input  wire        pe1_tx_drv_en_i,
    input  wire [3:0]  pe1_tx0_pin_i,
    input  wire        pe1_tx0_val_i,
    input  wire        pe1_tx0_oe_i,
    input  wire        pe1_tx1_en_i,
    input  wire [3:0]  pe1_tx1_pin_i,
    input  wire        pe1_tx1_val_i,
    input  wire        pe1_tx1_oe_i,

    input  wire        pe0_pat_arm_i,
    input  wire [12:0] pe0_pat_mask_i,
    input  wire [12:0] pe0_pat_val_i,
    input  wire        pe1_pat_arm_i,
    input  wire [12:0] pe1_pat_mask_i,
    input  wire [12:0] pe1_pat_val_i,

    input  wire [3:0]  trig_set_mask_i,
    input  wire [3:0]  trig_clr_mask_i,

    output wire [7:0]  uio_out_o,
    output wire [7:0]  uio_oe_o,
    output wire [5:0]  uo_proto_o,
    output wire [7:0]  p_cond_o,
    output wire [4:0]  i_cond_o,
    output wire [7:0]  p_rise_o,
    output wire [7:0]  p_fall_o,
    output wire [4:0]  i_rise_o,
    output wire [4:0]  i_fall_o,
    output wire        pe0_pat_hit_o,
    output wire        pe1_pat_hit_o,
    output wire [3:0]  trig_bus_o
);

    wire [7:0] pe0_p_val_q, pe0_p_oe_q;
    wire [5:0] pe0_o_val_q;
    wire [7:0] pe1_p_val_q, pe1_p_oe_q;
    wire [5:0] pe1_o_val_q;

    wire [7:0] next_pe0_p_val, next_pe0_p_oe;
    wire [5:0] next_pe0_o_val;
    wire [7:0] next_pe1_p_val, next_pe1_p_oe;
    wire [5:0] next_pe1_o_val;

    wire [7:0] p_sync1_q, p_sync2_q, p_sync3_q, p_prev_q;
    wire [4:0] i_sync1_q, i_sync2_q, i_sync3_q, i_prev_q;

    pin_matrix_ctrl u_ctrl (
        .pe0_p_val_i      (pe0_p_val_q),
        .pe0_p_oe_i       (pe0_p_oe_q),
        .pe0_o_val_i      (pe0_o_val_q),
        .pe1_p_val_i      (pe1_p_val_q),
        .pe1_p_oe_i       (pe1_p_oe_q),
        .pe1_o_val_i      (pe1_o_val_q),
        .pe0_own_mask_i   (pe0_own_mask_i),
        .pe1_own_mask_i   (pe1_own_mask_i),
        .pe0_pin_wr_i     (pe0_pin_wr_i),
        .pe0_pin_grp_i    (pe0_pin_grp_i),
        .pe0_pin_mask4_i  (pe0_pin_mask4_i),
        .pe0_pin_val4_i   (pe0_pin_val4_i),
        .pe0_pin_oe_i     (pe0_pin_oe_i),
        .pe0_dl_wr_i      (pe0_dl_wr_i),
        .pe0_dl_grp_i     (pe0_dl_grp_i),
        .pe0_dl_mask4_i   (pe0_dl_mask4_i),
        .pe0_dl_val4_i    (pe0_dl_val4_i),
        .pe0_dl_oe_i      (pe0_dl_oe_i),
        .pe0_tx_drv_en_i  (pe0_tx_drv_en_i),
        .pe0_tx0_pin_i    (pe0_tx0_pin_i),
        .pe0_tx0_val_i    (pe0_tx0_val_i),
        .pe0_tx0_oe_i     (pe0_tx0_oe_i),
        .pe0_tx1_en_i     (pe0_tx1_en_i),
        .pe0_tx1_pin_i    (pe0_tx1_pin_i),
        .pe0_tx1_val_i    (pe0_tx1_val_i),
        .pe0_tx1_oe_i     (pe0_tx1_oe_i),
        .pe1_pin_wr_i     (pe1_pin_wr_i),
        .pe1_pin_grp_i    (pe1_pin_grp_i),
        .pe1_pin_mask4_i  (pe1_pin_mask4_i),
        .pe1_pin_val4_i   (pe1_pin_val4_i),
        .pe1_pin_oe_i     (pe1_pin_oe_i),
        .pe1_dl_wr_i      (pe1_dl_wr_i),
        .pe1_dl_grp_i     (pe1_dl_grp_i),
        .pe1_dl_mask4_i   (pe1_dl_mask4_i),
        .pe1_dl_val4_i    (pe1_dl_val4_i),
        .pe1_dl_oe_i      (pe1_dl_oe_i),
        .pe1_tx_drv_en_i  (pe1_tx_drv_en_i),
        .pe1_tx0_pin_i    (pe1_tx0_pin_i),
        .pe1_tx0_val_i    (pe1_tx0_val_i),
        .pe1_tx0_oe_i     (pe1_tx0_oe_i),
        .pe1_tx1_en_i     (pe1_tx1_en_i),
        .pe1_tx1_pin_i    (pe1_tx1_pin_i),
        .pe1_tx1_val_i    (pe1_tx1_val_i),
        .pe1_tx1_oe_i     (pe1_tx1_oe_i),
        .sync_bypass_i    (sync_bypass_i),
        .glitch_filt_i    (glitch_filt_i),
        .raw_p_i          (raw_p_i),
        .raw_i_i          (raw_i_i),
        .p_sync1_i        (p_sync1_q),
        .p_sync2_i        (p_sync2_q),
        .p_sync3_i        (p_sync3_q),
        .p_prev_i         (p_prev_q),
        .i_sync1_i        (i_sync1_q),
        .i_sync2_i        (i_sync2_q),
        .i_sync3_i        (i_sync3_q),
        .i_prev_i         (i_prev_q),
        .pe0_pat_arm_i    (pe0_pat_arm_i),
        .pe0_pat_mask_i   (pe0_pat_mask_i),
        .pe0_pat_val_i    (pe0_pat_val_i),
        .pe1_pat_arm_i    (pe1_pat_arm_i),
        .pe1_pat_mask_i   (pe1_pat_mask_i),
        .pe1_pat_val_i    (pe1_pat_val_i),
        .next_pe0_p_val_o (next_pe0_p_val),
        .next_pe0_p_oe_o  (next_pe0_p_oe),
        .next_pe0_o_val_o (next_pe0_o_val),
        .next_pe1_p_val_o (next_pe1_p_val),
        .next_pe1_p_oe_o  (next_pe1_p_oe),
        .next_pe1_o_val_o (next_pe1_o_val),
        .uio_out_o        (uio_out_o),
        .uio_oe_o         (uio_oe_o),
        .uo_proto_o       (uo_proto_o),
        .p_cond_o         (p_cond_o),
        .i_cond_o         (i_cond_o),
        .p_rise_o         (p_rise_o),
        .p_fall_o         (p_fall_o),
        .i_rise_o         (i_rise_o),
        .i_fall_o         (i_fall_o),
        .pe0_pat_hit_o    (pe0_pat_hit_o),
        .pe1_pat_hit_o    (pe1_pat_hit_o)
    );

    pin_matrix_reg u_reg (
        .clk              (clk),
        .rst_n            (rst_n),
        .raw_p_i          (raw_p_i),
        .raw_i_i          (raw_i_i),
        .next_pe0_p_val_i (next_pe0_p_val),
        .next_pe0_p_oe_i  (next_pe0_p_oe),
        .next_pe0_o_val_i (next_pe0_o_val),
        .next_pe1_p_val_i (next_pe1_p_val),
        .next_pe1_p_oe_i  (next_pe1_p_oe),
        .next_pe1_o_val_i (next_pe1_o_val),
        .trig_set_mask_i  (trig_set_mask_i),
        .trig_clr_mask_i  (trig_clr_mask_i),
        .pe0_p_val_q      (pe0_p_val_q),
        .pe0_p_oe_q       (pe0_p_oe_q),
        .pe0_o_val_q      (pe0_o_val_q),
        .pe1_p_val_q      (pe1_p_val_q),
        .pe1_p_oe_q       (pe1_p_oe_q),
        .pe1_o_val_q      (pe1_o_val_q),
        .p_sync1_q        (p_sync1_q),
        .p_sync2_q        (p_sync2_q),
        .p_sync3_q        (p_sync3_q),
        .p_prev_q         (p_prev_q),
        .i_sync1_q        (i_sync1_q),
        .i_sync2_q        (i_sync2_q),
        .i_sync3_q        (i_sync3_q),
        .i_prev_q         (i_prev_q),
        .trig_bus_q       (trig_bus_o)
    );

endmodule

`default_nettype wire
