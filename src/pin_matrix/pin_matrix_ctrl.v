/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * pin_matrix_ctrl.v — Atomic pin-ownership enforcement, wired-AND resolution,
 * selectable 2-FF bypass / 3-tap majority glitch filtering, edge detection,
 * and dual-PE pattern matching.
 */

`default_nettype none

module pin_matrix_ctrl (
    // PE0 & PE1 current output registers
    input  wire [7:0]  pe0_p_val_i,
    input  wire [7:0]  pe0_p_oe_i,
    input  wire [5:0]  pe0_o_val_i,
    input  wire [7:0]  pe1_p_val_i,
    input  wire [7:0]  pe1_p_oe_i,
    input  wire [5:0]  pe1_o_val_i,

    // PE0 & PE1 hardware ownership masks ([7:0]=P[7:0], [13:8]=O[5:0])
    input  wire [13:0] pe0_own_mask_i,
    input  wire [13:0] pe1_own_mask_i,

    // PE0 atomic PIN_SET & PRL-Codec TX pin drive requests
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

    // PE1 atomic PIN_SET & PRL-Codec TX pin drive requests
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

    // Input conditioning config
    input  wire        sync_bypass_i,
    input  wire        glitch_filt_i,
    input  wire [7:0]  raw_p_i,
    input  wire [4:0]  raw_i_i,
    input  wire [7:0]  p_sync1_i,
    input  wire [7:0]  p_sync2_i,
    input  wire [7:0]  p_sync3_i,
    input  wire [7:0]  p_prev_i,
    input  wire [4:0]  i_sync1_i,
    input  wire [4:0]  i_sync2_i,
    input  wire [4:0]  i_sync3_i,
    input  wire [4:0]  i_prev_i,

    // Pattern match configs
    input  wire        pe0_pat_arm_i,
    input  wire [12:0] pe0_pat_mask_i,
    input  wire [12:0] pe0_pat_val_i,
    input  wire        pe1_pat_arm_i,
    input  wire [12:0] pe1_pat_mask_i,
    input  wire [12:0] pe1_pat_val_i,

    // Next-state outputs to pin_matrix_reg
    output reg  [7:0]  next_pe0_p_val_o,
    output reg  [7:0]  next_pe0_p_oe_o,
    output reg  [5:0]  next_pe0_o_val_o,
    output reg  [7:0]  next_pe1_p_val_o,
    output reg  [7:0]  next_pe1_p_oe_o,
    output reg  [5:0]  next_pe1_o_val_o,

    // Combined ASIC pad outputs
    output reg  [7:0]  uio_out_o,
    output wire [7:0]  uio_oe_o,
    output wire [5:0]  uo_proto_o,

    // Conditioned inputs & edges
    output wire [7:0]  p_cond_o,
    output wire [4:0]  i_cond_o,
    output wire [7:0]  p_rise_o,
    output wire [7:0]  p_fall_o,
    output wire [4:0]  i_rise_o,
    output wire [4:0]  i_fall_o,

    output wire        pe0_pat_hit_o,
    output wire        pe1_pat_hit_o
);

    integer b;
    reg [7:0] pe0_m8, pe1_m8;
    reg [5:0] pe0_m6, pe1_m6;

    // Apply single-PE atomic PIN_SET + codec drive, strictly masked by own_mask
    // Pure Verilog-2005 explicit combinational logic ensures identical sensitivity in Icarus, Verilator, and Yosys
    always @(*) begin
        next_pe0_p_val_o = pe0_p_val_i;
        next_pe0_p_oe_o  = pe0_p_oe_i;
        next_pe0_o_val_o = pe0_o_val_i;
        pe0_m8           = 8'h00;
        pe0_m6           = 6'h00;
        if (pe0_tx_drv_en_i) begin
            if ((pe0_tx0_pin_i < 4'd8) && pe0_own_mask_i[{1'b0, pe0_tx0_pin_i[2:0]}]) begin
                next_pe0_p_val_o[pe0_tx0_pin_i[2:0]] = pe0_tx0_val_i;
                next_pe0_p_oe_o[pe0_tx0_pin_i[2:0]]  = pe0_tx0_oe_i;
            end
            if (pe0_tx1_en_i && (pe0_tx1_pin_i < 4'd8) && pe0_own_mask_i[{1'b0, pe0_tx1_pin_i[2:0]}]) begin
                next_pe0_p_val_o[pe0_tx1_pin_i[2:0]] = pe0_tx1_val_i;
                next_pe0_p_oe_o[pe0_tx1_pin_i[2:0]]  = pe0_tx1_oe_i;
            end
        end
        if (pe0_dl_wr_i) begin
            case (pe0_dl_grp_i)
                2'd0: begin
                    pe0_m8           = {4'h0, pe0_dl_mask4_i} & pe0_own_mask_i[7:0];
                    next_pe0_p_val_o = (next_pe0_p_val_o & ~pe0_m8) | ({4'h0, pe0_dl_val4_i} & pe0_m8);
                    next_pe0_p_oe_o  = (next_pe0_p_oe_o  & ~pe0_m8) | ({8{pe0_dl_oe_i}} & pe0_m8);
                end
                2'd1: begin
                    pe0_m8           = {pe0_dl_mask4_i, 4'h0} & pe0_own_mask_i[7:0];
                    next_pe0_p_val_o = (next_pe0_p_val_o & ~pe0_m8) | ({pe0_dl_val4_i, 4'h0} & pe0_m8);
                    next_pe0_p_oe_o  = (next_pe0_p_oe_o  & ~pe0_m8) | ({8{pe0_dl_oe_i}} & pe0_m8);
                end
                2'd2: begin
                    pe0_m6           = {2'b00, pe0_dl_mask4_i} & pe0_own_mask_i[13:8];
                    next_pe0_o_val_o = (next_pe0_o_val_o & ~pe0_m6) | ({2'b00, pe0_dl_val4_i} & pe0_m6);
                end
                default: begin
                    pe0_m6           = {pe0_dl_mask4_i[1:0], 4'h0} & pe0_own_mask_i[13:8];
                    next_pe0_o_val_o = (next_pe0_o_val_o & ~pe0_m6) | ({pe0_dl_val4_i[1:0], 4'h0} & pe0_m6);
                end
            endcase
        end
        if (pe0_pin_wr_i) begin
            case (pe0_pin_grp_i)
                2'd0: begin
                    pe0_m8           = {4'h0, pe0_pin_mask4_i} & pe0_own_mask_i[7:0];
                    next_pe0_p_val_o = (next_pe0_p_val_o & ~pe0_m8) | ({4'h0, pe0_pin_val4_i} & pe0_m8);
                    next_pe0_p_oe_o  = (next_pe0_p_oe_o  & ~pe0_m8) | ({8{pe0_pin_oe_i}} & pe0_m8);
                end
                2'd1: begin
                    pe0_m8           = {pe0_pin_mask4_i, 4'h0} & pe0_own_mask_i[7:0];
                    next_pe0_p_val_o = (next_pe0_p_val_o & ~pe0_m8) | ({pe0_pin_val4_i, 4'h0} & pe0_m8);
                    next_pe0_p_oe_o  = (next_pe0_p_oe_o  & ~pe0_m8) | ({8{pe0_pin_oe_i}} & pe0_m8);
                end
                2'd2: begin
                    pe0_m6           = {2'b00, pe0_pin_mask4_i} & pe0_own_mask_i[13:8];
                    next_pe0_o_val_o = (next_pe0_o_val_o & ~pe0_m6) | ({2'b00, pe0_pin_val4_i} & pe0_m6);
                end
                default: begin
                    pe0_m6           = {pe0_pin_mask4_i[1:0], 4'h0} & pe0_own_mask_i[13:8];
                    next_pe0_o_val_o = (next_pe0_o_val_o & ~pe0_m6) | ({pe0_pin_val4_i[1:0], 4'h0} & pe0_m6);
                end
            endcase
        end

        next_pe1_p_val_o = pe1_p_val_i;
        next_pe1_p_oe_o  = pe1_p_oe_i;
        next_pe1_o_val_o = pe1_o_val_i;
        pe1_m8           = 8'h00;
        pe1_m6           = 6'h00;
        if (pe1_tx_drv_en_i) begin
            if ((pe1_tx0_pin_i < 4'd8) && pe1_own_mask_i[{1'b0, pe1_tx0_pin_i[2:0]}]) begin
                next_pe1_p_val_o[pe1_tx0_pin_i[2:0]] = pe1_tx0_val_i;
                next_pe1_p_oe_o[pe1_tx0_pin_i[2:0]]  = pe1_tx0_oe_i;
            end
            if (pe1_tx1_en_i && (pe1_tx1_pin_i < 4'd8) && pe1_own_mask_i[{1'b0, pe1_tx1_pin_i[2:0]}]) begin
                next_pe1_p_val_o[pe1_tx1_pin_i[2:0]] = pe1_tx1_val_i;
                next_pe1_p_oe_o[pe1_tx1_pin_i[2:0]]  = pe1_tx1_oe_i;
            end
        end
        if (pe1_dl_wr_i) begin
            case (pe1_dl_grp_i)
                2'd0: begin
                    pe1_m8           = {4'h0, pe1_dl_mask4_i} & pe1_own_mask_i[7:0];
                    next_pe1_p_val_o = (next_pe1_p_val_o & ~pe1_m8) | ({4'h0, pe1_dl_val4_i} & pe1_m8);
                    next_pe1_p_oe_o  = (next_pe1_p_oe_o  & ~pe1_m8) | ({8{pe1_dl_oe_i}} & pe1_m8);
                end
                2'd1: begin
                    pe1_m8           = {pe1_dl_mask4_i, 4'h0} & pe1_own_mask_i[7:0];
                    next_pe1_p_val_o = (next_pe1_p_val_o & ~pe1_m8) | ({pe1_dl_val4_i, 4'h0} & pe1_m8);
                    next_pe1_p_oe_o  = (next_pe1_p_oe_o  & ~pe1_m8) | ({8{pe1_dl_oe_i}} & pe1_m8);
                end
                2'd2: begin
                    pe1_m6           = {2'b00, pe1_dl_mask4_i} & pe1_own_mask_i[13:8];
                    next_pe1_o_val_o = (next_pe1_o_val_o & ~pe1_m6) | ({2'b00, pe1_dl_val4_i} & pe1_m6);
                end
                default: begin
                    pe1_m6           = {pe1_dl_mask4_i[1:0], 4'h0} & pe1_own_mask_i[13:8];
                    next_pe1_o_val_o = (next_pe1_o_val_o & ~pe1_m6) | ({pe1_dl_val4_i[1:0], 4'h0} & pe1_m6);
                end
            endcase
        end
        if (pe1_pin_wr_i) begin
            case (pe1_pin_grp_i)
                2'd0: begin
                    pe1_m8           = {4'h0, pe1_pin_mask4_i} & pe1_own_mask_i[7:0];
                    next_pe1_p_val_o = (next_pe1_p_val_o & ~pe1_m8) | ({4'h0, pe1_pin_val4_i} & pe1_m8);
                    next_pe1_p_oe_o  = (next_pe1_p_oe_o  & ~pe1_m8) | ({8{pe1_pin_oe_i}} & pe1_m8);
                end
                2'd1: begin
                    pe1_m8           = {pe1_pin_mask4_i, 4'h0} & pe1_own_mask_i[7:0];
                    next_pe1_p_val_o = (next_pe1_p_val_o & ~pe1_m8) | ({pe1_pin_val4_i, 4'h0} & pe1_m8);
                    next_pe1_p_oe_o  = (next_pe1_p_oe_o  & ~pe1_m8) | ({8{pe1_pin_oe_i}} & pe1_m8);
                end
                2'd2: begin
                    pe1_m6           = {2'b00, pe1_pin_mask4_i} & pe1_own_mask_i[13:8];
                    next_pe1_o_val_o = (next_pe1_o_val_o & ~pe1_m6) | ({2'b00, pe1_pin_val4_i} & pe1_m6);
                end
                default: begin
                    pe1_m6           = {pe1_pin_mask4_i[1:0], 4'h0} & pe1_own_mask_i[13:8];
                    next_pe1_o_val_o = (next_pe1_o_val_o & ~pe1_m6) | ({pe1_pin_val4_i[1:0], 4'h0} & pe1_m6);
                end
            endcase
        end
    end

    // Combined pad output with wired-AND arbitration if both PEs drive same uio pin
    assign uio_oe_o   = pe0_p_oe_i | pe1_p_oe_i;
    assign uo_proto_o = pe0_o_val_i | pe1_o_val_i;

    always @(*) begin
        for (b = 0; b < 8; b = b + 1) begin
            if (pe0_p_oe_i[b] && pe1_p_oe_i[b]) begin
                uio_out_o[b] = pe0_p_val_i[b] & pe1_p_val_i[b];
            end else if (pe0_p_oe_i[b]) begin
                uio_out_o[b] = pe0_p_val_i[b];
            end else if (pe1_p_oe_i[b]) begin
                uio_out_o[b] = pe1_p_val_i[b];
            end else begin
                uio_out_o[b] = 1'b0;
            end
        end
    end

    // 3-tap majority glitch filter or 2-FF sync or bypass
    wire [7:0] p_maj = (p_sync1_i & p_sync2_i) | (p_sync2_i & p_sync3_i) | (p_sync1_i & p_sync3_i);
    wire [4:0] i_maj = (i_sync1_i & i_sync2_i) | (i_sync2_i & i_sync3_i) | (i_sync1_i & i_sync3_i);

    assign p_cond_o = sync_bypass_i ? raw_p_i : (glitch_filt_i ? p_maj : p_sync2_i);
    assign i_cond_o = sync_bypass_i ? raw_i_i : (glitch_filt_i ? i_maj : i_sync2_i);

    assign p_rise_o = p_cond_o & ~p_prev_i;
    assign p_fall_o = ~p_cond_o & p_prev_i;
    assign i_rise_o = i_cond_o & ~i_prev_i;
    assign i_fall_o = ~i_cond_o & i_prev_i;

    wire [12:0] pat_bus = {i_cond_o, p_cond_o};
    assign pe0_pat_hit_o = pe0_pat_arm_i && ((pat_bus & pe0_pat_mask_i) == (pe0_pat_val_i & pe0_pat_mask_i));
    assign pe1_pat_hit_o = pe1_pat_arm_i && ((pat_bus & pe1_pat_mask_i) == (pe1_pat_val_i & pe1_pat_mask_i));

endmodule

`default_nettype wire
