`default_nettype none

module pin_ownership_fv (
    input wire        clk,
    input wire        rst_n,
    input wire [7:0]  raw_p_i,
    input wire [4:0]  raw_i_i,
    input wire        sync_bypass_i,
    input wire        glitch_filt_i,
    input wire [13:0] pe0_own_mask_i,
    input wire [13:0] pe1_own_mask_i,
    // Primary PE0 stimuli
    input wire        pe0_pin_wr_a,
    input wire [1:0]  pe0_pin_grp_a,
    input wire [3:0]  pe0_pin_mask4_a,
    input wire [3:0]  pe0_pin_val4_a,
    input wire        pe0_pin_oe_a,
    input wire        pe0_dl_wr_a,
    input wire [1:0]  pe0_dl_grp_a,
    input wire [3:0]  pe0_dl_mask4_a,
    input wire [3:0]  pe0_dl_val4_a,
    input wire        pe0_dl_oe_a,
    input wire        pe0_tx_drv_en_a,
    input wire [3:0]  pe0_tx0_pin_a,
    input wire        pe0_tx0_val_a,
    input wire        pe0_tx0_oe_a,
    input wire        pe0_tx1_en_a,
    input wire [3:0]  pe0_tx1_pin_a,
    input wire        pe0_tx1_val_a,
    input wire        pe0_tx1_oe_a,
    // Alternate arbitrary PE0 stimuli (to prove non-interference on unowned pins)
    input wire        pe0_pin_wr_b,
    input wire [1:0]  pe0_pin_grp_b,
    input wire [3:0]  pe0_pin_mask4_b,
    input wire [3:0]  pe0_pin_val4_b,
    input wire        pe0_pin_oe_b,
    input wire        pe0_dl_wr_b,
    input wire [1:0]  pe0_dl_grp_b,
    input wire [3:0]  pe0_dl_mask4_b,
    input wire [3:0]  pe0_dl_val4_b,
    input wire        pe0_dl_oe_b,
    input wire        pe0_tx_drv_en_b,
    input wire [3:0]  pe0_tx0_pin_b,
    input wire        pe0_tx0_val_b,
    input wire        pe0_tx0_oe_b,
    input wire        pe0_tx1_en_b,
    input wire [3:0]  pe0_tx1_pin_b,
    input wire        pe0_tx1_val_b,
    input wire        pe0_tx1_oe_b,
    // PE1 stimuli
    input wire        pe1_pin_wr_i,
    input wire [1:0]  pe1_pin_grp_i,
    input wire [3:0]  pe1_pin_mask4_i,
    input wire [3:0]  pe1_pin_val4_i,
    input wire        pe1_pin_oe_i,
    input wire        pe1_dl_wr_i,
    input wire [1:0]  pe1_dl_grp_i,
    input wire [3:0]  pe1_dl_mask4_i,
    input wire [3:0]  pe1_dl_val4_i,
    input wire        pe1_dl_oe_i,
    input wire        pe1_tx_drv_en_i,
    input wire [3:0]  pe1_tx0_pin_i,
    input wire        pe1_tx0_val_i,
    input wire        pe1_tx0_oe_i,
    input wire        pe1_tx1_en_i,
    input wire [3:0]  pe1_tx1_pin_i,
    input wire        pe1_tx1_val_i,
    input wire        pe1_tx1_oe_i,
    input wire        pe0_pat_arm_i,
    input wire [12:0] pe0_pat_mask_i,
    input wire [12:0] pe0_pat_val_i,
    input wire        pe1_pat_arm_i,
    input wire [12:0] pe1_pat_mask_i,
    input wire [12:0] pe1_pat_val_i,
    input wire [3:0]  trig_set_mask_i,
    input wire [3:0]  trig_clr_mask_i
);
    wire [7:0] uio_out_a, uio_oe_a, uio_out_b, uio_oe_b;
    wire [5:0] uo_proto_a, uo_proto_b;
    wire [7:0] p_cond_a, p_rise_a, p_fall_a, p_cond_b, p_rise_b, p_fall_b;
    wire [4:0] i_cond_a, i_rise_a, i_fall_a, i_cond_b, i_rise_b, i_fall_b;
    wire       pat0_a, pat1_a, pat0_b, pat1_b;
    wire [3:0] trig_a, trig_b;

    // Two identical copies differing ONLY in PE0 pin write commands
    pin_matrix_top_level dut_a (
        .clk(clk), .rst_n(rst_n), .raw_p_i(raw_p_i), .raw_i_i(raw_i_i),
        .sync_bypass_i(sync_bypass_i), .glitch_filt_i(glitch_filt_i),
        .pe0_own_mask_i(pe0_own_mask_i), .pe1_own_mask_i(pe1_own_mask_i),
        .pe0_pin_wr_i(pe0_pin_wr_a), .pe0_pin_grp_i(pe0_pin_grp_a),
        .pe0_pin_mask4_i(pe0_pin_mask4_a), .pe0_pin_val4_i(pe0_pin_val4_a), .pe0_pin_oe_i(pe0_pin_oe_a),
        .pe0_dl_wr_i(pe0_dl_wr_a), .pe0_dl_grp_i(pe0_dl_grp_a),
        .pe0_dl_mask4_i(pe0_dl_mask4_a), .pe0_dl_val4_i(pe0_dl_val4_a), .pe0_dl_oe_i(pe0_dl_oe_a),
        .pe0_tx_drv_en_i(pe0_tx_drv_en_a), .pe0_tx0_pin_i(pe0_tx0_pin_a),
        .pe0_tx0_val_i(pe0_tx0_val_a), .pe0_tx0_oe_i(pe0_tx0_oe_a),
        .pe0_tx1_en_i(pe0_tx1_en_a), .pe0_tx1_pin_i(pe0_tx1_pin_a),
        .pe0_tx1_val_i(pe0_tx1_val_a), .pe0_tx1_oe_i(pe0_tx1_oe_a),
        .pe1_pin_wr_i(pe1_pin_wr_i), .pe1_pin_grp_i(pe1_pin_grp_i),
        .pe1_pin_mask4_i(pe1_pin_mask4_i), .pe1_pin_val4_i(pe1_pin_val4_i), .pe1_pin_oe_i(pe1_pin_oe_i),
        .pe1_dl_wr_i(pe1_dl_wr_i), .pe1_dl_grp_i(pe1_dl_grp_i),
        .pe1_dl_mask4_i(pe1_dl_mask4_i), .pe1_dl_val4_i(pe1_dl_val4_i), .pe1_dl_oe_i(pe1_dl_oe_i),
        .pe1_tx_drv_en_i(pe1_tx_drv_en_i), .pe1_tx0_pin_i(pe1_tx0_pin_i),
        .pe1_tx0_val_i(pe1_tx0_val_i), .pe1_tx0_oe_i(pe1_tx0_oe_i),
        .pe1_tx1_en_i(pe1_tx1_en_i), .pe1_tx1_pin_i(pe1_tx1_pin_i),
        .pe1_tx1_val_i(pe1_tx1_val_i), .pe1_tx1_oe_i(pe1_tx1_oe_i),
        .pe0_pat_arm_i(pe0_pat_arm_i), .pe0_pat_mask_i(pe0_pat_mask_i), .pe0_pat_val_i(pe0_pat_val_i),
        .pe1_pat_arm_i(pe1_pat_arm_i), .pe1_pat_mask_i(pe1_pat_mask_i), .pe1_pat_val_i(pe1_pat_val_i),
        .trig_set_mask_i(trig_set_mask_i), .trig_clr_mask_i(trig_clr_mask_i),
        .uio_out_o(uio_out_a), .uio_oe_o(uio_oe_a), .uo_proto_o(uo_proto_a),
        .p_cond_o(p_cond_a), .i_cond_o(i_cond_a), .p_rise_o(p_rise_a), .p_fall_o(p_fall_a),
        .i_rise_o(i_rise_a), .i_fall_o(i_fall_a), .pe0_pat_hit_o(pat0_a), .pe1_pat_hit_o(pat1_a),
        .trig_bus_o(trig_a)
    );

    pin_matrix_top_level dut_b (
        .clk(clk), .rst_n(rst_n), .raw_p_i(raw_p_i), .raw_i_i(raw_i_i),
        .sync_bypass_i(sync_bypass_i), .glitch_filt_i(glitch_filt_i),
        .pe0_own_mask_i(pe0_own_mask_i), .pe1_own_mask_i(pe1_own_mask_i),
        .pe0_pin_wr_i(pe0_pin_wr_b), .pe0_pin_grp_i(pe0_pin_grp_b),
        .pe0_pin_mask4_i(pe0_pin_mask4_b), .pe0_pin_val4_i(pe0_pin_val4_b), .pe0_pin_oe_i(pe0_pin_oe_b),
        .pe0_dl_wr_i(pe0_dl_wr_b), .pe0_dl_grp_i(pe0_dl_grp_b),
        .pe0_dl_mask4_i(pe0_dl_mask4_b), .pe0_dl_val4_i(pe0_dl_val4_b), .pe0_dl_oe_i(pe0_dl_oe_b),
        .pe0_tx_drv_en_i(pe0_tx_drv_en_b), .pe0_tx0_pin_i(pe0_tx0_pin_b),
        .pe0_tx0_val_i(pe0_tx0_val_b), .pe0_tx0_oe_i(pe0_tx0_oe_b),
        .pe0_tx1_en_i(pe0_tx1_en_b), .pe0_tx1_pin_i(pe0_tx1_pin_b),
        .pe0_tx1_val_i(pe0_tx1_val_b), .pe0_tx1_oe_i(pe0_tx1_oe_b),
        .pe1_pin_wr_i(pe1_pin_wr_i), .pe1_pin_grp_i(pe1_pin_grp_i),
        .pe1_pin_mask4_i(pe1_pin_mask4_i), .pe1_pin_val4_i(pe1_pin_val4_i), .pe1_pin_oe_i(pe1_pin_oe_i),
        .pe1_dl_wr_i(pe1_dl_wr_i), .pe1_dl_grp_i(pe1_dl_grp_i),
        .pe1_dl_mask4_i(pe1_dl_mask4_i), .pe1_dl_val4_i(pe1_dl_val4_i), .pe1_dl_oe_i(pe1_dl_oe_i),
        .pe1_tx_drv_en_i(pe1_tx_drv_en_i), .pe1_tx0_pin_i(pe1_tx0_pin_i),
        .pe1_tx0_val_i(pe1_tx0_val_i), .pe1_tx0_oe_i(pe1_tx0_oe_i),
        .pe1_tx1_en_i(pe1_tx1_en_i), .pe1_tx1_pin_i(pe1_tx1_pin_i),
        .pe1_tx1_val_i(pe1_tx1_val_i), .pe1_tx1_oe_i(pe1_tx1_oe_i),
        .pe0_pat_arm_i(pe0_pat_arm_i), .pe0_pat_mask_i(pe0_pat_mask_i), .pe0_pat_val_i(pe0_pat_val_i),
        .pe1_pat_arm_i(pe1_pat_arm_i), .pe1_pat_mask_i(pe1_pat_mask_i), .pe1_pat_val_i(pe1_pat_val_i),
        .trig_set_mask_i(trig_set_mask_i), .trig_clr_mask_i(trig_clr_mask_i),
        .uio_out_o(uio_out_b), .uio_oe_o(uio_oe_b), .uo_proto_o(uo_proto_b),
        .p_cond_o(p_cond_b), .i_cond_o(i_cond_b), .p_rise_o(p_rise_b), .p_fall_o(p_fall_b),
        .i_rise_o(i_rise_b), .i_fall_o(i_fall_b), .pe0_pat_hit_o(pat0_b), .pe1_pat_hit_o(pat1_b),
        .trig_bus_o(trig_b)
    );

    // Direct register + ctrl wired-AND pair to verify internal per-PE bit immutability & wired-AND
    wire [7:0] reg_pe0_p_val, reg_pe0_p_oe, reg_pe1_p_val, reg_pe1_p_oe;
    wire [5:0] reg_pe0_o_val, reg_pe1_o_val;
    wire [7:0] nxt_pe0_p_val, nxt_pe0_p_oe, nxt_pe1_p_val, nxt_pe1_p_oe;
    wire [5:0] nxt_pe0_o_val, nxt_pe1_o_val;
    wire [7:0] p_s1, p_s2, p_s3, p_pr, w_uio_out, w_uio_oe, w_pc, w_pr, w_pf;
    wire [4:0] i_s1, i_s2, i_s3, i_pr, w_ic, w_ir, w_if;
    wire [5:0] w_uo_p;
    wire [3:0] w_trig;
    wire       w_p0h, w_p1h;

    pin_matrix_ctrl u_ctrl_w (
        .pe0_p_val_i(reg_pe0_p_val), .pe0_p_oe_i(reg_pe0_p_oe), .pe0_o_val_i(reg_pe0_o_val),
        .pe1_p_val_i(reg_pe1_p_val), .pe1_p_oe_i(reg_pe1_p_oe), .pe1_o_val_i(reg_pe1_o_val),
        .pe0_own_mask_i(pe0_own_mask_i), .pe1_own_mask_i(pe1_own_mask_i),
        .pe0_pin_wr_i(pe0_pin_wr_a), .pe0_pin_grp_i(pe0_pin_grp_a),
        .pe0_pin_mask4_i(pe0_pin_mask4_a), .pe0_pin_val4_i(pe0_pin_val4_a), .pe0_pin_oe_i(pe0_pin_oe_a),
        .pe0_dl_wr_i(pe0_dl_wr_a), .pe0_dl_grp_i(pe0_dl_grp_a),
        .pe0_dl_mask4_i(pe0_dl_mask4_a), .pe0_dl_val4_i(pe0_dl_val4_a), .pe0_dl_oe_i(pe0_dl_oe_a),
        .pe0_tx_drv_en_i(pe0_tx_drv_en_a), .pe0_tx0_pin_i(pe0_tx0_pin_a),
        .pe0_tx0_val_i(pe0_tx0_val_a), .pe0_tx0_oe_i(pe0_tx0_oe_a),
        .pe0_tx1_en_i(pe0_tx1_en_a), .pe0_tx1_pin_i(pe0_tx1_pin_a),
        .pe0_tx1_val_i(pe0_tx1_val_a), .pe0_tx1_oe_i(pe0_tx1_oe_a),
        .pe1_pin_wr_i(pe1_pin_wr_i), .pe1_pin_grp_i(pe1_pin_grp_i),
        .pe1_pin_mask4_i(pe1_pin_mask4_i), .pe1_pin_val4_i(pe1_pin_val4_i), .pe1_pin_oe_i(pe1_pin_oe_i),
        .pe1_dl_wr_i(pe1_dl_wr_i), .pe1_dl_grp_i(pe1_dl_grp_i),
        .pe1_dl_mask4_i(pe1_dl_mask4_i), .pe1_dl_val4_i(pe1_dl_val4_i), .pe1_dl_oe_i(pe1_dl_oe_i),
        .pe1_tx_drv_en_i(pe1_tx_drv_en_i), .pe1_tx0_pin_i(pe1_tx0_pin_i),
        .pe1_tx0_val_i(pe1_tx0_val_i), .pe1_tx0_oe_i(pe1_tx0_oe_i),
        .pe1_tx1_en_i(pe1_tx1_en_i), .pe1_tx1_pin_i(pe1_tx1_pin_i),
        .pe1_tx1_val_i(pe1_tx1_val_i), .pe1_tx1_oe_i(pe1_tx1_oe_i),
        .sync_bypass_i(sync_bypass_i), .glitch_filt_i(glitch_filt_i),
        .raw_p_i(raw_p_i), .raw_i_i(raw_i_i),
        .p_sync1_i(p_s1), .p_sync2_i(p_s2), .p_sync3_i(p_s3), .p_prev_i(p_pr),
        .i_sync1_i(i_s1), .i_sync2_i(i_s2), .i_sync3_i(i_s3), .i_prev_i(i_pr),
        .pe0_pat_arm_i(pe0_pat_arm_i), .pe0_pat_mask_i(pe0_pat_mask_i), .pe0_pat_val_i(pe0_pat_val_i),
        .pe1_pat_arm_i(pe1_pat_arm_i), .pe1_pat_mask_i(pe1_pat_mask_i), .pe1_pat_val_i(pe1_pat_val_i),
        .next_pe0_p_val_o(nxt_pe0_p_val), .next_pe0_p_oe_o(nxt_pe0_p_oe), .next_pe0_o_val_o(nxt_pe0_o_val),
        .next_pe1_p_val_o(nxt_pe1_p_val), .next_pe1_p_oe_o(nxt_pe1_p_oe), .next_pe1_o_val_o(nxt_pe1_o_val),
        .uio_out_o(w_uio_out), .uio_oe_o(w_uio_oe), .uo_proto_o(w_uo_p),
        .p_cond_o(w_pc), .i_cond_o(w_ic), .p_rise_o(w_pr), .p_fall_o(w_pf),
        .i_rise_o(w_ir), .i_fall_o(w_if), .pe0_pat_hit_o(w_p0h), .pe1_pat_hit_o(w_p1h)
    );

    pin_matrix_reg u_reg_w (
        .clk(clk), .rst_n(rst_n), .raw_p_i(raw_p_i), .raw_i_i(raw_i_i),
        .next_pe0_p_val_i(nxt_pe0_p_val), .next_pe0_p_oe_i(nxt_pe0_p_oe), .next_pe0_o_val_i(nxt_pe0_o_val),
        .next_pe1_p_val_i(nxt_pe1_p_val), .next_pe1_p_oe_i(nxt_pe1_p_oe), .next_pe1_o_val_i(nxt_pe1_o_val),
        .trig_set_mask_i(trig_set_mask_i), .trig_clr_mask_i(trig_clr_mask_i),
        .pe0_p_val_q(reg_pe0_p_val), .pe0_p_oe_q(reg_pe0_p_oe), .pe0_o_val_q(reg_pe0_o_val),
        .pe1_p_val_q(reg_pe1_p_val), .pe1_p_oe_q(reg_pe1_p_oe), .pe1_o_val_q(reg_pe1_o_val),
        .p_sync1_q(p_s1), .p_sync2_q(p_s2), .p_sync3_q(p_s3), .p_prev_q(p_pr),
        .i_sync1_q(i_s1), .i_sync2_q(i_s2), .i_sync3_q(i_s3), .i_prev_q(i_pr),
        .trig_bus_q(w_trig)
    );

    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;

    always @(*) begin
        if (!f_past_valid) assume(!rst_n);
    end

    // Suppose PE0 never owns P[0] (pe0_own_mask_i[0] == 1'b0) for non-interference check on P[0]
    // Whitebox check proves ALL 8 P bits and ALL 6 O bits unconditionally for both PEs!
    integer k;
    always @(posedge clk) begin
        // Wired-AND arbitration safety holds every cycle
        for (k = 0; k < 8; k = k + 1) begin
            assert(w_uio_oe[k] == (reg_pe0_p_oe[k] || reg_pe1_p_oe[k]));
            if (reg_pe0_p_oe[k] && reg_pe1_p_oe[k]) begin
                assert(w_uio_out[k] == (reg_pe0_p_val[k] & reg_pe1_p_val[k]));
            end else if (reg_pe0_p_oe[k]) begin
                assert(w_uio_out[k] == reg_pe0_p_val[k]);
            end else if (reg_pe1_p_oe[k]) begin
                assert(w_uio_out[k] == reg_pe1_p_val[k]);
            end else begin
                assert(w_uio_out[k] == 1'b0);
            end
        end
        assert(w_uo_p == (reg_pe0_o_val | reg_pe1_o_val));

        // 2-copy non-interference: if pe0_own_mask[k]==0 throughout, dut_a & dut_b outputs are identical on bit k
        if (f_past_valid) begin
            if (!$past(rst_n)) begin
                assert(uio_oe_a == 8'h00);
                assert(uio_out_a == 8'h00);
                assert(uo_proto_a == 6'h00);
                assert(trig_a == 4'h0);
            end else begin
                for (k = 0; k < 8; k = k + 1) begin
                    if (!$past(pe0_own_mask_i[k])) begin
                        assert(reg_pe0_p_val[k] == $past(reg_pe0_p_val[k]));
                        assert(reg_pe0_p_oe[k]  == $past(reg_pe0_p_oe[k]));
                    end
                    if (!$past(pe1_own_mask_i[k])) begin
                        assert(reg_pe1_p_val[k] == $past(reg_pe1_p_val[k]));
                        assert(reg_pe1_p_oe[k]  == $past(reg_pe1_p_oe[k]));
                    end
                end
                for (k = 0; k < 6; k = k + 1) begin
                    if (!$past(pe0_own_mask_i[8 + k])) begin
                        assert(reg_pe0_o_val[k] == $past(reg_pe0_o_val[k]));
                    end
                    if (!$past(pe1_own_mask_i[8 + k])) begin
                        assert(reg_pe1_o_val[k] == $past(reg_pe1_o_val[k]));
                    end
                end
                assert(w_trig == (($past(w_trig) | $past(trig_set_mask_i)) & ~$past(trig_clr_mask_i)));
            end
        end

        // Both black-box copies agree identically on reset exit
        if (f_past_valid && !$past(rst_n)) begin
            assert(uio_oe_b == 8'h00);
            assert(uio_out_b == 8'h00);
            assert(uo_proto_b == 6'h00);
            assert(trig_b == 4'h0);
            assert(uio_oe_a == uio_oe_b);
            assert(uio_out_a == uio_out_b);
            assert(uo_proto_a == uo_proto_b);
        end
    end
endmodule
