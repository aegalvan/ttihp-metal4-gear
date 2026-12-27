`default_nettype none

module reset_safety_fv (
    input wire [7:0] ui_in,
    input wire [7:0] uio_in,
    input wire       ena,
    input wire       clk,
    input wire       rst_n
);
    wire [7:0] uo_out, uio_out, uio_oe;

    tt_um_metal4_gear dut (
        .ui_in  (ui_in),
        .uo_out (uo_out),
        .uio_in (uio_in),
        .uio_out(uio_out),
        .uio_oe (uio_oe),
        .ena    (ena),
        .clk    (clk),
        .rst_n  (rst_n)
    );

    // Direct pe_core_top_level instance to prove PE halt reset completeness alongside full chip pins
    wire        pe_imem_en, pe_pmem_req, pe_pmem_wen;
    wire [7:0]  pe_imem_addr, pe_pc;
    wire [8:0]  pe_pmem_addr;
    wire [15:0] pe_pmem_din, pe_pmem_bm, pe_pat_m16, pe_trace_cfg, pe_r0, pe_r1, pe_r2, pe_r3, pe_r4, pe_r5, pe_r6, pe_r7, pe_mbox;
    wire [13:0] pe_own;
    wire        pe_pwr, pe_poe, pe_dwr, pe_doe, pe_txen, pe_tx0v, pe_tx0o, pe_tx1e, pe_tx1v, pe_tx1o;
    wire [1:0]  pe_pgrp, pe_dgrp;
    wire [3:0]  pe_pm4, pe_pv4, pe_dm4, pe_dv4, pe_tx0p, pe_tx1p, pe_ts, pe_tc;
    wire        pe_pat_arm, pe_sb, pe_gf, pe_irq, pe_halted;
    wire [12:0] pe_patm, pe_patv;
    wire [31:0] pe_crcf;
    wire [4:0]  pe_stat;

    pe_core_top_level u_pe_fv (
        .clk(clk), .rst_n(rst_n), .soft_rst_i(1'b0), .run_en_i(1'b1), .step_pulse_i(1'b0),
        .timer_i(24'd0), .p_cond_i(uio_in), .i_cond_i(ui_in[7:3]),
        .p_rise_i(8'd0), .p_fall_i(8'd0), .i_rise_i(5'd0), .i_fall_i(5'd0),
        .uio_oe_i(uio_oe), .pat_hit_i(1'b0), .trig_bus_i(4'd0),
        .imem_fetch_en_o(pe_imem_en), .imem_fetch_addr_o(pe_imem_addr), .imem_dout_i(16'd0),
        .pmem_req_o(pe_pmem_req), .pmem_wen_o(pe_pmem_wen), .pmem_addr_o(pe_pmem_addr),
        .pmem_din_o(pe_pmem_din), .pmem_bm_o(pe_pmem_bm),
        .pmem_gnt_i(1'b0), .pmem_rvalid_i(1'b0), .pmem_rdata_i(16'd0),
        .own_mask_o(pe_own), .pin_wr_o(pe_pwr), .pin_grp_o(pe_pgrp), .pin_mask4_o(pe_pm4),
        .pin_val4_o(pe_pv4), .pin_oe_o(pe_poe), .dl_wr_o(pe_dwr), .dl_grp_o(pe_dgrp),
        .dl_mask4_o(pe_dm4), .dl_val4_o(pe_dv4), .dl_oe_o(pe_doe),
        .tx_drv_en_o(pe_txen), .tx0_pin_o(pe_tx0p), .tx0_val_o(pe_tx0v), .tx0_oe_o(pe_tx0o),
        .tx1_en_o(pe_tx1e), .tx1_pin_o(pe_tx1p), .tx1_val_o(pe_tx1v), .tx1_oe_o(pe_tx1o),
        .trig_set_mask_o(pe_ts), .trig_clr_mask_o(pe_tc),
        .pat_arm_o(pe_pat_arm), .pat_mask_o(pe_patm), .pat_val_o(pe_patv),
        .sync_bypass_o(pe_sb), .glitch_filt_o(pe_gf), .trace_cfg_o(pe_trace_cfg),
        .irq_pulse_o(pe_irq), .halted_o(pe_halted), .pc_o(pe_pc),
        .r0_o(pe_r0), .r1_o(pe_r1), .r2_o(pe_r2), .r3_o(pe_r3),
        .r4_o(pe_r4), .r5_o(pe_r5), .r6_o(pe_r6), .r7_o(pe_r7),
        .crc_final_o(pe_crcf), .status_o(pe_stat), .host_mailbox_o(pe_mbox)
    );

    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;

    always @(posedge clk) begin
        if (f_past_valid && !$past(rst_n)) begin
            assert(uio_oe == 8'h00);
            assert(uio_out == 8'h00);
            assert(uo_out == 8'h00);
            assert(pe_halted == 1'b1);
            assert(pe_imem_en == 1'b0);
            assert(pe_pmem_req == 1'b0);
        end
    end
endmodule
