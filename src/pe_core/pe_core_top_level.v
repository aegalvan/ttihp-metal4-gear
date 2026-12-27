/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * pe_core_top_level.v — Protocol Engine top-level integrating pe_core_reg,
 * pe_core_ctrl, crc32_prog_top_level, and prl_codec_shifter_top_level.
 */

`default_nettype none

module pe_core_top_level (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst_i,
    input  wire        run_en_i,
    input  wire        step_pulse_i,

    input  wire [23:0] timer_i,
    input  wire [7:0]  p_cond_i,
    input  wire [4:0]  i_cond_i,
    input  wire [7:0]  p_rise_i,
    input  wire [7:0]  p_fall_i,
    input  wire [4:0]  i_rise_i,
    input  wire [4:0]  i_fall_i,
    input  wire [7:0]  uio_oe_i,
    input  wire        pat_hit_i,
    input  wire [3:0]  trig_bus_i,

    // IMEM synchronous macro interface
    output wire        imem_fetch_en_o,
    output wire [7:0]  imem_fetch_addr_o,
    input  wire [15:0] imem_dout_i,

    // PMEM Arbiter interface
    output wire        pmem_req_o,
    output wire        pmem_wen_o,
    output wire [8:0]  pmem_addr_o,
    output wire [15:0] pmem_din_o,
    output wire [15:0] pmem_bm_o,
    input  wire        pmem_gnt_i,
    input  wire        pmem_rvalid_i,
    input  wire [15:0] pmem_rdata_i,

    // Pin Matrix & Trigger outputs
    output wire [13:0] own_mask_o,
    output wire        pin_wr_o,
    output wire [1:0]  pin_grp_o,
    output wire [3:0]  pin_mask4_o,
    output wire [3:0]  pin_val4_o,
    output wire        pin_oe_o,
    output wire        dl_wr_o,
    output wire [1:0]  dl_grp_o,
    output wire [3:0]  dl_mask4_o,
    output wire [3:0]  dl_val4_o,
    output wire        dl_oe_o,
    output wire        tx_drv_en_o,
    output wire [3:0]  tx0_pin_o,
    output wire        tx0_val_o,
    output wire        tx0_oe_o,
    output wire        tx1_en_o,
    output wire [3:0]  tx1_pin_o,
    output wire        tx1_val_o,
    output wire        tx1_oe_o,
    output wire [3:0]  trig_set_mask_o,
    output wire [3:0]  trig_clr_mask_o,

    // Pattern & Input Conditioning & Trace CSR exports
    output wire        pat_arm_o,
    output wire [12:0] pat_mask_o,
    output wire [12:0] pat_val_o,
    output wire        sync_bypass_o,
    output wire        glitch_filt_o,
    output wire [15:0] trace_cfg_o,

    // Host IRQ & Debug readback
    output wire        irq_pulse_o,
    output wire        halted_o,
    output wire [7:0]  pc_o,
    output wire [15:0] r0_o, r1_o, r2_o, r3_o, r4_o, r5_o, r6_o, r7_o,
    output wire [31:0] crc_final_o,
    output wire [4:0]  status_o,
    output wire [15:0] host_mailbox_o
);

    wire        single_step_armed_q, ir_valid_q;
    wire [15:0] ir_q;
    wire        flag_z_q, flag_c_q;
    wire [7:0]  stack_top, loop_start_q, loop_end_q, loop_cnt_q;
    wire [5:0]  wait_cyc_q, wait_rx_cfg_q;
    wire        wait_ev_active_q, wait_rx_active_q;
    wire [11:0] wait_ev_cfg_q;
    wire        pmem_wait_gnt_q, pmem_wait_rvalid_q, pmem_req_wen_q, pmem_req_pinc_q;
    wire [2:0]  pmem_req_rd_q, pmem_req_ra_q;
    wire [8:0]  pmem_req_addr_q;
    wire [23:0] deadline_q;
    wire        dl_pin_pend_q;
    wire [10:0] dl_pin_args_q;

    wire [15:0] bit_div_int_q, pin_map_tx_q, pin_map_rx_q;
    wire [7:0]  bit_div_frac_q;
    wire [9:0]  dpll_cfg_q;
    wire [13:0] codec_cfg_q;
    wire [2:0]  pat_cfg_q;

    assign pat_arm_o     = pat_cfg_q[0];
    assign sync_bypass_o = dpll_cfg_q[8];
    assign glitch_filt_o = dpll_cfg_q[9];

    wire        stall_exec, branch_taken, halt_insn;
    wire [7:0]  branch_target;
    wire        rf_wr_en, r7_djnz_dec, flag_z_wr, flag_z_val, flag_c_wr, flag_c_val;
    wire [2:0]  rf_wr_addr;
    wire [15:0] rf_wr_data;
    wire [4:0]  status_set, status_w1c_mask;
    wire        status_w1c_en;
    wire        stack_push, stack_pop, loop_set_en, loop_dec_en;
    wire [7:0]  stack_push_pc, loop_set_cnt;
    wire        wait_cyc_load, wait_ev_load, wait_ev_clear, wait_ev_dec, wait_rx_load, wait_rx_clear;
    wire [5:0]  wait_cyc_val, wait_rx_cfg;
    wire [11:0] wait_ev_cfg;
    wire        pmem_req_load, pmem_req_wen, pmem_req_pinc;
    wire [2:0]  pmem_req_rd, pmem_req_ra;
    wire [8:0]  pmem_req_addr;
    wire        dl_wr_en, dl_pin_arm, dl_pin_clear;
    wire [23:0] dl_wr_val;
    wire [10:0] dl_pin_args;
    wire        csr_wr_en;
    wire [7:0]  csr_wr_addr, irq_host_code;
    wire [15:0] csr_wr_data;

    // CRC wires
    wire [8:0]  crc_cfg;
    wire [31:0] crc_poly, crc_xor;
    wire        crc_ok;
    wire        crc_wr_cfg, crc_wr_poly_lo, crc_wr_poly_hi, crc_wr_val_lo, crc_wr_val_hi, crc_wr_xor_lo, crc_wr_xor_hi;
    wire [15:0] crc_wdata;
    wire        crc_rst, crc_step_en, crc_step_bit;

    // Codec wires
    wire        tx_full, tx_empty, rx_ready, tx_phase_wrap, arb_lost_pulse, stuff_err_pulse;
    wire [15:0] rx_head_word, tx_cmd_data;
    wire        codec_flush, nco_rst, tx_cmd_push, tx_cmd_crc, rx_cmd_arm, rx_cmd_crc, rx_cmd_pop, rx_abort;
    wire [3:0]  tx_cmd_nb_m1, rx_cmd_nb_m1;
    wire [2:0]  tx_cmd_mode3, rx_cmd_mode3;

    wire pe_rst_n = rst_n && !soft_rst_i;

    crc32_prog_top_level u_crc (
        .clk              (clk),
        .rst_n            (pe_rst_n),
        .csr_wr_cfg_i     (crc_wr_cfg),
        .csr_wr_poly_lo_i (crc_wr_poly_lo),
        .csr_wr_poly_hi_i (crc_wr_poly_hi),
        .csr_wr_val_lo_i  (crc_wr_val_lo),
        .csr_wr_val_hi_i  (crc_wr_val_hi),
        .csr_wr_xor_lo_i  (crc_wr_xor_lo),
        .csr_wr_xor_hi_i  (crc_wr_xor_hi),
        .csr_wdata_i      (crc_wdata),
        .crc_rst_i        (crc_rst),
        .step_en_i        (crc_step_en),
        .step_bit_i       (crc_step_bit),
        .cfg_o            (crc_cfg),
        .poly_o           (crc_poly),
        .xor_out_o        (crc_xor),
        .crc_final_o      (crc_final_o),
        .crc_ok_o         (crc_ok)
    );

    prl_codec_shifter_top_level u_codec (
        .clk               (clk),
        .rst_n             (pe_rst_n),
        .flush_i           (codec_flush),
        .nco_rst_i         (nco_rst),
        .bit_div_int_i     (bit_div_int_q),
        .bit_div_frac_i    (bit_div_frac_q),
        .dpll_cfg_i        (dpll_cfg_q[7:0]),
        .codec_cfg_i       (codec_cfg_q),
        .pin_map_tx_i      (pin_map_tx_q),
        .pin_map_rx_i      (pin_map_rx_q),
        .p_cond_i          (p_cond_i),
        .i_cond_i          (i_cond_i),
        .tx_cmd_push_i     (tx_cmd_push),
        .tx_cmd_data_i     (tx_cmd_data),
        .tx_cmd_nb_m1_i    (tx_cmd_nb_m1),
        .tx_cmd_crc_i      (tx_cmd_crc),
        .tx_cmd_mode3_i    (tx_cmd_mode3),
        .rx_cmd_arm_i      (rx_cmd_arm),
        .rx_cmd_nb_m1_i    (rx_cmd_nb_m1),
        .rx_cmd_crc_i      (rx_cmd_crc),
        .rx_cmd_mode3_i    (rx_cmd_mode3),
        .rx_cmd_pop_i      (rx_cmd_pop),
        .rx_abort_i        (rx_abort),
        .tx_drv_en_o       (tx_drv_en_o),
        .tx0_pin_o         (tx0_pin_o),
        .tx0_val_o         (tx0_val_o),
        .tx0_oe_o          (tx0_oe_o),
        .tx1_en_o          (tx1_en_o),
        .tx1_pin_o         (tx1_pin_o),
        .tx1_val_o         (tx1_val_o),
        .tx1_oe_o          (tx1_oe_o),
        .crc_step_en_o     (crc_step_en),
        .crc_step_bit_o    (crc_step_bit),
        .tx_full_o         (tx_full),
        .tx_empty_o        (tx_empty),
        .rx_ready_o        (rx_ready),
        .rx_head_word_o    (rx_head_word),
        .tx_phase_wrap_o   (tx_phase_wrap),
        .arb_lost_pulse_o  (arb_lost_pulse),
        .stuff_err_pulse_o (stuff_err_pulse)
    );

    pe_core_reg u_reg (
        .clk                 (clk),
        .rst_n               (rst_n),
        .soft_rst_i          (soft_rst_i),
        .run_en_i            (run_en_i),
        .step_pulse_i        (step_pulse_i),
        .imem_dout_i         (imem_dout_i),
        .stall_exec_i        (stall_exec),
        .branch_taken_i      (branch_taken),
        .branch_target_i     (branch_target),
        .halt_insn_i         (halt_insn),
        .rf_wr_en_i          (rf_wr_en),
        .rf_wr_addr_i        (rf_wr_addr),
        .rf_wr_data_i        (rf_wr_data),
        .r7_djnz_dec_i       (r7_djnz_dec),
        .flag_z_wr_i         (flag_z_wr),
        .flag_z_val_i        (flag_z_val),
        .flag_c_wr_i         (flag_c_wr),
        .flag_c_val_i        (flag_c_val),
        .status_set_i        (status_set),
        .status_w1c_en_i     (status_w1c_en),
        .status_w1c_mask_i   (status_w1c_mask),
        .stack_push_i        (stack_push),
        .stack_push_pc_i     (stack_push_pc),
        .stack_pop_i         (stack_pop),
        .loop_set_en_i       (loop_set_en),
        .loop_set_cnt_i      (loop_set_cnt),
        .loop_dec_en_i       (loop_dec_en),
        .wait_cyc_load_i     (wait_cyc_load),
        .wait_cyc_val_i      (wait_cyc_val),
        .wait_ev_load_i      (wait_ev_load),
        .wait_ev_cfg_i       (wait_ev_cfg),
        .wait_ev_clear_i     (wait_ev_clear),
        .wait_ev_dec_i       (wait_ev_dec),
        .wait_rx_load_i      (wait_rx_load),
        .wait_rx_cfg_i       (wait_rx_cfg),
        .wait_rx_clear_i     (wait_rx_clear),
        .pmem_req_load_i     (pmem_req_load),
        .pmem_req_wen_i      (pmem_req_wen),
        .pmem_req_rd_i       (pmem_req_rd),
        .pmem_req_ra_i       (pmem_req_ra),
        .pmem_req_pinc_i     (pmem_req_pinc),
        .pmem_req_addr_i     (pmem_req_addr),
        .pmem_gnt_i          (pmem_gnt_i),
        .pmem_rvalid_i       (pmem_rvalid_i),
        .pmem_rdata_i        (pmem_rdata_i),
        .dl_wr_en_i          (dl_wr_en),
        .dl_wr_val_i         (dl_wr_val),
        .dl_pin_arm_i        (dl_pin_arm),
        .dl_pin_args_i       (dl_pin_args),
        .dl_pin_clear_i      (dl_pin_clear),
        .csr_wr_en_i         (csr_wr_en),
        .csr_wr_addr_i       (csr_wr_addr),
        .csr_wr_data_i       (csr_wr_data),
        .irq_host_set_i      (irq_pulse_o),
        .irq_host_code_i     (irq_host_code),
        .halted_q            (halted_o),
        .single_step_armed_q (single_step_armed_q),
        .fetch_pc_q          (imem_fetch_addr_o),
        .imem_ren_q          (imem_fetch_en_o),
        .ir_q                (ir_q),
        .ir_pc_q             (pc_o),
        .ir_valid_q          (ir_valid_q),
        .r0_q (r0_o), .r1_q (r1_o), .r2_q (r2_o), .r3_q (r3_o),
        .r4_q (r4_o), .r5_q (r5_o), .r6_q (r6_o), .r7_q (r7_o),
        .flag_z_q            (flag_z_q),
        .flag_c_q            (flag_c_q),
        .status_q            (status_o),
        .stack_top_o         (stack_top),
        .loop_start_q        (loop_start_q),
        .loop_end_q          (loop_end_q),
        .loop_cnt_q          (loop_cnt_q),
        .wait_cyc_q          (wait_cyc_q),
        .wait_ev_active_q    (wait_ev_active_q),
        .wait_ev_cfg_q       (wait_ev_cfg_q),
        .wait_rx_active_q    (wait_rx_active_q),
        .wait_rx_cfg_q       (wait_rx_cfg_q),
        .pmem_wait_gnt_q     (pmem_wait_gnt_q),
        .pmem_wait_rvalid_q  (pmem_wait_rvalid_q),
        .pmem_req_wen_q      (pmem_req_wen_q),
        .pmem_req_rd_q       (pmem_req_rd_q),
        .pmem_req_ra_q       (pmem_req_ra_q),
        .pmem_req_pinc_q     (pmem_req_pinc_q),
        .pmem_req_addr_q     (pmem_req_addr_q),
        .deadline_q          (deadline_q),
        .dl_pin_pend_q       (dl_pin_pend_q),
        .dl_pin_args_q       (dl_pin_args_q),
        .bit_div_int_q       (bit_div_int_q),
        .bit_div_frac_q      (bit_div_frac_q),
        .dpll_cfg_q          (dpll_cfg_q),
        .codec_cfg_q         (codec_cfg_q),
        .pin_map_tx_q        (pin_map_tx_q),
        .pin_map_rx_q        (pin_map_rx_q),
        .pin_own_mask_q      (own_mask_o),
        .pat_mask_q          (pat_mask_o),
        .pat_val_q           (pat_val_o),
        .pat_cfg_q           (pat_cfg_q),
        .trace_cfg_q         (trace_cfg_o),
        .host_mailbox_q      (host_mailbox_o)
    );

    pe_core_ctrl u_ctrl (
        .timer_i           (timer_i),
        .p_cond_i          (p_cond_i),
        .i_cond_i          (i_cond_i),
        .p_rise_i          (p_rise_i),
        .p_fall_i          (p_fall_i),
        .i_rise_i          (i_rise_i),
        .i_fall_i          (i_fall_i),
        .uio_oe_i          (uio_oe_i),
        .pat_hit_i         (pat_hit_i),
        .trig_bus_i        (trig_bus_i),
        .halted_i          (halted_o),
        .ir_i              (ir_q),
        .ir_pc_i           (pc_o),
        .ir_valid_i        (ir_valid_q),
        .r0_i (r0_o), .r1_i (r1_o), .r2_i (r2_o), .r3_i (r3_o),
        .r4_i (r4_o), .r5_i (r5_o), .r6_i (r6_o), .r7_i (r7_o),
        .flag_z_i          (flag_z_q),
        .flag_c_i          (flag_c_q),
        .status_i          (status_o),
        .stack_top_i       (stack_top),
        .loop_cnt_i        (loop_cnt_q),
        .wait_cyc_i        (wait_cyc_q),
        .wait_ev_active_i  (wait_ev_active_q),
        .wait_ev_cfg_i     (wait_ev_cfg_q),
        .wait_rx_active_i  (wait_rx_active_q),
        .wait_rx_cfg_i     (wait_rx_cfg_q),
        .pmem_wait_gnt_i   (pmem_wait_gnt_q),
        .pmem_wait_rvalid_i(pmem_wait_rvalid_q),
        .pmem_req_wen_i    (pmem_req_wen_q),
        .pmem_req_addr_i   (pmem_req_addr_q),
        .pmem_gnt_i        (pmem_gnt_i),
        .pmem_rvalid_i     (pmem_rvalid_i),
        .deadline_i        (deadline_q),
        .dl_pin_pend_i     (dl_pin_pend_q),
        .dl_pin_args_i    (dl_pin_args_q),
        .bit_div_int_i     (bit_div_int_q),
        .bit_div_frac_i    (bit_div_frac_q),
        .dpll_cfg_i        (dpll_cfg_q),
        .codec_cfg_i       (codec_cfg_q),
        .pin_map_tx_i      (pin_map_tx_q),
        .pin_map_rx_i      (pin_map_rx_q),
        .pin_own_mask_i    (own_mask_o),
        .pat_mask_i        (pat_mask_o),
        .pat_val_i         (pat_val_o),
        .pat_cfg_i         (pat_cfg_q),
        .trace_cfg_i       (trace_cfg_o),
        .host_mailbox_i    (host_mailbox_o),
        .loop_start_i      (loop_start_q),
        .loop_end_i        (loop_end_q),
        .crc_cfg_i         (crc_cfg),
        .crc_poly_i        (crc_poly),
        .crc_xor_i         (crc_xor),
        .crc_final_i       (crc_final_o),
        .crc_ok_i          (crc_ok),
        .crc_wr_cfg_o      (crc_wr_cfg),
        .crc_wr_poly_lo_o  (crc_wr_poly_lo),
        .crc_wr_poly_hi_o  (crc_wr_poly_hi),
        .crc_wr_val_lo_o   (crc_wr_val_lo),
        .crc_wr_val_hi_o   (crc_wr_val_hi),
        .crc_wr_xor_lo_o   (crc_wr_xor_lo),
        .crc_wr_xor_hi_o   (crc_wr_xor_hi),
        .crc_wdata_o       (crc_wdata),
        .crc_rst_o         (crc_rst),
        .tx_full_i         (tx_full),
        .tx_empty_i        (tx_empty),
        .rx_ready_i        (rx_ready),
        .rx_head_word_i    (rx_head_word),
        .tx_phase_wrap_i   (tx_phase_wrap),
        .arb_lost_pulse_i  (arb_lost_pulse),
        .stuff_err_pulse_i (stuff_err_pulse),
        .codec_flush_o     (codec_flush),
        .nco_rst_o         (nco_rst),
        .tx_cmd_push_o     (tx_cmd_push),
        .tx_cmd_data_o     (tx_cmd_data),
        .tx_cmd_nb_m1_o    (tx_cmd_nb_m1),
        .tx_cmd_crc_o      (tx_cmd_crc),
        .tx_cmd_mode3_o    (tx_cmd_mode3),
        .rx_cmd_arm_o      (rx_cmd_arm),
        .rx_cmd_nb_m1_o    (rx_cmd_nb_m1),
        .rx_cmd_crc_o      (rx_cmd_crc),
        .rx_cmd_mode3_o    (rx_cmd_mode3),
        .rx_cmd_pop_o      (rx_cmd_pop),
        .rx_abort_o        (rx_abort),
        .pin_wr_o          (pin_wr_o),
        .pin_grp_o         (pin_grp_o),
        .pin_mask4_o       (pin_mask4_o),
        .pin_val4_o        (pin_val4_o),
        .pin_oe_o          (pin_oe_o),
        .dl_wr_o           (dl_wr_o),
        .dl_grp_o          (dl_grp_o),
        .dl_mask4_o        (dl_mask4_o),
        .dl_val4_o         (dl_val4_o),
        .dl_oe_o           (dl_oe_o),
        .trig_set_mask_o   (trig_set_mask_o),
        .trig_clr_mask_o   (trig_clr_mask_o),
        .pmem_req_o        (pmem_req_o),
        .pmem_wen_o        (pmem_wen_o),
        .pmem_addr_o       (pmem_addr_o),
        .pmem_din_o        (pmem_din_o),
        .pmem_bm_o         (pmem_bm_o),
        .stall_exec_o      (stall_exec),
        .branch_taken_o    (branch_taken),
        .branch_target_o   (branch_target),
        .halt_insn_o       (halt_insn),
        .rf_wr_en_o        (rf_wr_en),
        .rf_wr_addr_o      (rf_wr_addr),
        .rf_wr_data_o      (rf_wr_data),
        .r7_djnz_dec_o     (r7_djnz_dec),
        .flag_z_wr_o       (flag_z_wr),
        .flag_z_val_o      (flag_z_val),
        .flag_c_wr_o       (flag_c_wr),
        .flag_c_val_o      (flag_c_val),
        .status_set_o      (status_set),
        .status_w1c_en_o   (status_w1c_en),
        .status_w1c_mask_o (status_w1c_mask),
        .stack_push_o      (stack_push),
        .stack_push_pc_o   (stack_push_pc),
        .stack_pop_o       (stack_pop),
        .loop_set_en_o     (loop_set_en),
        .loop_set_cnt_o    (loop_set_cnt),
        .loop_dec_en_o     (loop_dec_en),
        .wait_cyc_load_o   (wait_cyc_load),
        .wait_cyc_val_o    (wait_cyc_val),
        .wait_ev_load_o    (wait_ev_load),
        .wait_ev_cfg_o     (wait_ev_cfg),
        .wait_ev_clear_o   (wait_ev_clear),
        .wait_ev_dec_o     (wait_ev_dec),
        .wait_rx_load_o    (wait_rx_load),
        .wait_rx_cfg_o     (wait_rx_cfg),
        .wait_rx_clear_o   (wait_rx_clear),
        .pmem_req_load_o   (pmem_req_load),
        .pmem_req_wen_o    (pmem_req_wen),
        .pmem_req_rd_o     (pmem_req_rd),
        .pmem_req_ra_o     (pmem_req_ra),
        .pmem_req_pinc_o   (pmem_req_pinc),
        .pmem_req_addr_o   (pmem_req_addr),
        .dl_wr_en_o        (dl_wr_en),
        .dl_wr_val_o       (dl_wr_val),
        .dl_pin_arm_o      (dl_pin_arm),
        .dl_pin_args_o     (dl_pin_args),
        .dl_pin_clear_o    (dl_pin_clear),
        .csr_wr_en_o       (csr_wr_en),
        .csr_wr_addr_o     (csr_wr_addr),
        .csr_wr_data_o     (csr_wr_data),
        .irq_host_set_o    (irq_pulse_o),
        .irq_host_code_o   (irq_host_code)
    );

    wire _unused = &{
        single_step_armed_q, pmem_req_pinc_q, pmem_req_rd_q, pmem_req_ra_q, 1'b0
    };

endmodule

`default_nettype wire
