/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * prl_codec_shifter_top_level.v — Top-level wrapper for Q16.8 NCO/DPLL,
 * double-buffered TX/RX shifters, and orthogonal PRL-Codec.
 */

`default_nettype none

module prl_codec_shifter_top_level (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        flush_i,
    input  wire        nco_rst_i,

    input  wire [15:0] bit_div_int_i,
    input  wire [7:0]  bit_div_frac_i,
    input  wire [7:0]  dpll_cfg_i,
    input  wire [13:0] codec_cfg_i,
    input  wire [15:0] pin_map_tx_i,
    input  wire [15:0] pin_map_rx_i,

    input  wire [7:0]  p_cond_i,
    input  wire [4:0]  i_cond_i,

    input  wire        tx_cmd_push_i,
    input  wire [15:0] tx_cmd_data_i,
    input  wire [3:0]  tx_cmd_nb_m1_i,
    input  wire        tx_cmd_crc_i,
    input  wire [2:0]  tx_cmd_mode3_i,

    input  wire        rx_cmd_arm_i,
    input  wire [3:0]  rx_cmd_nb_m1_i,
    input  wire        rx_cmd_crc_i,
    input  wire [2:0]  rx_cmd_mode3_i,
    input  wire        rx_cmd_pop_i,
    input  wire        rx_abort_i,

    output wire        tx_drv_en_o,
    output wire [3:0]  tx0_pin_o,
    output wire        tx0_val_o,
    output wire        tx0_oe_o,
    output wire        tx1_en_o,
    output wire [3:0]  tx1_pin_o,
    output wire        tx1_val_o,
    output wire        tx1_oe_o,

    output wire        crc_step_en_o,
    output wire        crc_step_bit_o,

    output wire        tx_full_o,
    output wire        tx_empty_o,
    output wire        rx_ready_o,
    output wire [15:0] rx_head_word_o,
    output wire        tx_phase_wrap_o,
    output wire        arb_lost_pulse_o,
    output wire        stuff_err_pulse_o
);

    wire [23:0] tx_phase_q, rx_phase_q, next_tx_phase, next_rx_phase;
    wire        rx_prev_raw_q, rx_in_bit;
    wire [1:0]  tx_count_q, rx_count_q;
    wire [23:0] tx_head_entry, tx_push_entry, tx_cur_entry_q, next_tx_cur_entry;
    wire        tx_push_en, tx_pop_en;
    wire        tx_active_q, next_tx_active, tx_half_q, next_tx_half;
    wire [3:0]  tx_bit_idx_q, next_tx_bit_idx;
    wire        tx_nrzi_state_q, next_tx_nrzi_state;
    wire [2:0]  tx_stuff_cnt_q, next_tx_stuff_cnt;
    wire        tx_stuff_last_q, next_tx_stuff_last;
    wire        tx_stuff_pend_v_q, next_tx_stuff_pend_v, tx_stuff_pend_b_q, next_tx_stuff_pend_b;
    wire [1:0]  tx_eop_ticks_q, next_tx_eop_ticks;
    wire        tx_cur_bit_q, next_tx_cur_bit, tx_cons_payload_q, next_tx_cons_payload;

    wire        rx_push_en, rx_pop_en;
    wire [15:0] rx_push_word;
    wire        rx_active_q, next_rx_active, rx_wait_edge_q, next_rx_wait_edge;
    wire [15:0] rx_accum_q, next_rx_accum;
    wire [3:0]  rx_bit_idx_q, next_rx_bit_idx, rx_target_m1_q, next_rx_target_m1;
    wire        rx_crc_en_q, next_rx_crc_en, rx_raw_en_q, next_rx_raw_en;
    wire        rx_half_q, next_rx_half, rx_man_first_q, next_rx_man_first;
    wire        rx_nrzi_prev_q, next_rx_nrzi_prev;
    wire [2:0]  rx_stuff_cnt_q, next_rx_stuff_cnt;
    wire        rx_stuff_last_q, next_rx_stuff_last, rx_skip_stuff_q, next_rx_skip_stuff;

    prl_codec_shifter_ctrl u_ctrl (
        .bit_div_int_i          (bit_div_int_i),
        .bit_div_frac_i         (bit_div_frac_i),
        .dpll_cfg_i             (dpll_cfg_i),
        .codec_cfg_i            (codec_cfg_i),
        .pin_map_tx_i           (pin_map_tx_i),
        .pin_map_rx_i           (pin_map_rx_i),
        .p_cond_i               (p_cond_i),
        .i_cond_i               (i_cond_i),
        .tx_cmd_push_i          (tx_cmd_push_i),
        .tx_cmd_data_i          (tx_cmd_data_i),
        .tx_cmd_nb_m1_i         (tx_cmd_nb_m1_i),
        .tx_cmd_crc_i           (tx_cmd_crc_i),
        .tx_cmd_mode3_i         (tx_cmd_mode3_i),
        .rx_cmd_arm_i           (rx_cmd_arm_i),
        .rx_cmd_nb_m1_i         (rx_cmd_nb_m1_i),
        .rx_cmd_crc_i           (rx_cmd_crc_i),
        .rx_cmd_mode3_i         (rx_cmd_mode3_i),
        .rx_cmd_pop_i           (rx_cmd_pop_i),
        .rx_abort_i             (rx_abort_i),
        .tx_phase_i             (tx_phase_q),
        .rx_phase_i             (rx_phase_q),
        .rx_prev_raw_i          (rx_prev_raw_q),
        .tx_count_i             (tx_count_q),
        .tx_head_entry_i        (tx_head_entry),
        .tx_active_i            (tx_active_q),
        .tx_cur_entry_i         (tx_cur_entry_q),
        .tx_bit_idx_i           (tx_bit_idx_q),
        .tx_half_i              (tx_half_q),
        .tx_nrzi_state_i        (tx_nrzi_state_q),
        .tx_stuff_cnt_i         (tx_stuff_cnt_q),
        .tx_stuff_last_i        (tx_stuff_last_q),
        .tx_stuff_pend_v_i      (tx_stuff_pend_v_q),
        .tx_stuff_pend_b_i      (tx_stuff_pend_b_q),
        .tx_eop_ticks_i         (tx_eop_ticks_q),
        .tx_cur_bit_i           (tx_cur_bit_q),
        .tx_cons_payload_i      (tx_cons_payload_q),
        .rx_count_i             (rx_count_q),
        .rx_active_i            (rx_active_q),
        .rx_wait_edge_i         (rx_wait_edge_q),
        .rx_accum_i             (rx_accum_q),
        .rx_bit_idx_i           (rx_bit_idx_q),
        .rx_target_m1_i         (rx_target_m1_q),
        .rx_crc_en_i            (rx_crc_en_q),
        .rx_raw_en_i            (rx_raw_en_q),
        .rx_half_i              (rx_half_q),
        .rx_man_first_i         (rx_man_first_q),
        .rx_nrzi_prev_i         (rx_nrzi_prev_q),
        .rx_stuff_cnt_i         (rx_stuff_cnt_q),
        .rx_stuff_last_i        (rx_stuff_last_q),
        .rx_skip_stuff_i        (rx_skip_stuff_q),
        .next_tx_phase_o        (next_tx_phase),
        .next_rx_phase_o        (next_rx_phase),
        .rx_in_bit_o            (rx_in_bit),
        .tx_push_en_o           (tx_push_en),
        .tx_push_entry_o        (tx_push_entry),
        .tx_pop_en_o            (tx_pop_en),
        .next_tx_active_o       (next_tx_active),
        .next_tx_cur_entry_o    (next_tx_cur_entry),
        .next_tx_bit_idx_o      (next_tx_bit_idx),
        .next_tx_half_o         (next_tx_half),
        .next_tx_nrzi_state_o   (next_tx_nrzi_state),
        .next_tx_stuff_cnt_o    (next_tx_stuff_cnt),
        .next_tx_stuff_last_o   (next_tx_stuff_last),
        .next_tx_stuff_pend_v_o (next_tx_stuff_pend_v),
        .next_tx_stuff_pend_b_o (next_tx_stuff_pend_b),
        .next_tx_eop_ticks_o    (next_tx_eop_ticks),
        .next_tx_cur_bit_o      (next_tx_cur_bit),
        .next_tx_cons_payload_o (next_tx_cons_payload),
        .rx_push_en_o           (rx_push_en),
        .rx_push_word_o         (rx_push_word),
        .rx_pop_en_o            (rx_pop_en),
        .next_rx_active_o       (next_rx_active),
        .next_rx_wait_edge_o    (next_rx_wait_edge),
        .next_rx_accum_o        (next_rx_accum),
        .next_rx_bit_idx_o      (next_rx_bit_idx),
        .next_rx_target_m1_o    (next_rx_target_m1),
        .next_rx_crc_en_o       (next_rx_crc_en),
        .next_rx_raw_en_o       (next_rx_raw_en),
        .next_rx_half_o         (next_rx_half),
        .next_rx_man_first_o    (next_rx_man_first),
        .next_rx_nrzi_prev_o    (next_rx_nrzi_prev),
        .next_rx_stuff_cnt_o    (next_rx_stuff_cnt),
        .next_rx_stuff_last_o   (next_rx_stuff_last),
        .next_rx_skip_stuff_o   (next_rx_skip_stuff),
        .tx_drv_en_o            (tx_drv_en_o),
        .tx0_pin_o              (tx0_pin_o),
        .tx0_val_o              (tx0_val_o),
        .tx0_oe_o               (tx0_oe_o),
        .tx1_en_o               (tx1_en_o),
        .tx1_pin_o              (tx1_pin_o),
        .tx1_val_o              (tx1_val_o),
        .tx1_oe_o               (tx1_oe_o),
        .crc_step_en_o          (crc_step_en_o),
        .crc_step_bit_o         (crc_step_bit_o),
        .tx_full_o              (tx_full_o),
        .tx_empty_o             (tx_empty_o),
        .rx_ready_o             (rx_ready_o),
        .tx_phase_wrap_o        (tx_phase_wrap_o),
        .arb_lost_pulse_o       (arb_lost_pulse_o),
        .stuff_err_pulse_o      (stuff_err_pulse_o)
    );

    prl_codec_shifter_reg u_reg (
        .clk                    (clk),
        .rst_n                  (rst_n),
        .flush_i                (flush_i),
        .nco_rst_i              (nco_rst_i),
        .next_tx_phase_i        (next_tx_phase),
        .next_rx_phase_i        (next_rx_phase),
        .rx_in_bit_i            (rx_in_bit),
        .tx_push_en_i           (tx_push_en),
        .tx_push_entry_i        (tx_push_entry),
        .tx_pop_en_i            (tx_pop_en),
        .next_tx_active_i       (next_tx_active),
        .next_tx_cur_entry_i    (next_tx_cur_entry),
        .next_tx_bit_idx_i      (next_tx_bit_idx),
        .next_tx_half_i         (next_tx_half),
        .next_tx_nrzi_state_i   (next_tx_nrzi_state),
        .next_tx_stuff_cnt_i    (next_tx_stuff_cnt),
        .next_tx_stuff_last_i   (next_tx_stuff_last),
        .next_tx_stuff_pend_v_i (next_tx_stuff_pend_v),
        .next_tx_stuff_pend_b_i (next_tx_stuff_pend_b),
        .next_tx_eop_ticks_i    (next_tx_eop_ticks),
        .next_tx_cur_bit_i      (next_tx_cur_bit),
        .next_tx_cons_payload_i (next_tx_cons_payload),
        .rx_push_en_i           (rx_push_en),
        .rx_push_word_i         (rx_push_word),
        .rx_pop_en_i            (rx_pop_en),
        .next_rx_active_i       (next_rx_active),
        .next_rx_wait_edge_i    (next_rx_wait_edge),
        .next_rx_accum_i        (next_rx_accum),
        .next_rx_bit_idx_i      (next_rx_bit_idx),
        .next_rx_target_m1_i    (next_rx_target_m1),
        .next_rx_crc_en_i       (next_rx_crc_en),
        .next_rx_raw_en_i       (next_rx_raw_en),
        .next_rx_half_i         (next_rx_half),
        .next_rx_man_first_i    (next_rx_man_first),
        .next_rx_nrzi_prev_i    (next_rx_nrzi_prev),
        .next_rx_stuff_cnt_i    (next_rx_stuff_cnt),
        .next_rx_stuff_last_i   (next_rx_stuff_last),
        .next_rx_skip_stuff_i   (next_rx_skip_stuff),
        .tx_phase_q             (tx_phase_q),
        .rx_phase_q             (rx_phase_q),
        .rx_prev_raw_q          (rx_prev_raw_q),
        .tx_count_q             (tx_count_q),
        .tx_head_entry_o        (tx_head_entry),
        .tx_active_q            (tx_active_q),
        .tx_cur_entry_q         (tx_cur_entry_q),
        .tx_bit_idx_q           (tx_bit_idx_q),
        .tx_half_q              (tx_half_q),
        .tx_nrzi_state_q        (tx_nrzi_state_q),
        .tx_stuff_cnt_q         (tx_stuff_cnt_q),
        .tx_stuff_last_q        (tx_stuff_last_q),
        .tx_stuff_pend_v_q      (tx_stuff_pend_v_q),
        .tx_stuff_pend_b_q      (tx_stuff_pend_b_q),
        .tx_eop_ticks_q         (tx_eop_ticks_q),
        .tx_cur_bit_q           (tx_cur_bit_q),
        .tx_cons_payload_q      (tx_cons_payload_q),
        .rx_count_q             (rx_count_q),
        .rx_head_word_o         (rx_head_word_o),
        .rx_active_q            (rx_active_q),
        .rx_wait_edge_q         (rx_wait_edge_q),
        .rx_accum_q             (rx_accum_q),
        .rx_bit_idx_q           (rx_bit_idx_q),
        .rx_target_m1_q         (rx_target_m1_q),
        .rx_crc_en_q            (rx_crc_en_q),
        .rx_raw_en_q            (rx_raw_en_q),
        .rx_half_q              (rx_half_q),
        .rx_man_first_q         (rx_man_first_q),
        .rx_nrzi_prev_q         (rx_nrzi_prev_q),
        .rx_stuff_cnt_q         (rx_stuff_cnt_q),
        .rx_stuff_last_q        (rx_stuff_last_q),
        .rx_skip_stuff_q        (rx_skip_stuff_q)
    );

endmodule

`default_nettype wire
