`default_nettype none

module fifo_safety_fv (
    input wire        clk,
    input wire        rst_n,
    input wire        flush_i,
    input wire        nco_rst_i,
    input wire [15:0] bit_div_int_i,
    input wire [7:0]  bit_div_frac_i,
    input wire [7:0]  dpll_cfg_i,
    input wire [13:0] codec_cfg_i,
    input wire [15:0] pin_map_tx_i,
    input wire [15:0] pin_map_rx_i,
    input wire [7:0]  p_cond_i,
    input wire [4:0]  i_cond_i,
    input wire        tx_cmd_push_i,
    input wire [15:0] tx_cmd_data_i,
    input wire [3:0]  tx_cmd_nb_m1_i,
    input wire        tx_cmd_crc_i,
    input wire [2:0]  tx_cmd_mode3_i,
    input wire        rx_cmd_arm_i,
    input wire [3:0]  rx_cmd_nb_m1_i,
    input wire        rx_cmd_crc_i,
    input wire [2:0]  rx_cmd_mode3_i,
    input wire        rx_cmd_pop_i,
    input wire        rx_abort_i,
    // Arbitrary direct FIFO pop/push controls for exhaustive prl_codec_shifter_reg proof
    input wire        arb_tx_pop_i,
    input wire        arb_rx_push_i,
    input wire [15:0] arb_rx_word_i
);
    // 1. Full top-level codec instance
    wire        tx_drv_en_o, tx0_val_o, tx0_oe_o, tx1_en_o, tx1_val_o, tx1_oe_o;
    wire [3:0]  tx0_pin_o, tx1_pin_o;
    wire        crc_step_en_o, crc_step_bit_o;
    wire        tx_full_o, tx_empty_o, rx_ready_o, tx_phase_wrap_o, arb_lost_pulse_o, stuff_err_pulse_o;
    wire [15:0] rx_head_word_o;

    prl_codec_shifter_top_level dut_top (
        .clk(clk), .rst_n(rst_n), .flush_i(flush_i), .nco_rst_i(nco_rst_i),
        .bit_div_int_i(bit_div_int_i), .bit_div_frac_i(bit_div_frac_i),
        .dpll_cfg_i(dpll_cfg_i), .codec_cfg_i(codec_cfg_i),
        .pin_map_tx_i(pin_map_tx_i), .pin_map_rx_i(pin_map_rx_i),
        .p_cond_i(p_cond_i), .i_cond_i(i_cond_i),
        .tx_cmd_push_i(tx_cmd_push_i), .tx_cmd_data_i(tx_cmd_data_i),
        .tx_cmd_nb_m1_i(tx_cmd_nb_m1_i), .tx_cmd_crc_i(tx_cmd_crc_i), .tx_cmd_mode3_i(tx_cmd_mode3_i),
        .rx_cmd_arm_i(rx_cmd_arm_i), .rx_cmd_nb_m1_i(rx_cmd_nb_m1_i),
        .rx_cmd_crc_i(rx_cmd_crc_i), .rx_cmd_mode3_i(rx_cmd_mode3_i),
        .rx_cmd_pop_i(rx_cmd_pop_i), .rx_abort_i(rx_abort_i),
        .tx_drv_en_o(tx_drv_en_o), .tx0_pin_o(tx0_pin_o), .tx0_val_o(tx0_val_o), .tx0_oe_o(tx0_oe_o),
        .tx1_en_o(tx1_en_o), .tx1_pin_o(tx1_pin_o), .tx1_val_o(tx1_val_o), .tx1_oe_o(tx1_oe_o),
        .crc_step_en_o(crc_step_en_o), .crc_step_bit_o(crc_step_bit_o),
        .tx_full_o(tx_full_o), .tx_empty_o(tx_empty_o), .rx_ready_o(rx_ready_o),
        .rx_head_word_o(rx_head_word_o), .tx_phase_wrap_o(tx_phase_wrap_o),
        .arb_lost_pulse_o(arb_lost_pulse_o), .stuff_err_pulse_o(stuff_err_pulse_o)
    );

    // 2. Direct prl_codec_shifter_reg instance exposing internal FIFO counts & handshake invariants
    wire [23:0] dummy_tx_p, dummy_rx_p, dummy_tx_head, dummy_tx_cur;
    wire        dummy_prev, dummy_tx_act, dummy_tx_half, dummy_nrzi, dummy_sl, dummy_pv, dummy_pb, dummy_cb, dummy_cp;
    wire        dummy_rx_act, dummy_rx_we, dummy_rx_crc, dummy_rx_raw, dummy_rx_half, dummy_mf, dummy_np, dummy_rsl, dummy_rs;
    wire [1:0]  tx_count_q, rx_count_q, dummy_eop;
    wire [3:0]  dummy_tb, dummy_rb, dummy_rt;
    wire [2:0]  dummy_tsc, dummy_rsc;
    wire [15:0] dummy_rx_head, dummy_acc;

    prl_codec_shifter_reg dut_reg (
        .clk(clk), .rst_n(rst_n), .flush_i(flush_i), .nco_rst_i(nco_rst_i),
        .next_tx_phase_i(24'd0), .next_rx_phase_i(24'd0), .rx_in_bit_i(1'b0),
        .tx_push_en_i(tx_cmd_push_i), .tx_push_entry_i({tx_cmd_data_i, tx_cmd_nb_m1_i, tx_cmd_crc_i, tx_cmd_mode3_i}),
        .tx_pop_en_i(arb_tx_pop_i),
        .next_tx_active_i(1'b0), .next_tx_cur_entry_i(24'd0), .next_tx_bit_idx_i(4'd0), .next_tx_half_i(1'b0),
        .next_tx_nrzi_state_i(1'b1), .next_tx_stuff_cnt_i(3'd0), .next_tx_stuff_last_i(1'b1),
        .next_tx_stuff_pend_v_i(1'b0), .next_tx_stuff_pend_b_i(1'b0), .next_tx_eop_ticks_i(2'd0),
        .next_tx_cur_bit_i(1'b0), .next_tx_cons_payload_i(1'b0),
        .rx_push_en_i(arb_rx_push_i), .rx_push_word_i(arb_rx_word_i), .rx_pop_en_i(rx_cmd_pop_i),
        .next_rx_active_i(1'b0), .next_rx_wait_edge_i(1'b0), .next_rx_accum_i(16'd0),
        .next_rx_bit_idx_i(4'd0), .next_rx_target_m1_i(4'd7), .next_rx_crc_en_i(1'b0), .next_rx_raw_en_i(1'b0),
        .next_rx_half_i(1'b0), .next_rx_man_first_i(1'b0), .next_rx_nrzi_prev_i(1'b1),
        .next_rx_stuff_cnt_i(3'd0), .next_rx_stuff_last_i(1'b1), .next_rx_skip_stuff_i(1'b0),
        .tx_phase_q(dummy_tx_p), .rx_phase_q(dummy_rx_p), .rx_prev_raw_q(dummy_prev),
        .tx_count_q(tx_count_q), .tx_head_entry_o(dummy_tx_head), .tx_active_q(dummy_tx_act),
        .tx_cur_entry_q(dummy_tx_cur), .tx_bit_idx_q(dummy_tb), .tx_half_q(dummy_tx_half),
        .tx_nrzi_state_q(dummy_nrzi), .tx_stuff_cnt_q(dummy_tsc), .tx_stuff_last_q(dummy_sl),
        .tx_stuff_pend_v_q(dummy_pv), .tx_stuff_pend_b_q(dummy_pb), .tx_eop_ticks_q(dummy_eop),
        .tx_cur_bit_q(dummy_cb), .tx_cons_payload_q(dummy_cp),
        .rx_count_q(rx_count_q), .rx_head_word_o(dummy_rx_head), .rx_active_q(dummy_rx_act),
        .rx_wait_edge_q(dummy_rx_we), .rx_accum_q(dummy_acc), .rx_bit_idx_q(dummy_rb),
        .rx_target_m1_q(dummy_rt), .rx_crc_en_q(dummy_rx_crc), .rx_raw_en_q(dummy_rx_raw),
        .rx_half_q(dummy_rx_half), .rx_man_first_q(dummy_mf), .rx_nrzi_prev_q(dummy_np),
        .rx_stuff_cnt_q(dummy_rsc), .rx_stuff_last_q(dummy_rsl), .rx_skip_stuff_q(dummy_rs)
    );

    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;

    always @(*) begin
        if (!f_past_valid) assume(!rst_n);
    end

    always @(posedge clk) begin
        if (f_past_valid) begin
            // Strict capacity bounds for all possible push/pop sequences
            assert(tx_count_q <= 2'd2);
            assert(rx_count_q <= 2'd2);
            // TX empty implies not full on integrated top-level
            assert(!(tx_full_o && tx_empty_o));

            if (!$past(rst_n) || $past(flush_i)) begin
                assert(tx_count_q == 2'd0);
                assert(rx_count_q == 2'd0);
                assert(tx_full_o  == 1'b0);
                assert(tx_empty_o == 1'b1);
                assert(rx_ready_o == 1'b0);
            end else begin
                // No TX overflow when full and no pop
                if (($past(tx_count_q) == 2'd2) && $past(tx_cmd_push_i) && !$past(arb_tx_pop_i)) begin
                    assert(tx_count_q == 2'd2);
                end
                // No TX underflow when empty
                if (($past(tx_count_q) == 2'd0) && $past(arb_tx_pop_i) && !$past(tx_cmd_push_i)) begin
                    assert(tx_count_q == 2'd0);
                end
                // No RX overflow when full and no pop
                if (($past(rx_count_q) == 2'd2) && $past(arb_rx_push_i) && !$past(rx_cmd_pop_i)) begin
                    assert(rx_count_q == 2'd2);
                end
                // No RX underflow when empty
                if (($past(rx_count_q) == 2'd0) && $past(rx_cmd_pop_i) && !$past(arb_rx_push_i)) begin
                    assert(rx_count_q == 2'd0);
                end
            end
        end
    end
endmodule
