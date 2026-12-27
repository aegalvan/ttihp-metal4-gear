/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * prl_codec_shifter_ctrl.v — Combinational NCO/DPLL phase update and
 * orthogonal PRL-Codec TX/RX bit-stream engine.
 */

`default_nettype none

module prl_codec_shifter_ctrl (
    // CSR configuration
    input  wire [15:0] bit_div_int_i,
    input  wire [7:0]  bit_div_frac_i,
    input  wire [7:0]  dpll_cfg_i,
    input  wire [13:0] codec_cfg_i,
    input  wire [15:0] pin_map_tx_i,
    input  wire [15:0] pin_map_rx_i,

    // Synced pins from pin_matrix
    input  wire [7:0]  p_cond_i,
    input  wire [4:0]  i_cond_i,

    // Execute-stage commands from pe_core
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

    // Registered state from prl_codec_shifter_reg
    input  wire [23:0] tx_phase_i,
    input  wire [23:0] rx_phase_i,
    input  wire        rx_prev_raw_i,

    input  wire [1:0]  tx_count_i,
    input  wire [23:0] tx_head_entry_i,
    input  wire        tx_active_i,
    input  wire [23:0] tx_cur_entry_i,
    input  wire [3:0]  tx_bit_idx_i,
    input  wire        tx_half_i,
    input  wire        tx_nrzi_state_i,
    input  wire [2:0]  tx_stuff_cnt_i,
    input  wire        tx_stuff_last_i,
    input  wire        tx_stuff_pend_v_i,
    input  wire        tx_stuff_pend_b_i,
    input  wire [1:0]  tx_eop_ticks_i,
    input  wire        tx_cur_bit_i,
    input  wire        tx_cons_payload_i,

    input  wire [1:0]  rx_count_i,
    input  wire        rx_active_i,
    input  wire        rx_wait_edge_i,
    input  wire [15:0] rx_accum_i,
    input  wire [3:0]  rx_bit_idx_i,
    input  wire [3:0]  rx_target_m1_i,
    input  wire        rx_crc_en_i,
    input  wire        rx_raw_en_i,
    input  wire        rx_half_i,
    input  wire        rx_man_first_i,
    input  wire        rx_nrzi_prev_i,
    input  wire [2:0]  rx_stuff_cnt_i,
    input  wire        rx_stuff_last_i,
    input  wire        rx_skip_stuff_i,

    // Next-state outputs to prl_codec_shifter_reg
    output reg  [23:0] next_tx_phase_o,
    output reg  [23:0] next_rx_phase_o,
    output wire        rx_in_bit_o,

    output wire        tx_push_en_o,
    output wire [23:0] tx_push_entry_o,
    output reg         tx_pop_en_o,

    output reg         next_tx_active_o,
    output reg  [23:0] next_tx_cur_entry_o,
    output reg  [3:0]  next_tx_bit_idx_o,
    output reg         next_tx_half_o,
    output reg         next_tx_nrzi_state_o,
    output reg  [2:0]  next_tx_stuff_cnt_o,
    output reg         next_tx_stuff_last_o,
    output reg         next_tx_stuff_pend_v_o,
    output reg         next_tx_stuff_pend_b_o,
    output reg  [1:0]  next_tx_eop_ticks_o,
    output reg         next_tx_cur_bit_o,
    output reg         next_tx_cons_payload_o,

    output reg         rx_push_en_o,
    output reg  [15:0] rx_push_word_o,
    output wire        rx_pop_en_o,

    output reg         next_rx_active_o,
    output reg         next_rx_wait_edge_o,
    output reg  [15:0] next_rx_accum_o,
    output reg  [3:0]  next_rx_bit_idx_o,
    output reg  [3:0]  next_rx_target_m1_o,
    output reg         next_rx_crc_en_o,
    output reg         next_rx_raw_en_o,
    output reg         next_rx_half_o,
    output reg         next_rx_man_first_o,
    output reg         next_rx_nrzi_prev_o,
    output reg  [2:0]  next_rx_stuff_cnt_o,
    output reg         next_rx_stuff_last_o,
    output reg         next_rx_skip_stuff_o,

    // Pin Matrix TX drive & status pulses
    output reg         tx_drv_en_o,
    output wire [3:0]  tx0_pin_o,
    output reg         tx0_val_o,
    output reg         tx0_oe_o,
    output reg         tx1_en_o,
    output wire [3:0]  tx1_pin_o,
    output reg         tx1_val_o,
    output reg         tx1_oe_o,

    // Inline CRC step
    output reg         crc_step_en_o,
    output reg         crc_step_bit_o,

    // Status & handshake flags
    output wire        tx_full_o,
    output wire        tx_empty_o,
    output wire        rx_ready_o,
    output wire        tx_phase_wrap_o,
    output reg         arb_lost_pulse_o,
    output reg         stuff_err_pulse_o
);

    // Codec CSR fields
    wire [1:0] line_code  = codec_cfg_i[1:0];
    wire [1:0] stuff_mode = codec_cfg_i[3:2];
    wire [2:0] stuff_len  = codec_cfg_i[6:4];
    wire       msb_first  = codec_cfg_i[8];
    wire       diff_pair  = codec_cfg_i[11];
    wire       bmc_mode   = codec_cfg_i[12];
    wire       open_drain = codec_cfg_i[13];

    wire       is_biphase = (line_code == 2'd3);

    // DPLL CSR fields
    wire       dpll_en    = dpll_cfg_i[0];
    wire [1:0] edge_mode  = dpll_cfg_i[2:1];
    wire [2:0] gain_shift = dpll_cfg_i[6:4];

    // Pin selects
    assign tx0_pin_o = pin_map_tx_i[3:0];
    assign tx1_pin_o = pin_map_tx_i[7:4];
    wire [3:0] rx0_pin = pin_map_rx_i[3:0];
    wire [3:0] arb_pin = pin_map_rx_i[11:8];

    function reg read_sel_pin;
        input [3:0] idx;
        input [7:0] pv;
        input [4:0] iv;
        begin
            if (idx < 4'd8) begin
                read_sel_pin = pv[idx[2:0]];
            end else if (idx < 4'd13) begin
                read_sel_pin = iv[idx[2:0]];
            end else begin
                read_sel_pin = 1'b0;
            end
        end
    endfunction

    assign rx_in_bit_o = read_sel_pin(rx0_pin, p_cond_i, i_cond_i);
    wire arb_in_bit    = read_sel_pin(arb_pin, p_cond_i, i_cond_i);

    wire rx_edge = (rx_in_bit_o != rx_prev_raw_i);
    wire rx_rise = (rx_in_bit_o && !rx_prev_raw_i);
    wire rx_fall = (!rx_in_bit_o && rx_prev_raw_i);

    // Q16.8 step limit (clamp minimum 1.0 cycle = 256)
    wire [23:0] div_raw    = {bit_div_int_i, bit_div_frac_i};
    wire [23:0] div_q8     = (bit_div_int_i == 16'd0) ? 24'd256 : div_raw;
    wire [23:0] step_limit = is_biphase ? {1'b0, div_q8[23:1]} : div_q8;
    wire [23:0] half_limit = {1'b0, step_limit[23:1]};

    assign tx_full_o       = (tx_count_i == 2'd2);
    assign tx_empty_o      = (tx_count_i == 2'd0) && !tx_active_i && (tx_eop_ticks_i == 2'd0);
    assign rx_ready_o      = (rx_count_i != 2'd0);
    assign tx_phase_wrap_o = (tx_phase_i < 24'd256);

    assign tx_push_en_o    = tx_cmd_push_i;
    assign tx_push_entry_o = {tx_cmd_data_i, tx_cmd_nb_m1_i, tx_cmd_crc_i, tx_cmd_mode3_i};
    assign rx_pop_en_o     = rx_cmd_pop_i;

    // Internal combinational work variables
    reg        tx_tick;
    reg        rx_tick;
    reg        arm_edge_now;
    reg [23:0] tx_phase_sum;
    reg [23:0] rx_phase_pre;
    reg [23:0] rx_phase_sum;
    reg        dpll_edge_hit;
    reg signed [24:0] dpll_err;
    reg signed [24:0] dpll_corr;

    // TX entry fields: [23:8]=data, [7:4]=nb_m1, [3]=crc, [2]=eop_flush, [1]=arb_check, [0]=raw
    reg [23:0] cur_ent;
    reg        ent_active;
    reg [15:0] ent_data;
    reg [3:0]  ent_nb_m1;
    reg        ent_crc;
    reg        ent_eop;
    reg        ent_arb;
    reg        ent_raw;
    reg [3:0]  extract_idx;
    reg        tx_payload_bit;
    reg        out_bit;
    reg        line_lvl;
    reg        next_nrzi;
    reg        consumed_pay;

    // RX decode work vars
    reg        rx_eff_active;
    reg        rx_eff_half;
    reg        dec_ready;
    reg        dec_bit;
    reg        expected_stuff;
    reg [15:0] accum_next;
    reg [3:0]  rx_bidx_next;
    reg [15:0] rx_mask;

    always @(*) begin
        // Explicit defaults eliminate Verilator -Werror-LATCH inference on every branch
        tx_tick         = 1'b0;
        rx_tick         = 1'b0;
        arm_edge_now    = 1'b0;
        tx_phase_sum    = 24'd0;
        rx_phase_pre    = rx_phase_i;
        rx_phase_sum    = 24'd0;
        dpll_edge_hit   = 1'b0;
        dpll_err        = 25'sd0;
        dpll_corr       = 25'sd0;
        cur_ent         = tx_cur_entry_i;
        ent_active      = tx_active_i;
        ent_data        = 16'd0;
        ent_nb_m1       = 4'd0;
        ent_crc         = 1'b0;
        ent_eop         = 1'b0;
        ent_arb         = 1'b0;
        ent_raw         = 1'b0;
        extract_idx     = 4'd0;
        tx_payload_bit  = 1'b0;
        out_bit         = 1'b0;
        line_lvl        = 1'b0;
        next_nrzi       = tx_nrzi_state_i;
        consumed_pay    = 1'b0;
        rx_eff_active   = rx_active_i;
        rx_eff_half     = rx_half_i;
        dec_ready       = 1'b0;
        dec_bit         = 1'b0;
        expected_stuff  = 1'b0;
        accum_next      = 16'd0;
        rx_bidx_next    = 4'd0;
        rx_mask         = 16'd0;

        // --- 1. NCO / DPLL phase calculations ---
        tx_phase_sum = tx_phase_i + 24'd256;
        if (tx_phase_sum >= step_limit) begin
            tx_tick         = 1'b1;
            next_tx_phase_o = tx_phase_sum - step_limit;
        end else begin
            tx_tick         = 1'b0;
            next_tx_phase_o = tx_phase_sum;
        end

        arm_edge_now = rx_wait_edge_i && rx_edge;
        dpll_edge_hit = ((edge_mode == 2'd0) && rx_edge) ||
                        ((edge_mode == 2'd1) && rx_rise) ||
                        ((edge_mode == 2'd2) && rx_fall);

        rx_phase_pre = rx_phase_i;
        if (arm_edge_now) begin
            rx_phase_pre = half_limit;
        end else if (dpll_en && dpll_edge_hit) begin
            if (gain_shift == 3'd0) begin
                rx_phase_pre = half_limit;
            end else begin
                if (rx_phase_i < half_limit) begin
                    dpll_err = $signed({1'b0, rx_phase_i});
                end else begin
                    dpll_err = $signed({1'b0, rx_phase_i}) - $signed({1'b0, step_limit});
                end
                dpll_corr = $signed({1'b0, rx_phase_i}) - (dpll_err >>> gain_shift);
                rx_phase_pre = (dpll_corr < 25'sd0) ? 24'd0 : dpll_corr[23:0];
            end
        end

        rx_phase_sum = rx_phase_pre + 24'd256;
        if (rx_phase_sum >= step_limit) begin
            rx_tick         = 1'b1;
            next_rx_phase_o = rx_phase_sum - step_limit;
        end else begin
            rx_tick         = 1'b0;
            next_rx_phase_o = rx_phase_sum;
        end

        // --- 2. TX Shifter + PRL-Codec ---
        tx_pop_en_o            = 1'b0;
        next_tx_active_o       = tx_active_i;
        next_tx_cur_entry_o    = tx_cur_entry_i;
        next_tx_bit_idx_o      = tx_bit_idx_i;
        next_tx_half_o         = tx_half_i;
        next_tx_nrzi_state_o   = tx_nrzi_state_i;
        next_tx_stuff_cnt_o    = tx_stuff_cnt_i;
        next_tx_stuff_last_o   = tx_stuff_last_i;
        next_tx_stuff_pend_v_o = tx_stuff_pend_v_i;
        next_tx_stuff_pend_b_o = tx_stuff_pend_b_i;
        next_tx_eop_ticks_o    = tx_eop_ticks_i;
        next_tx_cur_bit_o      = tx_cur_bit_i;
        next_tx_cons_payload_o = tx_cons_payload_i;

        tx_drv_en_o            = 1'b0;
        tx0_val_o              = 1'b0;
        tx0_oe_o               = 1'b0;
        tx1_en_o               = 1'b0;
        tx1_val_o              = 1'b0;
        tx1_oe_o               = 1'b0;
        arb_lost_pulse_o       = 1'b0;
        crc_step_en_o          = 1'b0;
        crc_step_bit_o         = 1'b0;

        cur_ent    = tx_cur_entry_i;
        ent_active = tx_active_i;

        if (tx_tick) begin
            if (tx_eop_ticks_i != 2'd0) begin
                tx_drv_en_o         = 1'b1;
                tx0_val_o           = 1'b0;
                tx0_oe_o            = 1'b1;
                tx1_en_o            = diff_pair;
                tx1_val_o           = 1'b0;
                tx1_oe_o            = diff_pair;
                next_tx_eop_ticks_o = tx_eop_ticks_i - 2'd1;
            end else begin
                if (!ent_active && (tx_count_i != 2'd0)) begin
                    tx_pop_en_o         = 1'b1;
                    cur_ent             = tx_head_entry_i;
                    ent_active          = 1'b1;
                    next_tx_cur_entry_o = tx_head_entry_i;
                    next_tx_active_o    = 1'b1;
                    next_tx_bit_idx_o   = 4'd0;
                    next_tx_half_o      = 1'b0;
                end

                if (ent_active) begin
                    ent_data    = cur_ent[23:8];
                    ent_nb_m1   = cur_ent[7:4];
                    ent_crc     = cur_ent[3];
                    ent_eop     = cur_ent[2];
                    ent_arb     = cur_ent[1];
                    ent_raw     = cur_ent[0];
                    extract_idx = msb_first ? (ent_nb_m1 - (tx_active_i ? tx_bit_idx_i : 4'd0))
                                            : (tx_active_i ? tx_bit_idx_i : 4'd0);
                    tx_payload_bit = ent_data[extract_idx];

                    if (ent_raw) begin
                        tx_drv_en_o = 1'b1;
                        tx0_val_o   = open_drain ? 1'b0 : tx_payload_bit;
                        tx0_oe_o    = open_drain ? !tx_payload_bit : 1'b1;
                        tx1_en_o    = diff_pair;
                        tx1_val_o   = !tx_payload_bit;
                        tx1_oe_o    = diff_pair;
                        if ((tx_active_i ? tx_bit_idx_i : 4'd0) >= ent_nb_m1) begin
                            next_tx_active_o = 1'b0;
                            next_tx_bit_idx_o = 4'd0;
                        end else begin
                            next_tx_bit_idx_o = (tx_active_i ? tx_bit_idx_i : 4'd0) + 4'd1;
                        end
                    end else begin
                        out_bit      = tx_cur_bit_i;
                        consumed_pay = tx_cons_payload_i;

                        if (!is_biphase || !(tx_active_i ? tx_half_i : 1'b0)) begin
                            if (tx_stuff_pend_v_i) begin
                                out_bit                = tx_stuff_pend_b_i;
                                next_tx_stuff_pend_v_o = 1'b0;
                                consumed_pay           = 1'b0;
                            end else begin
                                out_bit      = tx_payload_bit;
                                consumed_pay = 1'b1;
                                if (ent_crc) begin
                                    crc_step_en_o  = 1'b1;
                                    crc_step_bit_o = out_bit;
                                end
                                if ((stuff_mode != 2'd0) && (stuff_len != 3'd0)) begin
                                    if (stuff_mode == 2'd1) begin
                                        if (out_bit) begin
                                            if ((tx_stuff_cnt_i + 3'd1) >= stuff_len) begin
                                                next_tx_stuff_pend_v_o = 1'b1;
                                                next_tx_stuff_pend_b_o = 1'b0;
                                                next_tx_stuff_cnt_o    = 3'd0;
                                            end else begin
                                                next_tx_stuff_cnt_o = tx_stuff_cnt_i + 3'd1;
                                            end
                                        end else begin
                                            next_tx_stuff_cnt_o = 3'd0;
                                        end
                                    end else if (stuff_mode == 2'd2) begin
                                        if (!out_bit) begin
                                            if ((tx_stuff_cnt_i + 3'd1) >= stuff_len) begin
                                                next_tx_stuff_pend_v_o = 1'b1;
                                                next_tx_stuff_pend_b_o = 1'b1;
                                                next_tx_stuff_cnt_o    = 3'd0;
                                            end else begin
                                                next_tx_stuff_cnt_o = tx_stuff_cnt_i + 3'd1;
                                            end
                                        end else begin
                                            next_tx_stuff_cnt_o = 3'd0;
                                        end
                                    end else begin
                                        if (out_bit == tx_stuff_last_i) begin
                                            if ((tx_stuff_cnt_i + 3'd1) >= stuff_len) begin
                                                next_tx_stuff_pend_v_o = 1'b1;
                                                next_tx_stuff_pend_b_o = !out_bit;
                                                next_tx_stuff_cnt_o    = 3'd1;
                                                next_tx_stuff_last_o   = !out_bit;
                                            end else begin
                                                next_tx_stuff_cnt_o = tx_stuff_cnt_i + 3'd1;
                                            end
                                        end else begin
                                            next_tx_stuff_cnt_o  = 3'd1;
                                            next_tx_stuff_last_o = out_bit;
                                        end
                                    end
                                end
                            end
                            next_tx_cur_bit_o      = out_bit;
                            next_tx_cons_payload_o = consumed_pay;
                        end

                        // Line encoding
                        next_nrzi = tx_nrzi_state_i;
                        if (line_code == 2'd0) begin
                            line_lvl = out_bit;
                        end else if (line_code == 2'd1) begin
                            if (!out_bit) next_nrzi = !tx_nrzi_state_i;
                            line_lvl = next_nrzi;
                        end else if (line_code == 2'd2) begin
                            if (out_bit) next_nrzi = !tx_nrzi_state_i;
                            line_lvl = next_nrzi;
                        end else begin
                            if (bmc_mode) begin
                                if (!(tx_active_i ? tx_half_i : 1'b0) || out_bit) begin
                                    next_nrzi = !tx_nrzi_state_i;
                                end
                                line_lvl = next_nrzi;
                            end else begin
                                line_lvl = (tx_active_i ? tx_half_i : 1'b0) ? out_bit : !out_bit;
                            end
                        end
                        next_tx_nrzi_state_o = next_nrzi;

                        tx_drv_en_o = 1'b1;
                        tx0_val_o   = open_drain ? 1'b0 : line_lvl;
                        tx0_oe_o    = open_drain ? !line_lvl : 1'b1;
                        tx1_en_o    = diff_pair;
                        tx1_val_o   = !line_lvl;
                        tx1_oe_o    = diff_pair;

                        if (ent_arb && line_lvl && !arb_in_bit) begin
                            arb_lost_pulse_o = 1'b1;
                        end

                        if (is_biphase && !(tx_active_i ? tx_half_i : 1'b0)) begin
                            next_tx_half_o = 1'b1;
                        end else begin
                            next_tx_half_o = 1'b0;
                            if (consumed_pay) begin
                                if ((tx_active_i ? tx_bit_idx_i : 4'd0) >= ent_nb_m1) begin
                                    if (ent_eop) begin
                                        next_tx_eop_ticks_o = 2'd2;
                                    end
                                    next_tx_active_o  = 1'b0;
                                    next_tx_bit_idx_o = 4'd0;
                                end else begin
                                    next_tx_bit_idx_o = (tx_active_i ? tx_bit_idx_i : 4'd0) + 4'd1;
                                end
                            end
                        end
                    end
                end
            end
        end

        // --- 3. RX Shifter + PRL-Codec ---
        rx_push_en_o         = 1'b0;
        rx_push_word_o       = 16'd0;
        next_rx_active_o     = rx_active_i;
        next_rx_wait_edge_o  = rx_wait_edge_i;
        next_rx_accum_o      = rx_accum_i;
        next_rx_bit_idx_o    = rx_bit_idx_i;
        next_rx_target_m1_o  = rx_target_m1_i;
        next_rx_crc_en_o     = rx_crc_en_i;
        next_rx_raw_en_o     = rx_raw_en_i;
        next_rx_half_o       = rx_half_i;
        next_rx_man_first_o  = rx_man_first_i;
        next_rx_nrzi_prev_o  = rx_nrzi_prev_i;
        next_rx_stuff_cnt_o  = rx_stuff_cnt_i;
        next_rx_stuff_last_o = rx_stuff_last_i;
        next_rx_skip_stuff_o = rx_skip_stuff_i;
        stuff_err_pulse_o    = 1'b0;

        if (rx_abort_i) begin
            next_rx_active_o    = 1'b0;
            next_rx_wait_edge_o = 1'b0;
        end else begin
            rx_eff_active = rx_active_i;
            rx_eff_half   = rx_half_i;
            if (arm_edge_now) begin
                next_rx_wait_edge_o = 1'b0;
                next_rx_active_o    = 1'b1;
                next_rx_half_o      = 1'b0;
                rx_eff_active       = 1'b1;
                rx_eff_half         = 1'b0;
            end

            if (rx_tick && rx_eff_active) begin
                dec_ready = 1'b0;
                dec_bit   = rx_in_bit_o;
                if (rx_raw_en_i) begin
                    dec_ready = 1'b1;
                    dec_bit   = rx_in_bit_o;
                end else if (line_code == 2'd0) begin
                    dec_ready = 1'b1;
                    dec_bit   = rx_in_bit_o;
                end else if (line_code == 2'd1) begin
                    dec_ready           = 1'b1;
                    dec_bit             = (rx_in_bit_o != rx_nrzi_prev_i) ? 1'b0 : 1'b1;
                    next_rx_nrzi_prev_o = rx_in_bit_o;
                end else if (line_code == 2'd2) begin
                    dec_ready           = 1'b1;
                    dec_bit             = (rx_in_bit_o != rx_nrzi_prev_i) ? 1'b1 : 1'b0;
                    next_rx_nrzi_prev_o = rx_in_bit_o;
                end else begin
                    if (!rx_eff_half) begin
                        next_rx_man_first_o = rx_in_bit_o;
                        next_rx_half_o      = 1'b1;
                    end else begin
                        next_rx_half_o = 1'b0;
                        dec_ready      = 1'b1;
                        if (bmc_mode) begin
                            dec_bit = (rx_in_bit_o != rx_man_first_i) ? 1'b1 : 1'b0;
                        end else begin
                            dec_bit = (!rx_man_first_i && rx_in_bit_o) ? 1'b1 : 1'b0;
                        end
                    end
                end

                if (dec_ready) begin
                    if (!rx_raw_en_i && rx_skip_stuff_i) begin
                        next_rx_skip_stuff_o = 1'b0;
                        expected_stuff = (stuff_mode == 2'd1) ? 1'b0 :
                                         ((stuff_mode == 2'd2) ? 1'b1 : !rx_stuff_last_i);
                        if (dec_bit != expected_stuff) begin
                            stuff_err_pulse_o = 1'b1;
                        end
                        if (stuff_mode == 2'd3) begin
                            next_rx_stuff_cnt_o  = 3'd1;
                            next_rx_stuff_last_o = dec_bit;
                        end
                    end else begin
                        if (!rx_raw_en_i && (stuff_mode != 2'd0) && (stuff_len != 3'd0)) begin
                            if (stuff_mode == 2'd1) begin
                                if (dec_bit) begin
                                    if ((rx_stuff_cnt_i + 3'd1) >= stuff_len) begin
                                        next_rx_skip_stuff_o = 1'b1;
                                        next_rx_stuff_cnt_o  = 3'd0;
                                    end else begin
                                        next_rx_stuff_cnt_o = rx_stuff_cnt_i + 3'd1;
                                    end
                                end else begin
                                    next_rx_stuff_cnt_o = 3'd0;
                                end
                            end else if (stuff_mode == 2'd2) begin
                                if (!dec_bit) begin
                                    if ((rx_stuff_cnt_i + 3'd1) >= stuff_len) begin
                                        next_rx_skip_stuff_o = 1'b1;
                                        next_rx_stuff_cnt_o  = 3'd0;
                                    end else begin
                                        next_rx_stuff_cnt_o = rx_stuff_cnt_i + 3'd1;
                                    end
                                end else begin
                                    next_rx_stuff_cnt_o = 3'd0;
                                end
                            end else begin
                                if (dec_bit == rx_stuff_last_i) begin
                                    if ((rx_stuff_cnt_i + 3'd1) >= stuff_len) begin
                                        next_rx_skip_stuff_o = 1'b1;
                                        next_rx_stuff_cnt_o  = 3'd0;
                                    end else begin
                                        next_rx_stuff_cnt_o = rx_stuff_cnt_i + 3'd1;
                                    end
                                end else begin
                                    next_rx_stuff_cnt_o  = 3'd1;
                                    next_rx_stuff_last_o = dec_bit;
                                end
                            end
                        end

                        if (!rx_raw_en_i && rx_crc_en_i && !crc_step_en_o) begin
                            crc_step_en_o  = 1'b1;
                            crc_step_bit_o = dec_bit;
                        end

                        if (msb_first) begin
                            accum_next = {rx_accum_i[14:0], dec_bit};
                        end else begin
                            accum_next = rx_accum_i | ({15'd0, dec_bit} << rx_bit_idx_i);
                        end
                        rx_bidx_next = rx_bit_idx_i + 4'd1;
                        rx_mask = (rx_target_m1_i == 4'd15) ? 16'hFFFF : ((16'd1 << ({1'b0, rx_target_m1_i} + 5'd1)) - 16'd1);
                        if (rx_bit_idx_i >= rx_target_m1_i) begin
                            rx_push_en_o      = 1'b1;
                            rx_push_word_o    = accum_next & rx_mask;
                            next_rx_accum_o   = 16'd0;
                            next_rx_bit_idx_o = 4'd0;
                            next_rx_active_o  = 1'b0;
                        end else begin
                            next_rx_accum_o   = accum_next;
                            next_rx_bit_idx_o = rx_bidx_next;
                        end
                    end
                end
            end

            // Execute-stage SHIFT_RX arm runs after codec tick (matches wf_sim step order)
            if (rx_cmd_arm_i) begin
                next_rx_target_m1_o = rx_cmd_nb_m1_i;
                next_rx_crc_en_o    = rx_cmd_crc_i;
                next_rx_raw_en_o    = rx_cmd_mode3_i[0];
                if (rx_cmd_mode3_i[1]) begin
                    next_rx_wait_edge_o = 1'b1;
                    next_rx_active_o    = 1'b0;
                end else begin
                    next_rx_active_o    = 1'b1;
                end
            end
        end
    end

    wire _unused = &{
        dpll_cfg_i[7], dpll_cfg_i[3],
        codec_cfg_i[10:9], codec_cfg_i[7],
        pin_map_tx_i[15:8], pin_map_rx_i[15:12], pin_map_rx_i[7:4],
        rx_cmd_mode3_i[2], 1'b0
    };

endmodule

`default_nettype wire
