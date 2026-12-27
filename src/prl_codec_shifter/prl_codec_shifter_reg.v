/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * prl_codec_shifter_reg.v — Registered state for the Q16.8 NCO/DPLL,
 * 2-entry TX/RX double-buffered shifters (overflow/underflow safe), and
 * orthogonal PRL-Codec (NRZ, NRZI-0/1, Manchester/BMC + bit stuffer).
 */

`default_nettype none

module prl_codec_shifter_reg (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        flush_i,
    input  wire        nco_rst_i,

    // Next-state inputs from prl_codec_shifter_ctrl
    input  wire [23:0] next_tx_phase_i,
    input  wire [23:0] next_rx_phase_i,
    input  wire        rx_in_bit_i,

    // TX FIFO push/pop
    input  wire        tx_push_en_i,
    input  wire [23:0] tx_push_entry_i,
    input  wire        tx_pop_en_i,

    // TX active shifter state
    input  wire        next_tx_active_i,
    input  wire [23:0] next_tx_cur_entry_i,
    input  wire [3:0]  next_tx_bit_idx_i,
    input  wire        next_tx_half_i,
    input  wire        next_tx_nrzi_state_i,
    input  wire [2:0]  next_tx_stuff_cnt_i,
    input  wire        next_tx_stuff_last_i,
    input  wire        next_tx_stuff_pend_v_i,
    input  wire        next_tx_stuff_pend_b_i,
    input  wire [1:0]  next_tx_eop_ticks_i,
    input  wire        next_tx_cur_bit_i,
    input  wire        next_tx_cons_payload_i,

    // RX FIFO push/pop
    input  wire        rx_push_en_i,
    input  wire [15:0] rx_push_word_i,
    input  wire        rx_pop_en_i,

    // RX active shifter state
    input  wire        next_rx_active_i,
    input  wire        next_rx_wait_edge_i,
    input  wire [15:0] next_rx_accum_i,
    input  wire [3:0]  next_rx_bit_idx_i,
    input  wire [3:0]  next_rx_target_m1_i,
    input  wire        next_rx_crc_en_i,
    input  wire        next_rx_raw_en_i,
    input  wire        next_rx_half_i,
    input  wire        next_rx_man_first_i,
    input  wire        next_rx_nrzi_prev_i,
    input  wire [2:0]  next_rx_stuff_cnt_i,
    input  wire        next_rx_stuff_last_i,
    input  wire        next_rx_skip_stuff_i,

    // Registered state outputs
    output reg  [23:0] tx_phase_q,
    output reg  [23:0] rx_phase_q,
    output reg         rx_prev_raw_q,

    output reg  [1:0]  tx_count_q,
    output wire [23:0] tx_head_entry_o,
    output reg         tx_active_q,
    output reg  [23:0] tx_cur_entry_q,
    output reg  [3:0]  tx_bit_idx_q,
    output reg         tx_half_q,
    output reg         tx_nrzi_state_q,
    output reg  [2:0]  tx_stuff_cnt_q,
    output reg         tx_stuff_last_q,
    output reg         tx_stuff_pend_v_q,
    output reg         tx_stuff_pend_b_q,
    output reg  [1:0]  tx_eop_ticks_q,
    output reg         tx_cur_bit_q,
    output reg         tx_cons_payload_q,

    output reg  [1:0]  rx_count_q,
    output wire [15:0] rx_head_word_o,
    output reg         rx_active_q,
    output reg         rx_wait_edge_q,
    output reg  [15:0] rx_accum_q,
    output reg  [3:0]  rx_bit_idx_q,
    output reg  [3:0]  rx_target_m1_q,
    output reg         rx_crc_en_q,
    output reg         rx_raw_en_q,
    output reg         rx_half_q,
    output reg         rx_man_first_q,
    output reg         rx_nrzi_prev_q,
    output reg  [2:0]  rx_stuff_cnt_q,
    output reg         rx_stuff_last_q,
    output reg         rx_skip_stuff_q
);

    reg [23:0] tx_fifo_mem [0:1];
    reg        tx_wr_ptr_q;
    reg        tx_rd_ptr_q;

    reg [15:0] rx_fifo_mem [0:1];
    reg        rx_wr_ptr_q;
    reg        rx_rd_ptr_q;

    assign tx_head_entry_o = tx_fifo_mem[tx_rd_ptr_q];
    assign rx_head_word_o  = rx_fifo_mem[rx_rd_ptr_q];

    wire tx_do_pop  = tx_pop_en_i  && (tx_count_q != 2'd0);
    wire tx_do_push = tx_push_en_i && ((tx_count_q != 2'd2) || tx_do_pop);

    wire rx_do_pop  = rx_pop_en_i  && (rx_count_q != 2'd0);
    wire rx_do_push = rx_push_en_i && ((rx_count_q != 2'd2) || rx_do_pop);

    always @(posedge clk) begin
        if (!rst_n || flush_i) begin
            tx_fifo_mem[0]    <= 24'd0;
            tx_fifo_mem[1]    <= 24'd0;
            tx_wr_ptr_q       <= 1'b0;
            tx_rd_ptr_q       <= 1'b0;
            tx_count_q        <= 2'd0;
            tx_active_q       <= 1'b0;
            tx_cur_entry_q    <= 24'd0;
            tx_bit_idx_q      <= 4'd0;
            tx_half_q         <= 1'b0;
            tx_nrzi_state_q   <= 1'b1;
            tx_stuff_cnt_q    <= 3'd0;
            tx_stuff_last_q   <= 1'b1;
            tx_stuff_pend_v_q <= 1'b0;
            tx_stuff_pend_b_q <= 1'b0;
            tx_eop_ticks_q    <= 2'd0;
            tx_cur_bit_q      <= 1'b0;
            tx_cons_payload_q <= 1'b0;

            rx_fifo_mem[0]    <= 16'd0;
            rx_fifo_mem[1]    <= 16'd0;
            rx_wr_ptr_q       <= 1'b0;
            rx_rd_ptr_q       <= 1'b0;
            rx_count_q        <= 2'd0;
            rx_active_q       <= 1'b0;
            rx_wait_edge_q    <= 1'b0;
            rx_accum_q        <= 16'd0;
            rx_bit_idx_q      <= 4'd0;
            rx_target_m1_q    <= 4'd7;
            rx_crc_en_q       <= 1'b0;
            rx_raw_en_q       <= 1'b0;
            rx_half_q         <= 1'b0;
            rx_man_first_q    <= 1'b0;
            rx_nrzi_prev_q    <= 1'b1;
            rx_stuff_cnt_q    <= 3'd0;
            rx_stuff_last_q   <= 1'b1;
            rx_skip_stuff_q   <= 1'b0;

            if (!rst_n) begin
                tx_phase_q    <= 24'd0;
                rx_phase_q    <= 24'd0;
                rx_prev_raw_q <= 1'b0;
            end
        end else begin
            rx_prev_raw_q <= rx_in_bit_i;
            tx_phase_q    <= nco_rst_i ? 24'd0 : next_tx_phase_i;
            rx_phase_q    <= nco_rst_i ? 24'd0 : next_rx_phase_i;

            // TX FIFO guarded push/pop
            if (tx_do_push) begin
                tx_fifo_mem[tx_wr_ptr_q] <= tx_push_entry_i;
                tx_wr_ptr_q <= ~tx_wr_ptr_q;
            end
            if (tx_do_pop) begin
                tx_rd_ptr_q <= ~tx_rd_ptr_q;
            end
            case ({tx_do_push, tx_do_pop})
                2'b10:   tx_count_q <= tx_count_q + 2'd1;
                2'b01:   tx_count_q <= tx_count_q - 2'd1;
                default: tx_count_q <= tx_count_q;
            endcase

            tx_active_q       <= next_tx_active_i;
            tx_cur_entry_q    <= next_tx_cur_entry_i;
            tx_bit_idx_q      <= next_tx_bit_idx_i;
            tx_half_q         <= next_tx_half_i;
            tx_nrzi_state_q   <= next_tx_nrzi_state_i;
            tx_stuff_cnt_q    <= next_tx_stuff_cnt_i;
            tx_stuff_last_q   <= next_tx_stuff_last_i;
            tx_stuff_pend_v_q <= next_tx_stuff_pend_v_i;
            tx_stuff_pend_b_q <= next_tx_stuff_pend_b_i;
            tx_eop_ticks_q    <= next_tx_eop_ticks_i;
            tx_cur_bit_q      <= next_tx_cur_bit_i;
            tx_cons_payload_q <= next_tx_cons_payload_i;

            // RX FIFO guarded push/pop
            if (rx_do_push) begin
                rx_fifo_mem[rx_wr_ptr_q] <= rx_push_word_i;
                rx_wr_ptr_q <= ~rx_wr_ptr_q;
            end
            if (rx_do_pop) begin
                rx_rd_ptr_q <= ~rx_rd_ptr_q;
            end
            case ({rx_do_push, rx_do_pop})
                2'b10:   rx_count_q <= rx_count_q + 2'd1;
                2'b01:   rx_count_q <= rx_count_q - 2'd1;
                default: rx_count_q <= rx_count_q;
            endcase

            rx_active_q    <= next_rx_active_i;
            rx_wait_edge_q <= next_rx_wait_edge_i;
            rx_accum_q     <= next_rx_accum_i;
            rx_bit_idx_q   <= next_rx_bit_idx_i;
            rx_target_m1_q <= next_rx_target_m1_i;
            rx_crc_en_q    <= next_rx_crc_en_i;
            rx_raw_en_q    <= next_rx_raw_en_i;
            rx_half_q      <= next_rx_half_i;
            rx_man_first_q <= next_rx_man_first_i;
            rx_nrzi_prev_q <= next_rx_nrzi_prev_i;
            rx_stuff_cnt_q <= next_rx_stuff_cnt_i;
            rx_stuff_last_q<= next_rx_stuff_last_i;
            rx_skip_stuff_q<= next_rx_skip_stuff_i;
        end
    end

endmodule

`default_nettype wire
