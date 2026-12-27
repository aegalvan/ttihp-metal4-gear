/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * trace_unit_top_level.v — Hardware RLE Edge-Timestamp Trace Unit.
 */

`default_nettype none

module trace_unit_top_level (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        trace_arm_i,
    input  wire [7:0]  base_word_addr_i,
    input  wire [7:0]  cur_pins_i,

    output wire        pmem_req_o,
    output wire        pmem_wen_o,
    output wire [8:0]  pmem_addr_o,
    output wire [15:0] pmem_din_o,
    output wire [15:0] pmem_bm_o,
    input  wire        pmem_gnt_i,

    output wire [7:0]  wr_offset_o
);

    wire [7:0]  prev_pins_q;
    wire [7:0]  delta_cnt_q;
    wire [2:0]  fifo_count_q;
    wire [15:0] fifo_head;
    wire        push_en;
    wire [15:0] push_word;
    wire        pop_en;
    wire        delta_reset;

    trace_unit_ctrl u_ctrl (
        .trace_arm_i      (trace_arm_i),
        .base_word_addr_i (base_word_addr_i),
        .cur_pins_i       (cur_pins_i),
        .prev_pins_i      (prev_pins_q),
        .delta_cnt_i      (delta_cnt_q),
        .wr_offset_i      (wr_offset_o),
        .fifo_count_i     (fifo_count_q),
        .fifo_head_i      (fifo_head),
        .pmem_gnt_i       (pmem_gnt_i),
        .push_en_o        (push_en),
        .push_word_o      (push_word),
        .pop_en_o         (pop_en),
        .delta_reset_o    (delta_reset),
        .pmem_req_o       (pmem_req_o),
        .pmem_wen_o       (pmem_wen_o),
        .pmem_addr_o      (pmem_addr_o),
        .pmem_din_o       (pmem_din_o),
        .pmem_bm_o        (pmem_bm_o)
    );

    trace_unit_reg u_reg (
        .clk              (clk),
        .rst_n            (rst_n),
        .trace_arm_i      (trace_arm_i),
        .base_word_addr_i (base_word_addr_i),
        .push_en_i        (push_en),
        .push_word_i      (push_word),
        .pop_en_i         (pop_en),
        .delta_reset_i    (delta_reset),
        .cur_pins_i       (cur_pins_i),
        .prev_pins_q      (prev_pins_q),
        .delta_cnt_q      (delta_cnt_q),
        .wr_offset_q      (wr_offset_o),
        .fifo_count_q     (fifo_count_q),
        .fifo_head_o      (fifo_head)
    );

endmodule

`default_nettype wire
