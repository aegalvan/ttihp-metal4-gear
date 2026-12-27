/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * trace_unit_ctrl.v — RLE edge detector and PMEM arbiter request generator.
 * Emits {delta[7:0], pins[7:0]} on every pin change or delta saturation (255).
 */

`default_nettype none

module trace_unit_ctrl (
    input  wire        trace_arm_i,
    input  wire [7:0]  base_word_addr_i,
    input  wire [7:0]  cur_pins_i,
    input  wire [7:0]  prev_pins_i,
    input  wire [7:0]  delta_cnt_i,
    input  wire [7:0]  wr_offset_i,
    input  wire [2:0]  fifo_count_i,
    input  wire [15:0] fifo_head_i,
    input  wire        pmem_gnt_i,

    output wire        push_en_o,
    output wire [15:0] push_word_o,
    output wire        pop_en_o,
    output wire        delta_reset_o,

    output wire        pmem_req_o,
    output wire        pmem_wen_o,
    output wire [8:0]  pmem_addr_o,
    output wire [15:0] pmem_din_o,
    output wire [15:0] pmem_bm_o
);

    wire pin_changed   = (cur_pins_i != prev_pins_i);
    wire delta_sat     = (delta_cnt_i == 8'hFF);
    wire emit_event    = trace_arm_i && (pin_changed || delta_sat);

    assign push_en_o     = emit_event;
    assign delta_reset_o = emit_event;
    assign push_word_o   = {delta_cnt_i, cur_pins_i};

    assign pmem_req_o    = (fifo_count_i != 3'd0);
    assign pmem_wen_o    = 1'b1;
    assign pmem_addr_o   = {1'b0, base_word_addr_i} + {1'b0, wr_offset_i};
    assign pmem_din_o    = fifo_head_i;
    assign pmem_bm_o     = 16'hFFFF;
    assign pop_en_o      = pmem_req_o && pmem_gnt_i;

endmodule

`default_nettype wire
