/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * trace_unit_reg.v — 4-entry RLE trace FIFO, delta-time counter, and PMEM
 * write-pointer state for the hardware edge-timestamp capture unit.
 */

`default_nettype none

module trace_unit_reg (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        trace_arm_i,
    input  wire [7:0]  base_word_addr_i,

    input  wire        push_en_i,
    input  wire [15:0] push_word_i,
    input  wire        pop_en_i,
    input  wire        delta_reset_i,
    input  wire [7:0]  cur_pins_i,

    output reg  [7:0]  prev_pins_q,
    output reg  [7:0]  delta_cnt_q,
    output reg  [7:0]  wr_offset_q,
    output reg  [2:0]  fifo_count_q,
    output wire [15:0] fifo_head_o
);

    reg [15:0] fifo_mem [0:3];
    reg [1:0]  wr_ptr_q;
    reg [1:0]  rd_ptr_q;
    reg        arm_prev_q;

    assign fifo_head_o = fifo_mem[rd_ptr_q];

    wire do_pop  = pop_en_i  && (fifo_count_q != 3'd0);
    wire do_push = push_en_i && ((fifo_count_q != 3'd4) || do_pop);

    always @(posedge clk) begin
        if (!rst_n) begin
            fifo_mem[0]  <= 16'd0;
            fifo_mem[1]  <= 16'd0;
            fifo_mem[2]  <= 16'd0;
            fifo_mem[3]  <= 16'd0;
            wr_ptr_q     <= 2'd0;
            rd_ptr_q     <= 2'd0;
            fifo_count_q <= 3'd0;
            prev_pins_q  <= 8'd0;
            delta_cnt_q  <= 8'd0;
            wr_offset_q  <= 8'd0;
            arm_prev_q   <= 1'b0;
        end else begin
            arm_prev_q <= trace_arm_i;

            // Reset offset on fresh arm rising edge
            if (trace_arm_i && !arm_prev_q) begin
                wr_offset_q <= 8'd0;
                delta_cnt_q <= 8'd0;
                prev_pins_q <= cur_pins_i;
            end else begin
                if (trace_arm_i) begin
                    prev_pins_q <= cur_pins_i;
                    if (delta_reset_i) begin
                        delta_cnt_q <= 8'd0;
                    end else if (delta_cnt_q != 8'hFF) begin
                        delta_cnt_q <= delta_cnt_q + 8'd1;
                    end
                end
                if (do_pop) begin
                    wr_offset_q <= wr_offset_q + 8'd1;
                end
            end

            if (do_push) begin
                fifo_mem[wr_ptr_q] <= push_word_i;
                wr_ptr_q <= wr_ptr_q + 2'd1;
            end
            if (do_pop) begin
                rd_ptr_q <= rd_ptr_q + 2'd1;
            end
            case ({do_push, do_pop})
                2'b10:   fifo_count_q <= fifo_count_q + 3'd1;
                2'b01:   fifo_count_q <= fifo_count_q - 3'd1;
                default: fifo_count_q <= fifo_count_q;
            endcase
        end
    end

    wire _unused = &{base_word_addr_i, 1'b0};

endmodule

`default_nettype wire
