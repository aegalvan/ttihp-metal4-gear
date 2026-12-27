/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * zybo_z7_reg.v — Synchronizer flops for Zybo Z7-10 pushbuttons, 60 MHz LED
 * heartbeat counter, and Host SPI activity pulse stretcher.
 */

`default_nettype none

module zybo_z7_reg (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [3:0]  btn_i,
    input  wire        spi_cs_n_i,

    output reg  [3:0]  btn_sync2_q,
    output wire        hb_led_o,
    output reg  [19:0] spi_act_cnt_q
);

    reg [3:0]  btn_sync1_q;
    reg [25:0] hb_cnt_q;

    assign hb_led_o = hb_cnt_q[25];

    always @(posedge clk) begin
        if (!rst_n) begin
            btn_sync1_q   <= 4'd0;
            btn_sync2_q   <= 4'd0;
            hb_cnt_q      <= 26'd0;
            spi_act_cnt_q <= 20'd0;
        end else begin
            btn_sync1_q <= btn_i;
            btn_sync2_q <= btn_sync1_q;
            hb_cnt_q    <= hb_cnt_q + 26'd1;

            if (!spi_cs_n_i) begin
                spi_act_cnt_q <= 20'hFFFFF;
            end else if (spi_act_cnt_q != 20'd0) begin
                spi_act_cnt_q <= spi_act_cnt_q - 20'd1;
            end
        end
    end

endmodule

`default_nettype wire
