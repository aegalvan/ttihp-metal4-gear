/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * zybo_z7_top_level.v — Lint-clean Verilog-2005 HIL subsystem top level for the
 * Digilent Zybo Z7-10. Wraps tt_um_metal4_gear (with SYNTH_FPGA BRAM macros) and
 * exposes clean I/O/OE buses for zybo_z7_board_top.v.
 */

`default_nettype none

module zybo_z7_top_level (
    input  wire       clk_60m_i,
    input  wire       rst_n_i,

    input  wire [15:0] emio_gpio_o_i,
    output wire [15:0] emio_gpio_i_o,

    input  wire [3:0] btn_i,
    output wire [3:0] led_o,

    input  wire [7:0] jc_in_i,
    output wire [7:0] jc_out_o,
    output wire [7:0] jc_oe_o,
    output wire [7:0] jd_out_o,
    input  wire [4:0] je_in_i,
    output wire [2:0] je_spi_probe_o
);

    wire [3:0]  btn_sync2;
    wire        hb_led;
    wire [19:0] spi_act_cnt;
    wire        spi_cs_n;

    wire        asic_rst_n;
    wire        asic_ena;
    wire [7:0]  asic_ui_in;
    wire [7:0]  asic_uo_out;
    wire [7:0]  asic_uio_in;
    wire [7:0]  asic_uio_out;
    wire [7:0]  asic_uio_oe;

    zybo_z7_reg u_reg (
        .clk           (clk_60m_i),
        .rst_n         (rst_n_i),
        .btn_i         (btn_i),
        .spi_cs_n_i    (spi_cs_n),
        .btn_sync2_q   (btn_sync2),
        .hb_led_o      (hb_led),
        .spi_act_cnt_q (spi_act_cnt)
    );

    zybo_z7_ctrl u_ctrl (
        .rst_n_i        (rst_n_i),
        .emio_gpio_o_i  (emio_gpio_o_i),
        .emio_gpio_i_o  (emio_gpio_i_o),
        .btn_sync2_i    (btn_sync2),
        .hb_led_i       (hb_led),
        .spi_act_cnt_i  (spi_act_cnt),
        .led_o          (led_o),
        .jc_in_i        (jc_in_i),
        .jc_out_o       (jc_out_o),
        .jc_oe_o        (jc_oe_o),
        .jd_out_o       (jd_out_o),
        .je_in_i        (je_in_i),
        .je_spi_probe_o (je_spi_probe_o),
        .asic_rst_n_o   (asic_rst_n),
        .asic_ena_o     (asic_ena),
        .asic_ui_in_o   (asic_ui_in),
        .asic_uo_out_i  (asic_uo_out),
        .asic_uio_in_o  (asic_uio_in),
        .asic_uio_out_i (asic_uio_out),
        .asic_uio_oe_i  (asic_uio_oe),
        .spi_cs_n_o     (spi_cs_n)
    );

    tt_um_metal4_gear u_metal4_gear_asic (
        .ui_in   (asic_ui_in),
        .uo_out  (asic_uo_out),
        .uio_in  (asic_uio_in),
        .uio_out (asic_uio_out),
        .uio_oe  (asic_uio_oe),
        .ena     (asic_ena),
        .clk     (clk_60m_i),
        .rst_n   (asic_rst_n)
    );

endmodule

`default_nettype wire
