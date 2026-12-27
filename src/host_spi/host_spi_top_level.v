/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * host_spi_top_level.v — Top-level integration for WireForge Host SPI slave.
 */

`default_nettype none

module host_spi_top_level (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        spi_sck_i,
    input  wire        spi_cs_n_i,
    input  wire        spi_mosi_i,
    output wire        spi_miso_o,
    output wire        host_irq_o,

    output wire        imem0_host_req_o,
    output wire        imem0_host_wen_o,
    output wire [7:0]  imem0_host_addr_o,
    output wire [15:0] imem0_host_din_o,
    output wire [15:0] imem0_host_bm_o,
    input  wire [15:0] imem0_dout_i,

    output wire        imem1_host_req_o,
    output wire        imem1_host_wen_o,
    output wire [7:0]  imem1_host_addr_o,
    output wire [15:0] imem1_host_din_o,
    output wire [15:0] imem1_host_bm_o,
    input  wire [15:0] imem1_dout_i,

    output wire        pmem_host_req_o,
    output wire        pmem_host_wen_o,
    output wire [8:0]  pmem_host_addr_o,
    output wire [15:0] pmem_host_din_o,
    output wire [15:0] pmem_host_bm_o,
    input  wire        pmem_host_gnt_i,
    input  wire        pmem_host_rvalid_i,
    input  wire [15:0] pmem_host_rdata_i,

    output wire [1:0]  pe_run_en_o,
    output wire [1:0]  pe_step_pulse_o,
    output wire [1:0]  pe_soft_rst_o,
    output wire        trace_arm_o,

    input  wire        pe0_irq_pulse_i,
    input  wire        pe1_irq_pulse_i,
    input  wire        pe0_irq_clear_i,
    input  wire        pe1_irq_clear_i,

    output wire [7:0]  dbg_sel_o,
    input  wire [15:0] debug_mux_data_i
);

    wire        csn_active;
    wire        sck_rise;
    wire        sck_fall;
    wire        mosi_bit;
    wire [5:0]  bit_cnt_q;
    wire [7:0]  cmd_q;
    wire [7:0]  ctrl_q;
    wire [7:0]  addr_q;
    wire [14:0] wdata_q;
    wire [15:0] tx_shift_q;

    wire [5:0]  next_bit_cnt;
    wire        bit_cnt_en;
    wire        cmd_load;
    wire        ctrl_load;
    wire        addr_load;
    wire        wdata_load;
    wire [7:0]  next_cmd;
    wire [7:0]  next_ctrl;
    wire [7:0]  next_addr;
    wire [14:0] next_wdata;
    wire        tx_load_en;
    wire        tx_shift_en;
    wire [15:0] tx_load_data;
    wire        ctrl_wr_en;
    wire [15:0] ctrl_wr_data;

    assign dbg_sel_o = next_addr;

    host_spi_reg u_reg (
        .clk             (clk),
        .rst_n           (rst_n),
        .spi_sck_i       (spi_sck_i),
        .spi_cs_n_i      (spi_cs_n_i),
        .spi_mosi_i      (spi_mosi_i),
        .next_bit_cnt_i  (next_bit_cnt),
        .bit_cnt_en_i    (bit_cnt_en),
        .cmd_load_i      (cmd_load),
        .ctrl_load_i     (ctrl_load),
        .addr_load_i     (addr_load),
        .wdata_load_i    (wdata_load),
        .next_cmd_i      (next_cmd),
        .next_ctrl_i     (next_ctrl),
        .next_addr_i     (next_addr),
        .next_wdata_i    (next_wdata),
        .tx_load_en_i    (tx_load_en),
        .tx_shift_en_i   (tx_shift_en),
        .tx_load_data_i  (tx_load_data),
        .ctrl_wr_en_i    (ctrl_wr_en),
        .ctrl_wr_data_i  (ctrl_wr_data),
        .pe0_irq_pulse_i (pe0_irq_pulse_i),
        .pe1_irq_pulse_i (pe1_irq_pulse_i),
        .pe0_irq_clear_i (pe0_irq_clear_i),
        .pe1_irq_clear_i (pe1_irq_clear_i),
        .csn_active_o    (csn_active),
        .sck_rise_o      (sck_rise),
        .sck_fall_o      (sck_fall),
        .mosi_bit_o      (mosi_bit),
        .miso_bit_o      (spi_miso_o),
        .bit_cnt_q       (bit_cnt_q),
        .cmd_q           (cmd_q),
        .ctrl_q          (ctrl_q),
        .addr_q          (addr_q),
        .wdata_q         (wdata_q),
        .tx_shift_q      (tx_shift_q),
        .pe_run_en_q     (pe_run_en_o),
        .pe_step_pulse_q (pe_step_pulse_o),
        .pe_soft_rst_q   (pe_soft_rst_o),
        .trace_arm_q     (trace_arm_o),
        .host_irq_q      (host_irq_o)
    );

    host_spi_ctrl u_ctrl (
        .clk               (clk),
        .rst_n             (rst_n),
        .csn_active_i      (csn_active),
        .sck_rise_i        (sck_rise),
        .sck_fall_i        (sck_fall),
        .mosi_bit_i        (mosi_bit),
        .bit_cnt_i         (bit_cnt_q),
        .cmd_i             (cmd_q),
        .ctrl_i            (ctrl_q),
        .addr_i            (addr_q),
        .wdata_i           (wdata_q),
        .next_bit_cnt_o    (next_bit_cnt),
        .bit_cnt_en_o      (bit_cnt_en),
        .cmd_load_o        (cmd_load),
        .ctrl_load_o       (ctrl_load),
        .addr_load_o       (addr_load),
        .wdata_load_o      (wdata_load),
        .next_cmd_o        (next_cmd),
        .next_ctrl_o       (next_ctrl),
        .next_addr_o       (next_addr),
        .next_wdata_o      (next_wdata),
        .tx_load_en_o      (tx_load_en),
        .tx_shift_en_o     (tx_shift_en),
        .tx_load_data_o    (tx_load_data),
        .ctrl_wr_en_o      (ctrl_wr_en),
        .ctrl_wr_data_o    (ctrl_wr_data),
        .imem0_host_req_o  (imem0_host_req_o),
        .imem0_host_wen_o  (imem0_host_wen_o),
        .imem0_host_addr_o (imem0_host_addr_o),
        .imem0_host_din_o  (imem0_host_din_o),
        .imem0_host_bm_o   (imem0_host_bm_o),
        .imem0_dout_i      (imem0_dout_i),
        .imem1_host_req_o  (imem1_host_req_o),
        .imem1_host_wen_o  (imem1_host_wen_o),
        .imem1_host_addr_o (imem1_host_addr_o),
        .imem1_host_din_o  (imem1_host_din_o),
        .imem1_host_bm_o   (imem1_host_bm_o),
        .imem1_dout_i      (imem1_dout_i),
        .pmem_host_req_o   (pmem_host_req_o),
        .pmem_host_wen_o   (pmem_host_wen_o),
        .pmem_host_addr_o  (pmem_host_addr_o),
        .pmem_host_din_o   (pmem_host_din_o),
        .pmem_host_bm_o    (pmem_host_bm_o),
        .pmem_host_gnt_i   (pmem_host_gnt_i),
        .pmem_host_rvalid_i(pmem_host_rvalid_i),
        .pmem_host_rdata_i (pmem_host_rdata_i),
        .debug_mux_data_i  (debug_mux_data_i)
    );

    wire _unused = &{tx_shift_q, 1'b0};

endmodule

`default_nettype wire
