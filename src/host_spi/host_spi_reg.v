/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * host_spi_reg.v — Synchronizer, control registers, and shift/readback storage
 * for the 2-FF synchronized Host SPI Mode-0 slave interface.
 */

`default_nettype none

module host_spi_reg (
    input  wire        clk,
    input  wire        rst_n,

    // Raw async SPI pins from pad ring (ui_in[2:0])
    input  wire        spi_sck_i,
    input  wire        spi_cs_n_i,
    input  wire        spi_mosi_i,

    // Next-state control inputs from host_spi_ctrl
    input  wire [5:0]  next_bit_cnt_i,
    input  wire        bit_cnt_en_i,
    input  wire        cmd_load_i,
    input  wire        ctrl_load_i,
    input  wire        addr_load_i,
    input  wire        wdata_load_i,
    input  wire [7:0]  next_cmd_i,
    input  wire [7:0]  next_ctrl_i,
    input  wire [7:0]  next_addr_i,
    input  wire [14:0] next_wdata_i,

    input  wire        tx_load_en_i,
    input  wire        tx_shift_en_i,
    input  wire [15:0] tx_load_data_i,

    input  wire        ctrl_wr_en_i,
    input  wire [15:0] ctrl_wr_data_i,
    input  wire        pe0_irq_pulse_i,
    input  wire        pe1_irq_pulse_i,
    input  wire        pe0_irq_clear_i,
    input  wire        pe1_irq_clear_i,

    // Synchronized SPI signals & registers
    output wire        csn_active_o,
    output wire        sck_rise_o,
    output wire        sck_fall_o,
    output wire        mosi_bit_o,
    output wire        miso_bit_o,

    output reg  [5:0]  bit_cnt_q,
    output reg  [7:0]  cmd_q,
    output reg  [7:0]  ctrl_q,
    output reg  [7:0]  addr_q,
    output reg  [14:0] wdata_q,
    output reg  [15:0] tx_shift_q,

    // System control outputs to PEs / Trace / IRQ
    output reg  [1:0]  pe_run_en_q,
    output reg  [1:0]  pe_step_pulse_q,
    output reg  [1:0]  pe_soft_rst_q,
    output reg         trace_arm_q,
    output reg         host_irq_q
);

    // 2-FF synchronizers + edge-detect stage for SCK; 2-FF for CS_N and MOSI.
    // Prevents metastability when Host SPI runs asynchronously up to f_clk / 6.
    reg [2:0] sck_sync_q;
    reg [1:0] csn_sync_q;
    reg [1:0] mosi_sync_q;

    assign csn_active_o = !csn_sync_q[1];
    assign sck_rise_o   = csn_active_o && (sck_sync_q[2:1] == 2'b01);
    assign sck_fall_o   = csn_active_o && (sck_sync_q[2:1] == 2'b10);
    assign mosi_bit_o   = mosi_sync_q[1];
    assign miso_bit_o   = csn_active_o ? tx_shift_q[15] : 1'b0;

    always @(posedge clk) begin
        if (!rst_n) begin
            sck_sync_q      <= 3'b000;
            csn_sync_q      <= 2'b11;
            mosi_sync_q     <= 2'b00;
            bit_cnt_q       <= 6'd0;
            cmd_q           <= 8'd0;
            ctrl_q          <= 8'd0;
            addr_q          <= 8'd0;
            wdata_q         <= 15'd0;
            tx_shift_q      <= 16'd0;
            pe_run_en_q     <= 2'b00;
            pe_step_pulse_q <= 2'b00;
            pe_soft_rst_q   <= 2'b00;
            trace_arm_q     <= 1'b0;
            host_irq_q      <= 1'b0;
        end else begin
            sck_sync_q  <= {sck_sync_q[1:0], spi_sck_i};
            csn_sync_q  <= {csn_sync_q[0],   spi_cs_n_i};
            mosi_sync_q <= {mosi_sync_q[0],  spi_mosi_i};

            // Single-cycle pulse outputs clear automatically
            pe_step_pulse_q <= 2'b00;
            pe_soft_rst_q   <= 2'b00;

            if (!csn_active_o) begin
                bit_cnt_q <= 6'd0;
            end else if (bit_cnt_en_i) begin
                bit_cnt_q <= next_bit_cnt_i;
            end

            if (cmd_load_i) begin
                cmd_q <= next_cmd_i;
            end
            if (ctrl_load_i) begin
                ctrl_q <= next_ctrl_i;
            end
            if (addr_load_i) begin
                addr_q <= next_addr_i;
            end
            if (wdata_load_i) begin
                wdata_q <= next_wdata_i;
            end

            if (tx_load_en_i) begin
                tx_shift_q <= tx_load_data_i;
            end else if (tx_shift_en_i) begin
                tx_shift_q <= {tx_shift_q[14:0], 1'b0};
            end

            // Host control register write (CMD_CTRL_WR = 0x05):
            // [1:0]=pe_run_en, [3:2]=step_pulse, [5:4]=soft_rst, [6]=irq_set, [7]=irq_clr, [8]=trace_arm
            if (ctrl_wr_en_i) begin
                pe_run_en_q     <= ctrl_wr_data_i[1:0];
                pe_step_pulse_q <= ctrl_wr_data_i[3:2];
                pe_soft_rst_q   <= ctrl_wr_data_i[5:4];
                trace_arm_q     <= ctrl_wr_data_i[8];
                if (ctrl_wr_data_i[7]) begin
                    host_irq_q <= 1'b0;
                end else if (ctrl_wr_data_i[6]) begin
                    host_irq_q <= 1'b1;
                end
            end else begin
                if (pe0_irq_pulse_i || pe1_irq_pulse_i) begin
                    host_irq_q <= 1'b1;
                end else if (pe0_irq_clear_i || pe1_irq_clear_i) begin
                    host_irq_q <= 1'b0;
                end
            end
        end
    end

    wire _unused = &{ctrl_wr_data_i[15:9], 1'b0};

endmodule

`default_nettype wire
