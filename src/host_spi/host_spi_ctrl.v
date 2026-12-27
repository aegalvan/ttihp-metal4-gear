/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * host_spi_ctrl.v — Protocol decoder and IMEM/PMEM/Debug read-write router
 * for the 48-bit (6-byte) Host SPI command frame:
 *   0x01: Read Chip ID (0x5746)
 *   0x02: Write 16-bit SRAM (bank 0=imem0, 1=imem1, 2=pmem_lo, 3=pmem_hi)
 *   0x03: Read  16-bit SRAM (bank 0..3)
 *   0x04: Byte-masked Write SRAM (ctrl[1]=bm_hi, ctrl[0]=bm_lo)
 *   0x05: Control register write (run_en, step, soft_rst, irq, trace_arm)
 *   0x06: Debug register read (addr selects status, PCs, R0..R7, CRC, mailboxes)
 */

`default_nettype none

module host_spi_ctrl (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        csn_active_i,
    input  wire        sck_rise_i,
    input  wire        sck_fall_i,
    input  wire        mosi_bit_i,
    input  wire [5:0]  bit_cnt_i,
    input  wire [7:0]  cmd_i,
    input  wire [7:0]  ctrl_i,
    input  wire [7:0]  addr_i,
    input  wire [14:0] wdata_i,

    // Outputs to host_spi_reg
    output reg  [5:0]  next_bit_cnt_o,
    output reg         bit_cnt_en_o,
    output reg         cmd_load_o,
    output reg         ctrl_load_o,
    output reg         addr_load_o,
    output reg         wdata_load_o,
    output wire [7:0]  next_cmd_o,
    output wire [7:0]  next_ctrl_o,
    output wire [7:0]  next_addr_o,
    output wire [14:0] next_wdata_o,

    output reg         tx_load_en_o,
    output reg         tx_shift_en_o,
    output reg  [15:0] tx_load_data_o,
    output reg         ctrl_wr_en_o,
    output wire [15:0] ctrl_wr_data_o,

    // IMEM0/IMEM1 Host Programming & Readback Ports (active when PE halted)
    output reg         imem0_host_req_o,
    output reg         imem0_host_wen_o,
    output reg  [7:0]  imem0_host_addr_o,
    output reg  [15:0] imem0_host_din_o,
    output reg  [15:0] imem0_host_bm_o,
    input  wire [15:0] imem0_dout_i,

    output reg         imem1_host_req_o,
    output reg         imem1_host_wen_o,
    output reg  [7:0]  imem1_host_addr_o,
    output reg  [15:0] imem1_host_din_o,
    output reg  [15:0] imem1_host_bm_o,
    input  wire [15:0] imem1_dout_i,

    // PMEM Arbiter Port 3 (Host Read/Write over 512x16 PMEM)
    output reg         pmem_host_req_o,
    output reg         pmem_host_wen_o,
    output reg  [8:0]  pmem_host_addr_o,
    output reg  [15:0] pmem_host_din_o,
    output reg  [15:0] pmem_host_bm_o,
    input  wire        pmem_host_gnt_i,
    input  wire        pmem_host_rvalid_i,
    input  wire [15:0] pmem_host_rdata_i,

    // Debug status mux input
    input  wire [15:0] debug_mux_data_i
);

    localparam [7:0] CMD_READ_ID  = 8'h01;
    localparam [7:0] CMD_WRITE_16 = 8'h02;
    localparam [7:0] CMD_READ_16  = 8'h03;
    localparam [7:0] CMD_WRITE_BM = 8'h04;
    localparam [7:0] CMD_CTRL_WR  = 8'h05;
    localparam [7:0] CMD_DBG_RD   = 8'h06;

    localparam [15:0] CHIP_ID = 16'h5746; // "WF"

    assign next_cmd_o     = {cmd_i[6:0],  mosi_bit_i};
    assign next_ctrl_o    = {ctrl_i[6:0], mosi_bit_i};
    assign next_addr_o    = {addr_i[6:0], mosi_bit_i};
    assign next_wdata_o   = {wdata_i[13:0], mosi_bit_i};
    assign ctrl_wr_data_o = {wdata_i, mosi_bit_i};

    wire [15:0] full_wdata = {wdata_i, mosi_bit_i};
    wire [15:0] wr_bm      = (cmd_i == CMD_WRITE_16) ? 16'hFFFF : {{8{ctrl_i[1]}}, {8{ctrl_i[0]}}};

    // Track 2-cycle registered IMEM read return and asynchronous PMEM arbiter wait
    reg [1:0] imem_rd_pipe_q;
    reg       imem_rd_bank_q;
    reg       pmem_rd_wait_q;

    always @(*) begin
        next_bit_cnt_o = (bit_cnt_i != 6'd47) ? (bit_cnt_i + 6'd1) : 6'd0;
        bit_cnt_en_o   = csn_active_i && sck_rise_i;
        cmd_load_o     = csn_active_i && sck_rise_i && (bit_cnt_i < 6'd8);
        ctrl_load_o    = csn_active_i && sck_rise_i && (bit_cnt_i >= 6'd8)  && (bit_cnt_i < 6'd16);
        addr_load_o    = csn_active_i && sck_rise_i && (bit_cnt_i >= 6'd16) && (bit_cnt_i < 6'd24);
        wdata_load_o   = csn_active_i && sck_rise_i && (bit_cnt_i >= 6'd32) && (bit_cnt_i < 6'd48);

        ctrl_wr_en_o   = csn_active_i && sck_rise_i && (bit_cnt_i == 6'd47) && (cmd_i == CMD_CTRL_WR);
        tx_shift_en_o  = csn_active_i && !sck_rise_i && sck_fall_i && (bit_cnt_i >= 6'd33) && (bit_cnt_i <= 6'd47);

        tx_load_en_o   = 1'b0;
        tx_load_data_o = 16'd0;
        if (csn_active_i && sck_rise_i && (bit_cnt_i == 6'd15) && (cmd_i == CMD_READ_ID)) begin
            tx_load_en_o   = 1'b1;
            tx_load_data_o = CHIP_ID;
        end else if (csn_active_i && sck_rise_i && (bit_cnt_i == 6'd23) && (cmd_i == CMD_DBG_RD)) begin
            tx_load_en_o   = 1'b1;
            tx_load_data_o = debug_mux_data_i;
        end else if (imem_rd_pipe_q[1]) begin
            tx_load_en_o   = 1'b1;
            tx_load_data_o = imem_rd_bank_q ? imem1_dout_i : imem0_dout_i;
        end else if (pmem_rd_wait_q && pmem_host_rvalid_i) begin
            tx_load_en_o   = 1'b1;
            tx_load_data_o = pmem_host_rdata_i;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            imem0_host_req_o  <= 1'b0;
            imem0_host_wen_o  <= 1'b0;
            imem0_host_addr_o <= 8'd0;
            imem0_host_din_o  <= 16'd0;
            imem0_host_bm_o   <= 16'd0;
            imem1_host_req_o  <= 1'b0;
            imem1_host_wen_o  <= 1'b0;
            imem1_host_addr_o <= 8'd0;
            imem1_host_din_o  <= 16'd0;
            imem1_host_bm_o   <= 16'd0;
            pmem_host_req_o   <= 1'b0;
            pmem_host_wen_o   <= 1'b0;
            pmem_host_addr_o  <= 9'd0;
            pmem_host_din_o   <= 16'd0;
            pmem_host_bm_o    <= 16'd0;
            imem_rd_pipe_q    <= 2'b00;
            imem_rd_bank_q    <= 1'b0;
            pmem_rd_wait_q    <= 1'b0;
        end else begin
            // Single-cycle IMEM strobe defaults
            imem0_host_req_o <= 1'b0;
            imem0_host_wen_o <= 1'b0;
            imem1_host_req_o <= 1'b0;
            imem1_host_wen_o <= 1'b0;
            imem_rd_pipe_q   <= {imem_rd_pipe_q[0], 1'b0};

            // Clear PMEM request once arbiter grants it; wait for read valid if read
            if (pmem_host_req_o && pmem_host_gnt_i) begin
                pmem_host_req_o <= 1'b0;
            end
            if (pmem_rd_wait_q && pmem_host_rvalid_i) begin
                pmem_rd_wait_q <= 1'b0;
            end

            if (csn_active_i && sck_rise_i) begin
                // End of Byte 2: trigger SRAM read for CMD_READ_16
                if ((bit_cnt_i == 6'd23) && (cmd_i == CMD_READ_16)) begin
                    if (ctrl_i[7:6] == 2'd0) begin
                        imem0_host_req_o  <= 1'b1;
                        imem0_host_wen_o  <= 1'b0;
                        imem0_host_addr_o <= next_addr_o;
                        imem0_host_bm_o   <= 16'hFFFF;
                        imem_rd_bank_q    <= 1'b0;
                        imem_rd_pipe_q    <= 2'b01;
                    end else if (ctrl_i[7:6] == 2'd1) begin
                        imem1_host_req_o  <= 1'b1;
                        imem1_host_wen_o  <= 1'b0;
                        imem1_host_addr_o <= next_addr_o;
                        imem1_host_bm_o   <= 16'hFFFF;
                        imem_rd_bank_q    <= 1'b1;
                        imem_rd_pipe_q    <= 2'b01;
                    end else begin
                        pmem_host_req_o   <= 1'b1;
                        pmem_host_wen_o   <= 1'b0;
                        pmem_host_addr_o  <= {ctrl_i[6], next_addr_o};
                        pmem_host_bm_o    <= 16'hFFFF;
                        pmem_rd_wait_q    <= 1'b1;
                    end
                end

                // End of Byte 5: trigger SRAM write for CMD_WRITE_16 / CMD_WRITE_BM
                if ((bit_cnt_i == 6'd47) && (cmd_i == CMD_WRITE_16 || cmd_i == CMD_WRITE_BM)) begin
                    if (ctrl_i[7:6] == 2'd0) begin
                        imem0_host_req_o  <= 1'b1;
                        imem0_host_wen_o  <= 1'b1;
                        imem0_host_addr_o <= addr_i;
                        imem0_host_din_o  <= full_wdata;
                        imem0_host_bm_o   <= wr_bm;
                    end else if (ctrl_i[7:6] == 2'd1) begin
                        imem1_host_req_o  <= 1'b1;
                        imem1_host_wen_o  <= 1'b1;
                        imem1_host_addr_o <= addr_i;
                        imem1_host_din_o  <= full_wdata;
                        imem1_host_bm_o   <= wr_bm;
                    end else begin
                        pmem_host_req_o   <= 1'b1;
                        pmem_host_wen_o   <= 1'b1;
                        pmem_host_addr_o  <= {ctrl_i[6], addr_i};
                        pmem_host_din_o   <= full_wdata;
                        pmem_host_bm_o    <= wr_bm;
                    end
                end
            end
        end
    end

endmodule

`default_nettype wire
