/*
 * Copyright (c) 2026 WireForge Contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * WireForge Phase 1 Top-Level Shell (Gate 1A: 4x IHP SRAM Integration)
 *
 * Instantiates 4x RM_IHPSG13_1P_256x16_c2_bm_bist macros directly at top level
 * (imem0, imem1, pmem_lo, pmem_hi) behind a 2-FF synchronized Host SPI bridge
 * so Gate 1A LibreLane hardening, PDN stripe extension, LVS, IR drop, and
 * cocotb RTL/GLS verification exercise every SRAM bank before Phase 2 RTL.
 *
 * Host SPI 6-Byte (48-bit, Mode 0, MSB-first) Frame (f_SCK <= f_clk / 6):
 *   Byte 0: cmd   (8'h01 = Read ID 0x5746, 8'h02 = Write16, 8'h03 = Read16,
 *                  8'h04 = Write Masked, 8'h05 = Set IRQ)
 *   Byte 1: ctrl  ([7:6] = bank 0..3, [1] = bm_hi, [0] = bm_lo or irq_val)
 *   Byte 2: addr  ([7:0] SRAM word address)
 *   Byte 3: turn  (dummy turnaround byte for deterministic SRAM read)
 *   Byte 4: data_hi (MOSI write data[15:8] / MISO read data[15:8])
 *   Byte 5: data_lo (MOSI write data[7:0]  / MISO read data[7:0])
 */

`default_nettype none

module tt_um_wireforge (
    input  wire [7:0] ui_in,    // Dedicated inputs: [0]=SCK, [1]=CS_N, [2]=MOSI, [7:3]=I[4:0]
    output wire [7:0] uo_out,   // Dedicated outputs: [0]=MISO, [1]=IRQ, [7:2]=O[5:0]
    input  wire [7:0] uio_in,   // Bidirectional inputs: P[7:0]
    output wire [7:0] uio_out,  // Bidirectional outputs: P[7:0]
    output wire [7:0] uio_oe,   // Bidirectional enables (0=input, 1=output)
    input  wire       ena,      // Always 1 when powered
    input  wire       clk,      // System clock (60 MHz target)
    input  wire       rst_n     // Active-low synchronous reset
);

    // -------------------------------------------------------------------------
    // Host SPI 2-FF Synchronizers + Edge Detection
    // -------------------------------------------------------------------------
    reg [2:0] sck_sync;
    reg [1:0] csn_sync;
    reg [1:0] mosi_sync;

    always @(posedge clk) begin
        if (!rst_n) begin
            sck_sync  <= 3'b000;
            csn_sync  <= 2'b11;
            mosi_sync <= 2'b00;
        end else begin
            sck_sync  <= {sck_sync[1:0], ui_in[0]};
            csn_sync  <= {csn_sync[0],   ui_in[1]};
            mosi_sync <= {mosi_sync[0],  ui_in[2]};
        end
    end

    wire csn_active = !csn_sync[1];
    wire sck_rise   = csn_active && (sck_sync[2:1] == 2'b01);
    wire sck_fall   = csn_active && (sck_sync[2:1] == 2'b10);
    wire mosi_bit   = mosi_sync[1];

    // -------------------------------------------------------------------------
    // Host SPI Shift / Command FSM
    // -------------------------------------------------------------------------
    localparam [7:0] CMD_READ_ID   = 8'h01;
    localparam [7:0] CMD_WRITE_16  = 8'h02;
    localparam [7:0] CMD_READ_16   = 8'h03;
    localparam [7:0] CMD_WRITE_BM  = 8'h04;
    localparam [7:0] CMD_SET_IRQ   = 8'h05;

    localparam [15:0] CHIP_ID      = 16'h5746; // "WF"

    reg [5:0]  bit_cnt;
    reg [7:0]  cmd_reg;
    reg [7:0]  ctrl_reg;
    reg [7:0]  addr_reg;
    reg [14:0] wdata_reg;
    reg [15:0] tx_shift;
    reg        host_irq_q;

    // Registered SRAM interface signals (every SRAM input driven directly by FFs)
    reg [3:0]  sram_men_q;
    reg        sram_wen_q;
    reg        sram_ren_q;
    reg [7:0]  sram_addr_q;
    reg [15:0] sram_din_q;
    reg [15:0] sram_bm_q;

    // Read pipeline tracking: req_q -> sram samples -> dout valid
    reg [1:0]  rd_pipe_q;
    reg [1:0]  rd_bank_q;

    wire [15:0] imem0_dout;
    wire [15:0] imem1_dout;
    wire [15:0] pmem_lo_dout;
    wire [15:0] pmem_hi_dout;

    reg [15:0] selected_dout;
    always @(*) begin
        case (rd_bank_q)
            2'd0:    selected_dout = imem0_dout;
            2'd1:    selected_dout = imem1_dout;
            2'd2:    selected_dout = pmem_lo_dout;
            default: selected_dout = pmem_hi_dout;
        endcase
    end

    wire [15:0] next_wdata = {wdata_reg, mosi_bit};
    wire [7:0]  next_addr  = {addr_reg[6:0],  mosi_bit};

    always @(posedge clk) begin
        if (!rst_n) begin
            bit_cnt     <= 6'd0;
            cmd_reg     <= 8'd0;
            ctrl_reg    <= 8'd0;
            addr_reg    <= 8'd0;
            wdata_reg   <= 15'd0;
            tx_shift    <= 16'd0;
            host_irq_q  <= 1'b0;
            sram_men_q  <= 4'b0000;
            sram_wen_q  <= 1'b0;
            sram_ren_q  <= 1'b0;
            sram_addr_q <= 8'd0;
            sram_din_q  <= 16'd0;
            sram_bm_q   <= 16'd0;
            rd_pipe_q   <= 2'b00;
            rd_bank_q   <= 2'd0;
        end else begin
            // Default: single-cycle SRAM command pulses
            sram_men_q <= 4'b0000;
            sram_wen_q <= 1'b0;
            sram_ren_q <= 1'b0;

            // Advance 2-cycle SRAM read pipeline
            rd_pipe_q <= {rd_pipe_q[0], 1'b0};
            if (rd_pipe_q[1]) begin
                tx_shift <= selected_dout;
            end

            if (!csn_active) begin
                bit_cnt <= 6'd0;
            end else begin
                if (sck_rise) begin
                    if (bit_cnt < 6'd8) begin
                        cmd_reg <= {cmd_reg[6:0], mosi_bit};
                    end else if (bit_cnt < 6'd16) begin
                        ctrl_reg <= {ctrl_reg[6:0], mosi_bit};
                        if ((bit_cnt == 6'd15) && (cmd_reg == CMD_READ_ID)) begin
                            tx_shift <= CHIP_ID;
                        end
                    end else if (bit_cnt < 6'd24) begin
                        addr_reg <= next_addr;
                        if ((bit_cnt == 6'd23) && (cmd_reg == CMD_READ_16)) begin
                            sram_men_q  <= (4'b0001 << ctrl_reg[7:6]);
                            sram_wen_q  <= 1'b0;
                            sram_ren_q  <= 1'b1;
                            sram_addr_q <= next_addr;
                            sram_bm_q   <= 16'hFFFF;
                            rd_bank_q   <= ctrl_reg[7:6];
                            rd_pipe_q   <= 2'b01;
                        end
                    end else if (bit_cnt >= 6'd32 && bit_cnt < 6'd48) begin
                        wdata_reg <= next_wdata[14:0];
                        if (bit_cnt == 6'd47) begin
                            if (cmd_reg == CMD_WRITE_16 || cmd_reg == CMD_WRITE_BM) begin
                                sram_men_q  <= (4'b0001 << ctrl_reg[7:6]);
                                sram_wen_q  <= 1'b1;
                                sram_ren_q  <= 1'b0;
                                sram_addr_q <= addr_reg;
                                sram_din_q  <= next_wdata;
                                if (cmd_reg == CMD_WRITE_16) begin
                                    sram_bm_q <= 16'hFFFF;
                                end else begin
                                    sram_bm_q <= {
                                        {8{ctrl_reg[1]}},
                                        {8{ctrl_reg[0]}}
                                    };
                                end
                            end else if (cmd_reg == CMD_SET_IRQ) begin
                                host_irq_q <= next_wdata[0];
                            end
                        end
                    end

                    if (bit_cnt != 6'd47) begin
                        bit_cnt <= bit_cnt + 6'd1;
                    end else begin
                        bit_cnt <= 6'd0;
                    end
                end else if (sck_fall) begin
                    // Shift out MISO MSB-first during Bytes 4 and 5 (bits 32..47)
                    if (bit_cnt >= 6'd33 && bit_cnt <= 6'd47) begin
                        tx_shift <= {tx_shift[14:0], 1'b0};
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4x Hard IHP SRAM Macros (instantiated at top level to match config.json)
    // -------------------------------------------------------------------------
`ifndef SYNTH_FPGA
    RM_IHPSG13_1P_256x16_c2_bm_bist imem0 (
        .A_CLK      (clk),
        .A_MEN      (sram_men_q[0]),
        .A_WEN      (sram_wen_q),
        .A_REN      (sram_ren_q),
        .A_ADDR     (sram_addr_q),
        .A_DIN      (sram_din_q),
        .A_DLY      (1'b1),
        .A_DOUT     (imem0_dout),
        .A_BM       (sram_bm_q),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (16'd0),
        .A_BIST_BM  (16'd0)
    );

    RM_IHPSG13_1P_256x16_c2_bm_bist imem1 (
        .A_CLK      (clk),
        .A_MEN      (sram_men_q[1]),
        .A_WEN      (sram_wen_q),
        .A_REN      (sram_ren_q),
        .A_ADDR     (sram_addr_q),
        .A_DIN      (sram_din_q),
        .A_DLY      (1'b1),
        .A_DOUT     (imem1_dout),
        .A_BM       (sram_bm_q),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (16'd0),
        .A_BIST_BM  (16'd0)
    );

    RM_IHPSG13_1P_256x16_c2_bm_bist pmem_lo (
        .A_CLK      (clk),
        .A_MEN      (sram_men_q[2]),
        .A_WEN      (sram_wen_q),
        .A_REN      (sram_ren_q),
        .A_ADDR     (sram_addr_q),
        .A_DIN      (sram_din_q),
        .A_DLY      (1'b1),
        .A_DOUT     (pmem_lo_dout),
        .A_BM       (sram_bm_q),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (16'd0),
        .A_BIST_BM  (16'd0)
    );

    RM_IHPSG13_1P_256x16_c2_bm_bist pmem_hi (
        .A_CLK      (clk),
        .A_MEN      (sram_men_q[3]),
        .A_WEN      (sram_wen_q),
        .A_REN      (sram_ren_q),
        .A_ADDR     (sram_addr_q),
        .A_DIN      (sram_din_q),
        .A_DLY      (1'b1),
        .A_DOUT     (pmem_hi_dout),
        .A_BM       (sram_bm_q),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (16'd0),
        .A_BIST_BM  (16'd0)
    );
`else
    wf_bram_256x16 imem0 (
        .A_CLK      (clk),
        .A_MEN      (sram_men_q[0]),
        .A_WEN      (sram_wen_q),
        .A_REN      (sram_ren_q),
        .A_ADDR     (sram_addr_q),
        .A_DIN      (sram_din_q),
        .A_DLY      (1'b1),
        .A_DOUT     (imem0_dout),
        .A_BM       (sram_bm_q),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (16'd0),
        .A_BIST_BM  (16'd0)
    );

    wf_bram_256x16 imem1 (
        .A_CLK      (clk),
        .A_MEN      (sram_men_q[1]),
        .A_WEN      (sram_wen_q),
        .A_REN      (sram_ren_q),
        .A_ADDR     (sram_addr_q),
        .A_DIN      (sram_din_q),
        .A_DLY      (1'b1),
        .A_DOUT     (imem1_dout),
        .A_BM       (sram_bm_q),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (16'd0),
        .A_BIST_BM  (16'd0)
    );

    wf_bram_256x16 pmem_lo (
        .A_CLK      (clk),
        .A_MEN      (sram_men_q[2]),
        .A_WEN      (sram_wen_q),
        .A_REN      (sram_ren_q),
        .A_ADDR     (sram_addr_q),
        .A_DIN      (sram_din_q),
        .A_DLY      (1'b1),
        .A_DOUT     (pmem_lo_dout),
        .A_BM       (sram_bm_q),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (16'd0),
        .A_BIST_BM  (16'd0)
    );

    wf_bram_256x16 pmem_hi (
        .A_CLK      (clk),
        .A_MEN      (sram_men_q[3]),
        .A_WEN      (sram_wen_q),
        .A_REN      (sram_ren_q),
        .A_ADDR     (sram_addr_q),
        .A_DIN      (sram_din_q),
        .A_DLY      (1'b1),
        .A_DOUT     (pmem_hi_dout),
        .A_BM       (sram_bm_q),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (16'd0),
        .A_BIST_BM  (16'd0)
    );
`endif

    // -------------------------------------------------------------------------
    // Pin Assignments (Safe Reset State: all protocol outputs & uio_oe = 0)
    // -------------------------------------------------------------------------
    assign uo_out[0]   = csn_active ? tx_shift[15] : 1'b0;
    assign uo_out[1]   = host_irq_q;
    assign uo_out[7:2] = 6'b000000;
    assign uio_out     = 8'h00;
    assign uio_oe      = 8'h00;

    wire _unused = &{ena, ui_in[7:3], uio_in, 1'b0};

endmodule

`default_nettype wire
