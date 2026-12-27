/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * pmem_arbiter_reg.v — Registered SRAM outputs, round-robin pointer, and
 * 2-cycle read-return pipeline for the shared 512x16 PMEM (pmem_lo + pmem_hi).
 */

`default_nettype none

module pmem_arbiter_reg (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        grant_valid_i,
    input  wire [1:0]  grant_port_i,
    input  wire        grant_wen_i,
    input  wire [8:0]  grant_addr_i,
    input  wire [15:0] grant_din_i,
    input  wire [15:0] grant_bm_i,

    input  wire [15:0] pmem_lo_dout_i,
    input  wire [15:0] pmem_hi_dout_i,

    output reg  [1:0]  rr_ptr_q,

    // Registered inputs directly driving pmem_lo and pmem_hi SRAM macros
    output reg         pmem_lo_men_q,
    output reg         pmem_hi_men_q,
    output reg         pmem_wen_q,
    output reg         pmem_ren_q,
    output reg  [7:0]  pmem_addr_q,
    output reg  [15:0] pmem_din_q,
    output reg  [15:0] pmem_bm_q,

    // Read-return interface to all 4 requesters
    output reg  [3:0]  rvalid_o,
    output wire [15:0] rdata_o
);

    // Track 2-cycle registered SRAM read pipeline:
    //   Cycle G:   grant_valid_i && !grant_wen_i -> latch MEN=1, REN=1, pipe[0]=1
    //   Cycle G+1: SRAM samples A_ADDR, pipe[1]=1
    //   Cycle G+2: SRAM A_DOUT valid -> rvalid_o[port] pulses
    reg [1:0] rd_pipe_q;
    reg [1:0] rd_port_s1_q;
    reg [1:0] rd_port_s2_q;
    reg       rd_bank_s1_q;
    reg       rd_bank_s2_q;

    assign rdata_o = rd_bank_s2_q ? pmem_hi_dout_i : pmem_lo_dout_i;

    always @(*) begin
        rvalid_o = 4'b0000;
        if (rd_pipe_q[1]) begin
            rvalid_o = (4'b0001 << rd_port_s2_q);
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            rr_ptr_q      <= 2'd0;
            pmem_lo_men_q <= 1'b0;
            pmem_hi_men_q <= 1'b0;
            pmem_wen_q    <= 1'b0;
            pmem_ren_q    <= 1'b0;
            pmem_addr_q   <= 8'd0;
            pmem_din_q    <= 16'd0;
            pmem_bm_q     <= 16'd0;
            rd_pipe_q     <= 2'b00;
            rd_port_s1_q  <= 2'd0;
            rd_port_s2_q  <= 2'd0;
            rd_bank_s1_q  <= 1'b0;
            rd_bank_s2_q  <= 1'b0;
        end else begin
            rd_pipe_q    <= {rd_pipe_q[0], 1'b0};
            rd_port_s2_q <= rd_port_s1_q;
            rd_bank_s2_q <= rd_bank_s1_q;

            if (grant_valid_i) begin
                // Rotate priority strictly past the winning port (bounded <= 4 cycles)
                rr_ptr_q      <= grant_port_i + 2'd1;
                pmem_lo_men_q <= !grant_addr_i[8];
                pmem_hi_men_q <= grant_addr_i[8];
                pmem_wen_q    <= grant_wen_i;
                pmem_ren_q    <= !grant_wen_i;
                pmem_addr_q   <= grant_addr_i[7:0];
                pmem_din_q    <= grant_din_i;
                pmem_bm_q     <= grant_bm_i;
                if (!grant_wen_i) begin
                    rd_pipe_q[0] <= 1'b1;
                    rd_port_s1_q <= grant_port_i;
                    rd_bank_s1_q <= grant_addr_i[8];
                end
            end else begin
                pmem_lo_men_q <= 1'b0;
                pmem_hi_men_q <= 1'b0;
                pmem_wen_q    <= 1'b0;
                pmem_ren_q    <= 1'b0;
            end
        end
    end

endmodule

`default_nettype wire
