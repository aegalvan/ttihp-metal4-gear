/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * pmem_arbiter_ctrl.v — Deterministic 4-port round-robin priority selector
 * across Port 0 (PE0), Port 1 (PE1), Port 2 (Trace Unit), and Port 3 (Host SPI).
 */

`default_nettype none

module pmem_arbiter_ctrl (
    input  wire [1:0]  rr_ptr_i,
    input  wire [3:0]  req_i,
    input  wire [3:0]  wen_i,
    input  wire [35:0] addr_i,
    input  wire [63:0] din_i,
    input  wire [63:0] bm_i,

    output reg         grant_valid_o,
    output reg  [1:0]  grant_port_o,
    output reg  [3:0]  gnt_o,
    output reg         grant_wen_o,
    output reg  [8:0]  grant_addr_o,
    output reg  [15:0] grant_din_o,
    output reg  [15:0] grant_bm_o
);

    integer k;
    reg [1:0] cand;
    reg       found;

    always @(*) begin
        grant_valid_o = 1'b0;
        grant_port_o  = 2'd0;
        gnt_o         = 4'b0000;
        grant_wen_o   = 1'b0;
        grant_addr_o  = 9'd0;
        grant_din_o   = 16'd0;
        grant_bm_o    = 16'd0;
        found         = 1'b0;

        // Scan 4 slots starting from rr_ptr_i; first active requester wins.
        // Because rr_ptr_q advances to (winner + 1), max wait is strictly <= 4 cycles.
        for (k = 0; k < 4; k = k + 1) begin
            cand = rr_ptr_i + k[1:0];
            if (!found && req_i[cand]) begin
                found         = 1'b1;
                grant_valid_o = 1'b1;
                grant_port_o  = cand;
                gnt_o         = (4'b0001 << cand);
                grant_wen_o   = wen_i[cand];
                grant_addr_o  = addr_i[cand*9  +: 9];
                grant_din_o   = din_i[cand*16  +: 16];
                grant_bm_o    = bm_i[cand*16   +: 16];
            end
        end
    end

endmodule

`default_nettype wire
