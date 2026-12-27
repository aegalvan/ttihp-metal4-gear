/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * pmem_arbiter_top_level.v — Shared 1 KB PMEM (pmem_lo + pmem_hi) 4-port arbiter.
 */

`default_nettype none

module pmem_arbiter_top_level (
    input  wire        clk,
    input  wire        rst_n,

    // Flattened 4-port requester buses: [0]=PE0, [1]=PE1, [2]=Trace, [3]=Host
    input  wire [3:0]  req_i,
    input  wire [3:0]  wen_i,
    input  wire [35:0] addr_i,
    input  wire [63:0] din_i,
    input  wire [63:0] bm_i,

    output wire [3:0]  gnt_o,
    output wire [3:0]  rvalid_o,
    output wire [15:0] rdata_o,

    // Registered SRAM macro control lines
    output wire        pmem_lo_men_o,
    output wire        pmem_hi_men_o,
    output wire        pmem_wen_o,
    output wire        pmem_ren_o,
    output wire [7:0]  pmem_addr_o,
    output wire [15:0] pmem_din_o,
    output wire [15:0] pmem_bm_o,
    input  wire [15:0] pmem_lo_dout_i,
    input  wire [15:0] pmem_hi_dout_i
);

    wire [1:0]  rr_ptr_q;
    wire        grant_valid;
    wire [1:0]  grant_port;
    wire        grant_wen;
    wire [8:0]  grant_addr;
    wire [15:0] grant_din;
    wire [15:0] grant_bm;

    pmem_arbiter_ctrl u_ctrl (
        .rr_ptr_i      (rr_ptr_q),
        .req_i         (req_i),
        .wen_i         (wen_i),
        .addr_i        (addr_i),
        .din_i         (din_i),
        .bm_i          (bm_i),
        .grant_valid_o (grant_valid),
        .grant_port_o  (grant_port),
        .gnt_o         (gnt_o),
        .grant_wen_o   (grant_wen),
        .grant_addr_o  (grant_addr),
        .grant_din_o   (grant_din),
        .grant_bm_o    (grant_bm)
    );

    pmem_arbiter_reg u_reg (
        .clk            (clk),
        .rst_n          (rst_n),
        .grant_valid_i  (grant_valid),
        .grant_port_i   (grant_port),
        .grant_wen_i    (grant_wen),
        .grant_addr_i   (grant_addr),
        .grant_din_i    (grant_din),
        .grant_bm_i     (grant_bm),
        .pmem_lo_dout_i (pmem_lo_dout_i),
        .pmem_hi_dout_i (pmem_hi_dout_i),
        .rr_ptr_q       (rr_ptr_q),
        .pmem_lo_men_q  (pmem_lo_men_o),
        .pmem_hi_men_q  (pmem_hi_men_o),
        .pmem_wen_q     (pmem_wen_o),
        .pmem_ren_q     (pmem_ren_o),
        .pmem_addr_q    (pmem_addr_o),
        .pmem_din_q     (pmem_din_o),
        .pmem_bm_q      (pmem_bm_o),
        .rvalid_o       (rvalid_o),
        .rdata_o        (rdata_o)
    );

endmodule

`default_nettype wire
