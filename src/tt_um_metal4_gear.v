/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * tt_um_metal4_gear.v — Top-level Metal Gear Protocol Emulator ASIC (Tiny Tapeout 8x4, IHP SG13CMOS5L)
 *
 * Integrates:
 *   - 2x WireForge-16 v2 Protocol Engines (u_pe0, u_pe1) with PRET deadlines,
 *     Q16.8 NCO/DPLL, orthogonal PRL-Codec, and programmable GF(2) CRC32
 *   - 4x IHP RM_IHPSG13_1P_256x16_c2_bm_bist hard SRAM macros instantiated
 *     directly at top level (imem0, imem1, pmem_lo, pmem_hi) matching config.json
 *   - Deterministic 4-port round-robin PMEM arbiter (u_pmem_arb)
 *   - Atomic Pin Matrix, 2-FF input sync, glitch filter & 4-line trigger bus (u_pin_matrix)
 *   - Hardware RLE Edge-Timestamp Trace Unit (u_trace)
 *   - 2-FF synchronized Host SPI Mode-0 boot & debug bridge (u_host_spi)
 */

`default_nettype none

module tt_um_metal4_gear (
    input  wire [7:0] ui_in,    // [0]=HOST_SCK, [1]=HOST_CS_N, [2]=HOST_MOSI, [7:3]=I[4:0]
    output wire [7:0] uo_out,   // [0]=HOST_MISO, [1]=HOST_IRQ, [7:2]=O[5:0]
    input  wire [7:0] uio_in,   // P[7:0] inputs
    output wire [7:0] uio_out,  // P[7:0] outputs
    output wire [7:0] uio_oe,   // P[7:0] output enables (0 on reset)
    input  wire       ena,      // Always 1 when powered
    input  wire       clk,      // System clock (60 MHz target)
    input  wire       rst_n     // Active-low synchronous reset
);

    // -------------------------------------------------------------------------
    // Global 24-bit Monotonic Cycle Timer
    // -------------------------------------------------------------------------
    reg [23:0] timer_q;
    always @(posedge clk) begin
        if (!rst_n) begin
            timer_q <= 24'd0;
        end else begin
            timer_q <= timer_q + 24'd1;
        end
    end

    // -------------------------------------------------------------------------
    // Host SPI Slave & System Control Signals
    // -------------------------------------------------------------------------
    wire [1:0]  pe_run_en;
    wire [1:0]  pe_step_pulse;
    wire [1:0]  pe_soft_rst;
    wire        host_trace_arm;
    wire [7:0]  dbg_sel;
    reg  [15:0] debug_mux_data;

    wire        imem0_host_req, imem0_host_wen;
    wire [7:0]  imem0_host_addr;
    wire [15:0] imem0_host_din, imem0_host_bm, imem0_dout;

    wire        imem1_host_req, imem1_host_wen;
    wire [7:0]  imem1_host_addr;
    wire [15:0] imem1_host_din, imem1_host_bm, imem1_dout;

    wire        pmem_host_req, pmem_host_wen;
    wire [8:0]  pmem_host_addr;
    wire [15:0] pmem_host_din, pmem_host_bm;

    wire        pe0_irq_pulse, pe1_irq_pulse;
    wire        host_irq;
    wire [3:0]  pmem_gnt, pmem_rvalid;
    wire [15:0] pmem_rdata;

    host_spi_top_level u_host_spi (
        .clk               (clk),
        .rst_n             (rst_n),
        .spi_sck_i         (ui_in[0]),
        .spi_cs_n_i        (ui_in[1]),
        .spi_mosi_i        (ui_in[2]),
        .spi_miso_o        (uo_out[0]),
        .host_irq_o        (host_irq),
        .imem0_host_req_o  (imem0_host_req),
        .imem0_host_wen_o  (imem0_host_wen),
        .imem0_host_addr_o (imem0_host_addr),
        .imem0_host_din_o  (imem0_host_din),
        .imem0_host_bm_o   (imem0_host_bm),
        .imem0_dout_i      (imem0_dout),
        .imem1_host_req_o  (imem1_host_req),
        .imem1_host_wen_o  (imem1_host_wen),
        .imem1_host_addr_o (imem1_host_addr),
        .imem1_host_din_o  (imem1_host_din),
        .imem1_host_bm_o   (imem1_host_bm),
        .imem1_dout_i      (imem1_dout),
        .pmem_host_req_o   (pmem_host_req),
        .pmem_host_wen_o   (pmem_host_wen),
        .pmem_host_addr_o  (pmem_host_addr),
        .pmem_host_din_o   (pmem_host_din),
        .pmem_host_bm_o    (pmem_host_bm),
        .pmem_host_gnt_i   (pmem_gnt[3]),
        .pmem_host_rvalid_i(pmem_rvalid[3]),
        .pmem_host_rdata_i (pmem_rdata),
        .pe_run_en_o       (pe_run_en),
        .pe_step_pulse_o   (pe_step_pulse),
        .pe_soft_rst_o     (pe_soft_rst),
        .trace_arm_o       (host_trace_arm),
        .pe0_irq_pulse_i   (pe0_irq_pulse),
        .pe1_irq_pulse_i   (pe1_irq_pulse),
        .pe0_irq_clear_i   (1'b0),
        .pe1_irq_clear_i   (1'b0),
        .dbg_sel_o         (dbg_sel),
        .debug_mux_data_i  (debug_mux_data)
    );

    assign uo_out[1] = host_irq;

    // -------------------------------------------------------------------------
    // IMEM0 & IMEM1 Registered SRAM Input Multiplexers
    // When PE is running, pe_core owns IMEM reads; when halted, Host SPI owns R/W.
    // -------------------------------------------------------------------------
    wire        pe0_imem_fetch_en, pe1_imem_fetch_en;
    wire [7:0]  pe0_imem_fetch_addr, pe1_imem_fetch_addr;
    wire        pe0_halted, pe1_halted;

    wire        imem0_host_sel = imem0_host_req && pe0_halted;
    wire        imem0_men_q    = imem0_host_sel ? 1'b1            : pe0_imem_fetch_en;
    wire        imem0_wen_q    = imem0_host_sel ? imem0_host_wen  : 1'b0;
    wire        imem0_ren_q    = imem0_host_sel ? !imem0_host_wen : pe0_imem_fetch_en;
    wire [7:0]  imem0_addr_q   = imem0_host_sel ? imem0_host_addr : pe0_imem_fetch_addr;
    wire [15:0] imem0_din_q    = imem0_host_sel ? imem0_host_din  : 16'd0;
    wire [15:0] imem0_bm_q     = imem0_host_sel ? imem0_host_bm   : 16'hFFFF;

    wire        imem1_host_sel = imem1_host_req && pe1_halted;
    wire        imem1_men_q    = imem1_host_sel ? 1'b1            : pe1_imem_fetch_en;
    wire        imem1_wen_q    = imem1_host_sel ? imem1_host_wen  : 1'b0;
    wire        imem1_ren_q    = imem1_host_sel ? !imem1_host_wen : pe1_imem_fetch_en;
    wire [7:0]  imem1_addr_q   = imem1_host_sel ? imem1_host_addr : pe1_imem_fetch_addr;
    wire [15:0] imem1_din_q    = imem1_host_sel ? imem1_host_din  : 16'd0;
    wire [15:0] imem1_bm_q     = imem1_host_sel ? imem1_host_bm   : 16'hFFFF;

    // -------------------------------------------------------------------------
    // Shared PMEM Arbiter (4-Port RR: [0]=PE0, [1]=PE1, [2]=Trace, [3]=Host)
    // -------------------------------------------------------------------------
    wire        pe0_pmem_req, pe0_pmem_wen;
    wire [8:0]  pe0_pmem_addr;
    wire [15:0] pe0_pmem_din, pe0_pmem_bm;

    wire        pe1_pmem_req, pe1_pmem_wen;
    wire [8:0]  pe1_pmem_addr;
    wire [15:0] pe1_pmem_din, pe1_pmem_bm;

    wire        trace_pmem_req, trace_pmem_wen;
    wire [8:0]  trace_pmem_addr;
    wire [15:0] trace_pmem_din, trace_pmem_bm;

    wire        pmem_lo_men_q, pmem_hi_men_q, pmem_wen_q, pmem_ren_q;
    wire [7:0]  pmem_addr_q;
    wire [15:0] pmem_din_q, pmem_bm_q, pmem_lo_dout, pmem_hi_dout;

    pmem_arbiter_top_level u_pmem_arb (
        .clk            (clk),
        .rst_n          (rst_n),
        .req_i          ({pmem_host_req,  trace_pmem_req,  pe1_pmem_req,  pe0_pmem_req}),
        .wen_i          ({pmem_host_wen,  trace_pmem_wen,  pe1_pmem_wen,  pe0_pmem_wen}),
        .addr_i         ({pmem_host_addr, trace_pmem_addr, pe1_pmem_addr, pe0_pmem_addr}),
        .din_i          ({pmem_host_din,  trace_pmem_din,  pe1_pmem_din,  pe0_pmem_din}),
        .bm_i           ({pmem_host_bm,   trace_pmem_bm,   pe1_pmem_bm,   pe0_pmem_bm}),
        .gnt_o          (pmem_gnt),
        .rvalid_o       (pmem_rvalid),
        .rdata_o        (pmem_rdata),
        .pmem_lo_men_o  (pmem_lo_men_q),
        .pmem_hi_men_o  (pmem_hi_men_q),
        .pmem_wen_o     (pmem_wen_q),
        .pmem_ren_o     (pmem_ren_q),
        .pmem_addr_o    (pmem_addr_q),
        .pmem_din_o     (pmem_din_q),
        .pmem_bm_o      (pmem_bm_q),
        .pmem_lo_dout_i (pmem_lo_dout),
        .pmem_hi_dout_i (pmem_hi_dout)
    );

    // -------------------------------------------------------------------------
    // Atomic Pin Matrix & Cross-Core Trigger Bus
    // -------------------------------------------------------------------------
    wire [7:0]  p_cond, p_rise, p_fall;
    wire [4:0]  i_cond, i_rise, i_fall;
    wire        pe0_pat_hit, pe1_pat_hit;
    wire [3:0]  trig_bus;

    wire [13:0] pe0_own_mask, pe1_own_mask;
    wire        pe0_pin_wr, pe1_pin_wr;
    wire [1:0]  pe0_pin_grp, pe1_pin_grp;
    wire [3:0]  pe0_pin_mask4, pe1_pin_mask4, pe0_pin_val4, pe1_pin_val4;
    wire        pe0_pin_oe, pe1_pin_oe;
    wire        pe0_dl_wr, pe1_dl_wr;
    wire [1:0]  pe0_dl_grp, pe1_dl_grp;
    wire [3:0]  pe0_dl_mask4, pe1_dl_mask4, pe0_dl_val4, pe1_dl_val4;
    wire        pe0_dl_oe, pe1_dl_oe;
    wire        pe0_tx_drv_en, pe1_tx_drv_en;
    wire [3:0]  pe0_tx0_pin, pe0_tx1_pin, pe1_tx0_pin, pe1_tx1_pin;
    wire        pe0_tx0_val, pe0_tx0_oe, pe0_tx1_en, pe0_tx1_val, pe0_tx1_oe;
    wire        pe1_tx0_val, pe1_tx0_oe, pe1_tx1_en, pe1_tx1_val, pe1_tx1_oe;
    wire [3:0]  pe0_trig_set, pe0_trig_clr, pe1_trig_set, pe1_trig_clr;
    wire        pe0_pat_arm, pe1_pat_arm;
    wire [12:0] pe0_pat_mask, pe0_pat_val, pe1_pat_mask, pe1_pat_val;
    wire        pe0_sync_bypass, pe1_sync_bypass, pe0_glitch_filt, pe1_glitch_filt;

    pin_matrix_top_level u_pin_matrix (
        .clk             (clk),
        .rst_n           (rst_n),
        .raw_p_i         (uio_in),
        .raw_i_i         (ui_in[7:3]),
        .sync_bypass_i   (pe0_sync_bypass || pe1_sync_bypass),
        .glitch_filt_i   (pe0_glitch_filt || pe1_glitch_filt),
        .pe0_own_mask_i  (pe0_own_mask),
        .pe1_own_mask_i  (pe1_own_mask),
        .pe0_pin_wr_i    (pe0_pin_wr),
        .pe0_pin_grp_i   (pe0_pin_grp),
        .pe0_pin_mask4_i (pe0_pin_mask4),
        .pe0_pin_val4_i  (pe0_pin_val4),
        .pe0_pin_oe_i    (pe0_pin_oe),
        .pe0_dl_wr_i     (pe0_dl_wr),
        .pe0_dl_grp_i    (pe0_dl_grp),
        .pe0_dl_mask4_i  (pe0_dl_mask4),
        .pe0_dl_val4_i   (pe0_dl_val4),
        .pe0_dl_oe_i     (pe0_dl_oe),
        .pe0_tx_drv_en_i (pe0_tx_drv_en),
        .pe0_tx0_pin_i   (pe0_tx0_pin),
        .pe0_tx0_val_i   (pe0_tx0_val),
        .pe0_tx0_oe_i    (pe0_tx0_oe),
        .pe0_tx1_en_i    (pe0_tx1_en),
        .pe0_tx1_pin_i   (pe0_tx1_pin),
        .pe0_tx1_val_i   (pe0_tx1_val),
        .pe0_tx1_oe_i    (pe0_tx1_oe),
        .pe1_pin_wr_i    (pe1_pin_wr),
        .pe1_pin_grp_i   (pe1_pin_grp),
        .pe1_pin_mask4_i (pe1_pin_mask4),
        .pe1_pin_val4_i  (pe1_pin_val4),
        .pe1_pin_oe_i    (pe1_pin_oe),
        .pe1_dl_wr_i     (pe1_dl_wr),
        .pe1_dl_grp_i    (pe1_dl_grp),
        .pe1_dl_mask4_i  (pe1_dl_mask4),
        .pe1_dl_val4_i   (pe1_dl_val4),
        .pe1_dl_oe_i     (pe1_dl_oe),
        .pe1_tx_drv_en_i (pe1_tx_drv_en),
        .pe1_tx0_pin_i   (pe1_tx0_pin),
        .pe1_tx0_val_i   (pe1_tx0_val),
        .pe1_tx0_oe_i    (pe1_tx0_oe),
        .pe1_tx1_en_i    (pe1_tx1_en),
        .pe1_tx1_pin_i   (pe1_tx1_pin),
        .pe1_tx1_val_i   (pe1_tx1_val),
        .pe1_tx1_oe_i    (pe1_tx1_oe),
        .pe0_pat_arm_i   (pe0_pat_arm),
        .pe0_pat_mask_i  (pe0_pat_mask),
        .pe0_pat_val_i   (pe0_pat_val),
        .pe1_pat_arm_i   (pe1_pat_arm),
        .pe1_pat_mask_i  (pe1_pat_mask),
        .pe1_pat_val_i   (pe1_pat_val),
        .trig_set_mask_i (pe0_trig_set | pe1_trig_set),
        .trig_clr_mask_i (pe0_trig_clr | pe1_trig_clr),
        .uio_out_o       (uio_out),
        .uio_oe_o        (uio_oe),
        .uo_proto_o      (uo_out[7:2]),
        .p_cond_o        (p_cond),
        .i_cond_o        (i_cond),
        .p_rise_o        (p_rise),
        .p_fall_o        (p_fall),
        .i_rise_o        (i_rise),
        .i_fall_o        (i_fall),
        .pe0_pat_hit_o   (pe0_pat_hit),
        .pe1_pat_hit_o   (pe1_pat_hit),
        .trig_bus_o      (trig_bus)
    );

    // -------------------------------------------------------------------------
    // Dual Protocol Engines (PE0 & PE1)
    // -------------------------------------------------------------------------
    wire [7:0]  pe0_pc, pe1_pc;
    wire [15:0] pe0_r0, pe0_r1, pe0_r2, pe0_r3, pe0_r4, pe0_r5, pe0_r6, pe0_r7;
    wire [15:0] pe1_r0, pe1_r1, pe1_r2, pe1_r3, pe1_r4, pe1_r5, pe1_r6, pe1_r7;
    wire [31:0] pe0_crc_final, pe1_crc_final;
    wire [4:0]  pe0_status, pe1_status;
    wire [15:0] pe0_mailbox, pe1_mailbox, pe0_trace_cfg, pe1_trace_cfg;

    pe_core_top_level u_pe0 (
        .clk               (clk),
        .rst_n             (rst_n),
        .soft_rst_i        (pe_soft_rst[0]),
        .run_en_i          (pe_run_en[0]),
        .step_pulse_i      (pe_step_pulse[0]),
        .timer_i           (timer_q),
        .p_cond_i          (p_cond),
        .i_cond_i          (i_cond),
        .p_rise_i          (p_rise),
        .p_fall_i          (p_fall),
        .i_rise_i          (i_rise),
        .i_fall_i          (i_fall),
        .uio_oe_i          (uio_oe),
        .pat_hit_i         (pe0_pat_hit),
        .trig_bus_i        (trig_bus),
        .imem_fetch_en_o   (pe0_imem_fetch_en),
        .imem_fetch_addr_o (pe0_imem_fetch_addr),
        .imem_dout_i       (imem0_dout),
        .pmem_req_o        (pe0_pmem_req),
        .pmem_wen_o        (pe0_pmem_wen),
        .pmem_addr_o       (pe0_pmem_addr),
        .pmem_din_o        (pe0_pmem_din),
        .pmem_bm_o         (pe0_pmem_bm),
        .pmem_gnt_i        (pmem_gnt[0]),
        .pmem_rvalid_i     (pmem_rvalid[0]),
        .pmem_rdata_i      (pmem_rdata),
        .own_mask_o        (pe0_own_mask),
        .pin_wr_o          (pe0_pin_wr),
        .pin_grp_o         (pe0_pin_grp),
        .pin_mask4_o       (pe0_pin_mask4),
        .pin_val4_o        (pe0_pin_val4),
        .pin_oe_o          (pe0_pin_oe),
        .dl_wr_o           (pe0_dl_wr),
        .dl_grp_o          (pe0_dl_grp),
        .dl_mask4_o        (pe0_dl_mask4),
        .dl_val4_o         (pe0_dl_val4),
        .dl_oe_o           (pe0_dl_oe),
        .tx_drv_en_o       (pe0_tx_drv_en),
        .tx0_pin_o         (pe0_tx0_pin),
        .tx0_val_o         (pe0_tx0_val),
        .tx0_oe_o          (pe0_tx0_oe),
        .tx1_en_o          (pe0_tx1_en),
        .tx1_pin_o         (pe0_tx1_pin),
        .tx1_val_o         (pe0_tx1_val),
        .tx1_oe_o          (pe0_tx1_oe),
        .trig_set_mask_o   (pe0_trig_set),
        .trig_clr_mask_o   (pe0_trig_clr),
        .pat_arm_o         (pe0_pat_arm),
        .pat_mask_o        (pe0_pat_mask),
        .pat_val_o         (pe0_pat_val),
        .sync_bypass_o     (pe0_sync_bypass),
        .glitch_filt_o     (pe0_glitch_filt),
        .trace_cfg_o       (pe0_trace_cfg),
        .irq_pulse_o       (pe0_irq_pulse),
        .halted_o          (pe0_halted),
        .pc_o              (pe0_pc),
        .r0_o (pe0_r0), .r1_o (pe0_r1), .r2_o (pe0_r2), .r3_o (pe0_r3),
        .r4_o (pe0_r4), .r5_o (pe0_r5), .r6_o (pe0_r6), .r7_o (pe0_r7),
        .crc_final_o       (pe0_crc_final),
        .status_o          (pe0_status),
        .host_mailbox_o    (pe0_mailbox)
    );

    pe_core_top_level u_pe1 (
        .clk               (clk),
        .rst_n             (rst_n),
        .soft_rst_i        (pe_soft_rst[1]),
        .run_en_i          (pe_run_en[1]),
        .step_pulse_i      (pe_step_pulse[1]),
        .timer_i           (timer_q),
        .p_cond_i          (p_cond),
        .i_cond_i          (i_cond),
        .p_rise_i          (p_rise),
        .p_fall_i          (p_fall),
        .i_rise_i          (i_rise),
        .i_fall_i          (i_fall),
        .uio_oe_i          (uio_oe),
        .pat_hit_i         (pe1_pat_hit),
        .trig_bus_i        (trig_bus),
        .imem_fetch_en_o   (pe1_imem_fetch_en),
        .imem_fetch_addr_o (pe1_imem_fetch_addr),
        .imem_dout_i       (imem1_dout),
        .pmem_req_o        (pe1_pmem_req),
        .pmem_wen_o        (pe1_pmem_wen),
        .pmem_addr_o       (pe1_pmem_addr),
        .pmem_din_o        (pe1_pmem_din),
        .pmem_bm_o         (pe1_pmem_bm),
        .pmem_gnt_i        (pmem_gnt[1]),
        .pmem_rvalid_i     (pmem_rvalid[1]),
        .pmem_rdata_i      (pmem_rdata),
        .own_mask_o        (pe1_own_mask),
        .pin_wr_o          (pe1_pin_wr),
        .pin_grp_o         (pe1_pin_grp),
        .pin_mask4_o       (pe1_pin_mask4),
        .pin_val4_o        (pe1_pin_val4),
        .pin_oe_o          (pe1_pin_oe),
        .dl_wr_o           (pe1_dl_wr),
        .dl_grp_o          (pe1_dl_grp),
        .dl_mask4_o        (pe1_dl_mask4),
        .dl_val4_o         (pe1_dl_val4),
        .dl_oe_o           (pe1_dl_oe),
        .tx_drv_en_o       (pe1_tx_drv_en),
        .tx0_pin_o         (pe1_tx0_pin),
        .tx0_val_o         (pe1_tx0_val),
        .tx0_oe_o          (pe1_tx0_oe),
        .tx1_en_o          (pe1_tx1_en),
        .tx1_pin_o         (pe1_tx1_pin),
        .tx1_val_o         (pe1_tx1_val),
        .tx1_oe_o          (pe1_tx1_oe),
        .trig_set_mask_o   (pe1_trig_set),
        .trig_clr_mask_o   (pe1_trig_clr),
        .pat_arm_o         (pe1_pat_arm),
        .pat_mask_o        (pe1_pat_mask),
        .pat_val_o         (pe1_pat_val),
        .sync_bypass_o     (pe1_sync_bypass),
        .glitch_filt_o     (pe1_glitch_filt),
        .trace_cfg_o       (pe1_trace_cfg),
        .irq_pulse_o       (pe1_irq_pulse),
        .halted_o          (pe1_halted),
        .pc_o              (pe1_pc),
        .r0_o (pe1_r0), .r1_o (pe1_r1), .r2_o (pe1_r2), .r3_o (pe1_r3),
        .r4_o (pe1_r4), .r5_o (pe1_r5), .r6_o (pe1_r6), .r7_o (pe1_r7),
        .crc_final_o       (pe1_crc_final),
        .status_o          (pe1_status),
        .host_mailbox_o    (pe1_mailbox)
    );

    // -------------------------------------------------------------------------
    // Hardware Edge-Timestamp Trace Unit
    // -------------------------------------------------------------------------
    wire       trace_arm_eff = host_trace_arm || pe0_trace_cfg[0] || pe1_trace_cfg[0];
    wire [7:0] trace_base    = pe0_trace_cfg[0] ? pe0_trace_cfg[15:8] : pe1_trace_cfg[15:8];
    wire [7:0] trace_wr_off;

    trace_unit_top_level u_trace (
        .clk              (clk),
        .rst_n            (rst_n),
        .trace_arm_i      (trace_arm_eff),
        .base_word_addr_i (trace_base),
        .cur_pins_i       (p_cond),
        .pmem_req_o       (trace_pmem_req),
        .pmem_wen_o       (trace_pmem_wen),
        .pmem_addr_o      (trace_pmem_addr),
        .pmem_din_o       (trace_pmem_din),
        .pmem_bm_o        (trace_pmem_bm),
        .pmem_gnt_i       (pmem_gnt[2]),
        .wr_offset_o      (trace_wr_off)
    );

    // -------------------------------------------------------------------------
    // Host SPI Debug Readback Mux (CMD 0x06)
    // -------------------------------------------------------------------------
    always @(*) begin
        case (dbg_sel)
            8'h00: debug_mux_data = {9'd0, trig_bus, host_irq, pe1_halted, pe0_halted};
            8'h01: debug_mux_data = {pe1_pc, pe0_pc};
            8'h02: debug_mux_data = pe0_mailbox;
            8'h03: debug_mux_data = pe1_mailbox;
            8'h04: debug_mux_data = {8'd0, trace_wr_off};
            8'h10: debug_mux_data = pe0_r0;
            8'h11: debug_mux_data = pe0_r1;
            8'h12: debug_mux_data = pe0_r2;
            8'h13: debug_mux_data = pe0_r3;
            8'h14: debug_mux_data = pe0_r4;
            8'h15: debug_mux_data = pe0_r5;
            8'h16: debug_mux_data = pe0_r6;
            8'h17: debug_mux_data = pe0_r7;
            8'h18: debug_mux_data = pe1_r0;
            8'h19: debug_mux_data = pe1_r1;
            8'h1A: debug_mux_data = pe1_r2;
            8'h1B: debug_mux_data = pe1_r3;
            8'h1C: debug_mux_data = pe1_r4;
            8'h1D: debug_mux_data = pe1_r5;
            8'h1E: debug_mux_data = pe1_r6;
            8'h1F: debug_mux_data = pe1_r7;
            8'h20: debug_mux_data = pe0_crc_final[15:0];
            8'h21: debug_mux_data = pe0_crc_final[31:16];
            8'h22: debug_mux_data = pe1_crc_final[15:0];
            8'h23: debug_mux_data = pe1_crc_final[31:16];
            8'h24: debug_mux_data = {11'd0, pe0_status};
            8'h25: debug_mux_data = {11'd0, pe1_status};
            default: debug_mux_data = 16'd0;
        endcase
    end

    // -------------------------------------------------------------------------
    // 4x Hard IHP SRAM Macros (direct top-level instances for config.json)
    // -------------------------------------------------------------------------
`ifndef SYNTH_FPGA
    RM_IHPSG13_1P_256x16_c2_bm_bist imem0 (
        .A_CLK(clk), .A_MEN(imem0_men_q), .A_WEN(imem0_wen_q), .A_REN(imem0_ren_q),
        .A_ADDR(imem0_addr_q), .A_DIN(imem0_din_q), .A_DLY(1'b1), .A_DOUT(imem0_dout),
        .A_BM(imem0_bm_q), .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
        .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
    );

    RM_IHPSG13_1P_256x16_c2_bm_bist imem1 (
        .A_CLK(clk), .A_MEN(imem1_men_q), .A_WEN(imem1_wen_q), .A_REN(imem1_ren_q),
        .A_ADDR(imem1_addr_q), .A_DIN(imem1_din_q), .A_DLY(1'b1), .A_DOUT(imem1_dout),
        .A_BM(imem1_bm_q), .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
        .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
    );

    RM_IHPSG13_1P_256x16_c2_bm_bist pmem_lo (
        .A_CLK(clk), .A_MEN(pmem_lo_men_q), .A_WEN(pmem_wen_q), .A_REN(pmem_ren_q),
        .A_ADDR(pmem_addr_q), .A_DIN(pmem_din_q), .A_DLY(1'b1), .A_DOUT(pmem_lo_dout),
        .A_BM(pmem_bm_q), .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
        .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
    );

    RM_IHPSG13_1P_256x16_c2_bm_bist pmem_hi (
        .A_CLK(clk), .A_MEN(pmem_hi_men_q), .A_WEN(pmem_wen_q), .A_REN(pmem_ren_q),
        .A_ADDR(pmem_addr_q), .A_DIN(pmem_din_q), .A_DLY(1'b1), .A_DOUT(pmem_hi_dout),
        .A_BM(pmem_bm_q), .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
        .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
    );
`else
    wf_bram_256x16 imem0 (
        .A_CLK(clk), .A_MEN(imem0_men_q), .A_WEN(imem0_wen_q), .A_REN(imem0_ren_q),
        .A_ADDR(imem0_addr_q), .A_DIN(imem0_din_q), .A_DLY(1'b1), .A_DOUT(imem0_dout),
        .A_BM(imem0_bm_q), .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
        .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
    );

    wf_bram_256x16 imem1 (
        .A_CLK(clk), .A_MEN(imem1_men_q), .A_WEN(imem1_wen_q), .A_REN(imem1_ren_q),
        .A_ADDR(imem1_addr_q), .A_DIN(imem1_din_q), .A_DLY(1'b1), .A_DOUT(imem1_dout),
        .A_BM(imem1_bm_q), .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
        .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
    );

    wf_bram_256x16 pmem_lo (
        .A_CLK(clk), .A_MEN(pmem_lo_men_q), .A_WEN(pmem_wen_q), .A_REN(pmem_ren_q),
        .A_ADDR(pmem_addr_q), .A_DIN(pmem_din_q), .A_DLY(1'b1), .A_DOUT(pmem_lo_dout),
        .A_BM(pmem_bm_q), .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
        .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
    );

    wf_bram_256x16 pmem_hi (
        .A_CLK(clk), .A_MEN(pmem_hi_men_q), .A_WEN(pmem_wen_q), .A_REN(pmem_ren_q),
        .A_ADDR(pmem_addr_q), .A_DIN(pmem_din_q), .A_DLY(1'b1), .A_DOUT(pmem_hi_dout),
        .A_BM(pmem_bm_q), .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
        .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
    );
`endif

    wire _unused = &{ena, pmem_rvalid[2], pe0_trace_cfg[7:1], pe1_trace_cfg[7:1], 1'b0};

endmodule

`default_nettype wire
