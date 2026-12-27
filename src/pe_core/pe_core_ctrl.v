/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * pe_core_ctrl.v — Full WireForge-16 v2 ISA decoder, 16-bit ALU, branch/loop
 * evaluation, PRET deadline scheduler, and sub-unit orchestrator.
 */

`default_nettype none

module pe_core_ctrl (
    // Global chip time & pin/trigger inputs
    input  wire [23:0] timer_i,
    input  wire [7:0]  p_cond_i,
    input  wire [4:0]  i_cond_i,
    input  wire [7:0]  p_rise_i,
    input  wire [7:0]  p_fall_i,
    input  wire [4:0]  i_rise_i,
    input  wire [4:0]  i_fall_i,
    input  wire [7:0]  uio_oe_i,
    input  wire        pat_hit_i,
    input  wire [3:0]  trig_bus_i,

    // Registered state from pe_core_reg
    input  wire        halted_i,
    input  wire [15:0] ir_i,
    input  wire [7:0]  ir_pc_i,
    input  wire        ir_valid_i,
    input  wire [15:0] r0_i, r1_i, r2_i, r3_i, r4_i, r5_i, r6_i, r7_i,
    input  wire        flag_z_i,
    input  wire        flag_c_i,
    input  wire [4:0]  status_i,
    input  wire [7:0]  stack_top_i,
    input  wire [7:0]  loop_cnt_i,

    input  wire [5:0]  wait_cyc_i,
    input  wire        wait_ev_active_i,
    input  wire [11:0] wait_ev_cfg_i,
    input  wire        wait_rx_active_i,
    input  wire [5:0]  wait_rx_cfg_i,
    input  wire        pmem_wait_gnt_i,
    input  wire        pmem_wait_rvalid_i,
    input  wire        pmem_req_wen_i,
    input  wire [8:0]  pmem_req_addr_i,
    input  wire        pmem_gnt_i,
    input  wire        pmem_rvalid_i,

    input  wire [23:0] deadline_i,
    input  wire        dl_pin_pend_i,
    input  wire [10:0] dl_pin_args_i,

    // CSR bank readbacks
    input  wire [15:0] bit_div_int_i,
    input  wire [7:0]  bit_div_frac_i,
    input  wire [9:0]  dpll_cfg_i,
    input  wire [13:0] codec_cfg_i,
    input  wire [15:0] pin_map_tx_i,
    input  wire [15:0] pin_map_rx_i,
    input  wire [13:0] pin_own_mask_i,
    input  wire [12:0] pat_mask_i,
    input  wire [12:0] pat_val_i,
    input  wire [2:0]  pat_cfg_i,
    input  wire [15:0] trace_cfg_i,
    input  wire [15:0] host_mailbox_i,
    input  wire [7:0]  loop_start_i,
    input  wire [7:0]  loop_end_i,

    // CRC sub-unit state & strobes
    input  wire [8:0]  crc_cfg_i,
    input  wire [31:0] crc_poly_i,
    input  wire [31:0] crc_xor_i,
    input  wire [31:0] crc_final_i,
    input  wire        crc_ok_i,
    output reg         crc_wr_cfg_o,
    output reg         crc_wr_poly_lo_o,
    output reg         crc_wr_poly_hi_o,
    output reg         crc_wr_val_lo_o,
    output reg         crc_wr_val_hi_o,
    output reg         crc_wr_xor_lo_o,
    output reg         crc_wr_xor_hi_o,
    output reg  [15:0] crc_wdata_o,
    output reg         crc_rst_o,

    // PRL-Codec sub-unit handshake
    input  wire        tx_full_i,
    input  wire        tx_empty_i,
    input  wire        rx_ready_i,
    input  wire [15:0] rx_head_word_i,
    input  wire        tx_phase_wrap_i,
    input  wire        arb_lost_pulse_i,
    input  wire        stuff_err_pulse_i,
    output reg         codec_flush_o,
    output reg         nco_rst_o,
    output reg         tx_cmd_push_o,
    output reg  [15:0] tx_cmd_data_o,
    output reg  [3:0]  tx_cmd_nb_m1_o,
    output reg         tx_cmd_crc_o,
    output reg  [2:0]  tx_cmd_mode3_o,
    output reg         rx_cmd_arm_o,
    output reg  [3:0]  rx_cmd_nb_m1_o,
    output reg         rx_cmd_crc_o,
    output reg  [2:0]  rx_cmd_mode3_o,
    output reg         rx_cmd_pop_o,
    output reg         rx_abort_o,

    // Pin Matrix controls
    output reg         pin_wr_o,
    output reg  [1:0]  pin_grp_o,
    output reg  [3:0]  pin_mask4_o,
    output reg  [3:0]  pin_val4_o,
    output reg         pin_oe_o,
    output reg         dl_wr_o,
    output reg  [1:0]  dl_grp_o,
    output reg  [3:0]  dl_mask4_o,
    output reg  [3:0]  dl_val4_o,
    output reg         dl_oe_o,
    output reg  [3:0]  trig_set_mask_o,
    output reg  [3:0]  trig_clr_mask_o,

    // PMEM Arbiter port
    output wire        pmem_req_o,
    output wire        pmem_wen_o,
    output wire [8:0]  pmem_addr_o,
    output reg  [15:0] pmem_din_o,
    output wire [15:0] pmem_bm_o,

    // Control back to pe_core_reg
    output reg         stall_exec_o,
    output reg         branch_taken_o,
    output reg  [7:0]  branch_target_o,
    output reg         halt_insn_o,

    output reg         rf_wr_en_o,
    output reg  [2:0]  rf_wr_addr_o,
    output reg  [15:0] rf_wr_data_o,
    output reg         r7_djnz_dec_o,
    output reg         flag_z_wr_o,
    output reg         flag_z_val_o,
    output reg         flag_c_wr_o,
    output reg         flag_c_val_o,

    output reg  [4:0]  status_set_o,
    output reg         status_w1c_en_o,
    output reg  [4:0]  status_w1c_mask_o,

    output reg         stack_push_o,
    output reg  [7:0]  stack_push_pc_o,
    output reg         stack_pop_o,
    output reg         loop_set_en_o,
    output reg  [7:0]  loop_set_cnt_o,
    output reg         loop_dec_en_o,

    output reg         wait_cyc_load_o,
    output reg  [5:0]  wait_cyc_val_o,
    output reg         wait_ev_load_o,
    output reg  [11:0] wait_ev_cfg_o,
    output reg         wait_ev_clear_o,
    output reg         wait_ev_dec_o,
    output reg         wait_rx_load_o,
    output reg  [5:0]  wait_rx_cfg_o,
    output reg         wait_rx_clear_o,
    output reg         pmem_req_load_o,
    output reg         pmem_req_wen_o,
    output reg  [2:0]  pmem_req_rd_o,
    output reg  [2:0]  pmem_req_ra_o,
    output reg         pmem_req_pinc_o,
    output reg  [8:0]  pmem_req_addr_o,

    output reg         dl_wr_en_o,
    output reg  [23:0] dl_wr_val_o,
    output reg         dl_pin_arm_o,
    output reg  [10:0] dl_pin_args_o,
    output reg         dl_pin_clear_o,

    output reg         csr_wr_en_o,
    output reg  [7:0]  csr_wr_addr_o,
    output reg  [15:0] csr_wr_data_o,
    output reg         irq_host_set_o,
    output reg  [7:0]  irq_host_code_o
);

    function [15:0] bitrev16;
        input [15:0] v;
        integer k;
        begin
            for (k = 0; k < 16; k = k + 1) bitrev16[k] = v[15 - k];
        end
    endfunction

    function [4:0] popcnt16;
        input [15:0] v;
        integer k;
        reg [4:0] acc;
        begin
            acc = 5'd0;
            for (k = 0; k < 16; k = k + 1) acc = acc + {4'd0, v[k]};
            popcnt16 = acc;
        end
    endfunction

    // Instruction field decoding
    wire [3:0] op     = ir_i[15:12];
    wire [2:0] f_r1   = ir_i[11:9];
    wire [2:0] f_r2   = ir_i[8:6];
    wire [3:0] f_sub4 = ir_i[11:8];
    wire [7:0] f_imm8 = ir_i[7:0];
    wire [8:0] f_imm9 = ir_i[8:0];

    // Explicit continuous muxes (Icarus @(*) ignores signals read implicitly inside functions)
    wire [15:0] val_r1 = (f_r1 == 3'd0) ? r0_i : (f_r1 == 3'd1) ? r1_i :
                         (f_r1 == 3'd2) ? r2_i : (f_r1 == 3'd3) ? r3_i :
                         (f_r1 == 3'd4) ? r4_i : (f_r1 == 3'd5) ? r5_i :
                         (f_r1 == 3'd6) ? r6_i : r7_i;
    wire [15:0] val_r2 = (f_r2 == 3'd0) ? r0_i : (f_r2 == 3'd1) ? r1_i :
                         (f_r2 == 3'd2) ? r2_i : (f_r2 == 3'd3) ? r3_i :
                         (f_r2 == 3'd4) ? r4_i : (f_r2 == 3'd5) ? r5_i :
                         (f_r2 == 3'd6) ? r6_i : r7_i;
    wire [15:0] jmp_ind_val = (ir_i[2:0] == 3'd0) ? r0_i : (ir_i[2:0] == 3'd1) ? r1_i :
                              (ir_i[2:0] == 3'd2) ? r2_i : (ir_i[2:0] == 3'd3) ? r3_i :
                              (ir_i[2:0] == 3'd4) ? r4_i : (ir_i[2:0] == 3'd5) ? r5_i :
                              (ir_i[2:0] == 3'd6) ? r6_i : r7_i;

    // PMEM arbiter wiring
    assign pmem_req_o  = pmem_wait_gnt_i;
    assign pmem_wen_o  = pmem_req_wen_i;
    assign pmem_addr_o = pmem_req_addr_i;
    assign pmem_bm_o   = 16'hFFFF;

    always @(*) begin
        pmem_din_o = val_r1; // Rs is always in ir_i[11:9] during PMEM_ST stall
    end

    // Event wait check
    wire [2:0]  wev_type     = wait_ev_cfg_i[11:9];
    wire        wev_to       = wait_ev_cfg_i[8];
    wire [7:0]  wev_arg      = wait_ev_cfg_i[7:0];
    wire [12:0] cond_vec     = {i_cond_i, p_cond_i};
    wire [12:0] rise_vec     = {i_rise_i, p_rise_i};
    wire [12:0] fall_vec     = {i_fall_i, p_fall_i};
    wire        wev_pin_val  = (wev_arg[3:0] < 4'd13) ? cond_vec[wev_arg[3:0]] : 1'b0;
    wire        wev_pin_rise = (wev_arg[3:0] < 4'd13) ? rise_vec[wev_arg[3:0]] : 1'b0;
    wire        wev_pin_fall = (wev_arg[3:0] < 4'd13) ? fall_vec[wev_arg[3:0]] : 1'b0;

    reg         ev_fired;
    always @(*) begin
        case (wev_type)
            3'd0: ev_fired = wev_pin_rise;
            3'd1: ev_fired = wev_pin_fall;
            3'd2: ev_fired = (wev_pin_val == 1'b1);
            3'd3: ev_fired = (wev_pin_val == 1'b0);
            3'd4: ev_fired = pat_hit_i;
            3'd5: ev_fired = |(trig_bus_i & wev_arg[3:0]);
            3'd6: ev_fired = tx_phase_wrap_i && (wev_arg <= 8'd1);
            3'd7: ev_fired = wev_arg[0] ? tx_empty_i : (timer_i == deadline_i);
        endcase
    end

    // Condition evaluation for BR_COND
    wire [3:0] cond_pin     = pin_map_rx_i[15:12];
    wire       cond_pin_val = (cond_pin < 4'd13) ? cond_vec[cond_pin] : 1'b0;
    reg        br_cond_hit;
    always @(*) begin
        case (f_sub4)
            4'h0: br_cond_hit = flag_z_i;
            4'h1: br_cond_hit = !flag_z_i;
            4'h2: br_cond_hit = flag_c_i;
            4'h3: br_cond_hit = !flag_c_i;
            4'h4: br_cond_hit = status_i[0];
            4'h5: br_cond_hit = status_i[1];
            4'h6: br_cond_hit = crc_ok_i;
            4'h7: br_cond_hit = status_i[3];
            4'h8: br_cond_hit = rx_ready_i;
            4'h9: br_cond_hit = !tx_full_i;
            4'hA: br_cond_hit = pat_hit_i || status_i[4];
            4'hB: br_cond_hit = (trig_bus_i != 4'd0);
            4'hC: br_cond_hit = (cond_pin_val == 1'b1);
            4'hD: br_cond_hit = (cond_pin_val == 1'b0);
            4'hE: br_cond_hit = ((r7_i - 16'd1) != 16'd0);
            4'hF: br_cond_hit = !status_i[0];
        endcase
    end

    // CSR read mux
    reg [15:0] csr_rdata;
    always @(*) begin
        case (f_imm8)
            8'h00: csr_rdata = bit_div_int_i;
            8'h01: csr_rdata = {8'd0, bit_div_frac_i};
            8'h02: csr_rdata = {6'd0, dpll_cfg_i};
            8'h03: csr_rdata = {11'd0, status_i};
            8'h04: csr_rdata = {2'd0, codec_cfg_i};
            8'h05: csr_rdata = pin_map_tx_i;
            8'h06: csr_rdata = pin_map_rx_i;
            8'h07: csr_rdata = {2'd0, pin_own_mask_i};
            8'h08: csr_rdata = {7'd0, crc_cfg_i};
            8'h09: csr_rdata = crc_poly_i[15:0];
            8'h0A: csr_rdata = crc_poly_i[31:16];
            8'h0B: csr_rdata = crc_final_i[15:0];
            8'h0C: csr_rdata = crc_final_i[31:16];
            8'h0D: csr_rdata = crc_xor_i[15:0];
            8'h0E: csr_rdata = crc_xor_i[31:16];
            8'h10: csr_rdata = {3'd0, pat_mask_i};
            8'h11: csr_rdata = {3'd0, pat_val_i};
            8'h12: csr_rdata = {13'd0, pat_cfg_i};
            8'h13: csr_rdata = trace_cfg_i;
            8'h14: csr_rdata = {8'd0, loop_start_i};
            8'h15: csr_rdata = {8'd0, loop_end_i};
            8'h16: csr_rdata = {8'd0, loop_cnt_i};
            8'h17: csr_rdata = host_mailbox_i;
            8'h18: csr_rdata = {8'd0, deadline_i[23:16]};
            default: csr_rdata = 16'd0;
        endcase
    end

    // Arithmetic / Sign-extension helpers
    wire [15:0] sext_imm9 = {{7{f_imm9[8]}}, f_imm9};
    wire [16:0] add_rr    = {1'b0, val_r1} + {1'b0, val_r2};
    wire [16:0] sub_rr    = {1'b0, val_r1} - {1'b0, val_r2};
    wire [16:0] add_imm   = {1'b0, val_r1} + {1'b0, sext_imm9};
    wire [23:0] bit_div_q8 = (bit_div_int_i == 16'd0) ? 24'd256 : {bit_div_int_i, bit_div_frac_i};
    wire [29:0] dl_tick_mul = ({24'd0, ir_i[5:0]} + 30'd1) * {6'd0, bit_div_q8};

    reg [15:0] alu_res;
    reg [2:0]  pin_rd_src;
    reg [5:0]  pin_rd_mask;
    reg [15:0] pin_rd_val;

    always @(*) begin
        // Safe defaults
        stall_exec_o      = 1'b0;
        branch_taken_o    = 1'b0;
        branch_target_o   = 8'd0;
        halt_insn_o       = 1'b0;

        rf_wr_en_o        = 1'b0;
        rf_wr_addr_o      = f_r1;
        rf_wr_data_o      = 16'd0;
        r7_djnz_dec_o     = 1'b0;
        flag_z_wr_o       = 1'b0;
        flag_z_val_o      = 1'b0;
        flag_c_wr_o       = 1'b0;
        flag_c_val_o      = 1'b0;

        status_set_o      = {pat_hit_i, stuff_err_pulse_i, 1'b0, arb_lost_pulse_i, 1'b0};
        status_w1c_en_o   = 1'b0;
        status_w1c_mask_o = 5'd0;

        stack_push_o      = 1'b0;
        stack_push_pc_o   = ir_pc_i + 8'd1;
        stack_pop_o       = 1'b0;
        loop_set_en_o     = 1'b0;
        loop_set_cnt_o    = 8'd0;
        loop_dec_en_o     = 1'b0;

        wait_cyc_load_o   = 1'b0;
        wait_cyc_val_o    = 6'd0;
        wait_ev_load_o    = 1'b0;
        wait_ev_cfg_o     = 12'd0;
        wait_ev_clear_o   = 1'b0;
        wait_ev_dec_o     = 1'b0;
        wait_rx_load_o    = 1'b0;
        wait_rx_cfg_o     = 6'd0;
        wait_rx_clear_o   = 1'b0;
        pmem_req_load_o   = 1'b0;
        pmem_req_wen_o    = 1'b0;
        pmem_req_rd_o     = f_r1;
        pmem_req_ra_o     = f_r2;
        pmem_req_pinc_o   = ir_i[5];
        pmem_req_addr_o   = (val_r2[8:0] + {4'd0, ir_i[4:0]});

        dl_wr_en_o        = 1'b0;
        dl_wr_val_o       = 24'd0;
        dl_pin_arm_o      = 1'b0;
        dl_pin_args_o     = ir_i[10:0];
        dl_pin_clear_o    = 1'b0;

        csr_wr_en_o       = 1'b0;
        csr_wr_addr_o     = f_imm8;
        csr_wr_data_o     = val_r1;
        irq_host_set_o    = 1'b0;
        irq_host_code_o   = f_imm8;

        crc_wr_cfg_o      = 1'b0;
        crc_wr_poly_lo_o  = 1'b0;
        crc_wr_poly_hi_o  = 1'b0;
        crc_wr_val_lo_o   = 1'b0;
        crc_wr_val_hi_o   = 1'b0;
        crc_wr_xor_lo_o   = 1'b0;
        crc_wr_xor_hi_o   = 1'b0;
        crc_wdata_o       = val_r1;
        crc_rst_o         = 1'b0;

        codec_flush_o     = 1'b0;
        nco_rst_o         = 1'b0;
        tx_cmd_push_o     = 1'b0;
        tx_cmd_data_o     = val_r1;
        tx_cmd_nb_m1_o    = ir_i[6:3];
        tx_cmd_crc_o      = ir_i[7];
        tx_cmd_mode3_o    = ir_i[2:0];
        rx_cmd_arm_o      = 1'b0;
        rx_cmd_nb_m1_o    = ir_i[6:3];
        rx_cmd_crc_o      = ir_i[7];
        rx_cmd_mode3_o    = ir_i[2:0];
        rx_cmd_pop_o      = 1'b0;
        rx_abort_o        = 1'b0;

        pin_wr_o          = 1'b0;
        pin_grp_o         = ir_i[1:0];
        pin_mask4_o       = ir_i[9:6];
        pin_val4_o        = ir_i[5:2];
        pin_oe_o          = ir_i[10];
        dl_wr_o           = 1'b0;
        dl_grp_o          = dl_pin_args_i[1:0];
        dl_mask4_o        = dl_pin_args_i[9:6];
        dl_val4_o         = dl_pin_args_i[5:2];
        dl_oe_o           = dl_pin_args_i[10];
        trig_set_mask_o   = 4'd0;
        trig_clr_mask_o   = 4'd0;

        // Deferred @DEADLINE pin commit fires independently of current instruction
        if (dl_pin_pend_i && (timer_i == deadline_i)) begin
            dl_wr_o        = 1'b1;
            dl_pin_clear_o = 1'b1;
        end

        alu_res    = 16'd0;
        pin_rd_src = ir_i[8:6];
        pin_rd_mask= ir_i[5:0];
        pin_rd_val = 16'd0;

        if (!halted_i && ir_valid_i) begin
            // Active stall continuations
            if (pmem_wait_gnt_i) begin
                if (pmem_gnt_i && pmem_req_wen_i) begin
                    stall_exec_o = 1'b0;
                end else begin
                    stall_exec_o = 1'b1;
                end
            end else if (pmem_wait_rvalid_i) begin
                if (pmem_rvalid_i) begin
                    stall_exec_o = 1'b0;
                end else begin
                    stall_exec_o = 1'b1;
                end
            end else if (wait_cyc_i != 6'd0) begin
                stall_exec_o = (wait_cyc_i > 6'd1);
            end else if (wait_ev_active_i) begin
                if (ev_fired) begin
                    wait_ev_clear_o = 1'b1;
                    stall_exec_o    = 1'b0;
                end else if (wev_to && (timer_i == deadline_i)) begin
                    wait_ev_clear_o = 1'b1;
                    status_set_o[0] = 1'b1;
                    stall_exec_o    = 1'b0;
                end else begin
                    if ((wev_type == 3'd6) && tx_phase_wrap_i && (wev_arg > 8'd1)) begin
                        wait_ev_dec_o = 1'b1;
                    end
                    stall_exec_o    = 1'b1;
                end
            end else if (wait_rx_active_i) begin
                if (rx_ready_i) begin
                    rx_cmd_pop_o    = 1'b1;
                    rf_wr_en_o      = 1'b1;
                    rf_wr_addr_o    = wait_rx_cfg_i[5:3];
                    rf_wr_data_o    = rx_head_word_i;
                    flag_z_wr_o     = 1'b1;
                    flag_z_val_o    = (rx_head_word_i == 16'd0);
                    wait_rx_clear_o = 1'b1;
                    stall_exec_o    = 1'b0;
                end else if (wait_rx_cfg_i[2] && (timer_i == deadline_i)) begin
                    rx_abort_o      = 1'b1;
                    status_set_o[0] = 1'b1;
                    wait_rx_clear_o = 1'b1;
                    stall_exec_o    = 1'b0;
                end else begin
                    stall_exec_o    = 1'b1;
                end
            end else begin
                // Decode & execute new instruction in ir_i
                case (op)
                    4'h0: begin // SYS
                        case (f_sub4)
                            4'h0: ; // NOP
                            4'h1: halt_insn_o = 1'b1;
                            4'h2: begin
                                irq_host_set_o  = 1'b1;
                                irq_host_code_o = f_imm8;
                            end
                            4'h3: trig_set_mask_o = f_imm8[3:0];
                            4'h4: trig_clr_mask_o = f_imm8[3:0];
                            4'h5: crc_rst_o       = 1'b1;
                            4'h6: codec_flush_o   = 1'b1;
                            4'h7: nco_rst_o       = 1'b1;
                            4'h8: begin
                                loop_set_en_o  = 1'b1;
                                loop_set_cnt_o = f_imm8;
                            end
                            4'h9: begin
                                stack_pop_o     = 1'b1;
                                branch_taken_o  = 1'b1;
                                branch_target_o = stack_top_i;
                            end
                            default: ;
                        endcase
                    end

                    4'h1: begin // ALU_RR
                        rf_wr_en_o   = 1'b1;
                        flag_z_wr_o  = 1'b1;
                        case (ir_i[5:2])
                            4'h0: alu_res = val_r2;
                            4'h1: begin
                                alu_res     = add_rr[15:0];
                                flag_c_wr_o = 1'b1;
                                flag_c_val_o= add_rr[16];
                            end
                            4'h2: begin
                                alu_res     = sub_rr[15:0];
                                flag_c_wr_o = 1'b1;
                                flag_c_val_o= (val_r1 >= val_r2);
                            end
                            4'h3: alu_res = val_r1 & val_r2;
                            4'h4: alu_res = val_r1 | val_r2;
                            4'h5: alu_res = val_r1 ^ val_r2;
                            4'h6: alu_res = ~val_r2;
                            4'h7: begin
                                alu_res     = val_r2 << ({1'b0, ir_i[1:0]} + 3'd1);
                                flag_c_wr_o = 1'b1;
                                flag_c_val_o= val_r2[4'd15 - {2'd0, ir_i[1:0]}];
                            end
                            4'h8: begin
                                alu_res     = val_r2 >> ({1'b0, ir_i[1:0]} + 3'd1);
                                flag_c_wr_o = 1'b1;
                                flag_c_val_o= val_r2[{2'b00, ir_i[1:0]}];
                            end
                            4'h9: alu_res = val_r1 << val_r2[3:0];
                            4'hA: alu_res = val_r1 >> val_r2[3:0];
                            4'hB: alu_res = bitrev16(val_r2);
                            4'hC: alu_res = {val_r2[7:0], val_r2[15:8]};
                            4'hD: begin
                                rf_wr_en_o   = 1'b0;
                                alu_res      = sub_rr[15:0];
                                flag_c_wr_o  = 1'b1;
                                flag_c_val_o = (val_r1 >= val_r2);
                            end
                            4'hE: begin
                                rf_wr_en_o = 1'b0;
                                alu_res    = val_r1 & val_r2;
                            end
                            4'hF: alu_res = {11'd0, popcnt16(val_r2)};
                        endcase
                        rf_wr_data_o = alu_res;
                        flag_z_val_o = (alu_res == 16'd0);
                    end

                    4'h2: begin // ADDI
                        rf_wr_en_o   = 1'b1;
                        rf_wr_data_o = add_imm[15:0];
                        flag_z_wr_o  = 1'b1;
                        flag_z_val_o = (add_imm[15:0] == 16'd0);
                        flag_c_wr_o  = 1'b1;
                        flag_c_val_o = f_imm9[8] ? (val_r1 >= (~sext_imm9 + 16'd1)) : add_imm[16];
                    end

                    4'h3: begin // MOVI_LO
                        rf_wr_en_o   = 1'b1;
                        rf_wr_data_o = {7'd0, f_imm9};
                    end

                    4'h4: begin // MOVI_HI
                        rf_wr_en_o   = 1'b1;
                        rf_wr_data_o = {f_imm8, val_r1[7:0]};
                    end

                    4'h5: begin // CSR
                        if (ir_i[8]) begin
                            csr_wr_en_o = 1'b1;
                            if (f_imm8 == 8'h03) begin
                                status_w1c_en_o   = 1'b1;
                                status_w1c_mask_o = val_r1[4:0];
                            end else if (f_imm8 == 8'h08) crc_wr_cfg_o     = 1'b1;
                            else if (f_imm8 == 8'h09) crc_wr_poly_lo_o = 1'b1;
                            else if (f_imm8 == 8'h0A) crc_wr_poly_hi_o = 1'b1;
                            else if (f_imm8 == 8'h0B) crc_wr_val_lo_o  = 1'b1;
                            else if (f_imm8 == 8'h0C) crc_wr_val_hi_o  = 1'b1;
                            else if (f_imm8 == 8'h0D) crc_wr_xor_lo_o  = 1'b1;
                            else if (f_imm8 == 8'h0E) crc_wr_xor_hi_o  = 1'b1;
                        end else begin
                            rf_wr_en_o   = 1'b1;
                            rf_wr_data_o = csr_rdata;
                        end
                    end

                    4'h6, 4'h7: begin // PMEM_LD / PMEM_ST
                        pmem_req_load_o = 1'b1;
                        pmem_req_wen_o  = (op == 4'h7);
                        stall_exec_o    = 1'b1;
                    end

                    4'h8: begin // PIN_SET
                        if (ir_i[11]) begin
                            if (timer_i == deadline_i) begin
                                pin_wr_o    = 1'b1;
                                pin_oe_o    = ir_i[10];
                                pin_mask4_o = ir_i[9:6];
                                pin_val4_o  = ir_i[5:2];
                                pin_grp_o   = ir_i[1:0];
                            end else begin
                                dl_pin_arm_o = 1'b1;
                            end
                        end else begin
                            pin_wr_o    = 1'b1;
                            pin_oe_o    = ir_i[10];
                            pin_mask4_o = ir_i[9:6];
                            pin_val4_o  = ir_i[5:2];
                            pin_grp_o   = ir_i[1:0];
                        end
                    end

                    4'h9: begin // PIN_RD
                        case (pin_rd_src)
                            3'd0: pin_rd_val = {8'd0, p_cond_i};
                            3'd1: pin_rd_val = {11'd0, i_cond_i};
                            3'd2: pin_rd_val = {8'd0, uio_oe_i};
                            3'd3: pin_rd_val = {15'd0, status_i[1]};
                            3'd4: pin_rd_val = {15'd0, pat_hit_i};
                            3'd5: pin_rd_val = {12'd0, trig_bus_i};
                            default: pin_rd_val = 16'd0;
                        endcase
                        if ((pin_rd_src <= 3'd2) && (pin_rd_mask != 6'h3F)) begin
                            pin_rd_val = pin_rd_val & {10'd0, pin_rd_mask};
                        end
                        rf_wr_en_o   = 1'b1;
                        rf_wr_data_o = pin_rd_val;
                        flag_z_wr_o  = 1'b1;
                        flag_z_val_o = (pin_rd_val == 16'd0);
                    end

                    4'hA: begin // SHIFT_TX
                        if (ir_i[8] && tx_full_i) begin
                            stall_exec_o = 1'b1;
                        end else begin
                            tx_cmd_push_o = 1'b1;
                        end
                    end

                    4'hB: begin // SHIFT_RX
                        rx_cmd_arm_o = 1'b1;
                        if (ir_i[8]) begin
                            if (rx_ready_i) begin
                                rx_cmd_pop_o = 1'b1;
                                rf_wr_en_o   = 1'b1;
                                rf_wr_data_o = rx_head_word_i;
                                flag_z_wr_o  = 1'b1;
                                flag_z_val_o = (rx_head_word_i == 16'd0);
                            end else begin
                                wait_rx_load_o = 1'b1;
                                wait_rx_cfg_o  = {f_r1, ir_i[2], 2'b00};
                                stall_exec_o   = 1'b1;
                            end
                        end else if (rx_ready_i) begin
                            rx_cmd_pop_o = 1'b1;
                            rf_wr_en_o   = 1'b1;
                            rf_wr_data_o = rx_head_word_i;
                            flag_z_wr_o  = 1'b1;
                            flag_z_val_o = (rx_head_word_i == 16'd0);
                        end
                    end

                    4'hC: begin // WAIT_EV
                        wait_ev_load_o = 1'b1;
                        wait_ev_cfg_o  = ir_i[11:0];
                        stall_exec_o   = 1'b1;
                    end

                    4'hD: begin // TIME_OP
                        case (ir_i[8:6])
                            3'd0: begin // DL_NOW
                                dl_wr_en_o  = 1'b1;
                                dl_wr_val_o = timer_i + {18'd0, ir_i[5:0]};
                            end
                            3'd1: begin // DL_ADD_R
                                dl_wr_en_o  = 1'b1;
                                dl_wr_val_o = deadline_i + {8'd0, val_r1};
                            end
                            3'd2: begin // DL_ADD_TICK
                                dl_wr_en_o  = 1'b1;
                                dl_wr_val_o = deadline_i + {2'b00, dl_tick_mul[29:8]};
                            end
                            3'd3: begin // RD_TMR_LO
                                rf_wr_en_o   = 1'b1;
                                rf_wr_data_o = timer_i[15:0];
                            end
                            3'd4: begin // RD_TMR_HI
                                rf_wr_en_o   = 1'b1;
                                rf_wr_data_o = {8'd0, timer_i[23:16]};
                            end
                            3'd5: begin // WAIT_CYC
                                if (ir_i[5:0] != 6'd0) begin
                                    wait_cyc_load_o = 1'b1;
                                    wait_cyc_val_o  = ir_i[5:0];
                                    stall_exec_o    = 1'b1;
                                end
                            end
                            3'd6: nco_rst_o = 1'b1;
                            3'd7: begin // DL_SET_R
                                dl_wr_en_o  = 1'b1;
                                dl_wr_val_o = {deadline_i[23:16], val_r1};
                            end
                        endcase
                    end

                    4'hE: begin // CTRL_J
                        case (ir_i[11:10])
                            2'd0: begin // JMP
                                branch_taken_o  = 1'b1;
                                branch_target_o = f_imm8;
                            end
                            2'd1: begin // CALL
                                stack_push_o    = 1'b1;
                                branch_taken_o  = 1'b1;
                                branch_target_o = f_imm8;
                            end
                            2'd2: begin // JMP_IND
                                branch_taken_o  = 1'b1;
                                branch_target_o = jmp_ind_val[7:0];
                            end
                            2'd3: begin // LOOP_END
                                if (loop_cnt_i > 8'd1) begin
                                    loop_dec_en_o   = 1'b1;
                                    branch_taken_o  = 1'b1;
                                    branch_target_o = f_imm8;
                                end
                            end
                        endcase
                    end

                    4'hF: begin // BR_COND
                        if (f_sub4 == 4'hE) begin
                            r7_djnz_dec_o = 1'b1;
                            flag_z_wr_o   = 1'b1;
                            flag_z_val_o  = ((r7_i - 16'd1) == 16'd0);
                        end
                        if (br_cond_hit) begin
                            branch_taken_o  = 1'b1;
                            branch_target_o = f_imm8;
                        end
                    end
                endcase
            end
        end
    end

    wire _unused = &{
        wait_rx_cfg_i[1:0], jmp_ind_val[15:8], wev_arg[7:4], sub_rr[16], dl_tick_mul[7:0], 1'b0
    };

endmodule

`default_nettype wire
