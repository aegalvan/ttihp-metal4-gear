/*
 * Copyright (c) 2026 Adolfo Galvan (Team Metal Four)
 * SPDX-License-Identifier: Apache-2.0
 *
 * pe_core_reg.v — Register file (R0-R7), 4-deep call stack, CSRs, 24-bit
 * deadline/timer control, and 2-entry IMEM prefetch skid buffer for WireForge-16 v2.
 */

`default_nettype none

module pe_core_reg (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst_i,
    input  wire        run_en_i,
    input  wire        step_pulse_i,

    // IMEM synchronous read data & skid control
    input  wire [15:0] imem_dout_i,
    input  wire        stall_exec_i,
    input  wire        branch_taken_i,
    input  wire [7:0]  branch_target_i,
    input  wire        halt_insn_i,

    // Register file & flag updates
    input  wire        rf_wr_en_i,
    input  wire [2:0]  rf_wr_addr_i,
    input  wire [15:0] rf_wr_data_i,
    input  wire        r7_djnz_dec_i,
    input  wire        flag_z_wr_i,
    input  wire        flag_z_val_i,
    input  wire        flag_c_wr_i,
    input  wire        flag_c_val_i,

    // Status bits & pulses
    input  wire [4:0]  status_set_i,
    input  wire        status_w1c_en_i,
    input  wire [4:0]  status_w1c_mask_i,

    // Call stack & HW loop
    input  wire        stack_push_i,
    input  wire [7:0]  stack_push_pc_i,
    input  wire        stack_pop_i,
    input  wire        loop_set_en_i,
    input  wire [7:0]  loop_set_cnt_i,
    input  wire        loop_dec_en_i,

    // Wait / PMEM / Stall counters
    input  wire        wait_cyc_load_i,
    input  wire [5:0]  wait_cyc_val_i,
    input  wire        wait_ev_load_i,
    input  wire [11:0] wait_ev_cfg_i,  // {ev3[2:0], use_to, arg8[7:0]}
    input  wire        wait_ev_clear_i,
    input  wire        wait_ev_dec_i,
    input  wire        wait_rx_load_i,
    input  wire [5:0]  wait_rx_cfg_i,  // {rd[2:0], abort_to, unused[1:0]}
    input  wire        wait_rx_clear_i,
    input  wire        pmem_req_load_i,
    input  wire        pmem_req_wen_i,
    input  wire [2:0]  pmem_req_rd_i,
    input  wire [2:0]  pmem_req_ra_i,
    input  wire        pmem_req_pinc_i,
    input  wire [8:0]  pmem_req_addr_i,
    input  wire        pmem_gnt_i,
    input  wire        pmem_rvalid_i,
    input  wire [15:0] pmem_rdata_i,

    // Deadline & deferred PIN_SET @DEADLINE
    input  wire        dl_wr_en_i,
    input  wire [23:0] dl_wr_val_i,
    input  wire        dl_pin_arm_i,
    input  wire [10:0] dl_pin_args_i, // {oe, mask4, val4, grp2}
    input  wire        dl_pin_clear_i,

    // CSR writes
    input  wire        csr_wr_en_i,
    input  wire [7:0]  csr_wr_addr_i,
    input  wire [15:0] csr_wr_data_i,
    input  wire        irq_host_set_i,
    input  wire [7:0]  irq_host_code_i,

    // Outputs
    output reg         halted_q,
    output reg         single_step_armed_q,
    output reg  [7:0]  fetch_pc_q,
    output reg         imem_ren_q,
    output reg  [15:0] ir_q,
    output reg  [7:0]  ir_pc_q,
    output reg         ir_valid_q,

    output reg  [15:0] r0_q, r1_q, r2_q, r3_q, r4_q, r5_q, r6_q, r7_q,
    output reg         flag_z_q,
    output reg         flag_c_q,
    output reg  [4:0]  status_q,
    output wire [7:0]  stack_top_o,
    output reg  [7:0]  loop_start_q,
    output reg  [7:0]  loop_end_q,
    output reg  [7:0]  loop_cnt_q,

    output reg  [5:0]  wait_cyc_q,
    output reg         wait_ev_active_q,
    output reg  [11:0] wait_ev_cfg_q,
    output reg         wait_rx_active_q,
    output reg  [5:0]  wait_rx_cfg_q,
    output reg         pmem_wait_gnt_q,
    output reg         pmem_wait_rvalid_q,
    output reg         pmem_req_wen_q,
    output reg  [2:0]  pmem_req_rd_q,
    output reg  [2:0]  pmem_req_ra_q,
    output reg         pmem_req_pinc_q,
    output reg  [8:0]  pmem_req_addr_q,

    output reg  [23:0] deadline_q,
    output reg         dl_pin_pend_q,
    output reg  [10:0] dl_pin_args_q,

    // CSR bank
    output reg  [15:0] bit_div_int_q,
    output reg  [7:0]  bit_div_frac_q,
    output reg  [9:0]  dpll_cfg_q,
    output reg  [13:0] codec_cfg_q,
    output reg  [15:0] pin_map_tx_q,
    output reg  [15:0] pin_map_rx_q,
    output reg  [13:0] pin_own_mask_q,
    output reg  [12:0] pat_mask_q,
    output reg  [12:0] pat_val_q,
    output reg  [2:0]  pat_cfg_q,
    output reg  [15:0] trace_cfg_q,
    output reg  [15:0] host_mailbox_q
);

    reg [7:0] call_stack [0:3];
    reg [2:0] sp_q;
    assign stack_top_o = (sp_q != 3'd0) ? call_stack[sp_q[1:0] - 2'd1] : 8'd0;

    // 2-entry IMEM prefetch skid buffer for zero-bubble stall resume
    reg [15:0] skid_word [0:1];
    reg [7:0]  skid_pc   [0:1];
    reg [1:0]  skid_cnt_q;
    reg        sram_out_valid_q;
    reg [7:0]  sram_out_pc_q;
    reg        run_en_prev_q;

    wire start_trigger = (run_en_i && !run_en_prev_q) || step_pulse_i;
    wire consume_ir    = !halted_q && !stall_exec_i && !branch_taken_i && !halt_insn_i &&
                         (ir_valid_q ? 1'b1 : 1'b1);
    wire refill_now    = !halted_q && ir_valid_q && !stall_exec_i && branch_taken_i;

    // Track skid + in-flight SRAM word count
    wire have_next_insn = (skid_cnt_q != 2'd0) || sram_out_valid_q;
    wire can_advance_ir = !halted_q && (!ir_valid_q || (!stall_exec_i && !branch_taken_i && !halt_insn_i));
    wire take_from_skid = can_advance_ir && (skid_cnt_q != 2'd0);
    wire take_from_sram = can_advance_ir && (skid_cnt_q == 2'd0) && sram_out_valid_q;
    wire push_to_skid   = sram_out_valid_q && !take_from_sram && (skid_cnt_q < 2'd2);
    wire [1:0] next_skid_cnt = skid_cnt_q + (push_to_skid ? 2'd1 : 2'd0) - (take_from_skid ? 2'd1 : 2'd0);
    wire issue_fetch    = !halted_q && !halt_insn_i &&
                          (({1'b0, next_skid_cnt} + {2'b0, imem_ren_q}) < 3'd2);

    integer idx;

    always @(posedge clk) begin
        if (!rst_n || soft_rst_i) begin
            halted_q            <= 1'b1;
            single_step_armed_q <= 1'b0;
            run_en_prev_q       <= 1'b0;
            fetch_pc_q          <= 8'd0;
            imem_ren_q          <= 1'b0;
            sram_out_valid_q    <= 1'b0;
            sram_out_pc_q       <= 8'd0;
            skid_cnt_q          <= 2'd0;
            skid_word[0]        <= 16'd0;
            skid_word[1]        <= 16'd0;
            skid_pc[0]          <= 8'd0;
            skid_pc[1]          <= 8'd0;
            ir_q                <= 16'd0;
            ir_pc_q             <= 8'd0;
            ir_valid_q          <= 1'b0;

            r0_q <= 16'd0; r1_q <= 16'd0; r2_q <= 16'd0; r3_q <= 16'd0;
            r4_q <= 16'd0; r5_q <= 16'd0; r6_q <= 16'd0; r7_q <= 16'd0;
            flag_z_q            <= 1'b0;
            flag_c_q            <= 1'b0;
            status_q            <= 5'd0;
            sp_q                <= 3'd0;
            for (idx = 0; idx < 4; idx = idx + 1) call_stack[idx] <= 8'd0;
            loop_start_q        <= 8'd0;
            loop_end_q          <= 8'd0;
            loop_cnt_q          <= 8'd0;

            wait_cyc_q          <= 6'd0;
            wait_ev_active_q    <= 1'b0;
            wait_ev_cfg_q       <= 12'd0;
            wait_rx_active_q    <= 1'b0;
            wait_rx_cfg_q       <= 6'd0;
            pmem_wait_gnt_q     <= 1'b0;
            pmem_wait_rvalid_q  <= 1'b0;
            pmem_req_wen_q      <= 1'b0;
            pmem_req_rd_q       <= 3'd0;
            pmem_req_ra_q       <= 3'd0;
            pmem_req_pinc_q     <= 1'b0;
            pmem_req_addr_q     <= 9'd0;

            deadline_q          <= 24'd0;
            dl_pin_pend_q       <= 1'b0;
            dl_pin_args_q       <= 11'd0;

            bit_div_int_q       <= 16'd10;
            bit_div_frac_q      <= 8'd0;
            dpll_cfg_q          <= 10'd0;
            codec_cfg_q         <= 14'd0;
            pin_map_tx_q        <= 16'h0210;
            pin_map_rx_q        <= 16'h0010;
            pin_own_mask_q      <= 14'h3FFF;
            pat_mask_q          <= 13'd0;
            pat_val_q           <= 13'd0;
            pat_cfg_q           <= 3'd0;
            trace_cfg_q         <= 16'd0;
            host_mailbox_q      <= 16'd0;
        end else begin
            run_en_prev_q <= run_en_i;

            // Sticky status flags (hardware set | existing) & ~W1C
            if (status_w1c_en_i) begin
                status_q <= (status_q & ~status_w1c_mask_i) | status_set_i;
            end else begin
                status_q <= status_q | status_set_i;
            end

            // Pipeline control (host halt check sits inside branch below so start_trigger takes priority)
            if (start_trigger) begin
                halted_q            <= 1'b0;
                single_step_armed_q <= step_pulse_i && !run_en_i;
                fetch_pc_q          <= 8'd0;
                imem_ren_q          <= 1'b1;
                sram_out_valid_q    <= 1'b0;
                skid_cnt_q          <= 2'd0;
                ir_valid_q          <= 1'b0;
            end else if (!run_en_i && !single_step_armed_q) begin
                halted_q         <= 1'b1;
                imem_ren_q       <= 1'b0;
                sram_out_valid_q <= 1'b0;
            end else if (!halted_q && ir_valid_q && !stall_exec_i && halt_insn_i) begin
                halted_q            <= 1'b1;
                single_step_armed_q <= 1'b0;
                imem_ren_q          <= 1'b0;
                sram_out_valid_q    <= 1'b0;
                skid_cnt_q          <= 2'd0;
                ir_valid_q          <= 1'b0;
            end else if (!halted_q && ir_valid_q && !stall_exec_i && single_step_armed_q) begin
                halted_q            <= 1'b1;
                single_step_armed_q <= 1'b0;
                imem_ren_q          <= 1'b0;
                sram_out_valid_q    <= 1'b0;
                skid_cnt_q          <= 2'd0;
                ir_valid_q          <= 1'b0;
            end else if (refill_now) begin
                fetch_pc_q       <= branch_target_i;
                imem_ren_q       <= 1'b1;
                sram_out_valid_q <= 1'b0;
                skid_cnt_q       <= 2'd0;
                ir_valid_q       <= 1'b0;
            end else if (!halted_q) begin
                sram_out_valid_q <= imem_ren_q;
                sram_out_pc_q    <= fetch_pc_q;

                if (take_from_skid) begin
                    ir_q       <= skid_word[0];
                    ir_pc_q    <= skid_pc[0];
                    ir_valid_q <= 1'b1;
                    if (skid_cnt_q == 2'd2) begin
                        skid_word[0] <= skid_word[1];
                        skid_pc[0]   <= skid_pc[1];
                        if (push_to_skid) begin
                            skid_word[1] <= imem_dout_i;
                            skid_pc[1]   <= sram_out_pc_q;
                        end
                    end else if (push_to_skid) begin
                        skid_word[0] <= imem_dout_i;
                        skid_pc[0]   <= sram_out_pc_q;
                    end
                    skid_cnt_q <= next_skid_cnt;
                end else if (take_from_sram) begin
                    ir_q       <= imem_dout_i;
                    ir_pc_q    <= sram_out_pc_q;
                    ir_valid_q <= 1'b1;
                    skid_cnt_q <= next_skid_cnt;
                end else begin
                    if (push_to_skid) begin
                        skid_word[skid_cnt_q[0]] <= imem_dout_i;
                        skid_pc[skid_cnt_q[0]]   <= sram_out_pc_q;
                    end
                    skid_cnt_q <= next_skid_cnt;
                    if (!stall_exec_i && ir_valid_q) begin
                        ir_valid_q <= 1'b0;
                    end
                end

                if (imem_ren_q) begin
                    fetch_pc_q <= fetch_pc_q + 8'd1;
                end
                imem_ren_q <= issue_fetch;
            end else begin
                imem_ren_q       <= 1'b0;
                sram_out_valid_q <= 1'b0;
            end

            // Register file writes (instruction writeback, PMEM_LD return, post_inc, or DJNZ R7)
            if (pmem_wait_rvalid_q && pmem_rvalid_i) begin
                case (pmem_req_rd_q)
                    3'd0: r0_q <= pmem_rdata_i;
                    3'd1: r1_q <= pmem_rdata_i;
                    3'd2: r2_q <= pmem_rdata_i;
                    3'd3: r3_q <= pmem_rdata_i;
                    3'd4: r4_q <= pmem_rdata_i;
                    3'd5: r5_q <= pmem_rdata_i;
                    3'd6: r6_q <= pmem_rdata_i;
                    3'd7: r7_q <= pmem_rdata_i;
                endcase
                if (pmem_req_pinc_q && (pmem_req_ra_q != pmem_req_rd_q)) begin
                    case (pmem_req_ra_q)
                        3'd0: r0_q <= r0_q + 16'd1;
                        3'd1: r1_q <= r1_q + 16'd1;
                        3'd2: r2_q <= r2_q + 16'd1;
                        3'd3: r3_q <= r3_q + 16'd1;
                        3'd4: r4_q <= r4_q + 16'd1;
                        3'd5: r5_q <= r5_q + 16'd1;
                        3'd6: r6_q <= r6_q + 16'd1;
                        3'd7: r7_q <= r7_q + 16'd1;
                    endcase
                end
            end else if (pmem_wait_gnt_q && pmem_gnt_i && pmem_req_wen_q && pmem_req_pinc_q) begin
                case (pmem_req_ra_q)
                    3'd0: r0_q <= r0_q + 16'd1;
                    3'd1: r1_q <= r1_q + 16'd1;
                    3'd2: r2_q <= r2_q + 16'd1;
                    3'd3: r3_q <= r3_q + 16'd1;
                    3'd4: r4_q <= r4_q + 16'd1;
                    3'd5: r5_q <= r5_q + 16'd1;
                    3'd6: r6_q <= r6_q + 16'd1;
                    3'd7: r7_q <= r7_q + 16'd1;
                endcase
            end else if (rf_wr_en_i) begin
                case (rf_wr_addr_i)
                    3'd0: r0_q <= rf_wr_data_i;
                    3'd1: r1_q <= rf_wr_data_i;
                    3'd2: r2_q <= rf_wr_data_i;
                    3'd3: r3_q <= rf_wr_data_i;
                    3'd4: r4_q <= rf_wr_data_i;
                    3'd5: r5_q <= rf_wr_data_i;
                    3'd6: r6_q <= rf_wr_data_i;
                    3'd7: r7_q <= rf_wr_data_i;
                endcase
            end else if (r7_djnz_dec_i) begin
                r7_q <= r7_q - 16'd1;
            end

            if (flag_z_wr_i) flag_z_q <= flag_z_val_i;
            if (flag_c_wr_i) flag_c_q <= flag_c_val_i;

            // Call stack
            if (stack_push_i && (sp_q < 3'd4)) begin
                call_stack[sp_q[1:0]] <= stack_push_pc_i;
                sp_q <= sp_q + 3'd1;
            end else if (stack_pop_i && (sp_q != 3'd0)) begin
                sp_q <= sp_q - 3'd1;
            end

            // Hardware loop
            if (loop_set_en_i) begin
                loop_cnt_q   <= loop_set_cnt_i;
                loop_start_q <= ir_pc_q + 8'd1;
            end else if (loop_dec_en_i && (loop_cnt_q > 8'd1)) begin
                loop_cnt_q <= loop_cnt_q - 8'd1;
            end

            // Stall state machines
            if (wait_cyc_load_i) begin
                wait_cyc_q <= wait_cyc_val_i;
            end else if (wait_cyc_q != 6'd0) begin
                wait_cyc_q <= wait_cyc_q - 6'd1;
            end

            if (wait_ev_load_i) begin
                wait_ev_active_q <= 1'b1;
                wait_ev_cfg_q    <= wait_ev_cfg_i;
            end else if (wait_ev_clear_i) begin
                wait_ev_active_q <= 1'b0;
            end else if (wait_ev_dec_i) begin
                wait_ev_cfg_q[7:0] <= wait_ev_cfg_q[7:0] - 8'd1;
            end

            if (wait_rx_load_i) begin
                wait_rx_active_q <= 1'b1;
                wait_rx_cfg_q    <= wait_rx_cfg_i;
            end else if (wait_rx_clear_i) begin
                wait_rx_active_q <= 1'b0;
            end

            if (pmem_req_load_i) begin
                pmem_wait_gnt_q  <= 1'b1;
                pmem_req_wen_q   <= pmem_req_wen_i;
                pmem_req_rd_q    <= pmem_req_rd_i;
                pmem_req_ra_q    <= pmem_req_ra_i;
                pmem_req_pinc_q  <= pmem_req_pinc_i;
                pmem_req_addr_q  <= pmem_req_addr_i;
            end else begin
                if (pmem_wait_gnt_q && pmem_gnt_i) begin
                    pmem_wait_gnt_q <= 1'b0;
                    if (!pmem_req_wen_q) begin
                        pmem_wait_rvalid_q <= 1'b1;
                    end
                end
                if (pmem_wait_rvalid_q && pmem_rvalid_i) begin
                    pmem_wait_rvalid_q <= 1'b0;
                end
            end

            // Deadline & deferred PIN_SET @DEADLINE
            if (dl_wr_en_i) deadline_q <= dl_wr_val_i;
            if (dl_pin_arm_i) begin
                dl_pin_pend_q <= 1'b1;
                dl_pin_args_q <= dl_pin_args_i;
            end else if (dl_pin_clear_i) begin
                dl_pin_pend_q <= 1'b0;
            end

            // CSR writes
            if (csr_wr_en_i) begin
                case (csr_wr_addr_i)
                    8'h00: bit_div_int_q  <= csr_wr_data_i;
                    8'h01: bit_div_frac_q <= csr_wr_data_i[7:0];
                    8'h02: dpll_cfg_q     <= csr_wr_data_i[9:0];
                    8'h04: codec_cfg_q    <= csr_wr_data_i[13:0];
                    8'h05: pin_map_tx_q   <= csr_wr_data_i;
                    8'h06: pin_map_rx_q   <= csr_wr_data_i;
                    8'h07: pin_own_mask_q <= csr_wr_data_i[13:0];
                    8'h10: pat_mask_q     <= csr_wr_data_i[12:0];
                    8'h11: pat_val_q      <= csr_wr_data_i[12:0];
                    8'h12: pat_cfg_q      <= csr_wr_data_i[2:0];
                    8'h13: trace_cfg_q    <= csr_wr_data_i;
                    8'h14: loop_start_q   <= csr_wr_data_i[7:0];
                    8'h15: loop_end_q     <= csr_wr_data_i[7:0];
                    8'h16: loop_cnt_q     <= csr_wr_data_i[7:0];
                    8'h17: host_mailbox_q <= csr_wr_data_i;
                    8'h18: deadline_q[23:16] <= csr_wr_data_i[7:0];
                    default: ;
                endcase
            end else if (irq_host_set_i) begin
                host_mailbox_q[7:0] <= irq_host_code_i;
            end
        end
    end

    wire _unused = &{consume_ir, have_next_insn, branch_target_i, 1'b0};

endmodule

`default_nettype wire
