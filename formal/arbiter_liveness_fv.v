`default_nettype none

module arbiter_liveness_fv (
    input wire        clk,
    input wire        rst_n,
    input wire [3:0]  req_i,
    input wire [3:0]  wen_i,
    input wire [35:0] addr_i,
    input wire [63:0] din_i,
    input wire [63:0] bm_i,
    input wire [15:0] pmem_lo_dout_i,
    input wire [15:0] pmem_hi_dout_i
);
    wire [1:0]  rr_ptr_q;
    wire        grant_valid;
    wire [1:0]  grant_port;
    wire [3:0]  gnt_o;
    wire        grant_wen;
    wire [8:0]  grant_addr;
    wire [15:0] grant_din;
    wire [15:0] grant_bm;

    wire [3:0]  rvalid_o;
    wire [15:0] rdata_o;
    wire        pmem_lo_men_o, pmem_hi_men_o, pmem_wen_o, pmem_ren_o;
    wire [7:0]  pmem_addr_o;
    wire [15:0] pmem_din_o, pmem_bm_o;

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

    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;

    always @(*) begin
        if (!f_past_valid) assume(!rst_n);
    end

    // Track per-port wait cycles when a request is held without grant
    reg [2:0] wait_cnt [0:3];
    integer p;

    always @(posedge clk) begin
        if (!rst_n) begin
            for (p = 0; p < 4; p = p + 1) wait_cnt[p] <= 3'd0;
        end else begin
            for (p = 0; p < 4; p = p + 1) begin
                if (!req_i[p] || gnt_o[p]) begin
                    wait_cnt[p] <= 3'd0;
                end else if (wait_cnt[p] < 3'd7) begin
                    wait_cnt[p] <= wait_cnt[p] + 3'd1;
                end
            end
        end
    end

    wire [1:0] dist_p0 = 2'd0 - rr_ptr_q;
    wire [1:0] dist_p1 = 2'd1 - rr_ptr_q;
    wire [1:0] dist_p2 = 2'd2 - rr_ptr_q;
    wire [1:0] dist_p3 = 2'd3 - rr_ptr_q;

    always @(posedge clk) begin
        // Combinational grant mutual exclusion & validity invariants (hold even before reset latches)
        assert($countones(gnt_o) <= 1);
        assert((gnt_o & ~req_i) == 4'b0000);
        assert((req_i == 4'b0000) || (gnt_o != 4'b0000));

        // Registered output invariants hold from the very first reset clock onward
        if (f_past_valid) begin
            assert($countones(rvalid_o) <= 1);
            assert(!(pmem_lo_men_o && pmem_hi_men_o));
            assert(!(pmem_wen_o && pmem_ren_o));
            if (!$past(rst_n)) begin
                assert(rr_ptr_q == 2'd0);
                assert(rvalid_o == 4'b0000);
                assert(pmem_lo_men_o == 1'b0);
                assert(pmem_hi_men_o == 1'b0);
            end
        end

        // Exact inductive starvation-freedom invariant: wait_cnt[p] + dist(rr_ptr -> p) <= 3 cycles
        if (f_past_valid && rst_n) begin
            if (wait_cnt[0] != 3'd0) assert(({1'b0, wait_cnt[0]} + {2'd0, dist_p0}) <= 4'd3);
            if (wait_cnt[1] != 3'd0) assert(({1'b0, wait_cnt[1]} + {2'd0, dist_p1}) <= 4'd3);
            if (wait_cnt[2] != 3'd0) assert(({1'b0, wait_cnt[2]} + {2'd0, dist_p2}) <= 4'd3);
            if (wait_cnt[3] != 3'd0) assert(({1'b0, wait_cnt[3]} + {2'd0, dist_p3}) <= 4'd3);
            assert(wait_cnt[0] <= 3'd3);
            assert(wait_cnt[1] <= 3'd3);
            assert(wait_cnt[2] <= 3'd3);
            assert(wait_cnt[3] <= 3'd3);
        end
    end
endmodule
