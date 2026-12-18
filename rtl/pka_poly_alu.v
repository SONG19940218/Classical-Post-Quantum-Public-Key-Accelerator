//==============================================================================
// Copyright K.K.
//
// Module      : pka_poly_alu
// Description : Polynomial and coefficient helper ALU for modular reductions and
//               transforms. Four-lane vector memory interface.
//
//==============================================================================

module pka_poly_alu #(
    parameter ACC_AW              = 16,
    parameter VEC_LANES           = 4
) (
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire                   s_cmd_valid,
    input  wire [3:0]             s_cmd_op,
    input  wire [ACC_AW-1:0]      s_cmd_opa,
    input  wire [ACC_AW-1:0]      s_cmd_opb,
    input  wire [ACC_AW-1:0]      s_cmd_opr,
    input  wire [11:0]            s_cmd_len,

    output wire                   m_done,
    output wire [1:0]             m_error,

    output wire [VEC_LANES-1:0]   m_vec_req_valid,
    input  wire [VEC_LANES-1:0]   m_vec_req_ready,
    output wire [VEC_LANES-1:0]   m_vec_we,
    output wire [VEC_LANES*ACC_AW-1:0] m_vec_addr,
    output wire [VEC_LANES*4-1:0] m_vec_be,
    output wire [VEC_LANES*32-1:0] m_vec_wdata,
    input  wire [VEC_LANES-1:0]   m_vec_rsp_valid,
    output wire [VEC_LANES-1:0]   m_vec_rsp_ready,
    input  wire [VEC_LANES*32-1:0] m_vec_rsp_rdata,

    output wire                   arith_req_valid,
    input  wire                   arith_req_ready,
    output wire [3:0]             arith_op,
    output wire [1:0]             arith_mod_sel,
    output wire [3:0]             arith_aux_d,
    output wire [4*48-1:0]        arith_a,
    output wire [4*48-1:0]        arith_b,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [4*96-1:0]        arith_rsp_data
    /* verilator lint_on UNUSEDSIGNAL */,

    output wire [95:0]            wmac_a,
    output wire [95:0]            wmac_b,
    output wire [95:0]            wmac_c,
    output wire [95:0]            wmac_d,
    output wire [95:0]            wmac_e,
    input  wire [95:0]            wmac_sum
);

    localparam [3:0] OP_ADD     = 4'd0;
    localparam [3:0] OP_SUB     = 4'd1;
    localparam [3:0] OP_NEG     = 4'd2;
    localparam [3:0] OP_REDUCE  = 4'd3;
    localparam [3:0] OP_CSUBQ   = 4'd4;
    localparam [3:0] OP_CHKNORM = 4'd6;
    localparam [3:0] OP_SQRSUM  = 4'd7;
    localparam [3:0] OP_SET_Q   = 4'd8;
    localparam [3:0] OP_SET_BND = 4'd9;
    localparam [3:0] OP_MASK    = 4'd10;
    localparam [3:0] OP_BSUB    = 4'd11;
    localparam [3:0] OP_BADD    = 4'd12;
    localparam [3:0] S_IDLE    = 4'd0;
    localparam [3:0] S_RA_REQ  = 4'd1;
    localparam [3:0] S_RA_WAIT = 4'd2;
    localparam [3:0] S_RB_REQ  = 4'd3;
    localparam [3:0] S_RB_WAIT = 4'd4;
    localparam [3:0] S_WR_REQ  = 4'd5;
    localparam [3:0] S_EVAL    = 4'd6;
    localparam [3:0] S_SUM_REQ = 4'd7;
    localparam [3:0] S_DONE    = 4'd8;
    localparam [3:0] S_SQ_REQ  = 4'd9;
    localparam [3:0] S_SQ_EVAL = 4'd10;

    localparam integer LP_ITER_4 = 4;
    integer ri;
    integer ri_1;
    integer ri_2;
    integer ri_3;
    integer rl;
    integer rl_1;
    integer     ar;
    integer ar_1;
    integer pi;
    integer pi_1;
    integer pi_2;
    integer pi_3;
    integer pl;

    genvar gv_rsp;
    genvar gv;

    wire [15:0] rem_c;
    wire [3:0]  act_mask_c;
    wire [2:0]  act_cnt_c;
    wire [3:0]  sent_next_c;
    wire [3:0]  rsp_hs_c;
    wire [3:0]  got_next_c;
    wire        all_sent_c;
    wire        all_got_c;
    wire [31:0] mk_mask_w;
    wire [31:0] vec_rsp_lane [0:3];
    wire [63:0] arith_rsp_l64 [0:3];
    wire      rst_n_s;

    reg  [3:0]            st;
    reg  [3:0]            op_r;
    reg  [ACC_AW-1:0]     opa_r, opb_r, opr_r;
    reg  [15:0]           n_r;
    reg  [15:0]           idx_r;
    reg  [31:0]           q_r;
    reg  [31:0]           bnd_r;
    reg  [11:0]           mk_r;
    reg  [31:0]           bor_r;
    reg  [31:0]           cry_r;
    reg  [63:0]           acc_r;
    reg                   done_r;
    reg                   err_norm_r;
    reg                   err_len_r;
    reg                   two_op_r;
    reg  [3:0]            sent_mask_r;
    reg  [3:0]            got_mask_r;
    reg  [31:0]           a_data [0:3];
    reg  [31:0]           b_data [0:3];
    reg  [63:0]           sq_prod_r [0:3];
    reg  [95:0]           wmac_a_c;
    reg  [95:0]           wmac_b_c;
    reg  [95:0]           wmac_c_c;
    reg  [95:0]           wmac_d_c;
    reg  [95:0]           wmac_e_c;
    reg [3:0] req_valid_c;
    reg [3:0] req_we_c;
    reg [3:0] rsp_ready_c;
    reg [ACC_AW-1:0] req_addr_c [0:3];
    reg [31:0] req_wdata_c [0:3];
    reg [31:0] res_lane [0:3];
    reg [31:0] next_bor_c;
    reg [31:0] next_cry_c;
    reg [31:0] lane_da;
    reg [31:0] lane_db;
    reg [32:0] lane_opa;
    reg [32:0] lane_opb;
    reg        lane_cin;
    reg [32:0] lane_add;
    reg [47:0] arith_a_arr [0:3];
    reg [47:0] arith_b_arr [0:3];
    reg [15:0] adv_idx;
    reg [2:0] rst_sync_r;

assign rem_c = n_r[15:0] - idx_r;
assign act_mask_c = (rem_c >= 16'd4) ? 4'b1111 :
                    (rem_c == 16'd3) ? 4'b0111 :
                    (rem_c == 16'd2) ? 4'b0011 :
                    (rem_c == 16'd1) ? 4'b0001 : 4'b0000;
assign act_cnt_c = (rem_c >= 16'd4) ? 3'd4 : rem_c[2:0];


// Datapath combinational evaluation for four lanes. Every operation shares
// one 33-bit add/sub unit per lane: operands and carry-in are muxed by the
// active opcode instead of building a separate adder for each arithmetic op.

assign mk_mask_w = (32'd1 << mk_r[4:0]) - 32'd1;

always @(*)
begin
    next_bor_c = bor_r;
    next_cry_c = cry_r;
    lane_da    = 32'd0;
    lane_db    = 32'd0;
    lane_opa   = 33'd0;
    lane_opb   = 33'd0;
    lane_cin   = 1'b0;
    lane_add   = 33'd0;
    for (rl = 0; rl < LP_ITER_4; rl = rl + 1)
        res_lane[rl] = 32'd0;
    for (rl_1 = 0; rl_1 < LP_ITER_4; rl_1 = rl_1 + 1)
    begin
        if (act_mask_c[rl_1])
        begin
            lane_da  = a_data[rl_1];
            lane_db  = b_data[rl_1];
            lane_opa = {1'b0, lane_da};
            lane_opb = 33'd0;
            lane_cin = 1'b0;
            case (op_r)
            OP_ADD: begin
                lane_opb = {1'b0, lane_db};
            end
            OP_SUB: begin
                lane_opb = ~{1'b0, lane_db};
                lane_cin = 1'b1;
            end
            OP_NEG: begin
                lane_opa = 33'd0;
                lane_opb = ~{1'b0, lane_da};
                lane_cin = 1'b1;
            end
            OP_REDUCE: begin
                if (lane_da[31])
                begin
                    lane_opb = {1'b0, q_r};
                end
                else if (lane_da >= q_r)
                begin
                    lane_opb = ~{1'b0, q_r};
                    lane_cin = 1'b1;
                end
            end
            OP_CSUBQ: begin
                if (lane_da >= q_r)
                begin
                    lane_opb = ~{1'b0, q_r};
                    lane_cin = 1'b1;
                end
            end
            OP_BSUB: begin
                lane_opb = ~{1'b0, lane_db};
                lane_cin = ~next_bor_c[0];
            end
            OP_BADD: begin
                lane_opb = {1'b0, lane_db};
                lane_cin = next_cry_c[0];
            end
            default: begin
                lane_opa = {1'b0, lane_da};
                lane_opb = 33'd0;
                lane_cin = 1'b0;
            end
            endcase
            lane_add = lane_opa + lane_opb + {32'd0, lane_cin};
            case (op_r)
            OP_MASK: begin
                if ((idx_r + rl_1[15:0]) < (mk_r >> 5))
                begin
                    res_lane[rl_1] = lane_da;
                end
                else if ((idx_r + rl_1[15:0]) == (mk_r >> 5))
                begin
                    res_lane[rl_1] = lane_da & mk_mask_w;
                end
                else
                begin
                    res_lane[rl_1] = 32'd0;
                end
            end
            OP_BSUB: begin
                res_lane[rl_1] = lane_add[31:0];
                next_bor_c   = {31'd0, lane_add[32]};
            end
            OP_BADD: begin
                res_lane[rl_1] = lane_add[31:0];
                next_cry_c   = {31'd0, lane_add[32]};
            end
            default: begin
                res_lane[rl_1] = lane_add[31:0];
            end
            endcase
        end
    end
end

assign rsp_hs_c = m_vec_rsp_valid & rsp_ready_c;
assign got_next_c = got_mask_r | rsp_hs_c;
assign all_got_c = ((got_next_c & act_mask_c) == act_mask_c) && (act_mask_c != 4'h0);
assign sent_next_c = sent_mask_r | (req_valid_c & m_vec_req_ready);
assign all_sent_c = ((sent_next_c & act_mask_c) == act_mask_c) && (act_mask_c != 4'h0);

// Four active lane products plus the running accumulator are summed by the
// shared 96-bit word MAC/accumulate primitive in pka_bignum_basic_unit.
always @(*)
begin
    wmac_a_c = 96'd0;
    wmac_b_c = 96'd0;
    wmac_c_c = 96'd0;
    wmac_d_c = 96'd0;
    wmac_e_c = 96'd0;
    if (st == S_SQ_EVAL)
    begin
        wmac_a_c = {32'd0, acc_r};
        wmac_b_c = {32'd0, (act_mask_c[0] ? sq_prod_r[0] : 64'd0)};
        wmac_c_c = {32'd0, (act_mask_c[1] ? sq_prod_r[1] : 64'd0)};
        wmac_d_c = {32'd0, (act_mask_c[2] ? sq_prod_r[2] : 64'd0)};
        wmac_e_c = {32'd0, (act_mask_c[3] ? sq_prod_r[3] : 64'd0)};
    end
end

assign wmac_a = wmac_a_c;
assign wmac_b = wmac_b_c;
assign wmac_c = wmac_c_c;
assign wmac_d = wmac_d_c;
assign wmac_e = wmac_e_c;

generate
    for (gv_rsp = 0; gv_rsp < LP_ITER_4; gv_rsp = gv_rsp + 1) begin : g_rsp_split
        assign vec_rsp_lane[gv_rsp] = m_vec_rsp_rdata[gv_rsp*32 + 31 : gv_rsp*32];
        assign arith_rsp_l64[gv_rsp] = arith_rsp_data[gv_rsp*96 + 63 : gv_rsp*96];
    end
endgenerate

always @(*)
begin
    for (ar = 0; ar < LP_ITER_4; ar = ar + 1) begin
        arith_a_arr[ar] = 48'd0;
        arith_b_arr[ar] = 48'd0;
    end
    if (st == S_SQ_REQ) begin
        for (ar_1 = 0; ar_1 < LP_ITER_4; ar_1 = ar_1 + 1) begin
            if (act_mask_c[ar_1]) begin
                arith_a_arr[ar_1] = {16'd0, a_data[ar_1]};
                arith_b_arr[ar_1] = {16'd0, a_data[ar_1]};
            end
        end
    end
end

assign arith_req_valid = (st == S_SQ_REQ);
assign arith_op        = 4'd0;
assign arith_mod_sel   = 2'd0;
assign arith_aux_d     = 4'd0;
assign arith_a         = {arith_a_arr[3], arith_a_arr[2], arith_a_arr[1], arith_a_arr[0]};
assign arith_b         = {arith_b_arr[3], arith_b_arr[2], arith_b_arr[1], arith_b_arr[0]};

always @(*)
begin
    req_valid_c = 4'h0;
    req_we_c    = 4'h0;
    rsp_ready_c = 4'h0;
    for (ri = 0; ri < LP_ITER_4; ri = ri + 1)
    begin
        req_addr_c[ri]  = {ACC_AW{1'b0}};
        req_wdata_c[ri] = 32'h0;
    end
    case (st)
    S_RA_REQ:
    begin
        for (ri_1 = 0; ri_1 < LP_ITER_4; ri_1 = ri_1 + 1)
        begin
            if (act_mask_c[ri_1] && !sent_mask_r[ri_1])
            begin
                req_valid_c[ri_1] = 1'b1;
                req_addr_c[ri_1] = opa_r + idx_r[ACC_AW-1:0] + ri_1[ACC_AW-1:0];
            end
        end
    end
    S_RB_REQ:
    begin
        for (ri_2 = 0; ri_2 < LP_ITER_4; ri_2 = ri_2 + 1)
        begin
            if (act_mask_c[ri_2] && !sent_mask_r[ri_2])
            begin
                req_valid_c[ri_2] = 1'b1;
                req_addr_c[ri_2] = opb_r + idx_r[ACC_AW-1:0] + ri_2[ACC_AW-1:0];
            end
        end
    end
    S_WR_REQ:
    begin
        for (ri_3 = 0; ri_3 < LP_ITER_4; ri_3 = ri_3 + 1)
        begin
            if (act_mask_c[ri_3] && !sent_mask_r[ri_3])
            begin
                req_valid_c[ri_3] = 1'b1;
                req_we_c[ri_3] = 1'b1;
                req_addr_c[ri_3] = opr_r + idx_r[ACC_AW-1:0] + ri_3[ACC_AW-1:0];
                req_wdata_c[ri_3] = res_lane[ri_3];
            end
        end
    end
    S_SUM_REQ:
    begin
        if (!sent_mask_r[0])
        begin
            req_valid_c[0] = 1'b1;
            req_we_c[0] = 1'b1;
            req_addr_c[0] = opr_r;
            req_wdata_c[0] = acc_r[31:0];
        end
    end
    S_RA_WAIT:
    begin
        rsp_ready_c = act_mask_c & (~got_mask_r);
    end
    S_RB_WAIT:
    begin
        rsp_ready_c = act_mask_c & (~got_mask_r);
    end
    default:
    begin
        req_valid_c = 4'h0;
        rsp_ready_c = 4'h0;
    end
    endcase
end

assign m_vec_req_valid = req_valid_c;
assign m_vec_we = req_we_c;
assign m_vec_rsp_ready = rsp_ready_c;
assign m_vec_be = {16{1'b1}};
generate
    for (gv = 0; gv < VEC_LANES; gv = gv + 1) begin : g_vec_poly
        assign m_vec_addr[gv*ACC_AW + ACC_AW - 1 : gv*ACC_AW] = req_addr_c[gv];
        assign m_vec_wdata[gv*32 + 31 : gv*32] = req_wdata_c[gv];
    end
endgenerate

assign m_done  = done_r;
assign m_error = {1'b0, err_len_r | err_norm_r};

/* verilator lint_off SYNCASYNCNET */
always @(posedge clk or negedge rst_n)
begin
    if (!rst_n)
    begin
        rst_sync_r <= 3'b000;
    end
    else
    begin
        rst_sync_r <= {rst_sync_r[1:0], 1'b1};
    end
end
assign rst_n_s = rst_sync_r[2];
/* verilator lint_on SYNCASYNCNET */

always @(posedge clk or negedge rst_n_s)
begin
    if (!rst_n_s)
    begin
        st          <= S_IDLE;
        op_r        <= 4'd0;
        opa_r       <= {ACC_AW{1'b0}};
        opb_r       <= {ACC_AW{1'b0}};
        opr_r       <= {ACC_AW{1'b0}};
        n_r         <= 16'd0;
        idx_r       <= 16'd0;
        q_r         <= 32'd0;
        bnd_r       <= 32'd0;
        mk_r        <= 12'd0;
        bor_r       <= 32'd0;
        cry_r       <= 32'd0;
        acc_r       <= 64'd0;
        done_r      <= 1'b0;
        err_norm_r  <= 1'b0;
        err_len_r   <= 1'b0;
        two_op_r    <= 1'b0;
        sent_mask_r <= 4'h0;
        got_mask_r  <= 4'h0;
        for (pi = 0; pi < LP_ITER_4; pi = pi + 1)
        begin
            a_data[pi] <= 32'd0;
            b_data[pi] <= 32'd0;
            sq_prod_r[pi] <= 64'd0;
        end
    end
    else
    begin
        done_r <= 1'b0;
        case (st)
        S_IDLE:
        begin
            sent_mask_r <= 4'h0;
            got_mask_r  <= 4'h0;
            if (s_cmd_valid)
            begin
                err_norm_r <= 1'b0;
                err_len_r  <= 1'b0;
                op_r       <= s_cmd_op;
                opa_r      <= s_cmd_opa;
                opb_r      <= s_cmd_opb;
                opr_r      <= s_cmd_opr;
                idx_r      <= 16'd0;
                acc_r      <= 64'd0;
                bor_r      <= 32'd0;
                cry_r      <= 32'd0;
                if (s_cmd_op == OP_SET_Q)
                begin
                    q_r    <= {s_cmd_opb[15:0], s_cmd_opa[15:0]};
                    done_r <= 1'b1;
                end
                else if (s_cmd_op == OP_SET_BND)
                begin
                    bnd_r  <= {s_cmd_opb[15:0], s_cmd_opa[15:0]};
                    done_r <= 1'b1;
                end
                else if (s_cmd_op == OP_MASK)
                begin
                    mk_r     <= s_cmd_len;
                    n_r      <= {4'd0, ((s_cmd_len + 12'd31) >> 5)};
                    two_op_r <= 1'b0;
                    st       <= S_RA_REQ;
                end
                else if (s_cmd_len == 12'd0)
                begin
                    err_len_r <= 1'b1;
                    done_r    <= 1'b1;
                end
                else
                begin
                    n_r      <= {4'd0, s_cmd_len};
                    two_op_r <= (s_cmd_op == OP_ADD) || (s_cmd_op == OP_SUB) ||
                                (s_cmd_op == OP_BSUB) || (s_cmd_op == OP_BADD);
                    st       <= S_RA_REQ;
                end
            end
        end
        S_RA_REQ:
        begin
            if (all_sent_c)
            begin
                sent_mask_r <= 4'h0;
                got_mask_r  <= 4'h0;
                st          <= S_RA_WAIT;
            end
            else
            begin
                sent_mask_r <= sent_next_c;
            end
        end
        S_RA_WAIT:
        begin
            for (pi_1 = 0; pi_1 < LP_ITER_4; pi_1 = pi_1 + 1)
            begin
                if (rsp_hs_c[pi_1])
                begin
                    a_data[pi_1] <= vec_rsp_lane[pi_1];
                end
            end
            got_mask_r <= got_next_c;
            if (all_got_c)
            begin
                got_mask_r  <= 4'h0;
                sent_mask_r <= 4'h0;
                if (op_r == OP_CHKNORM)
                begin
                    st <= S_EVAL;
                end
                else if (op_r == OP_SQRSUM)
                begin
                    st <= S_SQ_REQ;
                end
                else if (two_op_r)
                begin
                    st <= S_RB_REQ;
                end
                else
                begin
                    st <= S_WR_REQ;
                end
            end
        end
        S_RB_REQ:
        begin
            if (all_sent_c)
            begin
                sent_mask_r <= 4'h0;
                got_mask_r <= 4'h0;
                st <= S_RB_WAIT;
            end
            else
            begin
                sent_mask_r <= sent_next_c;
            end
        end
        S_RB_WAIT:
        begin
            for (pi_2 = 0; pi_2 < LP_ITER_4; pi_2 = pi_2 + 1)
            begin
                if (rsp_hs_c[pi_2])
                begin
                    b_data[pi_2] <= vec_rsp_lane[pi_2];
                end
            end
            got_mask_r <= got_next_c;
            if (all_got_c)
            begin
                got_mask_r  <= 4'h0;
                sent_mask_r <= 4'h0;
                st <= S_WR_REQ;
            end
        end
        S_WR_REQ:
        begin
            if (all_sent_c)
            begin
                sent_mask_r <= 4'h0;
                bor_r <= next_bor_c;
                cry_r <= next_cry_c;
                adv_idx = idx_r + {13'd0, act_cnt_c};
                idx_r <= adv_idx;
                if (adv_idx >= n_r)
                begin
                    st <= S_DONE;
                end
                else
                begin
                    st <= S_RA_REQ;
                end
            end
            else
            begin
                sent_mask_r <= sent_next_c;
            end
        end
        S_EVAL:
        begin
            if (op_r == OP_CHKNORM)
            begin
                for (pl = 0; pl < LP_ITER_4; pl = pl + 1)
                begin
                    if (act_mask_c[pl])
                    begin
                        if ((a_data[pl][31] ? (~a_data[pl] + 32'd1) : a_data[pl]) >= bnd_r)
                        begin
                            err_norm_r <= 1'b1;
                        end
                    end
                end
                adv_idx = idx_r + {13'd0, act_cnt_c};
                idx_r <= adv_idx;
                if (adv_idx >= n_r)
                begin
                    st <= S_DONE;
                end
                else
                begin
                    st <= S_RA_REQ;
                end
            end
            else
            begin
                adv_idx = idx_r + {13'd0, act_cnt_c};
                idx_r <= adv_idx;
                if (adv_idx >= n_r)
                begin
                    st <= S_DONE;
                end
                else
                begin
                    st <= S_RA_REQ;
                end
            end
        end
        S_SQ_REQ: begin
            if (arith_req_ready) begin
                for (pi_3 = 0; pi_3 < LP_ITER_4; pi_3 = pi_3 + 1)
                    sq_prod_r[pi_3] <= arith_rsp_l64[pi_3];
                st <= S_SQ_EVAL;
            end
        end
        S_SQ_EVAL: begin
            acc_r <= wmac_sum[63:0];
            adv_idx = idx_r + {13'd0, act_cnt_c};
            idx_r <= adv_idx;
            if (adv_idx >= n_r) begin
                sent_mask_r <= 4'h0;
                st <= S_SUM_REQ;
            end else begin
                st <= S_RA_REQ;
            end
        end
        S_SUM_REQ:
        begin
            if (sent_mask_r[0])
            begin
                st <= S_DONE;
            end
            else if (req_valid_c[0] && m_vec_req_ready[0])
            begin
                sent_mask_r[0] <= 1'b1;
                st <= S_DONE;
            end
        end
        S_DONE:
        begin
            done_r <= 1'b1;
            st     <= S_IDLE;
        end
        default:
        begin
            st <= S_IDLE;
        end
        endcase
    end
end

endmodule
