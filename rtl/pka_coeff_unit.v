//==============================================================================
// Copyright K.K.
//
// Module      : pka_coeff_unit
// Description : Coefficient-level ALU, sampler, compress/decompress and
//               bit pack/unpack unit.
//               op encoding:
//                 0 ADD   1 SUB   2 NEG   3 REDUCE  4 MUL
//                 5 COMPRESS      6 DECOMPRESS      7 POWER2ROUND
//                 8 DECOMPOSE     9 MAKEHINT        10 USEHINT
//                 11 CBD_SAMPLE   12 UNIFORM_SAMPLE 13 PACK
//                 14 UNPACK       15 COPY
//               param[1:0] modulus select (0:3329 1:8380417 2:12289 3:65537)
//               param[5:2] d / eta / bit-width
//
//==============================================================================

module pka_coeff_unit #(
    parameter MEM_AW = 13
) (
    input  wire                    clk,
    input  wire                    rst_n,

    input  wire                    s_cmd_valid,
    output wire                    s_cmd_ready,
    input  wire [3:0]              s_cmd_op,
    input  wire [MEM_AW-1:0]       s_cmd_opa,
    input  wire [MEM_AW-1:0]       s_cmd_opb,
    input  wire [MEM_AW-1:0]       s_cmd_opr,
    input  wire [9:0]              s_cmd_len,
    input  wire [7:0]              s_cmd_param,
    output wire                    m_rsp_done,
    output wire [1:0]              m_rsp_error,

    output wire                    m_mem_req,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire                    m_mem_gnt,
    /* verilator lint_on UNUSEDSIGNAL */
    output wire                    m_mem_we,
    output wire [MEM_AW-1:0]       m_mem_addr,
    output wire [3:0]              m_mem_be,
    output wire [31:0]             m_mem_wdata,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [31:0]             m_mem_rdata,
    /* verilator lint_on UNUSEDSIGNAL */

    output wire [3:0]              m_vec_req_valid,
    input  wire [3:0]              m_vec_req_ready,
    output wire [3:0]              m_vec_we,
    output wire [4*MEM_AW-1:0]     m_vec_addr,
    output wire [4*4-1:0]          m_vec_be,
    output wire [4*32-1:0]         m_vec_wdata,
    input  wire [3:0]              m_vec_rsp_valid,
    output wire [3:0]              m_vec_rsp_ready,
    input  wire [4*32-1:0]         m_vec_rsp_rdata,

    input  wire                    s_stream_valid,
    output wire                    s_stream_ready,
    input  wire [63:0]             s_stream_data,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [7:0]              s_stream_keep,
    /* verilator lint_on UNUSEDSIGNAL */
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire                    s_stream_last,
    /* verilator lint_on UNUSEDSIGNAL */

    output wire [3:0]              m_fault,

    output wire                    arith_req_valid,
    input  wire                    arith_req_ready,
    output wire [3:0]              arith_op,
    output wire [1:0]              arith_mod_sel,
    output wire [3:0]              arith_aux_d,
    output wire [4*48-1:0]         arith_a,
    output wire [4*48-1:0]         arith_b,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [4*96-1:0]         arith_rsp_data
    /* verilator lint_on UNUSEDSIGNAL */
);

    localparam [4:0] S_IDLE        = 5'd0;
    localparam [4:0] S_DONE        = 5'd1;
    localparam [4:0] S_FAST_LOAD   = 5'd2;
    localparam [4:0] S_FAST_WRONLY = 5'd3;
    localparam [4:0] S_FAST_STREAM = 5'd4;
    localparam [4:0] S_FAST_GEN    = 5'd5;
    localparam [4:0] S_PK_LOOP     = 5'd6;
    localparam [4:0] S_PK_WR       = 5'd7;
    localparam [4:0] S_UN_LOOP     = 5'd8;
    localparam [4:0] S_UN_WR       = 5'd9;
    localparam [4:0] S_CMP         = 5'd10;
    localparam [4:0] S_STRM        = 5'd11;

    localparam integer LP_ITER_4 = 4;
    localparam integer LP_ITER_7 = 7;
    integer flt;
    integer ubi;
    integer     cj;
    integer cj_1;
    integer    ce;
    integer vli;
    integer vli_1;
    integer vli_2;
    integer vli_3;
    integer vli_4;
    integer vli_5;
    integer vli_6;
    integer vli_7;
    integer vli_8;
    integer fi;
    integer fi_1;
    integer fi_2;
    integer fi_3;
    integer fi_4;
    integer fi_5;
    integer fi_6;
    integer fi_7;
    integer fi_8;
    integer fi_9;
    integer fi_10;
    integer fi_11;
    integer fi_12;
    integer fi_13;
    integer fi_14;
    integer fi_15;
    integer fi_16;
    integer fi_17;
    integer fi_18;
    integer fi_19;
    integer fi_20;
    integer fi_21;
    integer fi_22;
    integer fi_23;
    integer fi_24;
    integer wi_w;
    integer wi_r;

    genvar gv_arsp;
    genvar gv_vrsp;
    genvar vg;

    wire rst_i;
    wire       fast_gen_enough;
    wire [3:0] d_raw;
    wire [3:0] d_eff;
    wire [3:0] eta_sel;
    wire [6:0] need_bits;
    wire [6:0] fast_gen_need_c;
    wire [6:0] uni_need_c;
    wire [7:0] uni_b0_c;
    wire [7:0] uni_b1_c;
    wire [7:0] uni_b2_c;
    wire [11:0] uni_d1_c;
    wire [11:0] uni_d2_c;
    wire [22:0] uni_z204_c;
    wire [6:0] width_cmd;
    wire [63:0] pack_fill_c;
    wire [31:0] pack_fill_lo_c;
    wire [10:0] cmd_len_w;
    wire [10:0] first_chunk_len;
    wire [10:0] fast_rem_c;
    wire [10:0] fast_next_len_c;
    wire [3:0] fast_last_mask_c;
    wire [3:0] fast_load_mask_c;
    wire [3:0] fast_req_mask_c;
    wire [3:0] fast_wr_mask_c;
    wire [6:0] strm_batches_c;
    wire [5:0] cmp_batch_c;
    wire [1:0] strm_cmp_slot_c;
    wire [3:0] strm_cmp_mask_c;
    wire strm_a_ok_c;
    wire strm_b_ok_c;
    wire strm_cmp_go_c;
    wire [3:0] strm_rd_mask_c;
    wire [3:0] strm_wr_mask_c;
    wire strm_rd_has_c;
    wire strm_wr_has_c;
    wire strm_busy_rd_c;
    wire strm_busy_wr_c;
    wire strm_do_wr_c;
    wire strm_do_rd_c;
    wire [10:0] pack_wr_batches_w;
    wire [10:0] unp_wr_batches_w;
    wire [3:0] pack_wr_last_mask_c;
    wire [3:0] unp_wr_last_mask_c;
    wire [3:0] pack_wr_mask_c;
    wire [3:0] unp_wr_mask_c;
    wire [23:0] arith_rsp_l24 [0:3];
    wire [31:0] arith_rsp_l32 [0:3];
    wire [31:0] vec_rsp_lane [0:3];
    wire        op_arith_used;
    wire fast_bq_ready_all;
    wire fast_can_read;
    wire fast_can_write;
    wire fast_stream_sel_wr;
    wire fast_stream_issue;
    wire fast_load_all_recv;
    wire fast_vec_all_sent;
    wire fast_pop_all;
    wire [3:0] fast_pop_mask;
    wire [3:0] fast_vec_accept_mask;
    wire [3:0] fast_vec_sent_next;
    wire [3:0] fast_vec_rsp_hs;
    wire [3:0] fast_cur_mask_c;
    wire strm_wr_complete_c;
    wire strm_rd_complete_c;
    wire strm_cmp_ok_c;
    wire strm_cmp_finish_c;
    wire strm_cmp_prefetch_cur_c;
    wire strm_cmp_prefetch_next_c;
    wire [7:0] strm_cmp_nb_c;
    wire [3:0] strm_cmp_nmask_c;
    wire strm_cmp_next_ok_c;
    wire [7:0] strm_wr_nb_c;
    wire strm_wr_next_has_c;
    wire strm_wr_prefetch_cur_c;
    wire strm_wr_prefetch_next_c;
    wire fw_prefetch_cur_c;
    wire fw_prefetch_next_c;
    wire pk_wr_prefetch_cur_c;
    wire pk_wr_prefetch_next_c;
    wire un_wr_prefetch_cur_c;
    wire un_wr_prefetch_next_c;
    wire pk_consume_c;
    wire pk_rd_prefetch_cur_c;
    wire pk_rd_prefetch_next_c;
    wire un_consume_c;
    wire un_rd_prefetch_cur_c;
    wire un_rd_prefetch_next_c;
    wire [10:0] pk_rd_idx_w;
    wire [10:0] un_rd_idx_w;
    wire [5:0] fw_next_row_w;
    wire [5:0] pk_next_row_w;
    wire [5:0] un_next_row_w;

    reg [2:0] rst_sync_r;
    reg [4:0]  state;
    reg [3:0]  op_r;
    reg [MEM_AW-1:0] a_base_r;
    reg [MEM_AW-1:0] b_base_r;
    reg [MEM_AW-1:0] r_base_r;
    reg [10:0] len_r;
    reg [10:0] idx_r;
    reg [10:0] out_idx_r;
    reg [5:0]  param_r;
    reg [31:0] q_r;
    reg        two_op_r;
    reg        done_r;
    reg [1:0]  error_r;
    reg [3:0]  fault_r;
    reg [95:0]  bit_buf_r;
    reg [8:0]   bit_cnt_r;
    reg         uni_pending_r;
    reg [22:0]  uni_pending_val_r;
    reg [63:0] pack_buf_r;
    reg [6:0]  pack_cnt_r;
    reg [63:0] mask64_r;
    reg [6:0]  width_r;
    reg [10:0] chunk_off_r;
    reg [10:0] chunk_len_r;
    reg [6:0]  fast_batches_r;
    reg [6:0]  fast_load_batch_r;
    reg [6:0]  fast_load_recv_cnt [0:3];
    reg [3:0]  fast_sent_mask_r;
    reg [3:0]  fa_we_c;
    reg [3:0]  fb_we_c;
    reg [3:0]  fo_we_c;
    reg [3:0]  fa_re_c;
    reg [3:0]  fb_re_c;
    reg [3:0]  fo_re_c;
    reg [5:0]  fa_waddr_c [0:3];
    reg [5:0]  fb_waddr_c [0:3];
    reg [5:0]  fo_waddr_c [0:3];
    reg [5:0]  fa_raddr_c [0:3];
    reg [5:0]  fb_raddr_c [0:3];
    reg [5:0]  fo_raddr_c [0:3];
    reg [31:0] fa_wdata_c [0:3];
    reg [31:0] fb_wdata_c [0:3];
    reg [31:0] fo_wdata_c [0:3];
    wire [31:0] fa_rdata [0:3];
    wire [31:0] fb_rdata [0:3];
    wire [31:0] fo_rdata [0:3];
    reg        cmp_ab_vld_r;
    reg        strm_wr_vld_r;
    reg        fw_vld_r;
    reg        pk_wr_vld_r;
    reg        un_wr_vld_r;
    reg        pk_rd_vld_r;
    reg        un_rd_vld_r;
    reg [31:0] cmp_ra_r [0:3];
    reg [31:0] cmp_rb_r [0:3];
    reg [1:0]  cmp_step_r;
    reg        fast_ld_b_r;
    reg [6:0]  fast_wr_batch_r;
    reg [6:0]  fast_req_batch_r;
    reg        fast_phase_r;
    reg        fast_active_r;
    reg        fast_active_we_r;
    reg [1:0]  fast_bq_wptr [0:3];
    reg [1:0]  fast_bq_rptr [0:3];
    reg [2:0]  fast_bq_cnt [0:3];
    reg [10:0] fast_gen_cnt_r;
    reg [10:0] pack_in_idx_r;
    reg [10:0] pack_out_cnt_r;
    reg [10:0] pack_wr_off_r;
    reg [10:0] unp_in_idx_r;
    reg [10:0] unp_out_cnt_r;
    reg [10:0] unp_total_in_r;
    reg [3:0] pop_a;
    reg [3:0] pop_b;
    reg [31:0] cbd_calc;
    reg [6:0] fast_lane_total_c [0:3];
    reg [7:0] strm_rd_b_r;
    reg       strm_rd_ph_r;
    reg [3:0] strm_rd_sent_r;
    reg [7:0] strm_cmp_b_r;
    reg [7:0] strm_wr_b_r;
    reg [7:0] strm_wr_done_r;
    reg [3:0] strm_wr_sent_r;
    reg [3:0] strm_amask_r [0:3];
    reg [3:0] strm_bmask_r [0:3];
    reg [3:0] strm_ordy_r;
    reg [6:0] strm_rb_r [0:3];
    reg [3:0] strm_rph_r;
    reg [20:0] unp_bits_c;
    reg [20:0] ub_t [0:6];
    reg [20:0] ub_p0, ub_p1, ub_p2;
    reg [3:0]   arith_op_c;
    reg [1:0]   arith_mod_c;
    reg [3:0]   arith_aux_c;
    reg [47:0]  arith_a_arr [0:3];
    reg [47:0]  arith_b_arr [0:3];
    reg         arith_valid_c;
    reg [7:0]   cmp_base_a;
    reg [7:0]   cmp_base_e;
    reg [31:0] cmp_emit_val [0:3];
    reg [31:0] cmp_fa_w;
    reg [31:0] cmp_fb_w;
    reg [31:0] cmp_red_w;
    reg [32:0] c1_a;
    reg [32:0] c1_b;
    reg [32:0] c1_b_eff;
    reg        c1_sub;
    reg        c1_cin;
    reg [32:0] c1_res;
    reg [31:0] c2_a;
    reg [31:0] c2_b;
    reg [31:0] c2_b_eff;
    reg        c2_sub;
    reg        c2_cin;
    reg [31:0] c2_res;
    reg [31:0] c1_lo;
    reg [31:0] c2_lo;
    reg cmp_emit_now;
    reg [3:0] vec_req_valid_c;
    reg [3:0] vec_req_we_c;
    reg [3:0] vec_rsp_ready_c;
    reg [MEM_AW-1:0] vec_req_addr_c [0:3];
    reg [31:0] vec_req_wdata_c [0:3];

    // Four-bank 1R1W SRAM buffers: bank = word index[1:0], row = index[7:2]
    genvar gb;
    generate
        for (gb = 0; gb < 4; gb = gb + 1) begin : g_coeff_sram
            pka_sram_1r1w #(
                .DATA_W(32),
                .DEPTH(64),
                .ADDR_W(6)
            ) u_fa_bank (
                .clk   (clk),
                .we    (fa_we_c[gb]),
                .waddr (fa_waddr_c[gb]),
                .wdata (fa_wdata_c[gb]),
                .re    (fa_re_c[gb]),
                .raddr (fa_raddr_c[gb]),
                .rdata (fa_rdata[gb])
            );
            pka_sram_1r1w #(
                .DATA_W(32),
                .DEPTH(64),
                .ADDR_W(6)
            ) u_fb_bank (
                .clk   (clk),
                .we    (fb_we_c[gb]),
                .waddr (fb_waddr_c[gb]),
                .wdata (fb_wdata_c[gb]),
                .re    (fb_re_c[gb]),
                .raddr (fb_raddr_c[gb]),
                .rdata (fb_rdata[gb])
            );
            pka_sram_1r1w #(
                .DATA_W(32),
                .DEPTH(64),
                .ADDR_W(6)
            ) u_fo_bank (
                .clk   (clk),
                .we    (fo_we_c[gb]),
                .waddr (fo_waddr_c[gb]),
                .wdata (fo_wdata_c[gb]),
                .re    (fo_re_c[gb]),
                .raddr (fo_raddr_c[gb]),
                .rdata (fo_rdata[gb])
            );
        end
    endgenerate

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
    assign rst_i = ~rst_sync_r[2];



    // Stream bit buffer for CBD / uniform sampling

    // Pack / unpack working state

    // Fast 4-lane vector path state (length multiple of 4, chunked to 256)

    // q selection and parameter helpers
    assign d_raw = param_r[5:2];
    assign d_eff = (d_raw == 4'd0) ? 4'd1 : d_raw;


    // CBD sample combinational calculation (uses low 6 bits of bit_buf_r)
    assign eta_sel = d_eff;
    always @(*)
    begin
        pop_a = 4'd0;
        pop_b = 4'd0;
        if (eta_sel == 4'd3)
        begin
            pop_a = bit_buf_r[0] + bit_buf_r[1] + bit_buf_r[2];
            pop_b = bit_buf_r[3] + bit_buf_r[4] + bit_buf_r[5];
        end
        else
        begin
            pop_a = bit_buf_r[0] + bit_buf_r[1];
            pop_b = bit_buf_r[2] + bit_buf_r[3];
        end
        if (pop_a >= pop_b)
        begin
            cbd_calc = pop_a - pop_b;
        end
        else
        begin
            cbd_calc = q_r + pop_a - pop_b;
        end
    end

    assign need_bits = (eta_sel == 4'd3) ? 7'd6 : 7'd4;
    assign uni_need_c = ((param_r[1:0] == 2'd0) || (param_r[1:0] == 2'd1)) ?
                        7'd24 : 7'd23;
    assign fast_gen_need_c = (op_r == 4'd11) ? need_bits : uni_need_c;
    assign fast_gen_enough = (bit_cnt_r >= {2'b0, fast_gen_need_c});

    assign uni_b0_c = bit_buf_r[7:0];
    assign uni_b1_c = bit_buf_r[15:8];
    assign uni_b2_c = bit_buf_r[23:16];
    assign uni_d1_c = {uni_b1_c[3:0], uni_b0_c};
    assign uni_d2_c = {uni_b2_c, uni_b1_c[7:4]};
    assign uni_z204_c = {uni_b2_c[6:0], uni_b1_c, uni_b0_c};

    assign width_cmd = (s_cmd_param[7:2] == 6'd0) ? 7'd1 :
                       {1'b0, s_cmd_param[7:2]};

    assign s_cmd_ready   = (state == S_IDLE);
    assign m_rsp_done    = done_r;
    assign m_rsp_error   = error_r;
    assign m_fault       = fault_r;
    assign s_stream_ready = (state == S_FAST_GEN) &&
                            (!((op_r == 4'd12) && uni_pending_r)) &&
                            (!fast_gen_enough);

    // Legacy single-port memory interface is retained for top-level wiring
    // compatibility only; all functional operations use the four-lane
    // vector channel.
    assign m_mem_req   = 1'b0;
    assign m_mem_we    = 1'b0;
    assign m_mem_addr  = {MEM_AW{1'b0}};
    assign m_mem_be    = 4'hF;
    assign m_mem_wdata = 32'h0;

    assign pack_fill_c = pack_buf_r |
        (({32'b0, fa_rdata[pack_in_idx_r[1:0]]} & mask64_r) << pack_cnt_r);
    assign pack_fill_lo_c = pack_fill_c[31:0];

    // Fast 4-lane vector path decode and chunking helpers
    assign cmd_len_w = {1'b0, s_cmd_len};
    assign first_chunk_len = (cmd_len_w > 11'd256) ? 11'd256 : cmd_len_w;
    assign fast_rem_c = len_r - (chunk_off_r + chunk_len_r);
    assign fast_next_len_c = (fast_rem_c > 11'd256) ? 11'd256 : fast_rem_c;

    // Partial-lane support for arbitrary chunk lengths
    assign fast_last_mask_c = (chunk_len_r[1:0] == 2'd0) ? 4'b1111 :
                              (chunk_len_r[1:0] == 2'd1) ? 4'b0001 :
                              (chunk_len_r[1:0] == 2'd2) ? 4'b0011 : 4'b0111;
    assign fast_load_mask_c = (fast_load_batch_r == (fast_batches_r - 7'd1)) ?
                              fast_last_mask_c : 4'hF;
    assign fast_req_mask_c  = (fast_req_batch_r == (fast_batches_r - 7'd1)) ?
                              fast_last_mask_c : 4'hF;
    assign fast_wr_mask_c   = (fast_wr_batch_r == (fast_batches_r - 7'd1)) ?
                              fast_last_mask_c : 4'hF;
    always @(*)
    begin
        for (flt = 0; flt < LP_ITER_4; flt = flt + 1)
        begin
            if ((chunk_len_r[1:0] == 2'd0) || (flt[1:0] < chunk_len_r[1:0]))
            begin
                fast_lane_total_c[flt] = fast_batches_r;
            end
            else
            begin
                fast_lane_total_c[flt] = fast_batches_r - 7'd1;
            end
        end
    end


    // Streaming ALU path (ops 0..10, 15): read / compute / write as
    // concurrent in-order pipelines sharing the vector channel.

    assign strm_batches_c = (chunk_len_r + 11'd3) >> 2;
    assign cmp_batch_c = (state == S_STRM) ? strm_cmp_b_r[5:0] :
                                             fast_wr_batch_r[5:0];
    assign strm_cmp_slot_c = strm_cmp_b_r[1:0];
    assign strm_cmp_mask_c =
        (strm_cmp_b_r == ({1'b0, strm_batches_c} - 8'd1)) ?
        fast_last_mask_c : 4'hF;
    assign strm_a_ok_c =
        ((strm_amask_r[strm_cmp_slot_c] & strm_cmp_mask_c) == strm_cmp_mask_c);
    assign strm_b_ok_c =
        ((strm_bmask_r[strm_cmp_slot_c] & strm_cmp_mask_c) == strm_cmp_mask_c);
    assign strm_cmp_ok_c = (state == S_STRM) &&
                           (strm_cmp_b_r < {1'b0, strm_batches_c}) &&
                           strm_a_ok_c && ((!two_op_r) || strm_b_ok_c);
    assign strm_cmp_go_c = strm_cmp_ok_c && cmp_ab_vld_r;
    assign strm_cmp_nb_c = strm_cmp_b_r + 8'd1;
    assign strm_cmp_nmask_c =
        (strm_cmp_nb_c == ({1'b0, strm_batches_c} - 8'd1)) ?
        fast_last_mask_c : 4'hF;
    assign strm_cmp_next_ok_c =
        (strm_cmp_nb_c < {1'b0, strm_batches_c}) &&
        ((strm_amask_r[strm_cmp_nb_c[1:0]] & strm_cmp_nmask_c) == strm_cmp_nmask_c) &&
        ((!two_op_r) ||
         ((strm_bmask_r[strm_cmp_nb_c[1:0]] & strm_cmp_nmask_c) == strm_cmp_nmask_c));
    assign strm_cmp_finish_c = (state == S_STRM) && cmp_ab_vld_r &&
        strm_cmp_ok_c &&
        ((!op_arith_used) ||
         (arith_valid_c && arith_req_ready && cmp_emit_now));
    assign strm_cmp_prefetch_cur_c = (state == S_STRM) && (!cmp_ab_vld_r) &&
                                     strm_cmp_ok_c;
    assign strm_cmp_prefetch_next_c = strm_cmp_finish_c && strm_cmp_next_ok_c;
    assign strm_rd_mask_c =
        (strm_rd_b_r == ({1'b0, strm_batches_c} - 8'd1)) ?
        fast_last_mask_c : 4'hF;
    assign strm_wr_mask_c =
        (strm_wr_b_r == ({1'b0, strm_batches_c} - 8'd1)) ?
        fast_last_mask_c : 4'hF;
    assign strm_rd_has_c = (strm_rd_b_r < {1'b0, strm_batches_c}) &&
                           (strm_rd_b_r < (strm_wr_done_r + 8'd4));
    assign strm_wr_has_c = (strm_wr_b_r < {1'b0, strm_batches_c}) &&
                           strm_ordy_r[strm_wr_b_r[1:0]];
    assign strm_busy_rd_c = (strm_rd_sent_r != 4'h0);
    assign strm_busy_wr_c = (strm_wr_sent_r != 4'h0);
    assign strm_do_wr_c = strm_busy_wr_c ||
                          ((!strm_busy_rd_c) && strm_wr_has_c);
    assign strm_do_rd_c = strm_busy_rd_c ||
                          ((!strm_busy_wr_c) && strm_rd_has_c && (!strm_wr_has_c));
    assign strm_wr_nb_c = strm_wr_b_r + 8'd1;
    assign strm_wr_next_has_c =
        (strm_wr_nb_c < {1'b0, strm_batches_c}) &&
        strm_ordy_r[strm_wr_nb_c[1:0]];
    assign strm_wr_prefetch_cur_c = (state == S_STRM) && (!strm_wr_vld_r) &&
                                    strm_do_wr_c && strm_wr_has_c;
    assign strm_wr_prefetch_next_c = (state == S_STRM) && strm_wr_vld_r &&
                                     strm_wr_complete_c && strm_wr_next_has_c;

    // PACK / UNPACK fast output buffer geometry
    assign pack_wr_batches_w = (pack_out_cnt_r + 11'd3) >> 2;
    assign unp_wr_batches_w  = (unp_out_cnt_r + 11'd3) >> 2;
    assign pack_wr_last_mask_c = (pack_out_cnt_r[1:0] == 2'd0) ? 4'b1111 :
                                 (pack_out_cnt_r[1:0] == 2'd1) ? 4'b0001 :
                                 (pack_out_cnt_r[1:0] == 2'd2) ? 4'b0011 : 4'b0111;
    assign unp_wr_last_mask_c  = (unp_out_cnt_r[1:0] == 2'd0) ? 4'b1111 :
                                 (unp_out_cnt_r[1:0] == 2'd1) ? 4'b0001 :
                                 (unp_out_cnt_r[1:0] == 2'd2) ? 4'b0011 : 4'b0111;
    assign pack_wr_mask_c = (pack_wr_batches_w != 11'd0) &&
                            ({4'b0, fast_wr_batch_r} == (pack_wr_batches_w - 11'd1)) ?
                            pack_wr_last_mask_c : 4'hF;
    assign unp_wr_mask_c  = (unp_wr_batches_w != 11'd0) &&
                            ({4'b0, fast_wr_batch_r} == (unp_wr_batches_w - 11'd1)) ?
                            unp_wr_last_mask_c : 4'hF;

    // Unpacked bit-count helper (shift/add only)
    // Balanced tree over the seven width-weighted terms (avoids the seven
    // deep serial 21-bit accumulator chain).
    always @(*)
    begin
        for (ubi = 0; ubi < LP_ITER_7; ubi = ubi + 1)
            ub_t[ubi] = width_cmd[ubi] ? ({10'd0, s_cmd_len} << ubi) : 21'd0;
        ub_p0 = ub_t[0] + ub_t[1];
        ub_p1 = ub_t[2] + ub_t[3];
        ub_p2 = ub_t[4] + ub_t[5];
        unp_bits_c = (ub_p0 + ub_p1) + (ub_p2 + ub_t[6]);
    end

    // Shared arithmetic request generation for the coefficient ALU pass
    generate
        for (gv_arsp = 0; gv_arsp < LP_ITER_4; gv_arsp = gv_arsp + 1) begin : g_arsp_split
            assign arith_rsp_l24[gv_arsp] = arith_rsp_data[gv_arsp*96 + 23 : gv_arsp*96];
            assign arith_rsp_l32[gv_arsp] = arith_rsp_data[gv_arsp*96 + 31 : gv_arsp*96];
        end
        for (gv_vrsp = 0; gv_vrsp < LP_ITER_4; gv_vrsp = gv_vrsp + 1) begin : g_vrsp_split
            assign vec_rsp_lane[gv_vrsp] = m_vec_rsp_rdata[gv_vrsp*32 + 31 : gv_vrsp*32];
        end
    endgenerate
    assign op_arith_used = (op_r == 4'd0) || (op_r == 4'd1) ||
                           (op_r == 4'd2) || (op_r == 4'd3) ||
                           (op_r == 4'd4) || (op_r == 4'd5) ||
                           (op_r == 4'd6) || (op_r == 4'd7) ||
                           (op_r == 4'd8) || (op_r == 4'd9) ||
                           (op_r == 4'd10);

    always @(*)
    begin
        arith_op_c    = 4'd1;
        arith_mod_c   = param_r[1:0];
        arith_aux_c   = d_eff;
        for (cj = 0; cj < LP_ITER_4; cj = cj + 1) begin
            arith_a_arr[cj] = 48'd0;
            arith_b_arr[cj] = 48'd0;
        end
        arith_valid_c = 1'b0;
        cmp_base_a    = {cmp_batch_c, 2'b00};
        if (strm_cmp_go_c) begin
            for (cj_1 = 0; cj_1 < LP_ITER_4; cj_1 = cj_1 + 1) begin
                if (((op_r == 4'd0) || (op_r == 4'd1) || (op_r == 4'd4) ||
                     (op_r == 4'd5)) && (cmp_step_r == 2'd0)) begin
                    arith_valid_c = 1'b1;
                    arith_op_c = 4'd1;
                    arith_a_arr[cj_1] = {16'd0, fa_rdata[cj_1[1:0]]};
                    arith_b_arr[cj_1] = 48'd1;
                end else if (((op_r == 4'd2) || (op_r == 4'd3)) &&
                             (cmp_step_r == 2'd0)) begin
                    arith_valid_c = 1'b1;
                    arith_op_c = 4'd1;
                    arith_a_arr[cj_1] = {16'd0, fa_rdata[cj_1[1:0]]};
                    arith_b_arr[cj_1] = 48'd1;
                end else if (((op_r == 4'd0) || (op_r == 4'd1) || (op_r == 4'd4)) &&
                             (cmp_step_r == 2'd1)) begin
                    arith_valid_c = 1'b1;
                    arith_op_c = 4'd1;
                    arith_a_arr[cj_1] = {16'd0, fb_rdata[cj_1[1:0]]};
                    arith_b_arr[cj_1] = 48'd1;
                end else if ((op_r == 4'd4) && (cmp_step_r == 2'd2)) begin
                    arith_valid_c = 1'b1;
                    arith_op_c = 4'd1;
                    arith_a_arr[cj_1] = {16'd0, cmp_ra_r[cj_1]};
                    arith_b_arr[cj_1] = {16'd0, cmp_rb_r[cj_1]};
                end else if ((op_r == 4'd5) && (cmp_step_r == 2'd1)) begin
                    arith_valid_c = 1'b1;
                    arith_op_c = 4'd2;
                    arith_a_arr[cj_1] = {16'd0, cmp_ra_r[cj_1]};
                    arith_b_arr[cj_1] = 48'd0;
                end else if ((op_r == 4'd6) && (cmp_step_r == 2'd0)) begin
                    arith_valid_c = 1'b1;
                    arith_op_c = 4'd3;
                    arith_a_arr[cj_1] = {16'd0, fa_rdata[cj_1[1:0]]};
                    arith_b_arr[cj_1] = 48'd0;
                end else if (((op_r == 4'd7) || (op_r == 4'd8) ||
                              (op_r == 4'd9) || (op_r == 4'd10)) &&
                             (cmp_step_r == 2'd0)) begin
                    arith_valid_c = 1'b1;
                    if (op_r == 4'd7) begin
                        arith_op_c = 4'd5;
                    end else if (op_r == 4'd8) begin
                        arith_op_c = 4'd6;
                    end else if (op_r == 4'd9) begin
                        arith_op_c = 4'd7;
                    end else begin
                        arith_op_c = 4'd8;
                    end
                    arith_a_arr[cj_1] = {16'd0, fa_rdata[cj_1[1:0]]};
                    arith_b_arr[cj_1] = {16'd0, fb_rdata[cj_1[1:0]]};
                end
            end
        end
    end

    assign arith_req_valid = arith_valid_c;
    assign arith_op        = arith_op_c;
    assign arith_mod_sel   = arith_mod_c;
    assign arith_aux_d     = arith_aux_c;
    assign arith_a         = {arith_a_arr[3], arith_a_arr[2], arith_a_arr[1], arith_a_arr[0]};
    assign arith_b         = {arith_b_arr[3], arith_b_arr[2], arith_b_arr[1], arith_b_arr[0]};

    // Combinational emit values for local and pooled ALU operations. Each
    // lane shares one 33-bit add/sub unit for the first operation and one for
    // the modular correction/rounding step; operands are muxed by opcode.
    always @(*)
    begin
        cmp_fa_w   = 32'd0;
        cmp_fb_w   = 32'd0;
        cmp_red_w  = 32'd0;
        c1_a       = 33'd0;
        c1_b       = 33'd0;
        c1_b_eff   = 33'd0;
        c1_sub     = 1'b0;
        c1_cin     = 1'b0;
        c1_res     = 33'd0;
        c2_a       = 32'd0;
        c2_b       = 32'd0;
        c2_b_eff   = 32'd0;
        c2_sub     = 1'b0;
        c2_cin     = 1'b0;
        c2_res     = 32'd0;
        c1_lo      = 32'd0;
        c2_lo      = 32'd0;
        cmp_base_e = {cmp_batch_c, 2'b00};
        for (ce = 0; ce < LP_ITER_4; ce = ce + 1) begin
            cmp_fa_w  = fa_rdata[ce[1:0]];
            cmp_fb_w  = fb_rdata[ce[1:0]];
            cmp_red_w = arith_rsp_l24[ce];

            c1_a   = {1'b0, cmp_fa_w};
            c1_b   = 33'd0;
            c1_sub = 1'b0;
            c1_cin = 1'b0;
            case (op_r)
            4'd0: begin
                c1_a = {1'b0, cmp_ra_r[ce]};
                c1_b = {1'b0, cmp_red_w};
            end
            4'd1: begin
                c1_a   = {1'b0, cmp_ra_r[ce]};
                c1_b   = {1'b0, cmp_red_w};
                c1_sub = 1'b1;
                c1_cin = 1'b1;
            end
            4'd2: begin
                c1_a   = {1'b0, q_r};
                c1_b   = {1'b0, cmp_red_w};
                c1_sub = 1'b1;
                c1_cin = 1'b1;
            end
            default: begin
                c1_a = {1'b0, cmp_fa_w};
                c1_b = 33'd0;
            end
            endcase
            c1_b_eff = c1_sub ? (~c1_b) : c1_b;
            c1_res   = c1_a + c1_b_eff + {32'd0, c1_cin};
            c1_lo    = c1_res[31:0];

            c2_a   = 32'd0;
            c2_b   = 32'd0;
            c2_sub = 1'b0;
            c2_cin = 1'b0;
            case (op_r)
            4'd0: begin
                c2_a   = c1_res[31:0];
                c2_b   = q_r;
                c2_sub = 1'b1;
                c2_cin = 1'b1;
            end
            4'd1: begin
                c2_a   = c1_res[31:0];
                c2_b   = q_r;
                c2_sub = 1'b0;
                c2_cin = 1'b0;
            end
            default: begin
                c2_a   = 32'd0;
                c2_b   = 32'd0;
                c2_sub = 1'b0;
                c2_cin = 1'b0;
            end
            endcase
            c2_b_eff = c2_sub ? (~c2_b) : c2_b;
            c2_res   = c2_a + c2_b_eff + {31'd0, c2_cin};
            c2_lo    = c2_res;

            case (op_r)
            4'd0: begin
                if (c1_res >= {1'b0, q_r})
                begin
                    cmp_emit_val[ce] = c2_lo;
                end
                else
                begin
                    cmp_emit_val[ce] = c1_lo;
                end
            end
            4'd1: begin
                if (c1_res[32])
                begin
                    cmp_emit_val[ce] = c2_lo;
                end
                else
                begin
                    cmp_emit_val[ce] = c1_lo;
                end
            end
            4'd2: begin
                if (cmp_red_w == 32'd0)
                begin
                    cmp_emit_val[ce] = 32'd0;
                end
                else
                begin
                    cmp_emit_val[ce] = c1_lo;
                end
            end
            4'd3:
            begin
                cmp_emit_val[ce] = cmp_red_w;
            end
            4'd4:
            begin
                cmp_emit_val[ce] = cmp_red_w;
            end
            4'd5:
            begin
                cmp_emit_val[ce] = arith_rsp_l32[ce];
            end
            4'd6:
            begin
                cmp_emit_val[ce] = arith_rsp_l32[ce];
            end
            4'd7:
            begin
                cmp_emit_val[ce] = arith_rsp_l32[ce];
            end
            4'd8:
            begin
                cmp_emit_val[ce] = arith_rsp_l32[ce];
            end
            4'd9:
            begin
                cmp_emit_val[ce] = arith_rsp_l32[ce];
            end
            4'd10:
            begin
                cmp_emit_val[ce] = arith_rsp_l32[ce];
            end
            default:
            begin
                cmp_emit_val[ce] = cmp_fa_w;
            end
            endcase
        end
    end

    always @(*)
    begin
        cmp_emit_now = 1'b0;
        if (!op_arith_used) begin
            cmp_emit_now = 1'b1;
        end else begin
            case (op_r)
            4'd0, 4'd1: begin
                if (cmp_step_r == 2'd1) begin
                    cmp_emit_now = 1'b1;
                end
            end
            4'd2, 4'd3: begin
                if (cmp_step_r == 2'd0) begin
                    cmp_emit_now = 1'b1;
                end
            end
            4'd4: begin
                if (cmp_step_r == 2'd2) begin
                    cmp_emit_now = 1'b1;
                end
            end
            4'd5: begin
                if (cmp_step_r == 2'd1) begin
                    cmp_emit_now = 1'b1;
                end
            end
            4'd6: begin
                if (cmp_step_r == 2'd0) begin
                    cmp_emit_now = 1'b1;
                end
            end
            default: begin
                cmp_emit_now = 1'b1;
            end
            endcase
        end
    end

    // Fast path stream scheduler
    assign fast_bq_ready_all = ((fast_bq_cnt[0] != 3'd0) || (!fast_wr_mask_c[0])) &&
                               ((fast_bq_cnt[1] != 3'd0) || (!fast_wr_mask_c[1])) &&
                               ((fast_bq_cnt[2] != 3'd0) || (!fast_wr_mask_c[2])) &&
                               ((fast_bq_cnt[3] != 3'd0) || (!fast_wr_mask_c[3]));
    assign fast_can_read  = (fast_req_batch_r < fast_batches_r);
    assign fast_can_write = (fast_wr_batch_r < fast_batches_r) && fast_bq_ready_all;
    assign fast_stream_sel_wr = fast_active_r ? fast_active_we_r :
        (fast_can_write && (fast_phase_r || (!fast_can_read)));
    assign fast_stream_issue = fast_active_r ?
        (fast_active_we_r ? fast_can_write : fast_can_read) :
        (fast_stream_sel_wr ? fast_can_write : fast_can_read);

    // Fast path decoupled memory request / response
    assign fast_load_all_recv = (fast_load_recv_cnt[0] == fast_lane_total_c[0]) &&
                               (fast_load_recv_cnt[1] == fast_lane_total_c[1]) &&
                               (fast_load_recv_cnt[2] == fast_lane_total_c[2]) &&
                               (fast_load_recv_cnt[3] == fast_lane_total_c[3]);
    assign fast_pop_all = (state == S_FAST_STREAM) && fast_stream_issue &&
                          fast_stream_sel_wr && fast_vec_all_sent;
    assign fast_pop_mask = fast_pop_all ? fast_wr_mask_c : 4'h0;
    always @(*)
    begin
        vec_req_valid_c = 4'h0;
        vec_req_we_c = 4'h0;
        vec_rsp_ready_c = 4'h0;
        for (vli = 0; vli < LP_ITER_4; vli = vli + 1)
        begin
            vec_req_addr_c[vli] = {MEM_AW{1'b0}};
            vec_req_wdata_c[vli] = 32'h0;
        end
        case (state)
        S_PK_WR:
        begin
            if (pk_wr_vld_r && ({4'b0, fast_wr_batch_r} < pack_wr_batches_w))
            begin
                for (vli_1 = 0; vli_1 < LP_ITER_4; vli_1 = vli_1 + 1)
                begin
                    if (pack_wr_mask_c[vli_1] && !fast_sent_mask_r[vli_1])
                    begin
                        vec_req_valid_c[vli_1] = 1'b1;
                        vec_req_we_c[vli_1] = 1'b1;
                        vec_req_addr_c[vli_1] = r_base_r + pack_wr_off_r +
                            {1'b0, fast_wr_batch_r[5:0], 2'b00} + vli_1[MEM_AW-1:0];
                        vec_req_wdata_c[vli_1] =
                            fo_rdata[vli_1[1:0]];
                    end
                end
            end
        end
        S_UN_WR:
        begin
            if (un_wr_vld_r && ({4'b0, fast_wr_batch_r} < unp_wr_batches_w))
            begin
                for (vli_2 = 0; vli_2 < LP_ITER_4; vli_2 = vli_2 + 1)
                begin
                    if (unp_wr_mask_c[vli_2] && !fast_sent_mask_r[vli_2])
                    begin
                        vec_req_valid_c[vli_2] = 1'b1;
                        vec_req_we_c[vli_2] = 1'b1;
                        vec_req_addr_c[vli_2] = r_base_r + out_idx_r +
                            {1'b0, fast_wr_batch_r[5:0], 2'b00} + vli_2[MEM_AW-1:0];
                        vec_req_wdata_c[vli_2] =
                            fo_rdata[vli_2[1:0]];
                    end
                end
            end
        end
        S_FAST_LOAD:
        begin
            if (fast_load_batch_r < fast_batches_r)
            begin
                for (vli_3 = 0; vli_3 < LP_ITER_4; vli_3 = vli_3 + 1)
                begin
                    if (fast_load_mask_c[vli_3] && !fast_sent_mask_r[vli_3])
                    begin
                        vec_req_valid_c[vli_3] = 1'b1;
                        vec_req_we_c[vli_3] = 1'b0;
                        vec_req_addr_c[vli_3] = (fast_ld_b_r ? b_base_r : a_base_r) +
                            chunk_off_r + {1'b0, fast_load_batch_r[5:0], 2'b00} +
                            vli_3[MEM_AW-1:0];
                    end
                end
            end
            for (vli_4 = 0; vli_4 < LP_ITER_4; vli_4 = vli_4 + 1)
                vec_rsp_ready_c[vli_4] = (fast_load_recv_cnt[vli_4] < fast_lane_total_c[vli_4]);
        end
        S_FAST_WRONLY:
        begin
            if (fw_vld_r && (fast_wr_batch_r < fast_batches_r))
            begin
                for (vli_5 = 0; vli_5 < LP_ITER_4; vli_5 = vli_5 + 1)
                begin
                    if (fast_wr_mask_c[vli_5] && !fast_sent_mask_r[vli_5])
                    begin
                        vec_req_valid_c[vli_5] = 1'b1;
                        vec_req_we_c[vli_5] = 1'b1;
                        vec_req_addr_c[vli_5] = r_base_r + chunk_off_r +
                            {1'b0, fast_wr_batch_r[5:0], 2'b00} +
                            vli_5[MEM_AW-1:0];
                        if ((op_r == 4'd11) || (op_r == 4'd12))
                        begin
                            vec_req_wdata_c[vli_5] =
                                fa_rdata[vli_5[1:0]];
                        end
                        else
                        begin
                            vec_req_wdata_c[vli_5] =
                                fo_rdata[vli_5[1:0]];
                        end
                    end
                end
            end
        end
        S_STRM:
        begin
            for (vli_6 = 0; vli_6 < LP_ITER_4; vli_6 = vli_6 + 1)
                vec_rsp_ready_c[vli_6] = (strm_rb_r[vli_6] < {1'b0, strm_batches_c});
            if (strm_do_wr_c && strm_wr_vld_r)
            begin
                for (vli_7 = 0; vli_7 < LP_ITER_4; vli_7 = vli_7 + 1)
                begin
                    if (strm_wr_mask_c[vli_7] && !strm_wr_sent_r[vli_7])
                    begin
                        vec_req_valid_c[vli_7] = 1'b1;
                        vec_req_we_c[vli_7] = 1'b1;
                        vec_req_addr_c[vli_7] = r_base_r + chunk_off_r +
                            {1'b0, strm_wr_b_r[5:0], 2'b00} + vli_7[MEM_AW-1:0];
                        vec_req_wdata_c[vli_7] =
                            fo_rdata[vli_7[1:0]];
                    end
                end
            end
            else if (strm_do_rd_c)
            begin
                for (vli_8 = 0; vli_8 < LP_ITER_4; vli_8 = vli_8 + 1)
                begin
                    if (strm_rd_mask_c[vli_8] && !strm_rd_sent_r[vli_8])
                    begin
                        vec_req_valid_c[vli_8] = 1'b1;
                        vec_req_we_c[vli_8] = 1'b0;
                        vec_req_addr_c[vli_8] =
                            ((two_op_r && strm_rd_ph_r) ? b_base_r : a_base_r) +
                            chunk_off_r + {1'b0, strm_rd_b_r[5:0], 2'b00} +
                            vli_8[MEM_AW-1:0];
                    end
                end
            end
        end
        S_FAST_STREAM:
        begin
            vec_rsp_ready_c = 4'h0;
        end
        default:
        begin
            vec_req_valid_c = 4'h0;
        end
        endcase
    end

    assign fast_vec_accept_mask = vec_req_valid_c & m_vec_req_ready;
    assign fast_vec_sent_next = fast_sent_mask_r | fast_vec_accept_mask;
    assign fast_cur_mask_c = (state == S_FAST_LOAD) ? fast_load_mask_c :
                             (state == S_FAST_WRONLY) ? fast_wr_mask_c :
                             (state == S_PK_WR) ? pack_wr_mask_c :
                             (state == S_UN_WR) ? unp_wr_mask_c :
                             (fast_stream_sel_wr ? fast_wr_mask_c : fast_req_mask_c);
    assign fast_vec_all_sent = ((fast_vec_sent_next & fast_cur_mask_c) == fast_cur_mask_c) &&
                               (fast_cur_mask_c != 4'h0);
    assign fast_vec_rsp_hs = m_vec_rsp_valid & vec_rsp_ready_c;
    assign strm_wr_complete_c = (state == S_STRM) && strm_do_wr_c &&
        (((strm_wr_sent_r | fast_vec_accept_mask) & strm_wr_mask_c) == strm_wr_mask_c);
    assign strm_rd_complete_c = (state == S_STRM) && strm_do_rd_c &&
        (((strm_rd_sent_r | fast_vec_accept_mask) & strm_rd_mask_c) == strm_rd_mask_c);

    assign fw_prefetch_cur_c = (state == S_FAST_WRONLY) && (!fw_vld_r) &&
                               (fast_wr_batch_r < fast_batches_r);
    assign fw_prefetch_next_c = (state == S_FAST_WRONLY) && fw_vld_r &&
        fast_vec_all_sent &&
        (({1'b0, fast_wr_batch_r} + 8'd1) < {1'b0, fast_batches_r});
    assign fw_next_row_w = fast_wr_batch_r[5:0] + 6'd1;

    assign pk_wr_prefetch_cur_c = (state == S_PK_WR) && (!pk_wr_vld_r) &&
        ({4'b0, fast_wr_batch_r} < pack_wr_batches_w);
    assign pk_wr_prefetch_next_c = (state == S_PK_WR) && pk_wr_vld_r &&
        fast_vec_all_sent &&
        (({4'b0, fast_wr_batch_r} + 11'd1) < pack_wr_batches_w);
    assign pk_next_row_w = fast_wr_batch_r[5:0] + 6'd1;

    assign un_wr_prefetch_cur_c = (state == S_UN_WR) && (!un_wr_vld_r) &&
        ({4'b0, fast_wr_batch_r} < unp_wr_batches_w);
    assign un_wr_prefetch_next_c = (state == S_UN_WR) && un_wr_vld_r &&
        fast_vec_all_sent &&
        (({4'b0, fast_wr_batch_r} + 11'd1) < unp_wr_batches_w);
    assign un_next_row_w = fast_wr_batch_r[5:0] + 6'd1;

    assign pk_consume_c = (state == S_PK_LOOP) && pk_rd_vld_r &&
                          (pack_in_idx_r < chunk_len_r);
    assign pk_rd_prefetch_cur_c = (state == S_PK_LOOP) && (!pk_rd_vld_r) &&
                                  (pack_in_idx_r < chunk_len_r);
    assign pk_rd_prefetch_next_c = pk_consume_c &&
        ((pack_in_idx_r + 11'd1) < chunk_len_r);
    assign pk_rd_idx_w = pk_rd_prefetch_next_c ?
                         (pack_in_idx_r + 11'd1) : pack_in_idx_r;

    assign un_consume_c = (state == S_UN_LOOP) && un_rd_vld_r &&
        (idx_r < len_r) && (pack_cnt_r < width_r) &&
        (unp_in_idx_r < chunk_len_r);
    assign un_rd_prefetch_cur_c = (state == S_UN_LOOP) && (!un_rd_vld_r) &&
        (idx_r < len_r) && (pack_cnt_r < width_r) &&
        (unp_in_idx_r < chunk_len_r);
    assign un_rd_prefetch_next_c = un_consume_c &&
        ((unp_in_idx_r + 11'd1) < chunk_len_r);
    assign un_rd_idx_w = un_rd_prefetch_next_c ?
                         (unp_in_idx_r + 11'd1) : unp_in_idx_r;

    assign m_vec_req_valid = vec_req_valid_c;
    assign m_vec_we = vec_req_we_c;
    assign m_vec_rsp_ready = vec_rsp_ready_c;
    assign m_vec_be = {16{1'b1}};
    generate
        for (vg = 0; vg < LP_ITER_4; vg = vg + 1) begin : g_vec_out
            assign m_vec_addr[vg*MEM_AW + MEM_AW - 1 : vg*MEM_AW] = vec_req_addr_c[vg];
            assign m_vec_wdata[vg*32 + 31 : vg*32] = vec_req_wdata_c[vg];
        end
    endgenerate

    // SRAM bank write control
    always @(*)
    begin
        for (wi_w = 0; wi_w < LP_ITER_4; wi_w = wi_w + 1) begin
            fa_we_c[wi_w] = 1'b0;
            fa_waddr_c[wi_w] = 6'd0;
            fa_wdata_c[wi_w] = 32'd0;
            fb_we_c[wi_w] = 1'b0;
            fb_waddr_c[wi_w] = 6'd0;
            fb_wdata_c[wi_w] = 32'd0;
            fo_we_c[wi_w] = 1'b0;
            fo_waddr_c[wi_w] = 6'd0;
            fo_wdata_c[wi_w] = 32'd0;
        end
        if (state == S_FAST_LOAD) begin
            for (wi_w = 0; wi_w < LP_ITER_4; wi_w = wi_w + 1) begin
                if (fast_vec_rsp_hs[wi_w]) begin
                    if (fast_ld_b_r) begin
                        fb_we_c[wi_w] = 1'b1;
                        fb_waddr_c[wi_w] = fast_load_recv_cnt[wi_w][5:0];
                        fb_wdata_c[wi_w] = vec_rsp_lane[wi_w];
                    end else begin
                        fa_we_c[wi_w] = 1'b1;
                        fa_waddr_c[wi_w] = fast_load_recv_cnt[wi_w][5:0];
                        fa_wdata_c[wi_w] = vec_rsp_lane[wi_w];
                    end
                end
            end
        end else if (state == S_STRM) begin
            for (wi_w = 0; wi_w < LP_ITER_4; wi_w = wi_w + 1) begin
                if (fast_vec_rsp_hs[wi_w]) begin
                    if (strm_rph_r[wi_w]) begin
                        fb_we_c[wi_w] = 1'b1;
                        fb_waddr_c[wi_w] = strm_rb_r[wi_w][5:0];
                        fb_wdata_c[wi_w] = vec_rsp_lane[wi_w];
                    end else begin
                        fa_we_c[wi_w] = 1'b1;
                        fa_waddr_c[wi_w] = strm_rb_r[wi_w][5:0];
                        fa_wdata_c[wi_w] = vec_rsp_lane[wi_w];
                    end
                end
            end
        end else if (state == S_FAST_GEN) begin
            if ((op_r == 4'd12) && uni_pending_r) begin
                if (uni_pending_val_r < q_r[22:0]) begin
                    case (fast_gen_cnt_r[1:0])
                    2'd0: begin fa_we_c[0] = 1'b1; fa_waddr_c[0] = fast_gen_cnt_r[7:2]; fa_wdata_c[0] = {9'd0, uni_pending_val_r}; end
                    2'd1: begin fa_we_c[1] = 1'b1; fa_waddr_c[1] = fast_gen_cnt_r[7:2]; fa_wdata_c[1] = {9'd0, uni_pending_val_r}; end
                    2'd2: begin fa_we_c[2] = 1'b1; fa_waddr_c[2] = fast_gen_cnt_r[7:2]; fa_wdata_c[2] = {9'd0, uni_pending_val_r}; end
                    default: begin fa_we_c[3] = 1'b1; fa_waddr_c[3] = fast_gen_cnt_r[7:2]; fa_wdata_c[3] = {9'd0, uni_pending_val_r}; end
                    endcase
                end
            end else if (fast_gen_enough) begin
                if (op_r == 4'd11) begin
                    case (fast_gen_cnt_r[1:0])
                    2'd0: begin fa_we_c[0] = 1'b1; fa_waddr_c[0] = fast_gen_cnt_r[7:2]; fa_wdata_c[0] = cbd_calc; end
                    2'd1: begin fa_we_c[1] = 1'b1; fa_waddr_c[1] = fast_gen_cnt_r[7:2]; fa_wdata_c[1] = cbd_calc; end
                    2'd2: begin fa_we_c[2] = 1'b1; fa_waddr_c[2] = fast_gen_cnt_r[7:2]; fa_wdata_c[2] = cbd_calc; end
                    default: begin fa_we_c[3] = 1'b1; fa_waddr_c[3] = fast_gen_cnt_r[7:2]; fa_wdata_c[3] = cbd_calc; end
                    endcase
                end else if (param_r[1:0] == 2'd0) begin
                    if ({20'd0, uni_d1_c} < q_r) begin
                        case (fast_gen_cnt_r[1:0])
                        2'd0: begin fa_we_c[0] = 1'b1; fa_waddr_c[0] = fast_gen_cnt_r[7:2]; fa_wdata_c[0] = {20'd0, uni_d1_c}; end
                        2'd1: begin fa_we_c[1] = 1'b1; fa_waddr_c[1] = fast_gen_cnt_r[7:2]; fa_wdata_c[1] = {20'd0, uni_d1_c}; end
                        2'd2: begin fa_we_c[2] = 1'b1; fa_waddr_c[2] = fast_gen_cnt_r[7:2]; fa_wdata_c[2] = {20'd0, uni_d1_c}; end
                        default: begin fa_we_c[3] = 1'b1; fa_waddr_c[3] = fast_gen_cnt_r[7:2]; fa_wdata_c[3] = {20'd0, uni_d1_c}; end
                        endcase
                    end else if ({20'd0, uni_d2_c} < q_r) begin
                        case (fast_gen_cnt_r[1:0])
                        2'd0: begin fa_we_c[0] = 1'b1; fa_waddr_c[0] = fast_gen_cnt_r[7:2]; fa_wdata_c[0] = {20'd0, uni_d2_c}; end
                        2'd1: begin fa_we_c[1] = 1'b1; fa_waddr_c[1] = fast_gen_cnt_r[7:2]; fa_wdata_c[1] = {20'd0, uni_d2_c}; end
                        2'd2: begin fa_we_c[2] = 1'b1; fa_waddr_c[2] = fast_gen_cnt_r[7:2]; fa_wdata_c[2] = {20'd0, uni_d2_c}; end
                        default: begin fa_we_c[3] = 1'b1; fa_waddr_c[3] = fast_gen_cnt_r[7:2]; fa_wdata_c[3] = {20'd0, uni_d2_c}; end
                        endcase
                    end
                end else if (param_r[1:0] == 2'd1) begin
                    if ({1'b0, uni_z204_c} < q_r) begin
                        case (fast_gen_cnt_r[1:0])
                        2'd0: begin fa_we_c[0] = 1'b1; fa_waddr_c[0] = fast_gen_cnt_r[7:2]; fa_wdata_c[0] = {9'd0, uni_z204_c}; end
                        2'd1: begin fa_we_c[1] = 1'b1; fa_waddr_c[1] = fast_gen_cnt_r[7:2]; fa_wdata_c[1] = {9'd0, uni_z204_c}; end
                        2'd2: begin fa_we_c[2] = 1'b1; fa_waddr_c[2] = fast_gen_cnt_r[7:2]; fa_wdata_c[2] = {9'd0, uni_z204_c}; end
                        default: begin fa_we_c[3] = 1'b1; fa_waddr_c[3] = fast_gen_cnt_r[7:2]; fa_wdata_c[3] = {9'd0, uni_z204_c}; end
                        endcase
                    end
                end else begin
                    if (bit_buf_r[22:0] < q_r[22:0]) begin
                        case (fast_gen_cnt_r[1:0])
                        2'd0: begin fa_we_c[0] = 1'b1; fa_waddr_c[0] = fast_gen_cnt_r[7:2]; fa_wdata_c[0] = {9'd0, bit_buf_r[22:0]}; end
                        2'd1: begin fa_we_c[1] = 1'b1; fa_waddr_c[1] = fast_gen_cnt_r[7:2]; fa_wdata_c[1] = {9'd0, bit_buf_r[22:0]}; end
                        2'd2: begin fa_we_c[2] = 1'b1; fa_waddr_c[2] = fast_gen_cnt_r[7:2]; fa_wdata_c[2] = {9'd0, bit_buf_r[22:0]}; end
                        default: begin fa_we_c[3] = 1'b1; fa_waddr_c[3] = fast_gen_cnt_r[7:2]; fa_wdata_c[3] = {9'd0, bit_buf_r[22:0]}; end
                        endcase
                    end
                end
            end
        end
        if (state == S_STRM) begin
            if ((op_arith_used && arith_valid_c && arith_req_ready && cmp_emit_now) ||
                ((!op_arith_used) && strm_cmp_go_c)) begin
                for (wi_w = 0; wi_w < LP_ITER_4; wi_w = wi_w + 1) begin
                    fo_we_c[wi_w] = 1'b1;
                    fo_waddr_c[wi_w] = strm_cmp_b_r[5:0];
                    fo_wdata_c[wi_w] = cmp_emit_val[wi_w];
                end
            end
        end else if (state == S_PK_LOOP) begin
            if (pk_consume_c && ((pack_cnt_r + width_r) >= 7'd32)) begin
                case (pack_out_cnt_r[1:0])
                2'd0: begin fo_we_c[0] = 1'b1; fo_waddr_c[0] = pack_out_cnt_r[7:2]; fo_wdata_c[0] = pack_fill_lo_c; end
                2'd1: begin fo_we_c[1] = 1'b1; fo_waddr_c[1] = pack_out_cnt_r[7:2]; fo_wdata_c[1] = pack_fill_lo_c; end
                2'd2: begin fo_we_c[2] = 1'b1; fo_waddr_c[2] = pack_out_cnt_r[7:2]; fo_wdata_c[2] = pack_fill_lo_c; end
                default: begin fo_we_c[3] = 1'b1; fo_waddr_c[3] = pack_out_cnt_r[7:2]; fo_wdata_c[3] = pack_fill_lo_c; end
                endcase
            end else if ((!(pack_in_idx_r < chunk_len_r)) &&
                         ((chunk_off_r + chunk_len_r) >= len_r) &&
                         (pack_cnt_r != 7'd0)) begin
                case (pack_out_cnt_r[1:0])
                2'd0: begin fo_we_c[0] = 1'b1; fo_waddr_c[0] = pack_out_cnt_r[7:2]; fo_wdata_c[0] = pack_buf_r[31:0]; end
                2'd1: begin fo_we_c[1] = 1'b1; fo_waddr_c[1] = pack_out_cnt_r[7:2]; fo_wdata_c[1] = pack_buf_r[31:0]; end
                2'd2: begin fo_we_c[2] = 1'b1; fo_waddr_c[2] = pack_out_cnt_r[7:2]; fo_wdata_c[2] = pack_buf_r[31:0]; end
                default: begin fo_we_c[3] = 1'b1; fo_waddr_c[3] = pack_out_cnt_r[7:2]; fo_wdata_c[3] = pack_buf_r[31:0]; end
                endcase
            end
        end else if (state == S_UN_LOOP) begin
            if ((idx_r < len_r) && (pack_cnt_r >= width_r)) begin
                case (unp_out_cnt_r[1:0])
                2'd0: begin fo_we_c[0] = 1'b1; fo_waddr_c[0] = unp_out_cnt_r[7:2]; fo_wdata_c[0] = pack_buf_r[31:0] & mask64_r[31:0]; end
                2'd1: begin fo_we_c[1] = 1'b1; fo_waddr_c[1] = unp_out_cnt_r[7:2]; fo_wdata_c[1] = pack_buf_r[31:0] & mask64_r[31:0]; end
                2'd2: begin fo_we_c[2] = 1'b1; fo_waddr_c[2] = unp_out_cnt_r[7:2]; fo_wdata_c[2] = pack_buf_r[31:0] & mask64_r[31:0]; end
                default: begin fo_we_c[3] = 1'b1; fo_waddr_c[3] = unp_out_cnt_r[7:2]; fo_wdata_c[3] = pack_buf_r[31:0] & mask64_r[31:0]; end
                endcase
            end
        end
    end

    // SRAM bank read control
    always @(*)
    begin
        for (wi_r = 0; wi_r < LP_ITER_4; wi_r = wi_r + 1) begin
            fa_re_c[wi_r] = 1'b0;
            fa_raddr_c[wi_r] = 6'd0;
            fb_re_c[wi_r] = 1'b0;
            fb_raddr_c[wi_r] = 6'd0;
            fo_re_c[wi_r] = 1'b0;
            fo_raddr_c[wi_r] = 6'd0;
        end
        if (state == S_STRM) begin
            if (strm_cmp_prefetch_cur_c || strm_cmp_prefetch_next_c) begin
                for (wi_r = 0; wi_r < LP_ITER_4; wi_r = wi_r + 1) begin
                    fa_re_c[wi_r] = 1'b1;
                    if (strm_cmp_prefetch_next_c)
                        fa_raddr_c[wi_r] = strm_cmp_nb_c[5:0];
                    else
                        fa_raddr_c[wi_r] = strm_cmp_b_r[5:0];
                end
                if (two_op_r) begin
                    for (wi_r = 0; wi_r < LP_ITER_4; wi_r = wi_r + 1) begin
                        fb_re_c[wi_r] = 1'b1;
                        if (strm_cmp_prefetch_next_c)
                            fb_raddr_c[wi_r] = strm_cmp_nb_c[5:0];
                        else
                            fb_raddr_c[wi_r] = strm_cmp_b_r[5:0];
                    end
                end
            end
            if (strm_wr_prefetch_cur_c || strm_wr_prefetch_next_c) begin
                for (wi_r = 0; wi_r < LP_ITER_4; wi_r = wi_r + 1) begin
                    fo_re_c[wi_r] = 1'b1;
                    if (strm_wr_prefetch_next_c)
                        fo_raddr_c[wi_r] = strm_wr_nb_c[5:0];
                    else
                        fo_raddr_c[wi_r] = strm_wr_b_r[5:0];
                end
            end
        end else if (state == S_FAST_WRONLY) begin
            if (fw_prefetch_cur_c || fw_prefetch_next_c) begin
                for (wi_r = 0; wi_r < LP_ITER_4; wi_r = wi_r + 1) begin
                    fa_re_c[wi_r] = 1'b1;
                    if (fw_prefetch_next_c)
                        fa_raddr_c[wi_r] = fw_next_row_w;
                    else
                        fa_raddr_c[wi_r] = fast_wr_batch_r[5:0];
                end
            end
        end else if (state == S_PK_WR) begin
            if (pk_wr_prefetch_cur_c || pk_wr_prefetch_next_c) begin
                for (wi_r = 0; wi_r < LP_ITER_4; wi_r = wi_r + 1) begin
                    fo_re_c[wi_r] = 1'b1;
                    if (pk_wr_prefetch_next_c)
                        fo_raddr_c[wi_r] = pk_next_row_w;
                    else
                        fo_raddr_c[wi_r] = fast_wr_batch_r[5:0];
                end
            end
        end else if (state == S_UN_WR) begin
            if (un_wr_prefetch_cur_c || un_wr_prefetch_next_c) begin
                for (wi_r = 0; wi_r < LP_ITER_4; wi_r = wi_r + 1) begin
                    fo_re_c[wi_r] = 1'b1;
                    if (un_wr_prefetch_next_c)
                        fo_raddr_c[wi_r] = un_next_row_w;
                    else
                        fo_raddr_c[wi_r] = fast_wr_batch_r[5:0];
                end
            end
        end else if (state == S_PK_LOOP) begin
            if (pk_rd_prefetch_cur_c || pk_rd_prefetch_next_c) begin
                case (pk_rd_idx_w[1:0])
                2'd0: begin fa_re_c[0] = 1'b1; fa_raddr_c[0] = pk_rd_idx_w[7:2]; end
                2'd1: begin fa_re_c[1] = 1'b1; fa_raddr_c[1] = pk_rd_idx_w[7:2]; end
                2'd2: begin fa_re_c[2] = 1'b1; fa_raddr_c[2] = pk_rd_idx_w[7:2]; end
                default: begin fa_re_c[3] = 1'b1; fa_raddr_c[3] = pk_rd_idx_w[7:2]; end
                endcase
            end
        end else if (state == S_UN_LOOP) begin
            if (un_rd_prefetch_cur_c || un_rd_prefetch_next_c) begin
                case (un_rd_idx_w[1:0])
                2'd0: begin fa_re_c[0] = 1'b1; fa_raddr_c[0] = un_rd_idx_w[7:2]; end
                2'd1: begin fa_re_c[1] = 1'b1; fa_raddr_c[1] = un_rd_idx_w[7:2]; end
                2'd2: begin fa_re_c[2] = 1'b1; fa_raddr_c[2] = un_rd_idx_w[7:2]; end
                default: begin fa_re_c[3] = 1'b1; fa_raddr_c[3] = un_rd_idx_w[7:2]; end
                endcase
            end
        end
    end

    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            state       <= S_IDLE;
            op_r        <= 4'd0;
            a_base_r    <= {MEM_AW{1'b0}};
            b_base_r    <= {MEM_AW{1'b0}};
            r_base_r    <= {MEM_AW{1'b0}};
            len_r       <= 11'd0;
            idx_r       <= 11'd0;
            out_idx_r   <= 11'd0;
            param_r     <= 6'h0;
            q_r         <= 32'd3329;
            two_op_r    <= 1'b0;
            done_r      <= 1'b0;
            error_r     <= 2'b00;
            fault_r     <= 4'h0;
            bit_buf_r   <= 96'h0;
            bit_cnt_r   <= 9'd0;
            uni_pending_r <= 1'b0;
            uni_pending_val_r <= 23'd0;
            pack_buf_r  <= 64'h0;
            pack_cnt_r  <= 7'd0;
            mask64_r    <= 64'h0;
            width_r     <= 7'd1;
            chunk_off_r <= 11'd0;
            chunk_len_r <= 11'd0;
            fast_batches_r <= 7'd0;
            fast_load_batch_r <= 7'd0;
            fast_wr_batch_r <= 7'd0;
            fast_req_batch_r <= 7'd0;
            fast_sent_mask_r <= 4'h0;
            fast_phase_r <= 1'b0;
            fast_active_r <= 1'b0;
            fast_active_we_r <= 1'b0;
            fast_gen_cnt_r <= 11'd0;
            fast_ld_b_r <= 1'b0;
            cmp_step_r <= 2'd0;
            pack_in_idx_r <= 11'd0;
            pack_out_cnt_r <= 11'd0;
            pack_wr_off_r <= 11'd0;
            unp_in_idx_r <= 11'd0;
            unp_out_cnt_r <= 11'd0;
            unp_total_in_r <= 11'd0;
            strm_rd_b_r <= 8'd0;
            strm_rd_ph_r <= 1'b0;
            strm_rd_sent_r <= 4'h0;
            strm_cmp_b_r <= 8'd0;
            strm_wr_b_r <= 8'd0;
            strm_wr_done_r <= 8'd0;
            strm_wr_sent_r <= 4'h0;
            strm_ordy_r <= 4'h0;
            strm_rph_r <= 4'h0;
            for (fi = 0; fi < LP_ITER_4; fi = fi + 1)
            begin
                strm_amask_r[fi] <= 4'h0;
                strm_bmask_r[fi] <= 4'h0;
                strm_rb_r[fi] <= 7'd0;
            end
            for (fi_1 = 0; fi_1 < LP_ITER_4; fi_1 = fi_1 + 1)
            begin
                fast_load_recv_cnt[fi_1] <= 7'd0;
                fast_bq_wptr[fi_1] <= 2'd0;
                fast_bq_rptr[fi_1] <= 2'd0;
                fast_bq_cnt[fi_1] <= 3'd0;
                cmp_ra_r[fi_1] <= 32'd0;
                cmp_rb_r[fi_1] <= 32'd0;
            end
        end
        else
        begin
            done_r <= 1'b0;

            case (state)
            S_IDLE:
            begin
                if (s_cmd_valid)
                begin
                    op_r      <= s_cmd_op;
                    a_base_r  <= s_cmd_opa;
                    b_base_r  <= s_cmd_opb;
                    r_base_r  <= s_cmd_opr;
                    len_r     <= {1'b0, s_cmd_len};
                    param_r   <= s_cmd_param[5:0];
                    idx_r     <= 11'd0;
                    out_idx_r <= 11'd0;
                    error_r   <= 2'b00;
                    two_op_r  <= (s_cmd_op == 4'd0) || (s_cmd_op == 4'd1) ||
                                 (s_cmd_op == 4'd4) || (s_cmd_op == 4'd9) ||
                                 (s_cmd_op == 4'd10);
                    case (s_cmd_param[1:0])
                    2'd0:
                    begin
                        q_r <= 32'd3329;
                    end
                    2'd1:
                    begin
                        q_r <= 32'd8380417;
                    end
                    2'd2:
                    begin
                        q_r <= 32'd12289;
                    end
                    2'd3:
                    begin
                        q_r <= 32'd65537;
                    end
                    endcase

                    if (s_cmd_len == 10'd0)
                    begin
                        error_r <= 2'b10;
                        state   <= S_DONE;
                    end
                    else if (({2'b0, s_cmd_opa} + {4'b0, 1'b0, s_cmd_len} > (1 << MEM_AW)) ||
                             ({2'b0, s_cmd_opb} + {4'b0, 1'b0, s_cmd_len} > (1 << MEM_AW)) ||
                             ({2'b0, s_cmd_opr} + {4'b0, 1'b0, s_cmd_len} > (1 << MEM_AW)))
                    begin
                        error_r <= 2'b11;
                        state   <= S_DONE;
                    end
                    else if ((s_cmd_op == 4'd11) || (s_cmd_op == 4'd12))
                    begin
                        bit_buf_r <= 96'h0;
                        bit_cnt_r <= 9'd0;
                        uni_pending_r <= 1'b0;
                        uni_pending_val_r <= 23'd0;
                        chunk_off_r <= 11'd0;
                        chunk_len_r <= first_chunk_len;
                        fast_batches_r <= (first_chunk_len + 11'd3) >> 2;
                        fast_wr_batch_r <= 7'd0;
                        fast_sent_mask_r <= 4'h0;
                        fast_gen_cnt_r <= 11'd0;
                        fast_phase_r <= 1'b0;
                        fast_active_r <= 1'b0;
                        fast_active_we_r <= 1'b0;
                        state <= S_FAST_GEN;
                    end
                    else if (s_cmd_op == 4'd13)
                    begin
                        width_r    <= width_cmd;
                        mask64_r   <= (64'd1 << width_cmd) - 64'd1;
                        pack_buf_r <= 64'h0;
                        pack_cnt_r <= 7'd0;
                        chunk_off_r <= 11'd0;
                        chunk_len_r <= first_chunk_len;
                        fast_batches_r <= (first_chunk_len + 11'd3) >> 2;
                        fast_load_batch_r <= 7'd0;
                        fast_sent_mask_r <= 4'h0;
                        fast_wr_batch_r <= 7'd0;
                        pack_in_idx_r <= 11'd0;
                        pack_out_cnt_r <= 11'd0;
                        pack_wr_off_r <= 11'd0;
                        for (fi_2 = 0; fi_2 < LP_ITER_4; fi_2 = fi_2 + 1)
                        begin
                            fast_load_recv_cnt[fi_2] <= 7'd0;
                            fast_bq_wptr[fi_2] <= 2'd0;
                            fast_bq_rptr[fi_2] <= 2'd0;
                            fast_bq_cnt[fi_2] <= 3'd0;
                        end
                        state <= S_FAST_LOAD;
                    end
                    else if (s_cmd_op == 4'd14)
                    begin
                        width_r    <= width_cmd;
                        mask64_r   <= (64'd1 << width_cmd) - 64'd1;
                        pack_buf_r <= 64'h0;
                        pack_cnt_r <= 7'd0;
                        unp_total_in_r <= ((unp_bits_c + 21'd31)) >> 5;
                        chunk_off_r <= 11'd0;
                        chunk_len_r <= ((((unp_bits_c + 21'd31)) >> 5) > 21'd256) ?
                                       11'd256 : (((unp_bits_c + 21'd31)) >> 5);
                        fast_batches_r <= (((unp_bits_c + 21'd31)) >> 5) > 21'd256 ?
                                          ((((11'd256) + 11'd3) >> 2)) :
                                          ((((unp_bits_c + 21'd31)) >> 5) + 21'd3) >> 2;
                        fast_load_batch_r <= 7'd0;
                        fast_sent_mask_r <= 4'h0;
                        fast_wr_batch_r <= 7'd0;
                        idx_r <= 11'd0;
                        out_idx_r <= 11'd0;
                        unp_in_idx_r <= 11'd0;
                        unp_out_cnt_r <= 11'd0;
                        for (fi_3 = 0; fi_3 < LP_ITER_4; fi_3 = fi_3 + 1)
                        begin
                            fast_load_recv_cnt[fi_3] <= 7'd0;
                            fast_bq_wptr[fi_3] <= 2'd0;
                            fast_bq_rptr[fi_3] <= 2'd0;
                            fast_bq_cnt[fi_3] <= 3'd0;
                        end
                        state <= S_FAST_LOAD;
                    end
                    else
                    begin
                        chunk_off_r <= 11'd0;
                        chunk_len_r <= first_chunk_len;
                        fast_batches_r <= (first_chunk_len + 11'd3) >> 2;
                        fast_load_batch_r <= 7'd0;
                        fast_wr_batch_r <= 7'd0;
                        fast_req_batch_r <= 7'd0;
                        fast_sent_mask_r <= 4'h0;
                        fast_phase_r <= 1'b0;
                        fast_active_r <= 1'b0;
                        fast_active_we_r <= 1'b0;
                        strm_rd_b_r <= 8'd0;
                        strm_rd_ph_r <= 1'b0;
                        strm_rd_sent_r <= 4'h0;
                        strm_cmp_b_r <= 8'd0;
                        strm_wr_b_r <= 8'd0;
                        strm_wr_done_r <= 8'd0;
                        strm_wr_sent_r <= 4'h0;
                        strm_ordy_r <= 4'h0;
                        strm_rph_r <= 4'h0;
                        cmp_step_r <= 2'd0;
                        for (fi_4 = 0; fi_4 < LP_ITER_4; fi_4 = fi_4 + 1)
                        begin
                            strm_amask_r[fi_4] <= 4'h0;
                            strm_bmask_r[fi_4] <= 4'h0;
                            strm_rb_r[fi_4] <= 7'd0;
                        end
                        for (fi_5 = 0; fi_5 < LP_ITER_4; fi_5 = fi_5 + 1)
                        begin
                            fast_load_recv_cnt[fi_5] <= 7'd0;
                            fast_bq_wptr[fi_5] <= 2'd0;
                            fast_bq_rptr[fi_5] <= 2'd0;
                            fast_bq_cnt[fi_5] <= 3'd0;
                        end
                        state <= S_STRM;
                    end
                end
            end

            S_PK_LOOP:
            begin
                if (pack_in_idx_r < chunk_len_r)
                begin
                    if (pk_rd_vld_r)
                    begin
                        if ((pack_cnt_r + width_r) >= 7'd32)
                        begin
                            pack_buf_r <= pack_fill_c >> 32;
                            pack_cnt_r <= pack_cnt_r + width_r - 7'd32;
                            pack_out_cnt_r <= pack_out_cnt_r + 11'd1;
                        end
                        else
                        begin
                            pack_buf_r <= pack_fill_c[63:0];
                            pack_cnt_r <= pack_cnt_r + width_r;
                        end
                        pack_in_idx_r <= pack_in_idx_r + 11'd1;
                    end
                end
                else
                begin
                    if ((chunk_off_r + chunk_len_r) >= len_r)
                    begin
                        if (pack_cnt_r != 7'd0)
                        begin
                            pack_out_cnt_r <= pack_out_cnt_r + 11'd1;
                            pack_buf_r <= 64'h0;
                            pack_cnt_r <= 7'd0;
                        end
                        fast_wr_batch_r <= 7'd0;
                        fast_sent_mask_r <= 4'h0;
                        state <= S_PK_WR;
                    end
                    else if (pack_out_cnt_r != 11'd0)
                    begin
                        fast_wr_batch_r <= 7'd0;
                        fast_sent_mask_r <= 4'h0;
                        state <= S_PK_WR;
                    end
                    else
                    begin
                        chunk_off_r <= chunk_off_r + chunk_len_r;
                        chunk_len_r <= fast_next_len_c;
                        fast_batches_r <= (fast_next_len_c + 11'd3) >> 2;
                        fast_load_batch_r <= 7'd0;
                        fast_sent_mask_r <= 4'h0;
                        for (fi_6 = 0; fi_6 < LP_ITER_4; fi_6 = fi_6 + 1)
                            fast_load_recv_cnt[fi_6] <= 7'd0;
                        state <= S_FAST_LOAD;
                    end
                end
            end

            S_PK_WR:
            begin
                if ({4'b0, fast_wr_batch_r} < pack_wr_batches_w)
                begin
                    if (fast_vec_all_sent)
                    begin
                        fast_sent_mask_r <= 4'h0;
                        if ({4'b0, fast_wr_batch_r} == (pack_wr_batches_w - 11'd1))
                        begin
                            pack_wr_off_r <= pack_wr_off_r + pack_out_cnt_r;
                            pack_out_cnt_r <= 11'd0;
                            if ((chunk_off_r + chunk_len_r) >= len_r)
                            begin
                                state <= S_DONE;
                            end
                            else
                            begin
                                chunk_off_r <= chunk_off_r + chunk_len_r;
                                chunk_len_r <= fast_next_len_c;
                                fast_batches_r <= (fast_next_len_c + 11'd3) >> 2;
                                fast_load_batch_r <= 7'd0;
                                fast_wr_batch_r <= 7'd0;
                                for (fi_7 = 0; fi_7 < LP_ITER_4; fi_7 = fi_7 + 1)
                                    fast_load_recv_cnt[fi_7] <= 7'd0;
                                state <= S_FAST_LOAD;
                            end
                        end
                        else
                        begin
                            fast_wr_batch_r <= fast_wr_batch_r + 7'd1;
                        end
                    end
                    else
                    begin
                        fast_sent_mask_r <= fast_vec_sent_next;
                    end
                end
            end

            S_UN_LOOP:
            begin
                if (idx_r >= len_r)
                begin
                    if (unp_out_cnt_r != 11'd0)
                    begin
                        fast_wr_batch_r <= 7'd0;
                        fast_sent_mask_r <= 4'h0;
                        state <= S_UN_WR;
                    end
                    else
                    begin
                        state <= S_DONE;
                    end
                end
                else if (pack_cnt_r >= width_r)
                begin
                    pack_buf_r <= pack_buf_r >> width_r;
                    pack_cnt_r <= pack_cnt_r - width_r;
                    unp_out_cnt_r <= unp_out_cnt_r + 11'd1;
                    idx_r <= idx_r + 11'd1;
                    if ((unp_out_cnt_r + 11'd1) >= 11'd256)
                    begin
                        fast_wr_batch_r <= 7'd0;
                        fast_sent_mask_r <= 4'h0;
                        state <= S_UN_WR;
                    end
                end
                else if (unp_in_idx_r < chunk_len_r)
                begin
                    if (un_rd_vld_r)
                    begin
                        pack_buf_r <= pack_buf_r |
                            ({32'b0, fa_rdata[unp_in_idx_r[1:0]]} << pack_cnt_r);
                        pack_cnt_r <= pack_cnt_r + 7'd32;
                        unp_in_idx_r <= unp_in_idx_r + 11'd1;
                    end
                end
                else if (unp_out_cnt_r != 11'd0)
                begin
                    fast_wr_batch_r <= 7'd0;
                    fast_sent_mask_r <= 4'h0;
                    state <= S_UN_WR;
                end
                else
                begin
                    chunk_off_r <= chunk_off_r + chunk_len_r;
                    chunk_len_r <= ((unp_total_in_r - (chunk_off_r + chunk_len_r)) > 11'd256) ?
                                   11'd256 : (unp_total_in_r - (chunk_off_r + chunk_len_r));
                    fast_batches_r <= ((((unp_total_in_r - (chunk_off_r + chunk_len_r)) > 11'd256) ?
                                        11'd256 : (unp_total_in_r - (chunk_off_r + chunk_len_r))) + 11'd3) >> 2;
                    fast_load_batch_r <= 7'd0;
                    fast_sent_mask_r <= 4'h0;
                    for (fi_8 = 0; fi_8 < LP_ITER_4; fi_8 = fi_8 + 1)
                        fast_load_recv_cnt[fi_8] <= 7'd0;
                    state <= S_FAST_LOAD;
                end
            end

            S_UN_WR:
            begin
                if ({4'b0, fast_wr_batch_r} < unp_wr_batches_w)
                begin
                    if (fast_vec_all_sent)
                    begin
                        fast_sent_mask_r <= 4'h0;
                        if ({4'b0, fast_wr_batch_r} == (unp_wr_batches_w - 11'd1))
                        begin
                            out_idx_r <= out_idx_r + unp_out_cnt_r;
                            unp_out_cnt_r <= 11'd0;
                            if ((idx_r >= len_r) &&
                                ((out_idx_r + unp_out_cnt_r) >= len_r))
                            begin
                                state <= S_DONE;
                            end
                            else if (unp_in_idx_r < chunk_len_r)
                            begin
                                fast_wr_batch_r <= 7'd0;
                                state <= S_UN_LOOP;
                            end
                            else
                            begin
                                chunk_off_r <= chunk_off_r + chunk_len_r;
                                chunk_len_r <= ((unp_total_in_r - (chunk_off_r + chunk_len_r)) > 11'd256) ?
                                               11'd256 : (unp_total_in_r - (chunk_off_r + chunk_len_r));
                                fast_batches_r <= ((((unp_total_in_r - (chunk_off_r + chunk_len_r)) > 11'd256) ?
                                                    11'd256 : (unp_total_in_r - (chunk_off_r + chunk_len_r))) + 11'd3) >> 2;
                                fast_load_batch_r <= 7'd0;
                                fast_wr_batch_r <= 7'd0;
                                for (fi_9 = 0; fi_9 < LP_ITER_4; fi_9 = fi_9 + 1)
                                    fast_load_recv_cnt[fi_9] <= 7'd0;
                                state <= S_FAST_LOAD;
                            end
                        end
                        else
                        begin
                            fast_wr_batch_r <= fast_wr_batch_r + 7'd1;
                        end
                    end
                    else
                    begin
                        fast_sent_mask_r <= fast_vec_sent_next;
                    end
                end
            end

            S_FAST_GEN:
            begin
                if ((op_r == 4'd12) && uni_pending_r)
                begin
                    uni_pending_r <= 1'b0;
                    if (uni_pending_val_r < q_r[22:0])
                    begin
                        if ((fast_gen_cnt_r + 11'd1) >= chunk_len_r)
                        begin
                            fast_wr_batch_r <= 7'd0;
                            fast_sent_mask_r <= 4'h0;
                            state <= S_FAST_WRONLY;
                        end
                        else
                        begin
                            fast_gen_cnt_r <= fast_gen_cnt_r + 11'd1;
                        end
                    end
                end
                else if (fast_gen_enough)
                begin
                    if (op_r == 4'd11)
                    begin
                        bit_buf_r <= bit_buf_r >> need_bits;
                        bit_cnt_r <= bit_cnt_r - {2'b0, need_bits};
                        if ((fast_gen_cnt_r + 11'd1) >= chunk_len_r)
                        begin
                            fast_wr_batch_r <= 7'd0;
                            fast_sent_mask_r <= 4'h0;
                            state <= S_FAST_WRONLY;
                        end
                        else
                        begin
                            fast_gen_cnt_r <= fast_gen_cnt_r + 11'd1;
                        end
                    end
                    else if (param_r[1:0] == 2'd0)
                    begin
                        bit_buf_r <= bit_buf_r >> 24;
                        bit_cnt_r <= bit_cnt_r - 9'd24;
                        if ({20'd0, uni_d1_c} < q_r)
                        begin
                            if ((fast_gen_cnt_r + 11'd1) >= chunk_len_r)
                            begin
                                fast_wr_batch_r <= 7'd0;
                                fast_sent_mask_r <= 4'h0;
                                state <= S_FAST_WRONLY;
                            end
                            else
                            begin
                                fast_gen_cnt_r <= fast_gen_cnt_r + 11'd1;
                                uni_pending_r <= 1'b1;
                                uni_pending_val_r <= {11'd0, uni_d2_c};
                            end
                        end
                        else if ({20'd0, uni_d2_c} < q_r)
                        begin
                            if ((fast_gen_cnt_r + 11'd1) >= chunk_len_r)
                            begin
                                fast_wr_batch_r <= 7'd0;
                                fast_sent_mask_r <= 4'h0;
                                state <= S_FAST_WRONLY;
                            end
                            else
                            begin
                                fast_gen_cnt_r <= fast_gen_cnt_r + 11'd1;
                            end
                        end
                    end
                    else if (param_r[1:0] == 2'd1)
                    begin
                        bit_buf_r <= bit_buf_r >> 24;
                        bit_cnt_r <= bit_cnt_r - 9'd24;
                        if ({1'b0, uni_z204_c} < q_r)
                        begin
                            if ((fast_gen_cnt_r + 11'd1) >= chunk_len_r)
                            begin
                                fast_wr_batch_r <= 7'd0;
                                fast_sent_mask_r <= 4'h0;
                                state <= S_FAST_WRONLY;
                            end
                            else
                            begin
                                fast_gen_cnt_r <= fast_gen_cnt_r + 11'd1;
                            end
                        end
                    end
                    else
                    begin
                        bit_buf_r <= bit_buf_r >> 23;
                        bit_cnt_r <= bit_cnt_r - 9'd23;
                        if (bit_buf_r[22:0] < q_r[22:0])
                        begin
                            if ((fast_gen_cnt_r + 11'd1) >= chunk_len_r)
                            begin
                                fast_wr_batch_r <= 7'd0;
                                fast_sent_mask_r <= 4'h0;
                                state <= S_FAST_WRONLY;
                            end
                            else
                            begin
                                fast_gen_cnt_r <= fast_gen_cnt_r + 11'd1;
                            end
                        end
                    end
                end
                else if (s_stream_valid)
                begin
                    bit_buf_r <= bit_buf_r |
                                 ({32'h0, s_stream_data} << bit_cnt_r[4:0]);
                    bit_cnt_r <= bit_cnt_r + 9'd64;
                end
            end

            S_FAST_LOAD:
            begin
                for (fi_10 = 0; fi_10 < LP_ITER_4; fi_10 = fi_10 + 1)
                begin
                    if (fast_vec_rsp_hs[fi_10])
                    begin
                        fast_load_recv_cnt[fi_10] <= fast_load_recv_cnt[fi_10] + 7'd1;
                    end
                end
                if (fast_load_batch_r < fast_batches_r)
                begin
                    if (fast_vec_all_sent)
                    begin
                        fast_load_batch_r <= fast_load_batch_r + 7'd1;
                        fast_sent_mask_r <= 4'h0;
                    end
                    else
                    begin
                        fast_sent_mask_r <= fast_vec_sent_next;
                    end
                end
                if ((fast_load_batch_r == fast_batches_r) && fast_load_all_recv)
                begin
                    fast_sent_mask_r <= 4'h0;
                    if (op_r == 4'd13)
                    begin
                        pack_in_idx_r <= 11'd0;
                        pack_out_cnt_r <= 11'd0;
                        fast_wr_batch_r <= 7'd0;
                        state <= S_PK_LOOP;
                    end
                    else if (op_r == 4'd14)
                    begin
                        unp_in_idx_r <= 11'd0;
                        state <= S_UN_LOOP;
                    end
                    else if (two_op_r && !fast_ld_b_r)
                    begin
                        fast_ld_b_r <= 1'b1;
                        fast_load_batch_r <= 7'd0;
                        fast_sent_mask_r <= 4'h0;
                        for (fi_11 = 0; fi_11 < LP_ITER_4; fi_11 = fi_11 + 1)
                            fast_load_recv_cnt[fi_11] <= 7'd0;
                        state <= S_FAST_LOAD;
                    end
                    else
                    begin
                        fast_ld_b_r <= 1'b0;
                        fast_wr_batch_r <= 7'd0;
                        cmp_step_r <= 2'd0;
                        state <= S_DONE;
                    end
                end
            end

            S_FAST_WRONLY:
            begin
                if (fast_wr_batch_r < fast_batches_r)
                begin
                    if (fast_vec_all_sent)
                    begin
                        fast_sent_mask_r <= 4'h0;
                        if (fast_wr_batch_r == (fast_batches_r - 7'd1))
                        begin
                            if ((chunk_off_r + chunk_len_r) >= len_r)
                            begin
                                state <= S_DONE;
                            end
                            else
                            begin
                                chunk_off_r <= chunk_off_r + chunk_len_r;
                                chunk_len_r <= fast_next_len_c;
                                fast_batches_r <= (fast_next_len_c + 11'd3) >> 2;
                                fast_load_batch_r <= 7'd0;
                                fast_wr_batch_r <= 7'd0;
                                fast_gen_cnt_r <= 11'd0;
                                fast_ld_b_r <= 1'b0;
                                cmp_step_r <= 2'd0;
                                for (fi_12 = 0; fi_12 < LP_ITER_4; fi_12 = fi_12 + 1)
                                    fast_load_recv_cnt[fi_12] <= 7'd0;
                                if ((op_r == 4'd11) || (op_r == 4'd12))
                                begin
                                    state <= S_FAST_GEN;
                                end
                                else
                                begin
                                    state <= S_FAST_LOAD;
                                end
                            end
                        end
                        else
                        begin
                            fast_wr_batch_r <= fast_wr_batch_r + 7'd1;
                        end
                    end
                    else
                    begin
                        fast_sent_mask_r <= fast_vec_sent_next;
                    end
                end
            end

            S_FAST_STREAM:
            begin
                for (fi_13 = 0; fi_13 < LP_ITER_4; fi_13 = fi_13 + 1)
                begin
                    if (fast_vec_rsp_hs[fi_13])
                    begin
                        fast_bq_wptr[fi_13] <= fast_bq_wptr[fi_13] + 2'd1;
                    end
                    if (fast_pop_mask[fi_13])
                    begin
                        fast_bq_rptr[fi_13] <= fast_bq_rptr[fi_13] + 2'd1;
                    end
                    fast_bq_cnt[fi_13] <= fast_bq_cnt[fi_13]
                        + (fast_vec_rsp_hs[fi_13] ? 3'd1 : 3'd0)
                        - (fast_pop_mask[fi_13] ? 3'd1 : 3'd0);
                end
                if (fast_stream_issue)
                begin
                    if (fast_vec_all_sent)
                    begin
                        fast_sent_mask_r <= 4'h0;
                        fast_active_r <= 1'b0;
                        fast_active_we_r <= 1'b0;
                        if (fast_stream_sel_wr)
                        begin
                            fast_phase_r <= 1'b0;
                            if (fast_wr_batch_r == (fast_batches_r - 7'd1))
                            begin
                                if ((chunk_off_r + chunk_len_r) >= len_r)
                                begin
                                    state <= S_DONE;
                                end
                                else
                                begin
                                    chunk_off_r <= chunk_off_r + chunk_len_r;
                                    chunk_len_r <= fast_next_len_c;
                                    fast_batches_r <= (fast_next_len_c + 11'd3) >> 2;
                                    fast_load_batch_r <= 7'd0;
                                    fast_req_batch_r <= 7'd0;
                                    fast_wr_batch_r <= 7'd0;
                                    fast_active_r <= 1'b0;
                                    fast_active_we_r <= 1'b0;
                                    fast_phase_r <= 1'b0;
                                    for (fi_14 = 0; fi_14 < LP_ITER_4; fi_14 = fi_14 + 1)
                                    begin
                                        fast_load_recv_cnt[fi_14] <= 7'd0;
                                        fast_bq_wptr[fi_14] <= 2'd0;
                                        fast_bq_rptr[fi_14] <= 2'd0;
                                        fast_bq_cnt[fi_14] <= 3'd0;
                                    end
                                    state <= S_FAST_LOAD;
                                end
                            end
                            else
                            begin
                                fast_wr_batch_r <= fast_wr_batch_r + 7'd1;
                            end
                        end
                        else
                        begin
                            fast_phase_r <= 1'b1;
                            fast_req_batch_r <= fast_req_batch_r + 7'd1;
                        end
                    end
                    else
                    begin
                        fast_sent_mask_r <= fast_vec_sent_next;
                        fast_active_r <= 1'b1;
                        fast_active_we_r <= fast_stream_sel_wr;
                    end
                end
            end

            S_STRM:
            begin
                // Response intake: per-lane in-order expected batch/phase.
                for (fi_19 = 0; fi_19 < LP_ITER_4; fi_19 = fi_19 + 1)
                begin
                    if (fast_vec_rsp_hs[fi_19])
                    begin
                        if (strm_rph_r[fi_19])
                        begin
                            strm_bmask_r[strm_rb_r[fi_19][1:0]][fi_19] <= 1'b1;
                        end
                        else
                        begin
                            strm_amask_r[strm_rb_r[fi_19][1:0]][fi_19] <= 1'b1;
                        end
                        if (two_op_r)
                        begin
                            if (strm_rph_r[fi_19])
                            begin
                                strm_rph_r[fi_19] <= 1'b0;
                                strm_rb_r[fi_19] <= strm_rb_r[fi_19] + 7'd1;
                            end
                            else
                            begin
                                strm_rph_r[fi_19] <= 1'b1;
                            end
                        end
                        else
                        begin
                            strm_rb_r[fi_19] <= strm_rb_r[fi_19] + 7'd1;
                        end
                    end
                end

                // Read beat issue.
                if (strm_do_rd_c)
                begin
                    if (strm_rd_complete_c)
                    begin
                        strm_rd_sent_r <= 4'h0;
                        if (two_op_r && !strm_rd_ph_r)
                        begin
                            strm_rd_ph_r <= 1'b1;
                        end
                        else
                        begin
                            strm_rd_ph_r <= 1'b0;
                            strm_rd_b_r <= strm_rd_b_r + 8'd1;
                        end
                    end
                    else
                    begin
                        strm_rd_sent_r <= strm_rd_sent_r | fast_vec_accept_mask;
                    end
                end

                // Compute step.
                if (op_arith_used)
                begin
                    if (arith_valid_c && arith_req_ready)
                    begin
                        if (!cmp_emit_now)
                        begin
                            if (((op_r == 4'd0) || (op_r == 4'd1) || (op_r == 4'd4) ||
                                 (op_r == 4'd5)) && (cmp_step_r == 2'd0))
                            begin
                                for (fi_20 = 0; fi_20 < LP_ITER_4; fi_20 = fi_20 + 1)
                                    cmp_ra_r[fi_20] <= arith_rsp_l24[fi_20];
                            end
                            else if ((op_r == 4'd4) && (cmp_step_r == 2'd1))
                            begin
                                for (fi_21 = 0; fi_21 < LP_ITER_4; fi_21 = fi_21 + 1)
                                    cmp_rb_r[fi_21] <= arith_rsp_l24[fi_21];
                            end
                            cmp_step_r <= cmp_step_r + 2'd1;
                        end
                        else
                        begin
                            strm_amask_r[strm_cmp_slot_c] <= 4'h0;
                            strm_bmask_r[strm_cmp_slot_c] <= 4'h0;
                            strm_ordy_r[strm_cmp_slot_c] <= 1'b1;
                            strm_cmp_b_r <= strm_cmp_b_r + 8'd1;
                            cmp_step_r <= 2'd0;
                        end
                    end
                end
                else if (strm_cmp_go_c)
                begin
                    strm_amask_r[strm_cmp_slot_c] <= 4'h0;
                    strm_bmask_r[strm_cmp_slot_c] <= 4'h0;
                    strm_ordy_r[strm_cmp_slot_c] <= 1'b1;
                    strm_cmp_b_r <= strm_cmp_b_r + 8'd1;
                    cmp_step_r <= 2'd0;
                end

                // Write beat issue and chunk sequencing.
                if (strm_do_wr_c)
                begin
                    if (!strm_wr_complete_c)
                    begin
                        strm_wr_sent_r <= strm_wr_sent_r | fast_vec_accept_mask;
                    end
                    else if (strm_wr_b_r != ({1'b0, strm_batches_c} - 8'd1))
                    begin
                        strm_wr_sent_r <= 4'h0;
                        strm_ordy_r[strm_wr_b_r[1:0]] <= 1'b0;
                        strm_wr_b_r <= strm_wr_b_r + 8'd1;
                        strm_wr_done_r <= strm_wr_done_r + 8'd1;
                    end
                    else if ((chunk_off_r + chunk_len_r) >= len_r)
                    begin
                        strm_wr_sent_r <= 4'h0;
                        state <= S_DONE;
                    end
                    else
                    begin
                        chunk_off_r <= chunk_off_r + chunk_len_r;
                        chunk_len_r <= fast_next_len_c;
                        strm_rd_b_r <= 8'd0;
                        strm_rd_ph_r <= 1'b0;
                        strm_rd_sent_r <= 4'h0;
                        strm_cmp_b_r <= 8'd0;
                        strm_wr_b_r <= 8'd0;
                        strm_wr_done_r <= 8'd0;
                        strm_wr_sent_r <= 4'h0;
                        strm_ordy_r <= 4'h0;
                        strm_rph_r <= 4'h0;
                        cmp_step_r <= 2'd0;
                        for (fi_24 = 0; fi_24 < LP_ITER_4; fi_24 = fi_24 + 1)
                        begin
                            strm_amask_r[fi_24] <= 4'h0;
                            strm_bmask_r[fi_24] <= 4'h0;
                            strm_rb_r[fi_24] <= 7'd0;
                        end
                    end
                end
            end

            S_DONE:
            begin
                done_r <= 1'b1;
                state  <= S_IDLE;
            end
            default:
            begin
                state <= S_IDLE;
            end
            endcase
        end
    end


    // SRAM prefetch valid tracking
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i) begin
            cmp_ab_vld_r <= 1'b0;
            strm_wr_vld_r <= 1'b0;
            fw_vld_r <= 1'b0;
            pk_wr_vld_r <= 1'b0;
            un_wr_vld_r <= 1'b0;
            pk_rd_vld_r <= 1'b0;
            un_rd_vld_r <= 1'b0;
        end else begin
            if (state == S_STRM) begin
                if (strm_cmp_prefetch_cur_c || strm_cmp_prefetch_next_c)
                    cmp_ab_vld_r <= 1'b1;
                else if (strm_cmp_finish_c)
                    cmp_ab_vld_r <= 1'b0;
                if (strm_wr_prefetch_cur_c || strm_wr_prefetch_next_c)
                    strm_wr_vld_r <= 1'b1;
                else if (strm_wr_complete_c)
                    strm_wr_vld_r <= 1'b0;
            end else begin
                cmp_ab_vld_r <= 1'b0;
                strm_wr_vld_r <= 1'b0;
            end
            if (state == S_FAST_WRONLY) begin
                if (fw_prefetch_cur_c || fw_prefetch_next_c)
                    fw_vld_r <= 1'b1;
                else if (fast_vec_all_sent)
                    fw_vld_r <= 1'b0;
            end else begin
                fw_vld_r <= 1'b0;
            end
            if (state == S_PK_WR) begin
                if (pk_wr_prefetch_cur_c || pk_wr_prefetch_next_c)
                    pk_wr_vld_r <= 1'b1;
                else if (fast_vec_all_sent)
                    pk_wr_vld_r <= 1'b0;
            end else begin
                pk_wr_vld_r <= 1'b0;
            end
            if (state == S_UN_WR) begin
                if (un_wr_prefetch_cur_c || un_wr_prefetch_next_c)
                    un_wr_vld_r <= 1'b1;
                else if (fast_vec_all_sent)
                    un_wr_vld_r <= 1'b0;
            end else begin
                un_wr_vld_r <= 1'b0;
            end
            if (state == S_PK_LOOP) begin
                if (pk_rd_prefetch_cur_c || pk_rd_prefetch_next_c)
                    pk_rd_vld_r <= 1'b1;
                else if (pk_consume_c)
                    pk_rd_vld_r <= 1'b0;
            end else begin
                pk_rd_vld_r <= 1'b0;
            end
            if (state == S_UN_LOOP) begin
                if (un_rd_prefetch_cur_c || un_rd_prefetch_next_c)
                    un_rd_vld_r <= 1'b1;
                else if (un_consume_c)
                    un_rd_vld_r <= 1'b0;
            end else begin
                un_rd_vld_r <= 1'b0;
            end
        end
    end

endmodule
