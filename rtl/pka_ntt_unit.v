//==============================================================================
// Copyright K.K.
//
// Module      : pka_ntt_unit
// Description : Unified radix-2 NTT/INTT/pointwise unit. All modular multiply
//               and reduce operations are issued to the shared PKA arithmetic
//               fabric; this module contains no local multiplier or divider.
//               Supports FIPS 203 q=3329 (n=256), FIPS 204 q=8380417 (n=256)
//               and q=12289 (n=256/512/1024) with masked coefficient storage.
//
//==============================================================================

module pka_ntt_unit #(
    parameter DATA_W    = 32,
    parameter MEM_AW    = 13,
    parameter NTT_LANES = 4
) (
    input  wire                      clk,
    input  wire                      rst_n,

    input  wire                      s_cmd_valid,
    output wire                      s_cmd_ready,
    input  wire [2:0]                s_cmd_op,
    input  wire [MEM_AW-1:0]         s_cmd_opa,
    input  wire [MEM_AW-1:0]         s_cmd_opb,
    input  wire [MEM_AW-1:0]         s_cmd_opr,
    input  wire [9:0]                s_cmd_len,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [7:0]                s_cmd_param,
    /* verilator lint_on UNUSEDSIGNAL */
    output wire                      m_rsp_done,
    output wire [1:0]                m_rsp_error,

    output wire [NTT_LANES-1:0]      m_mem_req_valid,
    input  wire [NTT_LANES-1:0]      m_mem_req_ready,
    output wire [NTT_LANES-1:0]      m_mem_we,
    output wire [NTT_LANES*MEM_AW-1:0] m_mem_addr,
    output wire [NTT_LANES*(DATA_W >> 3)-1:0] m_mem_be,
    output wire [NTT_LANES*DATA_W-1:0]   m_mem_wdata,
    input  wire [NTT_LANES-1:0]      m_mem_rsp_valid,
    output wire [NTT_LANES-1:0]      m_mem_rsp_ready,
    input  wire [NTT_LANES*DATA_W-1:0]   m_mem_rsp_rdata,
    output wire [3:0]                m_fault,

    output wire                      arith_req_valid,
    input  wire                      arith_req_ready,
    output wire [3:0]                arith_op,
    output wire [1:0]                arith_mod_sel,
    output wire [3:0]                arith_aux_d,
    output wire [4*48-1:0]           arith_a,
    output wire [4*48-1:0]           arith_b,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [4*96-1:0]           arith_rsp_data
    /* verilator lint_on UNUSEDSIGNAL */
);

    localparam [3:0] OP_MODMUL = 4'd1;
    localparam [5:0] S_IDLE        = 6'd0;
    localparam [5:0] S_MASK_REQ    = 6'd1;
    localparam [5:0] S_ZETA_PREP   = 6'd2;
    localparam [5:0] S_NINV_PREP   = 6'd3;
    localparam [5:0] S_INIT_XFORM  = 6'd4;
    localparam [5:0] S_POW_LOOP    = 6'd5;
    localparam [5:0] S_POW_RET     = 6'd6;
    localparam [5:0] S_BLK_START   = 6'd7;
    localparam [5:0] S_BF_RUN      = 6'd8;
    localparam [5:0] S_LOAD_RED    = 6'd12;
    localparam [5:0] S_STORE_PREP  = 6'd13;
    localparam [5:0] S_STORE_WR    = 6'd14;
    localparam [5:0] S_DONE        = 6'd23;
    localparam [5:0] S_ZINV_PREP   = 6'd24;
    localparam [5:0] S_PWM_STRM    = 6'd25;
    localparam [2:0] PACT_NA       = 3'd0;
    localparam [2:0] PACT_NB       = 3'd1;
    localparam [2:0] PACT_NR       = 3'd2;
    localparam [2:0] PACT_MUL      = 3'd3;
    localparam [2:0] PACT_P0       = 3'd4;
    localparam [2:0] PACT_P1       = 3'd5;
    localparam [2:0] PACT_Z        = 3'd6;
    localparam [2:0] POW_RET_ZETA = 3'd0;
    localparam [2:0] POW_RET_NINV = 3'd1;
    localparam [2:0] POW_RET_TW   = 3'd2;
    localparam [2:0] POW_RET_STEP = 3'd4;
    localparam [2:0] POW_RET_ZINV = 3'd5;

    localparam integer LP_ITER_4 = 4;
    integer pml;
    integer pml_1;
    integer pmm;
    integer ml;
    integer ml_1;
    integer ml_2;
    integer ml_3;
    integer ml_4;
    integer ml_5;
    integer ml_6;
    integer wi;

    genvar gv_nttrsp;
    genvar gv_stsp;

    wire rst_i;
    wire [10:0] n_dec;
    wire [1:0] mod_sel_in;
    wire len_is_bad;
    wire mod_n_bad;
    wire [14:0] end_a;
    wire [14:0] end_b;
    wire [14:0] end_r;
    wire addr_bad;
    wire [23:0] ntt_rand_c;
    wire [3:0] logn_new_c;
    wire [3:0] twn_gsh_c;
    wire [23:0] twn_step_c;
    wire [9:0] twn_top_c;
    wire [3:0] init_blkbits_c;
    wire [9:0] init_blkmax_c;
    wire [9:0] blk_start_c;
    wire [10:0] st_nq_c;
    wire [9:0] st_prep_c;
    wire [9:0] st_src0_c;
    wire [9:0] st_src1_c;
    wire [9:0] st_src2_c;
    wire [9:0] st_src3_c;
    wire [24:0] st_unmask0_w;
    wire [24:0] st_unmask1_w;
    wire [24:0] st_unmask2_w;
    wire [24:0] st_unmask3_w;
    wire [23:0] st_a0_c;
    wire [23:0] st_a1_c;
    wire [23:0] st_a2_c;
    wire [23:0] st_a3_c;
    wire [3:0] ld_rsp_hs_c;
    wire [3:0] ld_avail_c;
    wire ld_all_c;
    wire [31:0] ld_w0_c;
    wire [31:0] ld_w1_c;
    wire [31:0] ld_w2_c;
    wire [31:0] ld_w3_c;
    wire [31:0] ld_a0_c;
    wire [31:0] ld_a1_c;
    wire [31:0] ld_a2_c;
    wire [31:0] ld_a3_c;
    wire [23:0] ld_r0_c;
    wire [23:0] ld_r1_c;
    wire [23:0] ld_r2_c;
    wire [23:0] ld_r3_c;
    wire [23:0] ld_s0_c;
    wire [23:0] ld_s1_c;
    wire [23:0] ld_s2_c;
    wire [23:0] ld_s3_c;
    wire [24:0] ld_m0_c;
    wire [24:0] ld_m1_c;
    wire [24:0] ld_m2_c;
    wire [24:0] ld_m3_c;
    wire [23:0] ld_word0_c;
    wire [23:0] ld_word1_c;
    wire [23:0] ld_word2_c;
    wire [23:0] ld_word3_c;
    wire [9:0]  ld_last_c;
    wire [9:0]  st_last_c;
    wire [MEM_AW-1:0] ld_cur_base_c;
    wire [9:0] ld_bidx_c;
    wire bf_pair_c;
    wire [24:0] bf_a0_un;
    wire [24:0] bf_a1_un;
    wire [24:0] bf_b0_un;
    wire [24:0] bf_b1_un;
    wire [23:0] bf_a0_c;
    wire [23:0] bf_a1_c;
    wire [23:0] bf_b0_c;
    wire [23:0] bf_b1_c;
    wire [24:0] bf_dif0_un;
    wire [24:0] bf_dif1_un;
    wire [23:0] bf_dif0_c;
    wire [23:0] bf_dif1_c;
    wire bf_last_c;
    wire bf_block_last_c;
    wire [23:0] bf_mul0_c;
    wire [23:0] bf_mul1_c;
    wire [24:0] bf_sum_u0_c;
    wire [24:0] bf_sum_v0_c;
    wire [24:0] bf_sum_u1_c;
    wire [24:0] bf_sum_v1_c;
    wire [23:0] bf_new_u0_c;
    wire [23:0] bf_new_v0_c;
    wire [23:0] bf_new_u1_c;
    wire [23:0] bf_new_v1_c;
    wire [24:0] bf_mask_u0_c;
    wire [24:0] bf_mask_v0_c;
    wire [24:0] bf_mask_u1_c;
    wire [24:0] bf_mask_v1_c;
    wire [23:0] bf_masked_u0_c;
    wire [23:0] bf_masked_v0_c;
    wire [23:0] bf_masked_u1_c;
    wire [23:0] bf_masked_v1_c;
    wire [8:0] pwm_gmax_c;
    wire [1:0] pwm_cslot_c;
    wire pwm_cmp_valid_c;
    wire pwm_act_rdy_c;
    wire pwm_final_act_c;
    wire [127:0] pwm_ra_c;
    wire [127:0] pwm_rb_c;
    wire [127:0] pwm_rr_c;
    wire [127:0] pwm_ra_abs_c;
    wire [127:0] pwm_rb_abs_c;
    wire [127:0] pwm_rr_abs_c;
    wire [23:0] arith_rsp_l24 [0:3];
    wire [MEM_AW-1:0] st_addr_l [0:3];
    wire [DATA_W-1:0] st_wdata_l [0:3];
    wire [3:0] mem_req_hs_c;
    wire [3:0] mem_rsp_hs_c;
    wire [3:0] ld_sent_next_c;
    wire [3:0] st_sent_next_c;
    wire pwm_rd_has_c;
    wire pwm_wr_has_c;
    wire pwm_do_wr_c;
    wire pwm_do_rd_c;
    wire [3:0] pwm_rds_next_c;
    wire [3:0] pwm_wrs_next_c;
    wire [4:0] pwm_wr_slot_base_c;
    wire st_can_load_c;
    wire st_load_ok_c;
    wire bf_hs_c;
    wire bf_has_next_c;
    wire bf_rd_prefetch_cur_c;
    wire bf_rd_prefetch_next_c;
    wire st_rd_prefetch_cur_c;
    wire st_rd_prefetch_next_c;
    wire [9:0] blk_cnt_next_w;
    reg [9:0] blk_rev_next_c;
    wire [9:0] blk_start_next_c;
    wire [10:0] j_next_w;
    wire [9:0] bf_nx_base_w;
    wire [9:0] bf_nx0_w;
    wire [9:0] bf_nx1_w;
    wire [9:0] bf_nx2_w;
    wire [9:0] bf_nx3_w;
    reg [10:0] st_dest_nx0_c;
    reg [10:0] st_dest_nx1_c;
    reg [10:0] st_dest_nx2_c;
    reg [10:0] st_dest_nx3_c;
    reg [10:0] st_rev_nx0_c;
    reg [10:0] st_rev_nx1_c;
    reg [10:0] st_rev_nx2_c;
    reg [10:0] st_rev_nx3_c;
    wire [9:0] st_prep_next_w;
    wire [9:0] st_src0_nx_w;
    wire [9:0] st_src1_nx_w;
    wire [9:0] st_src2_nx_w;
    wire [9:0] st_src3_nx_w;
    wire [9:0] cb_rd_idx0_w;
    wire [9:0] cb_rd_idx1_w;
    wire [9:0] cb_rd_idx2_w;
    wire [9:0] cb_rd_idx3_w;
    wire cb_rd_go_c;
    wire cb_rd_use2_c;
    wire cb_rd_use3_c;
    wire [1:0] rd0_bank_c;
    wire [1:0] rd1_bank_c;
    wire [1:0] rd2_bank_c;
    wire [1:0] rd3_bank_c;

    reg [2:0] rst_sync_r;
    reg [5:0]  state;
    reg        pwm_mode_r;
    reg        pwm_pair_r;
    reg [10:0] n_r;
    reg [3:0]  logn_r;
    reg [3:0]  tw_bits_r;
    reg [1:0]  mod_sel_r;
    reg [23:0] mod_r;
    reg        inv_r;
    reg        raw_bitrev_r;
    reg        accum_r;
    reg [MEM_AW-1:0] src_base_r;
    reg [MEM_AW-1:0] b_base_r;
    reg [MEM_AW-1:0] dst_base_r;
    reg        done_r;
    reg [1:0]  error_r;
    reg [23:0] ntt_lfsr_r;
    reg [3:0] cb_we_c;
    reg [3:0] cb_re_c;
    reg [7:0] cb_waddr_c [0:3];
    reg [7:0] cb_raddr_c [0:3];
    reg [23:0] cb_wdata_c [0:3];
    wire [23:0] cb_rdata [0:3];
    reg bf_rd_vld_r;
    reg st_rd_vld_r;
    reg [23:0] fast_mask_r;
    reg [23:0] mask_mod_r;
    reg [9:0]  ld_grp_r;
    reg [3:0]  ld_sent_r;
    reg [3:0]  ld_got_r;
    reg [4*32-1:0] ld_raw_r;
    reg [9:0]  st_grp_r;
    reg [3:0]  st_sent_r;
    reg        st_buf_v_r;
    reg [4*DATA_W-1:0] st_wdata_r;
    reg [4*MEM_AW-1:0] st_addr_r;
    reg [23:0] zeta_r;
    reg [23:0] n_inv_r;
    reg [23:0] pow_base_r;
    reg [23:0] pow_acc_r;
    reg [23:0] pow_exp_r;
    reg [23:0] pow_result_r;
    reg [2:0]  pow_ret_r;
    reg [23:0] tw_z_r;
    reg [9:0]  kbase_r;
    reg [9:0]  blk_cnt_r;
    reg [9:0]  blk_max_r;
    reg [3:0]  blk_bits_r;
    reg [3:0]  stage_bits_r;
    reg [23:0] tw_step_r;
    reg        tw_step_v_r;
    reg [23:0] zeta_inv_r;
    reg [10:0] stage_len_r;
    reg [10:0] j_r;
    reg [31:0] pwm_ra_r [0:15];
    reg [31:0] pwm_rb_r [0:15];
    reg [31:0] pwm_rr_r [0:15];
    reg [3:0]  pwm_amask_r [0:3];
    reg [3:0]  pwm_bmask_r [0:3];
    reg [3:0]  pwm_rmask_r [0:3];
    reg [23:0] pwm_pa_r [0:3];
    reg [23:0] pwm_pb_r [0:3];
    reg [23:0] pwm_pr_r [0:3];
    reg [23:0] pwm_t1a_r, pwm_t2a_r, pwm_t4a_r, pwm_t5a_r;
    reg [23:0] pwm_t1b_r, pwm_t2b_r, pwm_t4b_r, pwm_t5b_r;
    reg [23:0] pwm_out_r [0:15];
    reg [3:0]  pwm_ordy_r;
    reg [8:0]  pwm_rdg_r;
    reg [1:0]  pwm_rdk_r;
    reg [3:0]  pwm_rds_r;
    reg [8:0]  pwm_cmpg_r;
    reg [2:0]  pwm_st_r;
    reg [8:0]  pwm_wrg_r;
    reg [8:0]  pwm_wrd_r;
    reg [3:0]  pwm_wrs_r;
    reg [8:0]  pwm_rbg_r [0:3];
    reg [1:0]  pwm_rbk_r [0:3];
    reg [23:0] pwm_res_c [0:3];
    reg [23:0] pwm_mres_c [0:3];
    reg [23:0] pwm_zv0_c;
    reg [23:0] pwm_zv1_c;
    reg [24:0] pwm_ts_a_c;
    reg [24:0] pwm_ts_b_c;
    reg [23:0] pwm_tr_a_c;
    reg [24:0] pwm_ms_a_c;
    reg [2:0]  pwm_act_c;
    reg [9:0] blk_rev_c;
    reg [9:0] krev_c;
    reg [10:0] st_dest0_c;
    reg [10:0] st_dest1_c;
    reg [10:0] st_dest2_c;
    reg [10:0] st_dest3_c;
    reg [10:0] st_rev0_c;
    reg [10:0] st_rev1_c;
    reg [10:0] st_rev2_c;
    reg [10:0] st_rev3_c;
    reg [9:0] rd0_idx_c;
    reg [9:0] rd1_idx_c;
    reg [9:0] rd2_idx_c;
    reg [9:0] rd3_idx_c;
    reg [23:0] rd0_dat_c;
    reg [23:0] rd1_dat_c;
    reg [23:0] rd2_dat_c;
    reg [23:0] rd3_dat_c;
    reg        cb_wr0_en_c;
    reg        cb_wr1_en_c;
    reg        cb_wr2_en_c;
    reg        cb_wr3_en_c;
    reg [9:0] cb_wr0_idx_c;
    reg [9:0] cb_wr1_idx_c;
    reg [9:0] cb_wr2_idx_c;
    reg [9:0] cb_wr3_idx_c;
    reg [23:0] cb_wr0_dat_c;
    reg [23:0] cb_wr1_dat_c;
    reg [23:0] cb_wr2_dat_c;
    reg [23:0] cb_wr3_dat_c;
    reg [NTT_LANES-1:0] mem_req_valid_c;
    reg [NTT_LANES-1:0] mem_we_c;
    reg [MEM_AW-1:0] mem_addr_arr [0:3];
    reg [DATA_W-1:0] mem_wdata_arr [0:3];
    reg [NTT_LANES-1:0] mem_rsp_ready_c;
    reg        arith_req_valid_c;
    reg [4*48-1:0] arith_a_c;
    reg [4*48-1:0] arith_b_c;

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

    genvar gb;
    generate
        for (gb = 0; gb < 4; gb = gb + 1) begin : g_cb_sram
            pka_sram_1r1w #(
                .DATA_W(24),
                .DEPTH(256),
                .ADDR_W(8)
            ) u_cb_bank (
                .clk   (clk),
                .we    (cb_we_c[gb]),
                .waddr (cb_waddr_c[gb]),
                .wdata (cb_wdata_c[gb]),
                .re    (cb_re_c[gb]),
                .raddr (cb_raddr_c[gb]),
                .rdata (cb_rdata[gb])
            );
        end
    endgenerate





    assign n_dec = (s_cmd_len == 10'd0) ? 11'd1024 : {1'b0, s_cmd_len};

    assign mod_sel_in = s_cmd_param[1:0];

    assign len_is_bad = !((n_dec == 11'd256) || (n_dec == 11'd512) ||
                          (n_dec == 11'd1024));

    assign mod_n_bad = (mod_sel_in == 2'd0) ? (n_dec != 11'd256) :
                       (mod_sel_in == 2'd1) ? !((n_dec == 11'd256) || (n_dec == 11'd512)) :
                       (mod_sel_in == 2'd2) ? !((n_dec == 11'd256) || (n_dec == 11'd512) ||
                                                (n_dec == 11'd1024)) : 1'b1;

    assign end_a = {2'b0, s_cmd_opa} + {4'b0, n_dec};
    assign end_b = {2'b0, s_cmd_opb} + {4'b0, n_dec};
    assign end_r = {2'b0, s_cmd_opr} + {4'b0, n_dec};

    assign addr_bad = (end_a > (1 << MEM_AW)) || (end_r > (1 << MEM_AW)) ||
                      ((s_cmd_op == 3'd3) && (end_b > (1 << MEM_AW)));


    assign ntt_rand_c = (ntt_lfsr_r == 24'h0) ? 24'h5A5A5A : ntt_lfsr_r;

    // Masked coefficient store, banked by index[1:0] and indexed by
    // index[9:2] inside a bank. Each bank carries two read and two write
    // accesses per cycle, which is exactly what one group of two butterflies
    // needs: a group touches two banks with two reads and two writes each.
    // Compared with the flat array this replaces the 1024-way read
    // multiplexers with four 256-way ones selected by a fixed index slice.




    // Streaming PWM group buffer and request trackers.


    assign logn_new_c = (n_dec == 11'd256) ? 4'd8 :
                        (n_dec == 11'd512) ? 4'd9 : 4'd10;

    // Twiddle sequencing. The twiddle of a block is zeta to the bit-reversed
    // global block counter, so within one stage the exponents form a geometric
    // series and one modular multiply per block replaces a full modular
    // exponentiation. To make the series monotone the blocks of a stage are
    // visited in bit-reversed order, which is legal because the blocks of a
    // stage are independent.
    assign twn_gsh_c = tw_bits_r - blk_bits_r;

    assign twn_step_c = {24'd1} << twn_gsh_c;
    assign twn_top_c = ({10'd1} << tw_bits_r) - 10'd1;

    always @(*)
    begin
        case (blk_bits_r)
            4'd0:
            begin
                blk_rev_c = 10'd0;
            end
            4'd1:
            begin
                blk_rev_c = {9'd0, blk_cnt_r[0]};
            end
            4'd2:
            begin
                blk_rev_c = {8'd0, blk_cnt_r[0], blk_cnt_r[1]};
            end
            4'd3:
            begin
                blk_rev_c = {7'd0, blk_cnt_r[0], blk_cnt_r[1], blk_cnt_r[2]};
            end
            4'd4:
            begin
                blk_rev_c = {6'd0, blk_cnt_r[0], blk_cnt_r[1], blk_cnt_r[2],
                               blk_cnt_r[3]};
            end
            4'd5:
            begin
                blk_rev_c = {5'd0, blk_cnt_r[0], blk_cnt_r[1], blk_cnt_r[2],
                               blk_cnt_r[3], blk_cnt_r[4]};
            end
            4'd6:
            begin
                blk_rev_c = {4'd0, blk_cnt_r[0], blk_cnt_r[1], blk_cnt_r[2],
                               blk_cnt_r[3], blk_cnt_r[4], blk_cnt_r[5]};
            end
            4'd7:
            begin
                blk_rev_c = {3'd0, blk_cnt_r[0], blk_cnt_r[1], blk_cnt_r[2],
                               blk_cnt_r[3], blk_cnt_r[4], blk_cnt_r[5],
                               blk_cnt_r[6]};
            end
            4'd8:
            begin
                blk_rev_c = {2'd0, blk_cnt_r[0], blk_cnt_r[1], blk_cnt_r[2],
                               blk_cnt_r[3], blk_cnt_r[4], blk_cnt_r[5],
                               blk_cnt_r[6], blk_cnt_r[7]};
            end
            default:
            begin
                blk_rev_c = {1'd0, blk_cnt_r[0], blk_cnt_r[1], blk_cnt_r[2],
                                  blk_cnt_r[3], blk_cnt_r[4], blk_cnt_r[5],
                                  blk_cnt_r[6], blk_cnt_r[7], blk_cnt_r[8]};
            end
        endcase
    end
    always @(*)
    begin
        case (blk_bits_r)
            4'd0:
            begin
                blk_rev_next_c = 10'd0;
            end
            4'd1:
            begin
                blk_rev_next_c = {9'd0, blk_cnt_next_w[0]};
            end
            4'd2:
            begin
                blk_rev_next_c = {8'd0, blk_cnt_next_w[0], blk_cnt_next_w[1]};
            end
            4'd3:
            begin
                blk_rev_next_c = {7'd0, blk_cnt_next_w[0], blk_cnt_next_w[1], blk_cnt_next_w[2]};
            end
            4'd4:
            begin
                blk_rev_next_c = {6'd0, blk_cnt_next_w[0], blk_cnt_next_w[1], blk_cnt_next_w[2],
                               blk_cnt_next_w[3]};
            end
            4'd5:
            begin
                blk_rev_next_c = {5'd0, blk_cnt_next_w[0], blk_cnt_next_w[1], blk_cnt_next_w[2],
                               blk_cnt_next_w[3], blk_cnt_next_w[4]};
            end
            4'd6:
            begin
                blk_rev_next_c = {4'd0, blk_cnt_next_w[0], blk_cnt_next_w[1], blk_cnt_next_w[2],
                               blk_cnt_next_w[3], blk_cnt_next_w[4], blk_cnt_next_w[5]};
            end
            4'd7:
            begin
                blk_rev_next_c = {3'd0, blk_cnt_next_w[0], blk_cnt_next_w[1], blk_cnt_next_w[2],
                               blk_cnt_next_w[3], blk_cnt_next_w[4], blk_cnt_next_w[5],
                               blk_cnt_next_w[6]};
            end
            4'd8:
            begin
                blk_rev_next_c = {2'd0, blk_cnt_next_w[0], blk_cnt_next_w[1], blk_cnt_next_w[2],
                               blk_cnt_next_w[3], blk_cnt_next_w[4], blk_cnt_next_w[5],
                               blk_cnt_next_w[6], blk_cnt_next_w[7]};
            end
            default:
            begin
                blk_rev_next_c = {1'd0, blk_cnt_next_w[0], blk_cnt_next_w[1], blk_cnt_next_w[2],
                                  blk_cnt_next_w[3], blk_cnt_next_w[4], blk_cnt_next_w[5],
                                  blk_cnt_next_w[6], blk_cnt_next_w[7], blk_cnt_next_w[8]};
            end
        endcase
    end

    // Bit reversal of the running block counter, in twiddle-index width.
    always @(*)
    begin
        case (tw_bits_r)
            4'd7:
            begin
                krev_c = {3'd0, kbase_r[0], kbase_r[1], kbase_r[2], kbase_r[3],
                            kbase_r[4], kbase_r[5], kbase_r[6]};
            end
            4'd8:
            begin
                krev_c = {2'd0, kbase_r[0], kbase_r[1], kbase_r[2], kbase_r[3],
                            kbase_r[4], kbase_r[5], kbase_r[6], kbase_r[7]};
            end
            4'd9:
            begin
                krev_c = {1'd0, kbase_r[0], kbase_r[1], kbase_r[2], kbase_r[3],
                            kbase_r[4], kbase_r[5], kbase_r[6], kbase_r[7],
                            kbase_r[8]};
            end
            default:
            begin
                krev_c = {kbase_r[0], kbase_r[1], kbase_r[2], kbase_r[3],
                               kbase_r[4], kbase_r[5], kbase_r[6], kbase_r[7],
                               kbase_r[8], kbase_r[9]};
            end
        endcase
    end

    assign init_blkbits_c = inv_r ? ((mod_sel_r == 2'd0) ? (logn_r - 4'd2) :
                                                       (logn_r - 4'd1)) : 4'd0;
    assign init_blkmax_c = ({10'd1} << init_blkbits_c) - 10'd1;

    assign blk_start_c = blk_rev_c << (stage_bits_r + 4'd1);

    // Store-out group addressing. Four words per group go to the four
    // memory lanes. In symbol order a group is four consecutive indices; in
    // bit-reversed order it is the four indices i + k*(n/4), whose source
    // banks are pair-wise distinct, so all four banks are fetched at once.
    assign st_nq_c = n_r >> 2;
    assign st_prep_c = st_buf_v_r ? (st_grp_r + 10'd1) : st_grp_r;
    always @(*)
    begin
        if (raw_bitrev_r)
        begin
            st_dest0_c = {1'b0, st_prep_c};
            st_dest1_c = {1'b0, st_prep_c} + st_nq_c;
            st_dest2_c = {1'b0, st_prep_c} + {st_nq_c[9:0], 1'b0};
            st_dest3_c = {1'b0, st_prep_c} + {st_nq_c[9:0], 1'b0} + st_nq_c;
        end
        else
        begin
            st_dest0_c = {st_prep_c[8:0], 2'b00};
            st_dest1_c = {st_prep_c[8:0], 2'b00} + 11'd1;
            st_dest2_c = {st_prep_c[8:0], 2'b00} + 11'd2;
            st_dest3_c = {st_prep_c[8:0], 2'b00} + 11'd3;
        end
    end

    always @(*)
    begin
        if (raw_bitrev_r)
        begin
            st_dest_nx0_c = {1'b0, st_prep_next_w};
            st_dest_nx1_c = {1'b0, st_prep_next_w} + st_nq_c;
            st_dest_nx2_c = {1'b0, st_prep_next_w} + {st_nq_c[9:0], 1'b0};
            st_dest_nx3_c = {1'b0, st_prep_next_w} + {st_nq_c[9:0], 1'b0} + st_nq_c;
        end
        else
        begin
            st_dest_nx0_c = {st_prep_next_w[8:0], 2'b00};
            st_dest_nx1_c = {st_prep_next_w[8:0], 2'b00} + 11'd1;
            st_dest_nx2_c = {st_prep_next_w[8:0], 2'b00} + 11'd2;
            st_dest_nx3_c = {st_prep_next_w[8:0], 2'b00} + 11'd3;
        end
    end

    always @(*)
    begin
        st_rev0_c = 11'd0;
        st_rev1_c = 11'd0;
        st_rev2_c = 11'd0;
        st_rev3_c = 11'd0;
        case (logn_r)
            4'd8:
            begin
                st_rev0_c = {3'd0, st_dest0_c[0], st_dest0_c[1], st_dest0_c[2],
                             st_dest0_c[3], st_dest0_c[4], st_dest0_c[5],
                             st_dest0_c[6], st_dest0_c[7]};
                st_rev1_c = {3'd0, st_dest1_c[0], st_dest1_c[1], st_dest1_c[2],
                             st_dest1_c[3], st_dest1_c[4], st_dest1_c[5],
                             st_dest1_c[6], st_dest1_c[7]};
                st_rev2_c = {3'd0, st_dest2_c[0], st_dest2_c[1], st_dest2_c[2],
                             st_dest2_c[3], st_dest2_c[4], st_dest2_c[5],
                             st_dest2_c[6], st_dest2_c[7]};
                st_rev3_c = {3'd0, st_dest3_c[0], st_dest3_c[1], st_dest3_c[2],
                             st_dest3_c[3], st_dest3_c[4], st_dest3_c[5],
                             st_dest3_c[6], st_dest3_c[7]};
            end
            4'd9:
            begin
                st_rev0_c = {2'd0, st_dest0_c[0], st_dest0_c[1], st_dest0_c[2],
                             st_dest0_c[3], st_dest0_c[4], st_dest0_c[5],
                             st_dest0_c[6], st_dest0_c[7], st_dest0_c[8]};
                st_rev1_c = {2'd0, st_dest1_c[0], st_dest1_c[1], st_dest1_c[2],
                             st_dest1_c[3], st_dest1_c[4], st_dest1_c[5],
                             st_dest1_c[6], st_dest1_c[7], st_dest1_c[8]};
                st_rev2_c = {2'd0, st_dest2_c[0], st_dest2_c[1], st_dest2_c[2],
                             st_dest2_c[3], st_dest2_c[4], st_dest2_c[5],
                             st_dest2_c[6], st_dest2_c[7], st_dest2_c[8]};
                st_rev3_c = {2'd0, st_dest3_c[0], st_dest3_c[1], st_dest3_c[2],
                             st_dest3_c[3], st_dest3_c[4], st_dest3_c[5],
                             st_dest3_c[6], st_dest3_c[7], st_dest3_c[8]};
            end
            default:
            begin
                st_rev0_c = {1'd0, st_dest0_c[0], st_dest0_c[1], st_dest0_c[2],
                             st_dest0_c[3], st_dest0_c[4], st_dest0_c[5],
                             st_dest0_c[6], st_dest0_c[7], st_dest0_c[8],
                             st_dest0_c[9]};
                st_rev1_c = {1'd0, st_dest1_c[0], st_dest1_c[1], st_dest1_c[2],
                             st_dest1_c[3], st_dest1_c[4], st_dest1_c[5],
                             st_dest1_c[6], st_dest1_c[7], st_dest1_c[8],
                             st_dest1_c[9]};
                st_rev2_c = {1'd0, st_dest2_c[0], st_dest2_c[1], st_dest2_c[2],
                             st_dest2_c[3], st_dest2_c[4], st_dest2_c[5],
                             st_dest2_c[6], st_dest2_c[7], st_dest2_c[8],
                             st_dest2_c[9]};
                st_rev3_c = {1'd0, st_dest3_c[0], st_dest3_c[1], st_dest3_c[2],
                             st_dest3_c[3], st_dest3_c[4], st_dest3_c[5],
                             st_dest3_c[6], st_dest3_c[7], st_dest3_c[8],
                             st_dest3_c[9]};
            end
        endcase
    end

    always @(*)
    begin
        st_rev_nx0_c = 11'd0;
        st_rev_nx1_c = 11'd0;
        st_rev_nx2_c = 11'd0;
        st_rev_nx3_c = 11'd0;
        case (logn_r)
            4'd8:
            begin
                st_rev_nx0_c = {3'd0, st_dest_nx0_c[0], st_dest_nx0_c[1], st_dest_nx0_c[2],
                             st_dest_nx0_c[3], st_dest_nx0_c[4], st_dest_nx0_c[5],
                             st_dest_nx0_c[6], st_dest_nx0_c[7]};
                st_rev_nx1_c = {3'd0, st_dest_nx1_c[0], st_dest_nx1_c[1], st_dest_nx1_c[2],
                             st_dest_nx1_c[3], st_dest_nx1_c[4], st_dest_nx1_c[5],
                             st_dest_nx1_c[6], st_dest_nx1_c[7]};
                st_rev_nx2_c = {3'd0, st_dest_nx2_c[0], st_dest_nx2_c[1], st_dest_nx2_c[2],
                             st_dest_nx2_c[3], st_dest_nx2_c[4], st_dest_nx2_c[5],
                             st_dest_nx2_c[6], st_dest_nx2_c[7]};
                st_rev_nx3_c = {3'd0, st_dest_nx3_c[0], st_dest_nx3_c[1], st_dest_nx3_c[2],
                             st_dest_nx3_c[3], st_dest_nx3_c[4], st_dest_nx3_c[5],
                             st_dest_nx3_c[6], st_dest_nx3_c[7]};
            end
            4'd9:
            begin
                st_rev_nx0_c = {2'd0, st_dest_nx0_c[0], st_dest_nx0_c[1], st_dest_nx0_c[2],
                             st_dest_nx0_c[3], st_dest_nx0_c[4], st_dest_nx0_c[5],
                             st_dest_nx0_c[6], st_dest_nx0_c[7], st_dest_nx0_c[8]};
                st_rev_nx1_c = {2'd0, st_dest_nx1_c[0], st_dest_nx1_c[1], st_dest_nx1_c[2],
                             st_dest_nx1_c[3], st_dest_nx1_c[4], st_dest_nx1_c[5],
                             st_dest_nx1_c[6], st_dest_nx1_c[7], st_dest_nx1_c[8]};
                st_rev_nx2_c = {2'd0, st_dest_nx2_c[0], st_dest_nx2_c[1], st_dest_nx2_c[2],
                             st_dest_nx2_c[3], st_dest_nx2_c[4], st_dest_nx2_c[5],
                             st_dest_nx2_c[6], st_dest_nx2_c[7], st_dest_nx2_c[8]};
                st_rev_nx3_c = {2'd0, st_dest_nx3_c[0], st_dest_nx3_c[1], st_dest_nx3_c[2],
                             st_dest_nx3_c[3], st_dest_nx3_c[4], st_dest_nx3_c[5],
                             st_dest_nx3_c[6], st_dest_nx3_c[7], st_dest_nx3_c[8]};
            end
            default:
            begin
                st_rev_nx0_c = {1'd0, st_dest_nx0_c[0], st_dest_nx0_c[1], st_dest_nx0_c[2],
                             st_dest_nx0_c[3], st_dest_nx0_c[4], st_dest_nx0_c[5],
                             st_dest_nx0_c[6], st_dest_nx0_c[7], st_dest_nx0_c[8],
                             st_dest_nx0_c[9]};
                st_rev_nx1_c = {1'd0, st_dest_nx1_c[0], st_dest_nx1_c[1], st_dest_nx1_c[2],
                             st_dest_nx1_c[3], st_dest_nx1_c[4], st_dest_nx1_c[5],
                             st_dest_nx1_c[6], st_dest_nx1_c[7], st_dest_nx1_c[8],
                             st_dest_nx1_c[9]};
                st_rev_nx2_c = {1'd0, st_dest_nx2_c[0], st_dest_nx2_c[1], st_dest_nx2_c[2],
                             st_dest_nx2_c[3], st_dest_nx2_c[4], st_dest_nx2_c[5],
                             st_dest_nx2_c[6], st_dest_nx2_c[7], st_dest_nx2_c[8],
                             st_dest_nx2_c[9]};
                st_rev_nx3_c = {1'd0, st_dest_nx3_c[0], st_dest_nx3_c[1], st_dest_nx3_c[2],
                             st_dest_nx3_c[3], st_dest_nx3_c[4], st_dest_nx3_c[5],
                             st_dest_nx3_c[6], st_dest_nx3_c[7], st_dest_nx3_c[8],
                             st_dest_nx3_c[9]};
            end
        endcase
    end

    assign st_src0_c = raw_bitrev_r ? st_rev0_c : st_dest0_c;
    assign st_src1_c = raw_bitrev_r ? st_rev1_c : st_dest1_c;
    assign st_src2_c = raw_bitrev_r ? st_rev2_c : st_dest2_c;
    assign st_src3_c = raw_bitrev_r ? st_rev3_c : st_dest3_c;
    assign st_prep_next_w = st_prep_c + 10'd1;
    assign st_src0_nx_w = raw_bitrev_r ? st_rev_nx0_c[9:0] : st_dest_nx0_c[9:0];
    assign st_src1_nx_w = raw_bitrev_r ? st_rev_nx1_c[9:0] : st_dest_nx1_c[9:0];
    assign st_src2_nx_w = raw_bitrev_r ? st_rev_nx2_c[9:0] : st_dest_nx2_c[9:0];
    assign st_src3_nx_w = raw_bitrev_r ? st_rev_nx3_c[9:0] : st_dest_nx3_c[9:0];

    // Coefficient store read ports: 0/1 serve the first butterfly of a group
    // (u0, v0) or the store-out word, 2/3 the second butterfly (u1, v1).
    always @(*)
    begin
        rd0_idx_c = blk_start_c + j_r[9:0];
        rd1_idx_c = blk_start_c + j_r[9:0] + stage_len_r[9:0];
        rd2_idx_c = blk_start_c + j_r[9:0] + 10'd1;
        rd3_idx_c = blk_start_c + j_r[9:0] + stage_len_r[9:0] + 10'd1;
        if ((state == S_STORE_PREP) || (state == S_STORE_WR))
        begin
            rd0_idx_c = st_src0_c;
            rd1_idx_c = st_src1_c;
            rd2_idx_c = st_src2_c;
            rd3_idx_c = st_src3_c;
        end
    end

    assign rd0_bank_c = {^rd0_idx_c[9:1], rd0_idx_c[0]};
    assign rd1_bank_c = {^rd1_idx_c[9:1], rd1_idx_c[0]};
    assign rd2_bank_c = {^rd2_idx_c[9:1], rd2_idx_c[0]};
    assign rd3_bank_c = {^rd3_idx_c[9:1], rd3_idx_c[0]};
    always @(*)
    begin
        rd0_dat_c = cb_rdata[rd0_bank_c];
        rd1_dat_c = cb_rdata[rd1_bank_c];
        rd2_dat_c = cb_rdata[rd2_bank_c];
        rd3_dat_c = cb_rdata[rd3_bank_c];
    end

    assign st_unmask0_w = {1'b0, rd0_dat_c} + {1'b0, mod_r} - {1'b0, mask_mod_r};
    assign st_unmask1_w = {1'b0, rd1_dat_c} + {1'b0, mod_r} - {1'b0, mask_mod_r};
    assign st_unmask2_w = {1'b0, rd2_dat_c} + {1'b0, mod_r} - {1'b0, mask_mod_r};
    assign st_unmask3_w = {1'b0, rd3_dat_c} + {1'b0, mod_r} - {1'b0, mask_mod_r};
    assign st_a0_c = (st_unmask0_w >= {1'b0, mod_r}) ?
                     (st_unmask0_w[23:0] - mod_r) : st_unmask0_w[23:0];
    assign st_a1_c = (st_unmask1_w >= {1'b0, mod_r}) ?
                     (st_unmask1_w[23:0] - mod_r) : st_unmask1_w[23:0];
    assign st_a2_c = (st_unmask2_w >= {1'b0, mod_r}) ?
                     (st_unmask2_w[23:0] - mod_r) : st_unmask2_w[23:0];
    assign st_a3_c = (st_unmask3_w >= {1'b0, mod_r}) ?
                     (st_unmask3_w[23:0] - mod_r) : st_unmask3_w[23:0];

    // Load group reduction: four raw words enter the fabric in one request
    // (one lane each), and each lane result is folded back to the unsigned
    // residue with the output mask applied.
    // A lane that has not been captured yet is taken straight from the
    // response bus in the cycle it arrives.
    assign ld_rsp_hs_c = m_mem_rsp_valid &
                         ((state == S_LOAD_RED) ? (~ld_got_r) : 4'h0);
    assign ld_avail_c = ld_got_r | ld_rsp_hs_c;
    assign ld_all_c = (ld_avail_c == 4'hF);
    assign ld_w0_c = ld_got_r[0] ? ld_raw_r[31:0] : m_mem_rsp_rdata[31:0];
    assign ld_w1_c = ld_got_r[1] ? ld_raw_r[63:32] : m_mem_rsp_rdata[63:32];
    assign ld_w2_c = ld_got_r[2] ? ld_raw_r[95:64] : m_mem_rsp_rdata[95:64];
    assign ld_w3_c = ld_got_r[3] ? ld_raw_r[127:96] : m_mem_rsp_rdata[127:96];
    assign ld_a0_c = ld_w0_c[31] ? (~ld_w0_c + 32'd1) : ld_w0_c;
    assign ld_a1_c = ld_w1_c[31] ? (~ld_w1_c + 32'd1) : ld_w1_c;
    assign ld_a2_c = ld_w2_c[31] ? (~ld_w2_c + 32'd1) : ld_w2_c;
    assign ld_a3_c = ld_w3_c[31] ? (~ld_w3_c + 32'd1) : ld_w3_c;
    assign ld_r0_c = arith_rsp_data[23:0];
    assign ld_r1_c = arith_rsp_data[119:96];
    assign ld_r2_c = arith_rsp_data[215:192];
    assign ld_r3_c = arith_rsp_data[311:288];
    assign ld_s0_c = ld_w0_c[31] ? ((ld_r0_c == 24'd0) ? 24'd0 : (mod_r - ld_r0_c)) : ld_r0_c;
    assign ld_s1_c = ld_w1_c[31] ? ((ld_r1_c == 24'd0) ? 24'd0 : (mod_r - ld_r1_c)) : ld_r1_c;
    assign ld_s2_c = ld_w2_c[31] ? ((ld_r2_c == 24'd0) ? 24'd0 : (mod_r - ld_r2_c)) : ld_r2_c;
    assign ld_s3_c = ld_w3_c[31] ? ((ld_r3_c == 24'd0) ? 24'd0 : (mod_r - ld_r3_c)) : ld_r3_c;
    assign ld_m0_c = {1'b0, ld_s0_c} + {1'b0, mask_mod_r};
    assign ld_m1_c = {1'b0, ld_s1_c} + {1'b0, mask_mod_r};
    assign ld_m2_c = {1'b0, ld_s2_c} + {1'b0, mask_mod_r};
    assign ld_m3_c = {1'b0, ld_s3_c} + {1'b0, mask_mod_r};
    assign ld_word0_c = (ld_m0_c >= {1'b0, mod_r}) ? (ld_m0_c[23:0] - mod_r) : ld_m0_c[23:0];
    assign ld_word1_c = (ld_m1_c >= {1'b0, mod_r}) ? (ld_m1_c[23:0] - mod_r) : ld_m1_c[23:0];
    assign ld_word2_c = (ld_m2_c >= {1'b0, mod_r}) ? (ld_m2_c[23:0] - mod_r) : ld_m2_c[23:0];
    assign ld_word3_c = (ld_m3_c >= {1'b0, mod_r}) ? (ld_m3_c[23:0] - mod_r) : ld_m3_c[23:0];

    // Load / store group counters and handshake masks.
    assign ld_last_c = {1'b0, n_r[10:2]} - 10'd1;
    assign st_last_c = {1'b0, n_r[10:2]} - 10'd1;
    assign ld_cur_base_c = src_base_r + {1'b0, ld_grp_r, 2'b00};
    assign ld_bidx_c = {ld_grp_r[7:0], 2'b00};

    always @(*)
    begin
        cb_wr0_en_c = 1'b0;
        cb_wr1_en_c = 1'b0;
        cb_wr2_en_c = 1'b0;
        cb_wr3_en_c = 1'b0;
        cb_wr0_idx_c = 10'd0;
        cb_wr1_idx_c = 10'd0;
        cb_wr2_idx_c = 10'd0;
        cb_wr3_idx_c = 10'd0;
        cb_wr0_dat_c = 24'd0;
        cb_wr1_dat_c = 24'd0;
        cb_wr2_dat_c = 24'd0;
        cb_wr3_dat_c = 24'd0;
        if (arith_req_ready && ((state != S_LOAD_RED) || ld_all_c) &&
            ((state != S_BF_RUN) || bf_rd_vld_r))
        begin
            case (state)
                S_LOAD_RED:
                begin
                    cb_wr0_en_c = 1'b1;
                    cb_wr1_en_c = 1'b1;
                    cb_wr2_en_c = 1'b1;
                    cb_wr3_en_c = 1'b1;
                    cb_wr0_idx_c = ld_bidx_c;
                    cb_wr1_idx_c = ld_bidx_c + 10'd1;
                    cb_wr2_idx_c = ld_bidx_c + 10'd2;
                    cb_wr3_idx_c = ld_bidx_c + 10'd3;
                    cb_wr0_dat_c = ld_word0_c;
                    cb_wr1_dat_c = ld_word1_c;
                    cb_wr2_dat_c = ld_word2_c;
                    cb_wr3_dat_c = ld_word3_c;
                end
                S_BF_RUN:
                begin
                    cb_wr0_en_c = 1'b1;
                    cb_wr1_en_c = 1'b1;
                    cb_wr0_idx_c = blk_start_c + j_r[9:0];
                    cb_wr1_idx_c = cb_wr0_idx_c + stage_len_r[9:0];
                    cb_wr0_dat_c = bf_masked_u0_c;
                    cb_wr1_dat_c = bf_masked_v0_c;
                    if (bf_pair_c)
                    begin
                        cb_wr0_en_c = 1'b1;
                        cb_wr1_en_c = 1'b1;
                        cb_wr2_en_c = 1'b1;
                        cb_wr3_en_c = 1'b1;
                        cb_wr2_idx_c = cb_wr0_idx_c + 10'd1;
                        cb_wr3_idx_c = cb_wr1_idx_c + 10'd1;
                        cb_wr2_dat_c = bf_masked_u1_c;
                        cb_wr3_dat_c = bf_masked_v1_c;
                    end
                end
                S_PWM_STRM:
                begin
                    if (pwm_act_rdy_c && pwm_final_act_c)
                    begin
                        cb_wr0_en_c = 1'b1;
                        cb_wr1_en_c = 1'b1;
                        cb_wr2_en_c = 1'b1;
                        cb_wr3_en_c = 1'b1;
                        cb_wr0_idx_c = {pwm_cmpg_r[7:0], 2'b00};
                        cb_wr1_idx_c = {pwm_cmpg_r[7:0], 2'b00} + 10'd1;
                        cb_wr2_idx_c = {pwm_cmpg_r[7:0], 2'b00} + 10'd2;
                        cb_wr3_idx_c = {pwm_cmpg_r[7:0], 2'b00} + 10'd3;
                        cb_wr0_dat_c = pwm_mres_c[0];
                        cb_wr1_dat_c = pwm_mres_c[1];
                        cb_wr2_dat_c = pwm_mres_c[2];
                        cb_wr3_dat_c = pwm_mres_c[3];
                    end
                end
                default:
                begin
                end
            endcase
        end
    end

    wire [1:0] cbw0_bank_w;
    wire [1:0] cbw1_bank_w;
    wire [1:0] cbw2_bank_w;
    wire [1:0] cbw3_bank_w;
    assign cbw0_bank_w = {^cb_wr0_idx_c[9:1], cb_wr0_idx_c[0]};
    assign cbw1_bank_w = {^cb_wr1_idx_c[9:1], cb_wr1_idx_c[0]};
    assign cbw2_bank_w = {^cb_wr2_idx_c[9:1], cb_wr2_idx_c[0]};
    assign cbw3_bank_w = {^cb_wr3_idx_c[9:1], cb_wr3_idx_c[0]};
    always @(*)
    begin
        for (wi = 0; wi < LP_ITER_4; wi = wi + 1) begin
            cb_we_c[wi] = 1'b0;
            cb_waddr_c[wi] = 8'd0;
            cb_wdata_c[wi] = 24'd0;
        end
        for (wi = 0; wi < LP_ITER_4; wi = wi + 1) begin
            if (cb_wr0_en_c && (cbw0_bank_w == wi[1:0])) begin
                cb_we_c[wi] = 1'b1;
                cb_waddr_c[wi] = cb_wr0_idx_c[9:2];
                cb_wdata_c[wi] = cb_wr0_dat_c;
            end else if (cb_wr1_en_c && (cbw1_bank_w == wi[1:0])) begin
                cb_we_c[wi] = 1'b1;
                cb_waddr_c[wi] = cb_wr1_idx_c[9:2];
                cb_wdata_c[wi] = cb_wr1_dat_c;
            end else if (cb_wr2_en_c && (cbw2_bank_w == wi[1:0])) begin
                cb_we_c[wi] = 1'b1;
                cb_waddr_c[wi] = cb_wr2_idx_c[9:2];
                cb_wdata_c[wi] = cb_wr2_dat_c;
            end else if (cb_wr3_en_c && (cbw3_bank_w == wi[1:0])) begin
                cb_we_c[wi] = 1'b1;
                cb_waddr_c[wi] = cb_wr3_idx_c[9:2];
                cb_wdata_c[wi] = cb_wr3_dat_c;
            end
        end
    end

    // Butterfly index and coefficient read.
    // Butterfly group: two butterflies of one 2L-wide block per cycle, both
    // driven by the block twiddle. A width-one block falls back to a single
    // butterfly per cycle.
    assign bf_pair_c = (stage_len_r != 11'd1);

    assign bf_a0_un = {1'b0, rd0_dat_c} + {1'b0, mod_r} - {1'b0, mask_mod_r};
    assign bf_a1_un = {1'b0, rd1_dat_c} + {1'b0, mod_r} - {1'b0, mask_mod_r};
    assign bf_b0_un = {1'b0, rd2_dat_c} + {1'b0, mod_r} - {1'b0, mask_mod_r};
    assign bf_b1_un = {1'b0, rd3_dat_c} + {1'b0, mod_r} - {1'b0, mask_mod_r};

    assign bf_a0_c = (bf_a0_un >= {1'b0, mod_r}) ? (bf_a0_un[23:0] - mod_r) : bf_a0_un[23:0];
    assign bf_a1_c = (bf_a1_un >= {1'b0, mod_r}) ? (bf_a1_un[23:0] - mod_r) : bf_a1_un[23:0];
    assign bf_b0_c = (bf_b0_un >= {1'b0, mod_r}) ? (bf_b0_un[23:0] - mod_r) : bf_b0_un[23:0];
    assign bf_b1_c = (bf_b1_un >= {1'b0, mod_r}) ? (bf_b1_un[23:0] - mod_r) : bf_b1_un[23:0];

    assign bf_dif0_un = {1'b0, bf_a1_c} + {1'b0, mod_r} - {1'b0, bf_a0_c};
    assign bf_dif1_un = {1'b0, bf_b1_c} + {1'b0, mod_r} - {1'b0, bf_b0_c};
    assign bf_dif0_c = (bf_dif0_un >= {1'b0, mod_r}) ? (bf_dif0_un[23:0] - mod_r) : bf_dif0_un[23:0];
    assign bf_dif1_c = (bf_dif1_un >= {1'b0, mod_r}) ? (bf_dif1_un[23:0] - mod_r) : bf_dif1_un[23:0];

    assign bf_last_c = bf_pair_c ? (j_r == (stage_len_r - 11'd2)) :
                                  (j_r == (stage_len_r - 11'd1));
    assign bf_block_last_c = (blk_cnt_r == blk_max_r);
    assign blk_cnt_next_w = blk_cnt_r + 10'd1;
    assign blk_start_next_c = blk_rev_next_c << (stage_bits_r + 4'd1);
    assign j_next_w = j_r + (bf_pair_c ? 11'd2 : 11'd1);
    assign bf_nx_base_w = bf_last_c ? blk_start_next_c :
                          (blk_start_c + j_next_w[9:0]);
    assign bf_nx0_w = bf_nx_base_w;
    assign bf_nx1_w = bf_nx_base_w + stage_len_r[9:0];
    assign bf_nx2_w = bf_nx_base_w + 10'd1;
    assign bf_nx3_w = bf_nx_base_w + stage_len_r[9:0] + 10'd1;
    assign bf_has_next_c = !(bf_last_c && bf_block_last_c);
    assign bf_hs_c = (state == S_BF_RUN) && bf_rd_vld_r && arith_req_ready;
    assign bf_rd_prefetch_cur_c = (state == S_BF_RUN) && (!bf_rd_vld_r);
    assign bf_rd_prefetch_next_c = bf_hs_c && bf_has_next_c;
    assign st_rd_prefetch_cur_c = (state == S_STORE_PREP) && (!st_rd_vld_r) &&
                                   (st_prep_c <= st_last_c);
    assign st_rd_prefetch_next_c = (state == S_STORE_PREP) && st_load_ok_c &&
                                   ((st_prep_c + 10'd1) <= st_last_c);

    // Butterfly results. Lane 0 of the shared fabric carries the first
    // butterfly of the group and lane 1 the second.
    assign bf_mul0_c = arith_rsp_data[23:0];
    assign bf_mul1_c = arith_rsp_data[119:96];

    assign bf_sum_u0_c = inv_r ? ({1'b0, bf_a0_c} + {1'b0, bf_a1_c}) :
                                ({1'b0, bf_a0_c} + {1'b0, bf_mul0_c});
    assign bf_sum_v0_c = inv_r ? {1'b0, bf_mul0_c} :
                                ({1'b0, bf_a0_c} + {1'b0, mod_r} - {1'b0, bf_mul0_c});
    assign bf_sum_u1_c = inv_r ? ({1'b0, bf_b0_c} + {1'b0, bf_b1_c}) :
                                ({1'b0, bf_b0_c} + {1'b0, bf_mul1_c});
    assign bf_sum_v1_c = inv_r ? {1'b0, bf_mul1_c} :
                                ({1'b0, bf_b0_c} + {1'b0, mod_r} - {1'b0, bf_mul1_c});
    assign bf_new_u0_c = (bf_sum_u0_c >= {1'b0, mod_r}) ?
                         (bf_sum_u0_c[23:0] - mod_r) : bf_sum_u0_c[23:0];
    assign bf_new_v0_c = (bf_sum_v0_c >= {1'b0, mod_r}) ?
                         (bf_sum_v0_c[23:0] - mod_r) : bf_sum_v0_c[23:0];
    assign bf_new_u1_c = (bf_sum_u1_c >= {1'b0, mod_r}) ?
                         (bf_sum_u1_c[23:0] - mod_r) : bf_sum_u1_c[23:0];
    assign bf_new_v1_c = (bf_sum_v1_c >= {1'b0, mod_r}) ?
                         (bf_sum_v1_c[23:0] - mod_r) : bf_sum_v1_c[23:0];

    assign bf_mask_u0_c = {1'b0, bf_new_u0_c} + {1'b0, mask_mod_r};
    assign bf_mask_v0_c = {1'b0, bf_new_v0_c} + {1'b0, mask_mod_r};
    assign bf_mask_u1_c = {1'b0, bf_new_u1_c} + {1'b0, mask_mod_r};
    assign bf_mask_v1_c = {1'b0, bf_new_v1_c} + {1'b0, mask_mod_r};
    assign bf_masked_u0_c = (bf_mask_u0_c >= {1'b0, mod_r}) ?
                            (bf_mask_u0_c[23:0] - mod_r) : bf_mask_u0_c[23:0];
    assign bf_masked_v0_c = (bf_mask_v0_c >= {1'b0, mod_r}) ?
                            (bf_mask_v0_c[23:0] - mod_r) : bf_mask_v0_c[23:0];
    assign bf_masked_u1_c = (bf_mask_u1_c >= {1'b0, mod_r}) ?
                            (bf_mask_u1_c[23:0] - mod_r) : bf_mask_u1_c[23:0];
    assign bf_masked_v1_c = (bf_mask_v1_c >= {1'b0, mod_r}) ?
                            (bf_mask_v1_c[23:0] - mod_r) : bf_mask_v1_c[23:0];

    // Streaming PWM combinational paths.
    always @(*)
    begin
        pwm_act_c = PACT_NA;
        if (pwm_pair_r)
        begin
            if (accum_r)
            begin
                case (pwm_st_r)
                    3'd0:
                    begin
                        pwm_act_c = PACT_NA;
                    end
                    3'd1:
                    begin
                        pwm_act_c = PACT_NB;
                    end
                    3'd2:
                    begin
                        pwm_act_c = PACT_NR;
                    end
                    3'd3:
                    begin
                        pwm_act_c = PACT_P0;
                    end
                    3'd4:
                    begin
                        pwm_act_c = PACT_P1;
                    end
                    default:
                    begin
                        pwm_act_c = PACT_Z;
                    end
                endcase
            end
            else
            begin
                case (pwm_st_r)
                    3'd0:
                    begin
                        pwm_act_c = PACT_NA;
                    end
                    3'd1:
                    begin
                        pwm_act_c = PACT_NB;
                    end
                    3'd2:
                    begin
                        pwm_act_c = PACT_P0;
                    end
                    3'd3:
                    begin
                        pwm_act_c = PACT_P1;
                    end
                    default:
                    begin
                        pwm_act_c = PACT_Z;
                    end
                endcase
            end
        end
        else
        begin
            if (accum_r)
            begin
                case (pwm_st_r)
                    3'd0:
                    begin
                        pwm_act_c = PACT_NA;
                    end
                    3'd1:
                    begin
                        pwm_act_c = PACT_NB;
                    end
                    3'd2:
                    begin
                        pwm_act_c = PACT_NR;
                    end
                    default:
                    begin
                        pwm_act_c = PACT_MUL;
                    end
                endcase
            end
            else
            begin
                case (pwm_st_r)
                    3'd0:
                    begin
                        pwm_act_c = PACT_NA;
                    end
                    3'd1:
                    begin
                        pwm_act_c = PACT_NB;
                    end
                    default:
                    begin
                        pwm_act_c = PACT_MUL;
                    end
                endcase
            end
        end
    end

    assign pwm_gmax_c = n_r[10:2];
    assign pwm_cslot_c = pwm_cmpg_r[1:0];

    assign pwm_cmp_valid_c = (pwm_cmpg_r < pwm_gmax_c);
    assign pwm_act_rdy_c = (!pwm_cmp_valid_c) ? 1'b0 :
        (pwm_act_c == PACT_NA) ? (pwm_amask_r[pwm_cslot_c] == 4'hF) :
        (pwm_act_c == PACT_NB) ? (pwm_bmask_r[pwm_cslot_c] == 4'hF) :
        (pwm_act_c == PACT_NR) ? (pwm_rmask_r[pwm_cslot_c] == 4'hF) : 1'b1;
    assign pwm_final_act_c = (pwm_act_c == PACT_MUL) || (pwm_act_c == PACT_Z);

    assign pwm_ra_c[31:0] = pwm_ra_r[{pwm_cslot_c, 2'd0}];
    assign pwm_ra_c[63:32] = pwm_ra_r[{pwm_cslot_c, 2'd1}];
    assign pwm_ra_c[95:64] = pwm_ra_r[{pwm_cslot_c, 2'd2}];
    assign pwm_ra_c[127:96] = pwm_ra_r[{pwm_cslot_c, 2'd3}];
    assign pwm_rb_c[31:0] = pwm_rb_r[{pwm_cslot_c, 2'd0}];
    assign pwm_rb_c[63:32] = pwm_rb_r[{pwm_cslot_c, 2'd1}];
    assign pwm_rb_c[95:64] = pwm_rb_r[{pwm_cslot_c, 2'd2}];
    assign pwm_rb_c[127:96] = pwm_rb_r[{pwm_cslot_c, 2'd3}];
    assign pwm_rr_c[31:0] = pwm_rr_r[{pwm_cslot_c, 2'd0}];
    assign pwm_rr_c[63:32] = pwm_rr_r[{pwm_cslot_c, 2'd1}];
    assign pwm_rr_c[95:64] = pwm_rr_r[{pwm_cslot_c, 2'd2}];
    assign pwm_rr_c[127:96] = pwm_rr_r[{pwm_cslot_c, 2'd3}];
    assign pwm_ra_abs_c[31:0] = pwm_ra_c[31] ?
        (~pwm_ra_c[31:0] + 32'd1) : pwm_ra_c[31:0];
    assign pwm_ra_abs_c[63:32] = pwm_ra_c[63] ?
        (~pwm_ra_c[63:32] + 32'd1) : pwm_ra_c[63:32];
    assign pwm_ra_abs_c[95:64] = pwm_ra_c[95] ?
        (~pwm_ra_c[95:64] + 32'd1) : pwm_ra_c[95:64];
    assign pwm_ra_abs_c[127:96] = pwm_ra_c[127] ?
        (~pwm_ra_c[127:96] + 32'd1) : pwm_ra_c[127:96];
    assign pwm_rb_abs_c[31:0] = pwm_rb_c[31] ?
        (~pwm_rb_c[31:0] + 32'd1) : pwm_rb_c[31:0];
    assign pwm_rb_abs_c[63:32] = pwm_rb_c[63] ?
        (~pwm_rb_c[63:32] + 32'd1) : pwm_rb_c[63:32];
    assign pwm_rb_abs_c[95:64] = pwm_rb_c[95] ?
        (~pwm_rb_c[95:64] + 32'd1) : pwm_rb_c[95:64];
    assign pwm_rb_abs_c[127:96] = pwm_rb_c[127] ?
        (~pwm_rb_c[127:96] + 32'd1) : pwm_rb_c[127:96];
    assign pwm_rr_abs_c[31:0] = pwm_rr_c[31] ?
        (~pwm_rr_c[31:0] + 32'd1) : pwm_rr_c[31:0];
    assign pwm_rr_abs_c[63:32] = pwm_rr_c[63] ?
        (~pwm_rr_c[63:32] + 32'd1) : pwm_rr_c[63:32];
    assign pwm_rr_abs_c[95:64] = pwm_rr_c[95] ?
        (~pwm_rr_c[95:64] + 32'd1) : pwm_rr_c[95:64];
    assign pwm_rr_abs_c[127:96] = pwm_rr_c[127] ?
        (~pwm_rr_c[127:96] + 32'd1) : pwm_rr_c[127:96];

    // Pair twiddle ROM: zeta^(2*bitrev7(2g)+1) and zeta^(2*bitrev7(2g+1)+1).
    always @(*)
    begin
        pwm_zv0_c = 24'd0;
        pwm_zv1_c = 24'd0;
        case (pwm_cmpg_r[5:0])
            6'd0: begin pwm_zv0_c = 24'd17; pwm_zv1_c = 24'd3312; end
            6'd1: begin pwm_zv0_c = 24'd2761; pwm_zv1_c = 24'd568; end
            6'd2: begin pwm_zv0_c = 24'd583; pwm_zv1_c = 24'd2746; end
            6'd3: begin pwm_zv0_c = 24'd2649; pwm_zv1_c = 24'd680; end
            6'd4: begin pwm_zv0_c = 24'd1637; pwm_zv1_c = 24'd1692; end
            6'd5: begin pwm_zv0_c = 24'd723; pwm_zv1_c = 24'd2606; end
            6'd6: begin pwm_zv0_c = 24'd2288; pwm_zv1_c = 24'd1041; end
            6'd7: begin pwm_zv0_c = 24'd1100; pwm_zv1_c = 24'd2229; end
            6'd8: begin pwm_zv0_c = 24'd1409; pwm_zv1_c = 24'd1920; end
            6'd9: begin pwm_zv0_c = 24'd2662; pwm_zv1_c = 24'd667; end
            6'd10: begin pwm_zv0_c = 24'd3281; pwm_zv1_c = 24'd48; end
            6'd11: begin pwm_zv0_c = 24'd233; pwm_zv1_c = 24'd3096; end
            6'd12: begin pwm_zv0_c = 24'd756; pwm_zv1_c = 24'd2573; end
            6'd13: begin pwm_zv0_c = 24'd2156; pwm_zv1_c = 24'd1173; end
            6'd14: begin pwm_zv0_c = 24'd3015; pwm_zv1_c = 24'd314; end
            6'd15: begin pwm_zv0_c = 24'd3050; pwm_zv1_c = 24'd279; end
            6'd16: begin pwm_zv0_c = 24'd1703; pwm_zv1_c = 24'd1626; end
            6'd17: begin pwm_zv0_c = 24'd1651; pwm_zv1_c = 24'd1678; end
            6'd18: begin pwm_zv0_c = 24'd2789; pwm_zv1_c = 24'd540; end
            6'd19: begin pwm_zv0_c = 24'd1789; pwm_zv1_c = 24'd1540; end
            6'd20: begin pwm_zv0_c = 24'd1847; pwm_zv1_c = 24'd1482; end
            6'd21: begin pwm_zv0_c = 24'd952; pwm_zv1_c = 24'd2377; end
            6'd22: begin pwm_zv0_c = 24'd1461; pwm_zv1_c = 24'd1868; end
            6'd23: begin pwm_zv0_c = 24'd2687; pwm_zv1_c = 24'd642; end
            6'd24: begin pwm_zv0_c = 24'd939; pwm_zv1_c = 24'd2390; end
            6'd25: begin pwm_zv0_c = 24'd2308; pwm_zv1_c = 24'd1021; end
            6'd26: begin pwm_zv0_c = 24'd2437; pwm_zv1_c = 24'd892; end
            6'd27: begin pwm_zv0_c = 24'd2388; pwm_zv1_c = 24'd941; end
            6'd28: begin pwm_zv0_c = 24'd733; pwm_zv1_c = 24'd2596; end
            6'd29: begin pwm_zv0_c = 24'd2337; pwm_zv1_c = 24'd992; end
            6'd30: begin pwm_zv0_c = 24'd268; pwm_zv1_c = 24'd3061; end
            6'd31: begin pwm_zv0_c = 24'd641; pwm_zv1_c = 24'd2688; end
            6'd32: begin pwm_zv0_c = 24'd1584; pwm_zv1_c = 24'd1745; end
            6'd33: begin pwm_zv0_c = 24'd2298; pwm_zv1_c = 24'd1031; end
            6'd34: begin pwm_zv0_c = 24'd2037; pwm_zv1_c = 24'd1292; end
            6'd35: begin pwm_zv0_c = 24'd3220; pwm_zv1_c = 24'd109; end
            6'd36: begin pwm_zv0_c = 24'd375; pwm_zv1_c = 24'd2954; end
            6'd37: begin pwm_zv0_c = 24'd2549; pwm_zv1_c = 24'd780; end
            6'd38: begin pwm_zv0_c = 24'd2090; pwm_zv1_c = 24'd1239; end
            6'd39: begin pwm_zv0_c = 24'd1645; pwm_zv1_c = 24'd1684; end
            6'd40: begin pwm_zv0_c = 24'd1063; pwm_zv1_c = 24'd2266; end
            6'd41: begin pwm_zv0_c = 24'd319; pwm_zv1_c = 24'd3010; end
            6'd42: begin pwm_zv0_c = 24'd2773; pwm_zv1_c = 24'd556; end
            6'd43: begin pwm_zv0_c = 24'd757; pwm_zv1_c = 24'd2572; end
            6'd44: begin pwm_zv0_c = 24'd2099; pwm_zv1_c = 24'd1230; end
            6'd45: begin pwm_zv0_c = 24'd561; pwm_zv1_c = 24'd2768; end
            6'd46: begin pwm_zv0_c = 24'd2466; pwm_zv1_c = 24'd863; end
            6'd47: begin pwm_zv0_c = 24'd2594; pwm_zv1_c = 24'd735; end
            6'd48: begin pwm_zv0_c = 24'd2804; pwm_zv1_c = 24'd525; end
            6'd49: begin pwm_zv0_c = 24'd1092; pwm_zv1_c = 24'd2237; end
            6'd50: begin pwm_zv0_c = 24'd403; pwm_zv1_c = 24'd2926; end
            6'd51: begin pwm_zv0_c = 24'd1026; pwm_zv1_c = 24'd2303; end
            6'd52: begin pwm_zv0_c = 24'd1143; pwm_zv1_c = 24'd2186; end
            6'd53: begin pwm_zv0_c = 24'd2150; pwm_zv1_c = 24'd1179; end
            6'd54: begin pwm_zv0_c = 24'd2775; pwm_zv1_c = 24'd554; end
            6'd55: begin pwm_zv0_c = 24'd886; pwm_zv1_c = 24'd2443; end
            6'd56: begin pwm_zv0_c = 24'd1722; pwm_zv1_c = 24'd1607; end
            6'd57: begin pwm_zv0_c = 24'd1212; pwm_zv1_c = 24'd2117; end
            6'd58: begin pwm_zv0_c = 24'd1874; pwm_zv1_c = 24'd1455; end
            6'd59: begin pwm_zv0_c = 24'd1029; pwm_zv1_c = 24'd2300; end
            6'd60: begin pwm_zv0_c = 24'd2110; pwm_zv1_c = 24'd1219; end
            6'd61: begin pwm_zv0_c = 24'd2935; pwm_zv1_c = 24'd394; end
            6'd62: begin pwm_zv0_c = 24'd885; pwm_zv1_c = 24'd2444; end
            6'd63: begin pwm_zv0_c = 24'd2154; pwm_zv1_c = 24'd1175; end
            default: begin pwm_zv0_c = 24'd0; pwm_zv1_c = 24'd0; end
        endcase
    end

    generate
        for (gv_nttrsp = 0; gv_nttrsp < LP_ITER_4; gv_nttrsp = gv_nttrsp + 1) begin : g_nttrsp_split
            assign arith_rsp_l24[gv_nttrsp] = arith_rsp_data[gv_nttrsp*96 + 23 : gv_nttrsp*96];
        end
        for (gv_stsp = 0; gv_stsp < LP_ITER_4; gv_stsp = gv_stsp + 1) begin : g_stsp_split
            assign st_addr_l[gv_stsp] = st_addr_r[gv_stsp*MEM_AW + MEM_AW - 1 : gv_stsp*MEM_AW];
            assign st_wdata_l[gv_stsp] = st_wdata_r[gv_stsp*DATA_W + DATA_W - 1 : gv_stsp*DATA_W];
        end
    endgenerate

    always @(*)
    begin
        pwm_ts_a_c = 25'd0;
        pwm_ts_b_c = 25'd0;
        pwm_tr_a_c = 24'd0;
        for (pml = 0; pml < LP_ITER_4; pml = pml + 1)
            pwm_res_c[pml] = 24'd0;
        case (pwm_act_c)
            PACT_MUL:
            begin
                for (pml_1 = 0; pml_1 < LP_ITER_4; pml_1 = pml_1 + 1)
                begin
                    pwm_ts_a_c = {1'b0, arith_rsp_l24[pml_1]} +
                                 (accum_r ? {1'b0, pwm_pr_r[pml_1]} : 25'd0);
                    pwm_res_c[pml_1] = (pwm_ts_a_c >= {1'b0, mod_r}) ?
                                     (pwm_ts_a_c[23:0] - mod_r) :
                                     pwm_ts_a_c[23:0];
                end
            end
            PACT_Z:
            begin
                pwm_ts_a_c = {1'b0, pwm_t1a_r} + {1'b0, arith_rsp_data[23:0]};
                pwm_tr_a_c = (pwm_ts_a_c >= {1'b0, mod_r}) ?
                             (pwm_ts_a_c[23:0] - mod_r) : pwm_ts_a_c[23:0];
                pwm_ts_b_c = {1'b0, pwm_tr_a_c} +
                             (accum_r ? {1'b0, pwm_pr_r[0]} : 25'd0);
                pwm_res_c[0] = (pwm_ts_b_c >= {1'b0, mod_r}) ?
                               (pwm_ts_b_c[23:0] - mod_r) : pwm_ts_b_c[23:0];
                pwm_ts_a_c = {1'b0, pwm_t4a_r} + {1'b0, pwm_t5a_r};
                pwm_tr_a_c = (pwm_ts_a_c >= {1'b0, mod_r}) ?
                             (pwm_ts_a_c[23:0] - mod_r) : pwm_ts_a_c[23:0];
                pwm_ts_b_c = {1'b0, pwm_tr_a_c} +
                             (accum_r ? {1'b0, pwm_pr_r[1]} : 25'd0);
                pwm_res_c[1] = (pwm_ts_b_c >= {1'b0, mod_r}) ?
                               (pwm_ts_b_c[23:0] - mod_r) : pwm_ts_b_c[23:0];
                pwm_ts_a_c = {1'b0, pwm_t1b_r} + {1'b0, arith_rsp_data[119:96]};
                pwm_tr_a_c = (pwm_ts_a_c >= {1'b0, mod_r}) ?
                             (pwm_ts_a_c[23:0] - mod_r) : pwm_ts_a_c[23:0];
                pwm_ts_b_c = {1'b0, pwm_tr_a_c} +
                             (accum_r ? {1'b0, pwm_pr_r[2]} : 25'd0);
                pwm_res_c[2] = (pwm_ts_b_c >= {1'b0, mod_r}) ?
                               (pwm_ts_b_c[23:0] - mod_r) : pwm_ts_b_c[23:0];
                pwm_ts_a_c = {1'b0, pwm_t4b_r} + {1'b0, pwm_t5b_r};
                pwm_tr_a_c = (pwm_ts_a_c >= {1'b0, mod_r}) ?
                             (pwm_ts_a_c[23:0] - mod_r) : pwm_ts_a_c[23:0];
                pwm_ts_b_c = {1'b0, pwm_tr_a_c} +
                             (accum_r ? {1'b0, pwm_pr_r[3]} : 25'd0);
                pwm_res_c[3] = (pwm_ts_b_c >= {1'b0, mod_r}) ?
                               (pwm_ts_b_c[23:0] - mod_r) : pwm_ts_b_c[23:0];
            end
            default: begin end
        endcase
    end

    always @(*)
    begin
        pwm_ms_a_c = 25'd0;
        for (pmm = 0; pmm < LP_ITER_4; pmm = pmm + 1)
        begin
            pwm_ms_a_c = {1'b0, pwm_res_c[pmm]} + {1'b0, mask_mod_r};
            pwm_mres_c[pmm] = (pwm_ms_a_c >= {1'b0, mod_r}) ?
                              (pwm_ms_a_c[23:0] - mod_r) : pwm_ms_a_c[23:0];
        end
    end

    // Memory interface (lane 0 only).
    always @(*)
    begin
        mem_req_valid_c = {NTT_LANES{1'b0}};
        mem_we_c = {NTT_LANES{1'b0}};
        for (ml = 0; ml < LP_ITER_4; ml = ml + 1) begin
            mem_addr_arr[ml] = {MEM_AW{1'b0}};
            mem_wdata_arr[ml] = {DATA_W{1'b0}};
        end
        mem_rsp_ready_c = {NTT_LANES{1'b0}};
        case (state)
            S_LOAD_RED:
            begin
                mem_rsp_ready_c = ~ld_got_r;
                if (ld_all_c && arith_req_ready)
                begin
                    if (ld_grp_r != ld_last_c)
                    begin
                        for (ml_1 = 0; ml_1 < LP_ITER_4; ml_1 = ml_1 + 1)
                        begin
                            mem_req_valid_c[ml_1] = 1'b1;
                            mem_addr_arr[ml_1] = ld_cur_base_c + 13'd4 + ml_1;
                        end
                    end
                end
                else
                begin
                    for (ml_2 = 0; ml_2 < LP_ITER_4; ml_2 = ml_2 + 1)
                    begin
                        if (!ld_sent_r[ml_2])
                        begin
                            mem_req_valid_c[ml_2] = 1'b1;
                            mem_addr_arr[ml_2] = ld_cur_base_c + ml_2;
                        end
                    end
                end
            end
            S_STORE_PREP:
            begin
                if (st_buf_v_r)
                begin
                    for (ml_3 = 0; ml_3 < LP_ITER_4; ml_3 = ml_3 + 1)
                    begin
                        if (!st_sent_r[ml_3])
                        begin
                            mem_req_valid_c[ml_3] = 1'b1;
                            mem_we_c[ml_3] = 1'b1;
                            mem_addr_arr[ml_3] = st_addr_l[ml_3];
                            mem_wdata_arr[ml_3] = st_wdata_l[ml_3];
                        end
                    end
                end
            end
            S_PWM_STRM:
            begin
                for (ml_4 = 0; ml_4 < LP_ITER_4; ml_4 = ml_4 + 1)
                    mem_rsp_ready_c[ml_4] = (pwm_rbg_r[ml_4] < pwm_gmax_c);
                if (pwm_do_wr_c)
                begin
                    for (ml_5 = 0; ml_5 < LP_ITER_4; ml_5 = ml_5 + 1)
                    begin
                        if (!pwm_wrs_r[ml_5])
                        begin
                            mem_req_valid_c[ml_5] = 1'b1;
                            mem_we_c[ml_5] = 1'b1;
                            mem_addr_arr[ml_5] = dst_base_r +
                                {3'b000, pwm_wrg_r[7:0], 2'b00} + ml_5;
                            mem_wdata_arr[ml_5] =
                                {8'd0, pwm_out_r[pwm_wr_slot_base_c + ml_5]};
                        end
                    end
                end
                else if (pwm_do_rd_c)
                begin
                    for (ml_6 = 0; ml_6 < LP_ITER_4; ml_6 = ml_6 + 1)
                    begin
                        if (!pwm_rds_r[ml_6])
                        begin
                            mem_req_valid_c[ml_6] = 1'b1;
                            mem_addr_arr[ml_6] =
                                ((pwm_rdk_r == 2'd0) ? src_base_r :
                                 (pwm_rdk_r == 2'd1) ? b_base_r : dst_base_r) +
                                {3'b000, pwm_rdg_r[7:0], 2'b00} + ml_6;
                        end
                    end
                end
            end
            default:
            begin
            end
        endcase
    end

    assign m_mem_req_valid = mem_req_valid_c;
    assign m_mem_we = mem_we_c;
    assign m_mem_addr = {mem_addr_arr[3], mem_addr_arr[2], mem_addr_arr[1], mem_addr_arr[0]};
    assign m_mem_be = {(NTT_LANES*(DATA_W >> 3)){1'b1}};
    assign m_mem_wdata = {mem_wdata_arr[3], mem_wdata_arr[2], mem_wdata_arr[1], mem_wdata_arr[0]};
    assign m_mem_rsp_ready = mem_rsp_ready_c;

    assign mem_req_hs_c  = mem_req_valid_c & m_mem_req_ready;
    assign mem_rsp_hs_c  = m_mem_rsp_valid & mem_rsp_ready_c;
    assign ld_sent_next_c = ld_sent_r | mem_req_hs_c;
    assign st_sent_next_c = st_sent_r | mem_req_hs_c;

    assign pwm_rd_has_c = (pwm_rdg_r < pwm_gmax_c) &&
                          (pwm_rdg_r < (pwm_wrd_r + 9'd4));
    assign pwm_wr_has_c = (pwm_wrg_r < pwm_gmax_c) &&
                          pwm_ordy_r[pwm_wrg_r[1:0]];
    assign pwm_do_wr_c = (pwm_wrs_r != 4'h0) ||
                         ((pwm_rds_r == 4'h0) && pwm_wr_has_c);
    assign pwm_do_rd_c = (pwm_rds_r != 4'h0) ||
                         ((pwm_wrs_r == 4'h0) && (!pwm_wr_has_c) && pwm_rd_has_c);
    assign pwm_rds_next_c = pwm_rds_r | (pwm_do_rd_c ? mem_req_hs_c : 4'h0);
    assign pwm_wrs_next_c = pwm_wrs_r | (pwm_do_wr_c ? mem_req_hs_c : 4'h0);
    assign pwm_wr_slot_base_c = {1'b0, pwm_wrg_r[1:0], 2'b00};

    // Store-out streaming control: the buffer is replaced when the
    // current group's writes complete (or on the initial prefill).
    assign st_can_load_c = ((!st_buf_v_r) || (st_sent_next_c == 4'hF)) &&
                           (st_prep_c <= st_last_c) && st_rd_vld_r;
    assign st_load_ok_c = st_can_load_c && ((!inv_r) || arith_req_ready);

    assign cb_rd_go_c = ((state == S_STORE_PREP) &&
                         (st_rd_prefetch_cur_c || st_rd_prefetch_next_c)) ||
                        ((state == S_BF_RUN) &&
                         (bf_rd_prefetch_cur_c || bf_rd_prefetch_next_c));
    assign cb_rd_idx0_w = (state == S_STORE_PREP) ?
        (st_rd_prefetch_next_c ? st_src0_nx_w : st_src0_c) :
        (bf_rd_prefetch_next_c ? bf_nx0_w : rd0_idx_c);
    assign cb_rd_idx1_w = (state == S_STORE_PREP) ?
        (st_rd_prefetch_next_c ? st_src1_nx_w : st_src1_c) :
        (bf_rd_prefetch_next_c ? bf_nx1_w : rd1_idx_c);
    assign cb_rd_idx2_w = (state == S_STORE_PREP) ?
        (st_rd_prefetch_next_c ? st_src2_nx_w : st_src2_c) :
        (bf_rd_prefetch_next_c ? bf_nx2_w : rd2_idx_c);
    assign cb_rd_idx3_w = (state == S_STORE_PREP) ?
        (st_rd_prefetch_next_c ? st_src3_nx_w : st_src3_c) :
        (bf_rd_prefetch_next_c ? bf_nx3_w : rd3_idx_c);
    assign cb_rd_use2_c = (state == S_STORE_PREP) || bf_pair_c;
    assign cb_rd_use3_c = (state == S_STORE_PREP) || bf_pair_c;

    always @(*)
    begin
        for (wi = 0; wi < LP_ITER_4; wi = wi + 1) begin
            cb_re_c[wi] = 1'b0;
            cb_raddr_c[wi] = 8'd0;
        end
        if (cb_rd_go_c) begin
            case ({^cb_rd_idx0_w[9:1], cb_rd_idx0_w[0]})
            2'd0: begin cb_re_c[0] = 1'b1; cb_raddr_c[0] = cb_rd_idx0_w[9:2]; end
            2'd1: begin cb_re_c[1] = 1'b1; cb_raddr_c[1] = cb_rd_idx0_w[9:2]; end
            2'd2: begin cb_re_c[2] = 1'b1; cb_raddr_c[2] = cb_rd_idx0_w[9:2]; end
            default: begin cb_re_c[3] = 1'b1; cb_raddr_c[3] = cb_rd_idx0_w[9:2]; end
            endcase
            case ({^cb_rd_idx1_w[9:1], cb_rd_idx1_w[0]})
            2'd0: begin cb_re_c[0] = 1'b1; cb_raddr_c[0] = cb_rd_idx1_w[9:2]; end
            2'd1: begin cb_re_c[1] = 1'b1; cb_raddr_c[1] = cb_rd_idx1_w[9:2]; end
            2'd2: begin cb_re_c[2] = 1'b1; cb_raddr_c[2] = cb_rd_idx1_w[9:2]; end
            default: begin cb_re_c[3] = 1'b1; cb_raddr_c[3] = cb_rd_idx1_w[9:2]; end
            endcase
            if (cb_rd_use2_c) begin
                case ({^cb_rd_idx2_w[9:1], cb_rd_idx2_w[0]})
                2'd0: begin cb_re_c[0] = 1'b1; cb_raddr_c[0] = cb_rd_idx2_w[9:2]; end
                2'd1: begin cb_re_c[1] = 1'b1; cb_raddr_c[1] = cb_rd_idx2_w[9:2]; end
                2'd2: begin cb_re_c[2] = 1'b1; cb_raddr_c[2] = cb_rd_idx2_w[9:2]; end
                default: begin cb_re_c[3] = 1'b1; cb_raddr_c[3] = cb_rd_idx2_w[9:2]; end
                endcase
            end
            if (cb_rd_use3_c) begin
                case ({^cb_rd_idx3_w[9:1], cb_rd_idx3_w[0]})
                2'd0: begin cb_re_c[0] = 1'b1; cb_raddr_c[0] = cb_rd_idx3_w[9:2]; end
                2'd1: begin cb_re_c[1] = 1'b1; cb_raddr_c[1] = cb_rd_idx3_w[9:2]; end
                2'd2: begin cb_re_c[2] = 1'b1; cb_raddr_c[2] = cb_rd_idx3_w[9:2]; end
                default: begin cb_re_c[3] = 1'b1; cb_raddr_c[3] = cb_rd_idx3_w[9:2]; end
                endcase
            end
        end
    end

    // Shared arithmetic request.
    always @(*)
    begin
        arith_req_valid_c = 1'b0;
        arith_a_c = {4*48{1'b0}};
        arith_b_c = {4*48{1'b0}};
        case (state)
            S_MASK_REQ:
            begin
                arith_req_valid_c = 1'b1;
                arith_a_c[47:0] = {24'd0, fast_mask_r};
                arith_b_c[47:0] = 48'd1;
            end
            S_POW_LOOP:
            begin
                arith_req_valid_c = 1'b1;
                arith_a_c[47:0] = {24'd0, pow_acc_r};
                arith_b_c[47:0] = {24'd0, pow_base_r};
                arith_a_c[95:48] = {24'd0, pow_base_r};
                arith_b_c[95:48] = {24'd0, pow_base_r};
            end
            S_LOAD_RED:
            begin
                arith_req_valid_c = ld_all_c;
                arith_a_c[47:0] = {16'd0, ld_a0_c};
                arith_b_c[47:0] = 48'd1;
                arith_a_c[95:48] = {16'd0, ld_a1_c};
                arith_b_c[95:48] = 48'd1;
                arith_a_c[143:96] = {16'd0, ld_a2_c};
                arith_b_c[143:96] = 48'd1;
                arith_a_c[191:144] = {16'd0, ld_a3_c};
                arith_b_c[191:144] = 48'd1;
            end
            S_BF_RUN:
            begin
                arith_req_valid_c = bf_rd_vld_r;
                arith_a_c[47:0] = {24'd0, inv_r ? bf_dif0_c : bf_a1_c};
                arith_b_c[47:0] = {24'd0, tw_z_r};
                arith_a_c[95:48] = {24'd0, inv_r ? bf_dif1_c : bf_b1_c};
                arith_b_c[95:48] = {24'd0, tw_z_r};
                // Lane 2 prefetches the next block twiddle.
                arith_a_c[143:96] = {24'd0, tw_z_r};
                arith_b_c[143:96] = {24'd0, tw_step_r};
            end
            S_STORE_PREP:
            begin
                if (inv_r && st_can_load_c)
                begin
                    arith_req_valid_c = 1'b1;
                    arith_a_c[47:0] = {24'd0, st_a0_c};
                    arith_b_c[47:0] = {24'd0, n_inv_r};
                    arith_a_c[95:48] = {24'd0, st_a1_c};
                    arith_b_c[95:48] = {24'd0, n_inv_r};
                    arith_a_c[143:96] = {24'd0, st_a2_c};
                    arith_b_c[143:96] = {24'd0, n_inv_r};
                    arith_a_c[191:144] = {24'd0, st_a3_c};
                    arith_b_c[191:144] = {24'd0, n_inv_r};
                end
            end
            S_PWM_STRM:
            begin
                arith_req_valid_c = pwm_act_rdy_c;
                case (pwm_act_c)
                    PACT_NA:
                    begin
                        arith_a_c[47:0] = {16'd0, pwm_ra_abs_c[31:0]};
                        arith_b_c[47:0] = 48'd1;
                        arith_a_c[95:48] = {16'd0, pwm_ra_abs_c[63:32]};
                        arith_b_c[95:48] = 48'd1;
                        arith_a_c[143:96] = {16'd0, pwm_ra_abs_c[95:64]};
                        arith_b_c[143:96] = 48'd1;
                        arith_a_c[191:144] = {16'd0, pwm_ra_abs_c[127:96]};
                        arith_b_c[191:144] = 48'd1;
                    end
                    PACT_NB:
                    begin
                        arith_a_c[47:0] = {16'd0, pwm_rb_abs_c[31:0]};
                        arith_b_c[47:0] = 48'd1;
                        arith_a_c[95:48] = {16'd0, pwm_rb_abs_c[63:32]};
                        arith_b_c[95:48] = 48'd1;
                        arith_a_c[143:96] = {16'd0, pwm_rb_abs_c[95:64]};
                        arith_b_c[143:96] = 48'd1;
                        arith_a_c[191:144] = {16'd0, pwm_rb_abs_c[127:96]};
                        arith_b_c[191:144] = 48'd1;
                    end
                    PACT_NR:
                    begin
                        arith_a_c[47:0] = {16'd0, pwm_rr_abs_c[31:0]};
                        arith_b_c[47:0] = 48'd1;
                        arith_a_c[95:48] = {16'd0, pwm_rr_abs_c[63:32]};
                        arith_b_c[95:48] = 48'd1;
                        arith_a_c[143:96] = {16'd0, pwm_rr_abs_c[95:64]};
                        arith_b_c[143:96] = 48'd1;
                        arith_a_c[191:144] = {16'd0, pwm_rr_abs_c[127:96]};
                        arith_b_c[191:144] = 48'd1;
                    end
                    PACT_MUL:
                    begin
                        arith_a_c[47:0] = {24'd0, pwm_pa_r[0]};
                        arith_b_c[47:0] = {24'd0, pwm_pb_r[0]};
                        arith_a_c[95:48] = {24'd0, pwm_pa_r[1]};
                        arith_b_c[95:48] = {24'd0, pwm_pb_r[1]};
                        arith_a_c[143:96] = {24'd0, pwm_pa_r[2]};
                        arith_b_c[143:96] = {24'd0, pwm_pb_r[2]};
                        arith_a_c[191:144] = {24'd0, pwm_pa_r[3]};
                        arith_b_c[191:144] = {24'd0, pwm_pb_r[3]};
                    end
                    PACT_P0:
                    begin
                        arith_a_c[47:0] = {24'd0, pwm_pa_r[0]};
                        arith_b_c[47:0] = {24'd0, pwm_pb_r[0]};
                        arith_a_c[95:48] = {24'd0, pwm_pa_r[1]};
                        arith_b_c[95:48] = {24'd0, pwm_pb_r[1]};
                        arith_a_c[143:96] = {24'd0, pwm_pa_r[0]};
                        arith_b_c[143:96] = {24'd0, pwm_pb_r[1]};
                        arith_a_c[191:144] = {24'd0, pwm_pa_r[1]};
                        arith_b_c[191:144] = {24'd0, pwm_pb_r[0]};
                    end
                    PACT_P1:
                    begin
                        arith_a_c[47:0] = {24'd0, pwm_pa_r[2]};
                        arith_b_c[47:0] = {24'd0, pwm_pb_r[2]};
                        arith_a_c[95:48] = {24'd0, pwm_pa_r[3]};
                        arith_b_c[95:48] = {24'd0, pwm_pb_r[3]};
                        arith_a_c[143:96] = {24'd0, pwm_pa_r[2]};
                        arith_b_c[143:96] = {24'd0, pwm_pb_r[3]};
                        arith_a_c[191:144] = {24'd0, pwm_pa_r[3]};
                        arith_b_c[191:144] = {24'd0, pwm_pb_r[2]};
                    end
                    PACT_Z:
                    begin
                        arith_a_c[47:0] = {24'd0, pwm_t2a_r};
                        arith_b_c[47:0] = {24'd0, pwm_zv0_c};
                        arith_a_c[95:48] = {24'd0, pwm_t2b_r};
                        arith_b_c[95:48] = {24'd0, pwm_zv1_c};
                    end
                    default: begin end
                endcase
            end
            default:
            begin
            end
        endcase
    end

    assign arith_req_valid = arith_req_valid_c;
    assign arith_op = OP_MODMUL;
    assign arith_mod_sel = mod_sel_r;
    assign arith_aux_d = 4'd0;
    assign arith_a = arith_a_c;
    assign arith_b = arith_b_c;

    assign s_cmd_ready = (state == S_IDLE);
    assign m_rsp_done = done_r;
    assign m_rsp_error = error_r;
    assign m_fault = 4'd0;

    // Sequential FSM.
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            state <= S_IDLE;
            done_r <= 1'b0;
            error_r <= 2'd0;
            ntt_lfsr_r <= 24'h1D2B3C;
            fast_mask_r <= 24'h0042_1234;
            mask_mod_r <= 24'd0;
            pwm_mode_r <= 1'b0;
            pwm_pair_r <= 1'b0;
            n_r <= 11'd256;
            logn_r <= 4'd8;
            tw_bits_r <= 4'd8;
            mod_sel_r <= 2'd0;
            mod_r <= 24'd3329;
            inv_r <= 1'b0;
            raw_bitrev_r <= 1'b0;
            accum_r <= 1'b0;
            src_base_r <= {MEM_AW{1'b0}};
            b_base_r <= {MEM_AW{1'b0}};
            dst_base_r <= {MEM_AW{1'b0}};
            ld_grp_r <= 10'd0;
            ld_sent_r <= 4'h0;
            ld_got_r <= 4'h0;
            ld_raw_r <= 128'd0;
            st_grp_r <= 10'd0;
            st_sent_r <= 4'h0;
            st_buf_v_r <= 1'b0;
            st_wdata_r <= {4*DATA_W{1'b0}};
            st_addr_r <= {4*MEM_AW{1'b0}};
            zeta_r <= 24'd17;
            n_inv_r <= 24'd1;
            pow_base_r <= 24'd1;
            pow_acc_r <= 24'd1;
            pow_exp_r <= 24'd0;
            pow_result_r <= 24'd1;
            pow_ret_r <= POW_RET_ZETA;
            tw_z_r <= 24'd1;
            kbase_r <= 10'd1;
            blk_cnt_r <= 10'd0;
            blk_max_r <= 10'd0;
            blk_bits_r <= 4'd0;
            stage_bits_r <= 4'd0;
            tw_step_r <= 24'd1;
            tw_step_v_r <= 1'b0;
            zeta_inv_r <= 24'd1;
            stage_len_r <= 11'd1;
            j_r <= 11'd0;
            pwm_rdg_r <= 9'd0;
            pwm_rdk_r <= 2'd0;
            pwm_rds_r <= 4'h0;
            pwm_cmpg_r <= 9'd0;
            pwm_st_r <= 3'd0;
            pwm_wrg_r <= 9'd0;
            pwm_wrd_r <= 9'd0;
            pwm_wrs_r <= 4'h0;
            pwm_ordy_r <= 4'h0;
            pwm_amask_r[0] <= 4'h0;
            pwm_amask_r[1] <= 4'h0;
            pwm_amask_r[2] <= 4'h0;
            pwm_amask_r[3] <= 4'h0;
            pwm_bmask_r[0] <= 4'h0;
            pwm_bmask_r[1] <= 4'h0;
            pwm_bmask_r[2] <= 4'h0;
            pwm_bmask_r[3] <= 4'h0;
            pwm_rmask_r[0] <= 4'h0;
            pwm_rmask_r[1] <= 4'h0;
            pwm_rmask_r[2] <= 4'h0;
            pwm_rmask_r[3] <= 4'h0;
            pwm_rbg_r[0] <= 9'd0;
            pwm_rbg_r[1] <= 9'd0;
            pwm_rbg_r[2] <= 9'd0;
            pwm_rbg_r[3] <= 9'd0;
            pwm_rbk_r[0] <= 2'd0;
            pwm_rbk_r[1] <= 2'd0;
            pwm_rbk_r[2] <= 2'd0;
            pwm_rbk_r[3] <= 2'd0;
        end
        else
        begin
            ntt_lfsr_r <= {ntt_lfsr_r[22:0], ntt_lfsr_r[23] ^ ntt_lfsr_r[17] ^ ntt_lfsr_r[4]};
            case (state)
                S_IDLE:
                begin
                    done_r <= 1'b0;
                    error_r <= 2'd0;
                    if (s_cmd_valid)
                    begin
                        if (s_cmd_op > 3'd3)
                        begin
                            error_r <= 2'd1;
                            done_r <= 1'b1;
                        end
                        else if ((s_cmd_op <= 3'd2) && len_is_bad)
                        begin
                            error_r <= 2'd2;
                            done_r <= 1'b1;
                        end
                        else if ((s_cmd_param[1:0] == 2'd3) || mod_n_bad)
                        begin
                            error_r <= 2'd1;
                            done_r <= 1'b1;
                        end
                        else if (addr_bad)
                        begin
                            error_r <= 2'd3;
                            done_r <= 1'b1;
                        end
                        else
                        begin
                            n_r <= n_dec;
                            logn_r <= logn_new_c;
                            tw_bits_r <= (mod_sel_in == 2'd0) ? 4'd7 : logn_new_c;
                            mod_sel_r <= mod_sel_in;
                            mod_r <= (mod_sel_in == 2'd0) ? 24'd3329 :
                                     (mod_sel_in == 2'd1) ? 24'd8380417 : 24'd12289;
                            src_base_r <= s_cmd_opa;
                            b_base_r <= s_cmd_opb;
                            dst_base_r <= s_cmd_opr;
                            accum_r <= s_cmd_param[3];
                            raw_bitrev_r <= s_cmd_param[3];
                            inv_r <= (s_cmd_op == 3'd1) ||
                                     ((s_cmd_op == 3'd2) && s_cmd_param[2]);
                            pwm_mode_r <= (s_cmd_op == 3'd3);
                            pwm_pair_r <= (s_cmd_op == 3'd3) && (mod_sel_in == 2'd0);
                            fast_mask_r <= ntt_rand_c;
                            state <= S_MASK_REQ;
                        end
                    end
                end
                S_MASK_REQ:
                begin
                    if (arith_req_ready)
                    begin
                        mask_mod_r <= arith_rsp_data[23:0];
                        ld_grp_r <= 10'd0;
                        ld_sent_r <= 4'h0;
                        ld_got_r <= 4'h0;
                        st_grp_r <= 10'd0;
                        st_sent_r <= 4'h0;
                        st_buf_v_r <= 1'b0;
                        if (pwm_mode_r)
                        begin
                            pwm_rdg_r <= 9'd0;
                            pwm_rdk_r <= 2'd0;
                            pwm_rds_r <= 4'h0;
                            pwm_cmpg_r <= 9'd0;
                            pwm_st_r <= 3'd0;
                            pwm_wrg_r <= 9'd0;
                            pwm_wrd_r <= 9'd0;
                            pwm_wrs_r <= 4'h0;
                            pwm_ordy_r <= 4'h0;
                            pwm_amask_r[0] <= 4'h0;
                            pwm_amask_r[1] <= 4'h0;
                            pwm_amask_r[2] <= 4'h0;
                            pwm_amask_r[3] <= 4'h0;
                            pwm_bmask_r[0] <= 4'h0;
                            pwm_bmask_r[1] <= 4'h0;
                            pwm_bmask_r[2] <= 4'h0;
                            pwm_bmask_r[3] <= 4'h0;
                            pwm_rmask_r[0] <= 4'h0;
                            pwm_rmask_r[1] <= 4'h0;
                            pwm_rmask_r[2] <= 4'h0;
                            pwm_rmask_r[3] <= 4'h0;
                            pwm_rbg_r[0] <= 9'd0;
                            pwm_rbg_r[1] <= 9'd0;
                            pwm_rbg_r[2] <= 9'd0;
                            pwm_rbg_r[3] <= 9'd0;
                            pwm_rbk_r[0] <= 2'd0;
                            pwm_rbk_r[1] <= 2'd0;
                            pwm_rbk_r[2] <= 2'd0;
                            pwm_rbk_r[3] <= 2'd0;
                            state <= S_PWM_STRM;
                        end
                        else
                        begin
                            state <= S_LOAD_RED;
                        end
                    end
                end
                S_LOAD_RED:
                begin
                    if (ld_rsp_hs_c[0])
                    begin
                        ld_raw_r[31:0] <= m_mem_rsp_rdata[31:0];
                    end
                    if (ld_rsp_hs_c[1])
                    begin
                        ld_raw_r[63:32] <= m_mem_rsp_rdata[63:32];
                    end
                    if (ld_rsp_hs_c[2])
                    begin
                        ld_raw_r[95:64] <= m_mem_rsp_rdata[95:64];
                    end
                    if (ld_rsp_hs_c[3])
                    begin
                        ld_raw_r[127:96] <= m_mem_rsp_rdata[127:96];
                    end
                    if (ld_all_c && arith_req_ready)
                    begin
                        if (ld_grp_r == ld_last_c)
                        begin
                            ld_grp_r <= 10'd0;
                            ld_sent_r <= 4'h0;
                            ld_got_r <= 4'h0;
                            state <= S_ZETA_PREP;
                        end
                        else
                        begin
                            ld_grp_r <= ld_grp_r + 10'd1;
                            ld_got_r <= 4'h0;
                            ld_sent_r <= mem_req_hs_c;
                        end
                    end
                    else
                    begin
                        ld_got_r <= ld_avail_c;
                        ld_sent_r <= ld_sent_next_c;
                    end
                end
                S_ZETA_PREP:
                begin
                    if (mod_sel_r == 2'd0)
                    begin
                        zeta_r <= 24'd17;
                        state <= S_NINV_PREP;
                    end
                    else if (mod_sel_r == 2'd1)
                    begin
                        zeta_r <= 24'd1753;
                        state <= S_NINV_PREP;
                    end
                    else
                    begin
                        pow_base_r <= 24'd11;
                        pow_acc_r <= 24'd1;
                        pow_exp_r <= (n_r == 11'd256) ? 24'd24 :
                                     (n_r == 11'd512) ? 24'd12 : 24'd6;
                        pow_ret_r <= POW_RET_ZETA;
                        state <= S_POW_LOOP;
                    end
                end
                S_NINV_PREP:
                begin
                    if (inv_r)
                    begin
                        pow_base_r <= (mod_sel_r == 2'd0) ? 24'd128 : {13'd0, n_r};
                        pow_acc_r <= 24'd1;
                        pow_exp_r <= mod_r - 24'd2;
                        pow_ret_r <= POW_RET_NINV;
                        state <= S_POW_LOOP;
                    end
                    else
                    begin
                        n_inv_r <= 24'd1;
                        state <= S_INIT_XFORM;
                    end
                end
                S_ZINV_PREP:
                begin
                    pow_base_r <= zeta_r;
                    pow_acc_r <= 24'd1;
                    pow_exp_r <= mod_r - 24'd2;
                    pow_ret_r <= POW_RET_ZINV;
                    state <= S_POW_LOOP;
                end
                S_POW_LOOP:
                begin
                    if (arith_req_ready)
                    begin
                        if (pow_exp_r == 24'd1)
                        begin
                            pow_result_r <= arith_rsp_data[23:0];
                            state <= S_POW_RET;
                        end
                        else
                        begin
                            if (pow_exp_r[0])
                            begin
                                pow_acc_r <= arith_rsp_data[23:0];
                            end
                            pow_base_r <= arith_rsp_data[119:96];
                            pow_exp_r <= pow_exp_r >> 1;
                        end
                    end
                end
                S_POW_RET:
                begin
                    case (pow_ret_r)
                        POW_RET_ZETA:
                        begin
                            zeta_r <= pow_result_r;
                            state <= S_NINV_PREP;
                        end
                        POW_RET_NINV:
                        begin
                            n_inv_r <= pow_result_r;
                            state <= S_ZINV_PREP;
                        end
                        POW_RET_ZINV:
                        begin
                            zeta_inv_r <= pow_result_r;
                            state <= S_INIT_XFORM;
                        end
                        POW_RET_TW:
                        begin
                            tw_z_r <= pow_result_r;
                            j_r <= 11'd0;
                            state <= S_BF_RUN;
                        end
                        POW_RET_STEP:
                        begin
                            tw_step_r <= pow_result_r;
                            tw_step_v_r <= 1'b1;
                            state <= S_BLK_START;
                        end
                        default:
                        begin
                            state <= S_IDLE;
                        end
                    endcase
                end
                S_INIT_XFORM:
                begin
                    j_r <= 11'd0;
                    blk_cnt_r <= 10'd0;
                    tw_step_v_r <= 1'b0;
                    kbase_r <= inv_r ? twn_top_c : 11'd1;
                    if (inv_r)
                    begin
                        stage_len_r <= (mod_sel_r == 2'd0) ? 11'd2 : 11'd1;
                        stage_bits_r <= (mod_sel_r == 2'd0) ? 4'd1 : 4'd0;
                    end
                    else
                    begin
                        stage_len_r <= n_r >> 1;
                        stage_bits_r <= logn_r - 4'd1;
                    end
                    blk_bits_r <= init_blkbits_c;
                    blk_max_r <= init_blkmax_c;
                    state <= S_BLK_START;
                end
                S_BLK_START:
                begin
                    if (!tw_step_v_r)
                    begin
                        pow_base_r <= inv_r ? zeta_inv_r : zeta_r;
                        pow_acc_r <= 24'd1;
                        pow_exp_r <= twn_step_c;
                        pow_ret_r <= POW_RET_STEP;
                        state <= S_POW_LOOP;
                    end
                    else if (blk_cnt_r == 10'd0)
                    begin
                        pow_base_r <= zeta_r;
                        pow_acc_r <= 24'd1;
                        pow_exp_r <= {14'd0, krev_c};
                        pow_ret_r <= POW_RET_TW;
                        state <= S_POW_LOOP;
                    end
                    else
                    begin
                        pow_base_r <= tw_step_r;
                        pow_acc_r <= tw_z_r;
                        pow_exp_r <= 24'd1;
                        pow_ret_r <= POW_RET_TW;
                        state <= S_POW_LOOP;
                    end
                end
                S_BF_RUN:
                begin
                    if (bf_rd_vld_r && arith_req_ready)
                    begin
                        if (!bf_last_c)
                        begin
                            j_r <= bf_pair_c ? (j_r + 11'd2) : (j_r + 11'd1);
                        end
                        else
                        begin
                            j_r <= 11'd0;
                            if (!bf_block_last_c)
                            begin
                                blk_cnt_r <= blk_cnt_r + 10'd1;
                                tw_z_r <= arith_rsp_data[215:192];
                                state <= S_BF_RUN;
                            end
                            else
                            begin
                                blk_cnt_r <= 10'd0;
                                if (inv_r)
                                begin
                                    if (stage_len_r < (n_r >> 1))
                                    begin
                                        kbase_r <= kbase_r - {6'd0, blk_max_r} - 10'd1;
                                        stage_len_r <= stage_len_r << 1;
                                        stage_bits_r <= stage_bits_r + 4'd1;
                                        blk_bits_r <= blk_bits_r - 4'd1;
                                        blk_max_r <= blk_max_r >> 1;
                                        tw_step_v_r <= 1'b0;
                                        state <= S_BLK_START;
                                    end
                                    else
                                    begin
                                        st_grp_r <= 10'd0;
                                        st_sent_r <= 4'h0;
                                        st_buf_v_r <= 1'b0;
                                        state <= S_STORE_PREP;
                                    end
                                end
                                else
                                begin
                                    if (((mod_sel_r == 2'd0) && (stage_len_r == 11'd2)) ||
                                        ((mod_sel_r != 2'd0) && (stage_len_r == 11'd1)))
                                    begin
                                        st_grp_r <= 10'd0;
                                        st_sent_r <= 4'h0;
                                        st_buf_v_r <= 1'b0;
                                        state <= S_STORE_PREP;
                                    end
                                    else
                                    begin
                                        kbase_r <= kbase_r + {6'd0, blk_max_r} + 10'd1;
                                        tw_step_v_r <= 1'b0;
                                        stage_len_r <= stage_len_r >> 1;
                                        stage_bits_r <= stage_bits_r - 4'd1;
                                        blk_bits_r <= blk_bits_r + 4'd1;
                                        blk_max_r <= {blk_max_r[8:0], 1'b1};
                                        state <= S_BLK_START;
                                    end
                                end
                            end
                        end
                    end
                end
                S_STORE_PREP:
                begin
                    if (!st_buf_v_r)
                    begin
                        if (st_load_ok_c)
                        begin
                            st_buf_v_r <= 1'b1;
                            st_grp_r <= 10'd0;
                            st_sent_r <= 4'h0;
                            st_addr_r[MEM_AW-1:0] <= dst_base_r + st_dest0_c;
                            st_addr_r[2*MEM_AW-1:1*MEM_AW] <= dst_base_r + st_dest1_c;
                            st_addr_r[3*MEM_AW-1:2*MEM_AW] <= dst_base_r + st_dest2_c;
                            st_addr_r[4*MEM_AW-1:3*MEM_AW] <= dst_base_r + st_dest3_c;
                            if (inv_r)
                            begin
                                st_wdata_r[31:0] <= {8'd0, arith_rsp_data[23:0]};
                                st_wdata_r[63:32] <= {8'd0, arith_rsp_data[119:96]};
                                st_wdata_r[95:64] <= {8'd0, arith_rsp_data[215:192]};
                                st_wdata_r[127:96] <= {8'd0, arith_rsp_data[311:288]};
                            end
                            else
                            begin
                                st_wdata_r[31:0] <= {8'd0, st_a0_c};
                                st_wdata_r[63:32] <= {8'd0, st_a1_c};
                                st_wdata_r[95:64] <= {8'd0, st_a2_c};
                                st_wdata_r[127:96] <= {8'd0, st_a3_c};
                            end
                        end
                    end
                    else
                    begin
                        st_sent_r <= st_sent_next_c;
                        if (st_sent_next_c == 4'hF)
                        begin
                            if (st_grp_r == st_last_c)
                            begin
                                st_buf_v_r <= 1'b0;
                                st_sent_r <= 4'h0;
                                state <= S_DONE;
                            end
                            else if (st_load_ok_c)
                            begin
                                st_grp_r <= st_grp_r + 10'd1;
                                st_sent_r <= 4'h0;
                                st_addr_r[MEM_AW-1:0] <= dst_base_r + st_dest0_c;
                                st_addr_r[2*MEM_AW-1:1*MEM_AW] <= dst_base_r + st_dest1_c;
                                st_addr_r[3*MEM_AW-1:2*MEM_AW] <= dst_base_r + st_dest2_c;
                                st_addr_r[4*MEM_AW-1:3*MEM_AW] <= dst_base_r + st_dest3_c;
                                if (inv_r)
                                begin
                                    st_wdata_r[31:0] <= {8'd0, arith_rsp_data[23:0]};
                                    st_wdata_r[63:32] <= {8'd0, arith_rsp_data[119:96]};
                                    st_wdata_r[95:64] <= {8'd0, arith_rsp_data[215:192]};
                                    st_wdata_r[127:96] <= {8'd0, arith_rsp_data[311:288]};
                                end
                                else
                                begin
                                    st_wdata_r[31:0] <= {8'd0, st_a0_c};
                                    st_wdata_r[63:32] <= {8'd0, st_a1_c};
                                    st_wdata_r[95:64] <= {8'd0, st_a2_c};
                                    st_wdata_r[127:96] <= {8'd0, st_a3_c};
                                end
                            end
                        end
                    end
                end
                S_PWM_STRM:
                begin
                    if (pwm_do_rd_c)
                    begin
                        if (pwm_rds_next_c == 4'hF)
                        begin
                            pwm_rds_r <= 4'h0;
                            if (pwm_rdk_r == 2'd0)
                            begin
                                pwm_rdk_r <= 2'd1;
                            end
                            else if ((pwm_rdk_r == 2'd1) && accum_r)
                            begin
                                pwm_rdk_r <= 2'd2;
                            end
                            else
                            begin
                                pwm_rdk_r <= 2'd0;
                                pwm_rdg_r <= pwm_rdg_r + 9'd1;
                            end
                        end
                        else
                        begin
                            pwm_rds_r <= pwm_rds_next_c;
                        end
                    end
                    if (pwm_do_wr_c)
                    begin
                        if (pwm_wrs_next_c == 4'hF)
                        begin
                            pwm_wrs_r <= 4'h0;
                            pwm_ordy_r[pwm_wrg_r[1:0]] <= 1'b0;
                            pwm_wrg_r <= pwm_wrg_r + 9'd1;
                            pwm_wrd_r <= pwm_wrd_r + 9'd1;
                        end
                        else
                        begin
                            pwm_wrs_r <= pwm_wrs_next_c;
                        end
                    end
                    if (mem_rsp_hs_c[0])
                    begin
                        if (pwm_rbk_r[0] == 2'd0)
                        begin
                            pwm_ra_r[{pwm_rbg_r[0][1:0], 2'd0}] <= m_mem_rsp_rdata[DATA_W-1:0];
                            pwm_amask_r[pwm_rbg_r[0][1:0]][0] <= 1'b1;
                        end
                        else if (pwm_rbk_r[0] == 2'd1)
                        begin
                            pwm_rb_r[{pwm_rbg_r[0][1:0], 2'd0}] <= m_mem_rsp_rdata[DATA_W-1:0];
                            pwm_bmask_r[pwm_rbg_r[0][1:0]][0] <= 1'b1;
                        end
                        else
                        begin
                            pwm_rr_r[{pwm_rbg_r[0][1:0], 2'd0}] <= m_mem_rsp_rdata[DATA_W-1:0];
                            pwm_rmask_r[pwm_rbg_r[0][1:0]][0] <= 1'b1;
                        end
                        if (pwm_rbk_r[0] == 2'd1)
                        begin
                            if (accum_r)
                            begin
                                pwm_rbk_r[0] <= 2'd2;
                            end
                            else
                            begin
                                pwm_rbk_r[0] <= 2'd0;
                                pwm_rbg_r[0] <= pwm_rbg_r[0] + 9'd1;
                            end
                        end
                        else if (pwm_rbk_r[0] == 2'd2)
                        begin
                            pwm_rbk_r[0] <= 2'd0;
                            pwm_rbg_r[0] <= pwm_rbg_r[0] + 9'd1;
                        end
                        else
                        begin
                            pwm_rbk_r[0] <= 2'd1;
                        end
                    end
                    if (mem_rsp_hs_c[1])
                    begin
                        if (pwm_rbk_r[1] == 2'd0)
                        begin
                            pwm_ra_r[{pwm_rbg_r[1][1:0], 2'd1}] <= m_mem_rsp_rdata[2*DATA_W-1:1*DATA_W];
                            pwm_amask_r[pwm_rbg_r[1][1:0]][1] <= 1'b1;
                        end
                        else if (pwm_rbk_r[1] == 2'd1)
                        begin
                            pwm_rb_r[{pwm_rbg_r[1][1:0], 2'd1}] <= m_mem_rsp_rdata[2*DATA_W-1:1*DATA_W];
                            pwm_bmask_r[pwm_rbg_r[1][1:0]][1] <= 1'b1;
                        end
                        else
                        begin
                            pwm_rr_r[{pwm_rbg_r[1][1:0], 2'd1}] <= m_mem_rsp_rdata[2*DATA_W-1:1*DATA_W];
                            pwm_rmask_r[pwm_rbg_r[1][1:0]][1] <= 1'b1;
                        end
                        if (pwm_rbk_r[1] == 2'd1)
                        begin
                            if (accum_r)
                            begin
                                pwm_rbk_r[1] <= 2'd2;
                            end
                            else
                            begin
                                pwm_rbk_r[1] <= 2'd0;
                                pwm_rbg_r[1] <= pwm_rbg_r[1] + 9'd1;
                            end
                        end
                        else if (pwm_rbk_r[1] == 2'd2)
                        begin
                            pwm_rbk_r[1] <= 2'd0;
                            pwm_rbg_r[1] <= pwm_rbg_r[1] + 9'd1;
                        end
                        else
                        begin
                            pwm_rbk_r[1] <= 2'd1;
                        end
                    end
                    if (mem_rsp_hs_c[2])
                    begin
                        if (pwm_rbk_r[2] == 2'd0)
                        begin
                            pwm_ra_r[{pwm_rbg_r[2][1:0], 2'd2}] <= m_mem_rsp_rdata[3*DATA_W-1:2*DATA_W];
                            pwm_amask_r[pwm_rbg_r[2][1:0]][2] <= 1'b1;
                        end
                        else if (pwm_rbk_r[2] == 2'd1)
                        begin
                            pwm_rb_r[{pwm_rbg_r[2][1:0], 2'd2}] <= m_mem_rsp_rdata[3*DATA_W-1:2*DATA_W];
                            pwm_bmask_r[pwm_rbg_r[2][1:0]][2] <= 1'b1;
                        end
                        else
                        begin
                            pwm_rr_r[{pwm_rbg_r[2][1:0], 2'd2}] <= m_mem_rsp_rdata[3*DATA_W-1:2*DATA_W];
                            pwm_rmask_r[pwm_rbg_r[2][1:0]][2] <= 1'b1;
                        end
                        if (pwm_rbk_r[2] == 2'd1)
                        begin
                            if (accum_r)
                            begin
                                pwm_rbk_r[2] <= 2'd2;
                            end
                            else
                            begin
                                pwm_rbk_r[2] <= 2'd0;
                                pwm_rbg_r[2] <= pwm_rbg_r[2] + 9'd1;
                            end
                        end
                        else if (pwm_rbk_r[2] == 2'd2)
                        begin
                            pwm_rbk_r[2] <= 2'd0;
                            pwm_rbg_r[2] <= pwm_rbg_r[2] + 9'd1;
                        end
                        else
                        begin
                            pwm_rbk_r[2] <= 2'd1;
                        end
                    end
                    if (mem_rsp_hs_c[3])
                    begin
                        if (pwm_rbk_r[3] == 2'd0)
                        begin
                            pwm_ra_r[{pwm_rbg_r[3][1:0], 2'd3}] <= m_mem_rsp_rdata[4*DATA_W-1:3*DATA_W];
                            pwm_amask_r[pwm_rbg_r[3][1:0]][3] <= 1'b1;
                        end
                        else if (pwm_rbk_r[3] == 2'd1)
                        begin
                            pwm_rb_r[{pwm_rbg_r[3][1:0], 2'd3}] <= m_mem_rsp_rdata[4*DATA_W-1:3*DATA_W];
                            pwm_bmask_r[pwm_rbg_r[3][1:0]][3] <= 1'b1;
                        end
                        else
                        begin
                            pwm_rr_r[{pwm_rbg_r[3][1:0], 2'd3}] <= m_mem_rsp_rdata[4*DATA_W-1:3*DATA_W];
                            pwm_rmask_r[pwm_rbg_r[3][1:0]][3] <= 1'b1;
                        end
                        if (pwm_rbk_r[3] == 2'd1)
                        begin
                            if (accum_r)
                            begin
                                pwm_rbk_r[3] <= 2'd2;
                            end
                            else
                            begin
                                pwm_rbk_r[3] <= 2'd0;
                                pwm_rbg_r[3] <= pwm_rbg_r[3] + 9'd1;
                            end
                        end
                        else if (pwm_rbk_r[3] == 2'd2)
                        begin
                            pwm_rbk_r[3] <= 2'd0;
                            pwm_rbg_r[3] <= pwm_rbg_r[3] + 9'd1;
                        end
                        else
                        begin
                            pwm_rbk_r[3] <= 2'd1;
                        end
                    end
                    if (pwm_act_rdy_c && arith_req_ready)
                    begin
                        case (pwm_act_c)
                            PACT_NA:
                            begin
                pwm_pa_r[0] <= pwm_ra_c[31] ?
                    ((arith_rsp_data[23:0] == 24'd0) ? 24'd0 :
                     (mod_r - arith_rsp_data[23:0])) : arith_rsp_data[23:0];
                pwm_pa_r[1] <= pwm_ra_c[63] ?
                    ((arith_rsp_data[119:96] == 24'd0) ? 24'd0 :
                     (mod_r - arith_rsp_data[119:96])) : arith_rsp_data[119:96];
                pwm_pa_r[2] <= pwm_ra_c[95] ?
                    ((arith_rsp_data[215:192] == 24'd0) ? 24'd0 :
                     (mod_r - arith_rsp_data[215:192])) : arith_rsp_data[215:192];
                pwm_pa_r[3] <= pwm_ra_c[127] ?
                    ((arith_rsp_data[311:288] == 24'd0) ? 24'd0 :
                     (mod_r - arith_rsp_data[311:288])) : arith_rsp_data[311:288];
                            end
                            PACT_NB:
                            begin
                pwm_pb_r[0] <= pwm_rb_c[31] ?
                    ((arith_rsp_data[23:0] == 24'd0) ? 24'd0 :
                     (mod_r - arith_rsp_data[23:0])) : arith_rsp_data[23:0];
                pwm_pb_r[1] <= pwm_rb_c[63] ?
                    ((arith_rsp_data[119:96] == 24'd0) ? 24'd0 :
                     (mod_r - arith_rsp_data[119:96])) : arith_rsp_data[119:96];
                pwm_pb_r[2] <= pwm_rb_c[95] ?
                    ((arith_rsp_data[215:192] == 24'd0) ? 24'd0 :
                     (mod_r - arith_rsp_data[215:192])) : arith_rsp_data[215:192];
                pwm_pb_r[3] <= pwm_rb_c[127] ?
                    ((arith_rsp_data[311:288] == 24'd0) ? 24'd0 :
                     (mod_r - arith_rsp_data[311:288])) : arith_rsp_data[311:288];
                            end
                            PACT_NR:
                            begin
                pwm_pr_r[0] <= pwm_rr_c[31] ?
                    ((arith_rsp_data[23:0] == 24'd0) ? 24'd0 :
                     (mod_r - arith_rsp_data[23:0])) : arith_rsp_data[23:0];
                pwm_pr_r[1] <= pwm_rr_c[63] ?
                    ((arith_rsp_data[119:96] == 24'd0) ? 24'd0 :
                     (mod_r - arith_rsp_data[119:96])) : arith_rsp_data[119:96];
                pwm_pr_r[2] <= pwm_rr_c[95] ?
                    ((arith_rsp_data[215:192] == 24'd0) ? 24'd0 :
                     (mod_r - arith_rsp_data[215:192])) : arith_rsp_data[215:192];
                pwm_pr_r[3] <= pwm_rr_c[127] ?
                    ((arith_rsp_data[311:288] == 24'd0) ? 24'd0 :
                     (mod_r - arith_rsp_data[311:288])) : arith_rsp_data[311:288];
                            end
                            PACT_P0:
                            begin
                                pwm_t1a_r <= arith_rsp_data[23:0];
                                pwm_t2a_r <= arith_rsp_data[119:96];
                                pwm_t4a_r <= arith_rsp_data[215:192];
                                pwm_t5a_r <= arith_rsp_data[311:288];
                            end
                            PACT_P1:
                            begin
                                pwm_t1b_r <= arith_rsp_data[23:0];
                                pwm_t2b_r <= arith_rsp_data[119:96];
                                pwm_t4b_r <= arith_rsp_data[215:192];
                                pwm_t5b_r <= arith_rsp_data[311:288];
                            end
                            default: begin end
                        endcase
                        if (pwm_final_act_c)
                        begin
                            pwm_out_r[{pwm_cslot_c, 2'd0}] <= pwm_res_c[0];
                            pwm_out_r[{pwm_cslot_c, 2'd1}] <= pwm_res_c[1];
                            pwm_out_r[{pwm_cslot_c, 2'd2}] <= pwm_res_c[2];
                            pwm_out_r[{pwm_cslot_c, 2'd3}] <= pwm_res_c[3];
                            pwm_ordy_r[pwm_cslot_c] <= 1'b1;
                            pwm_amask_r[pwm_cslot_c] <= 4'h0;
                            pwm_bmask_r[pwm_cslot_c] <= 4'h0;
                            pwm_rmask_r[pwm_cslot_c] <= 4'h0;
                            pwm_cmpg_r <= pwm_cmpg_r + 9'd1;
                            pwm_st_r <= 3'd0;
                        end
                        else
                        begin
                            pwm_st_r <= pwm_st_r + 3'd1;
                        end
                    end
                    if (pwm_wrd_r == pwm_gmax_c)
                    begin
                        state <= S_DONE;
                    end
                end
                S_DONE:
                begin
                    done_r <= 1'b1;
                    state <= S_IDLE;
                end
                default:
                begin
                    state <= S_IDLE;
                end
            endcase
        end
    end

    // Coefficient-buffer SRAM prefetch valid tracking
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i) begin
            bf_rd_vld_r <= 1'b0;
            st_rd_vld_r <= 1'b0;
        end else begin
            if (state == S_BF_RUN) begin
                if (bf_rd_prefetch_cur_c || bf_rd_prefetch_next_c)
                    bf_rd_vld_r <= 1'b1;
                else if (bf_hs_c && bf_last_c && bf_block_last_c)
                    bf_rd_vld_r <= 1'b0;
            end else begin
                bf_rd_vld_r <= 1'b0;
            end
            if (state == S_STORE_PREP) begin
                if (st_rd_prefetch_cur_c || st_rd_prefetch_next_c)
                    st_rd_vld_r <= 1'b1;
                else if (st_load_ok_c)
                    st_rd_vld_r <= 1'b0;
            end else begin
                st_rd_vld_r <= 1'b0;
            end
        end
    end

endmodule
