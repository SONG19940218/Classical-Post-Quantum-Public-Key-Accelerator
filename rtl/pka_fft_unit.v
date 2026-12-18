//==============================================================================
// Copyright K.K.
//
// Module      : pka_fft_unit
// Description : Fixed-point complex FFT/iFFT, FFT-domain complex multiply,
//               Gaussian sampler and norm check for FN-DSA.
//               Complex samples are stored as two adjacent 32-bit words
//               (real, imag) in signed fixed-point format.
//               Memory interface uses two decoupled lanes; copy/scale run as
//               a pipelined 2-lane stream, and FFT butterflies use a 4-slot
//               in-flight queue with simultaneous real/imag lane transfers.
//
//==============================================================================

module pka_fft_unit #(
    parameter DATA_W    = 32,
    parameter MEM_AW    = 13,
    parameter FFT_LANES = 2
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
    input  wire [7:0]                s_cmd_param,
    output wire                      m_rsp_done,
    output wire [1:0]                m_rsp_error,

    output wire [FFT_LANES-1:0]      m_mem_req_valid,
    input  wire [FFT_LANES-1:0]      m_mem_req_ready,
    output wire [FFT_LANES-1:0]      m_mem_we,
    output wire [FFT_LANES*MEM_AW-1:0] m_mem_addr,
    output wire [FFT_LANES*(DATA_W >> 3)-1:0] m_mem_be,
    output wire [FFT_LANES*DATA_W-1:0]   m_mem_wdata,
    input  wire [FFT_LANES-1:0]      m_mem_rsp_valid,
    output wire [FFT_LANES-1:0]      m_mem_rsp_ready,
    input  wire [FFT_LANES*DATA_W-1:0] m_mem_rsp_rdata,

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

    localparam [4:0] S_IDLE        = 5'd0;
    localparam [4:0] S_STREAM      = 5'd1;
    localparam [4:0] S_F_RUN       = 5'd2;
    localparam [4:0] S_BRV_LOOP    = 5'd3;
    localparam [4:0] S_BRV_RD      = 5'd4;
    localparam [4:0] S_BRV_RSP     = 5'd5;
    localparam [4:0] S_BRV_WR      = 5'd6;
    localparam [4:0] S_M_RD        = 5'd7;
    localparam [4:0] S_M_RSP       = 5'd8;
    localparam [4:0] S_M_WR        = 5'd9;
    localparam [4:0] S_G_RUN       = 5'd10;
    localparam [4:0] S_N_RD        = 5'd11;
    localparam [4:0] S_N_RSP       = 5'd12;
    localparam [4:0] S_N_ACC       = 5'd13;
    localparam [4:0] S_N_RD_T      = 5'd14;
    localparam [4:0] S_N_RSP_T     = 5'd15;
    localparam [4:0] S_N_WR        = 5'd16;
    localparam [4:0] S_DONE        = 5'd17;
    localparam [4:0] S_M_CALC      = 5'd18;

    localparam integer LP_ITER_4 = 4;
    localparam integer LP_ITER_10 = 10;
    localparam integer LP_ITER_11 = 11;
    integer twi;
    integer rb;
    integer ri;

    genvar gi;

    wire rst_i;
    wire [31:0] fft_rand_c;
    wire [47:0] fft_rand48_c;
    wire [47:0] ms_sum_re_s;
    wire [47:0] ms_sum_im_s;
    wire [47:0] ms_urtr48;
    wire [47:0] ms_urti48;
    wire [47:0] ms_uitr48;
    wire [47:0] ms_uiti48;
    wire [47:0] ms_msumre48;
    wire [47:0] ms_msumim48;
    wire [31:0] ms_re_share;
    wire [31:0] ms_im_share;
    wire [31:0] ms_rr_share32;
    wire [31:0] ms_ri_share32;
    wire [31:0] ms_mul_re_plain;
    wire [31:0] ms_mul_im_plain;
    wire [31:0] ms_acc_re_plain;
    wire [31:0] ms_acc_im_plain;
    wire [47:0] w_ur_s;
    wire [47:0] w_ui_s;
    wire [47:0] w_vr_s;
    wire [47:0] w_vi_s;
    wire signed [31:0] w_tr;
    wire signed [31:0] w_ti;
    wire [47:0] w_tr48;
    wire [47:0] w_ti48;
    wire [47:0] w_ti_eff48;
    wire [31:0] w_sum_re_s;
    wire [31:0] w_sum_im_s;
    wire [47:0] w_dif_re_s;
    wire [47:0] w_dif_im_s;
    wire [47:0] bf_p_drtr48;
    wire [47:0] bf_p_diti48;
    wire [47:0] bf_p_drti48;
    wire [47:0] bf_p_ditr48;
    wire [47:0] bf_p_mtr48;
    wire [47:0] bf_p_mti48;
    wire [47:0] w_t_re_lo;
    wire [47:0] w_t_re_hi;
    wire [47:0] w_t_im_lo;
    wire [47:0] w_t_im_hi;
    wire [31:0] w_fft_p_re_share;
    wire [31:0] w_fft_p_im_share;
    wire [31:0] w_sum_re_share;
    wire [31:0] w_sum_im_share;
    wire [31:0] w_sum_re_plain;
    wire [31:0] w_sum_im_plain;
    wire [31:0] w_fft_p_re_plain;
    wire [31:0] w_fft_p_im_plain;
    wire [10:0] rd_k0;
    wire [10:0] rd_k1;
    wire [10:0] wr_k0;
    wire [10:0] wr_k1;
    wire [MEM_AW-1:0] rd_addr_k0_re;
    wire [MEM_AW-1:0] rd_addr_k0_im;
    wire [MEM_AW-1:0] rd_addr_k1_re;
    wire [MEM_AW-1:0] rd_addr_k1_im;
    wire [MEM_AW-1:0] rd_addr_tw_re;
    wire [MEM_AW-1:0] rd_addr_tw_im;
    wire [MEM_AW-1:0] wr_addr_k0_re;
    wire [MEM_AW-1:0] wr_addr_k0_im;
    wire [MEM_AW-1:0] wr_addr_k1_re;
    wire [MEM_AW-1:0] wr_addr_k1_im;
    wire [9:0] bitrev_res;
    wire [10:0] n_dec;
    wire [11:0] total_dec;
    wire [31:0] lfsr_nxt1;
    wire [31:0] lfsr_nxt2;
    wire [3:0] pop12_0;
    wire [3:0] pop12_1;
    wire signed [31:0] gauss0_c;
    wire signed [31:0] gauss1_c;
    wire [31:0] l0_rsp_data;
    wire [31:0] l1_rsp_data;
    wire [47:0] l0_rsp_sext48;
    wire [47:0] l1_rsp_sext48;
    wire [47:0] l0_rsp_share48;
    wire [47:0] l1_rsp_share48;
    wire [47:0] inv_scale48;
    wire [47:0] stream_s0_cur;
    wire [47:0] stream_s1_cur;
    wire [47:0] st_prod0_48;
    wire [47:0] st_prod1_48;
    wire [47:0] st_mscale48;
    wire [31:0] st_scale_share0;
    wire [31:0] st_scale_share1;
    wire [31:0] st_scale_plain0;
    wire [31:0] st_scale_plain1;
    wire [31:0] st_copy_share0;
    wire [31:0] st_copy_share1;
    wire [31:0] st_copy_plain0;
    wire [31:0] st_copy_plain1;
    wire [31:0] stream_wr0_plain;
    wire [31:0] stream_wr1_plain;
    wire st_wr_ready;
    wire st_rd_ready;
    wire st_sel_wr;
    wire st_sel_rd;
    wire [1:0] st_mask_base;
    wire st_wr_base_ready;
    wire bf_wr_ready;
    wire bf_rd_room;
    wire bf_sel_wr;
    wire bf_sel_rd;
    wire [1:0] bf_mask_base;
    wire bf_wr_base_ready;
    wire [2:0] m_target_c;
    wire [1:0] g_need_c;
    wire bf_calc_cond;
    wire st_calc_cond;
    wire [3:0] arith_op_c;
    wire l0_req_hs;
    wire l1_req_hs;
    wire [1:0] req_mask_next;
    wire pair_req_done;
    wire single_req_done;
    wire [1:0] st_mask_next;
    wire st_req_done;
    wire [1:0] bf_mask_next;
    wire bf_req_done;
    wire l0_rsp_hs;
    wire l1_rsp_hs;
    wire [2:0] recv0_next;
    wire [2:0] recv1_next;

    reg [2:0] rst_sync_r;
    reg [4:0]  state;
    reg [1:0]  error_r;
    reg        done_r;
    reg [3:0]  fault_r;
    reg [10:0] n_r;
    reg [10:0] total_r;
    reg [10:0] idx_r;
    reg [10:0] stage_len_r;
    reg [10:0] half_r;
    reg [10:0] stride_r;
    reg [10:0] bitrev_j_r;
    reg [4:0]  logn_r;
    reg [MEM_AW-1:0] a_base_r;
    reg [MEM_AW-1:0] b_base_r;
    reg [MEM_AW-1:0] r_base_r;
    reg signed [31:0] ur, ui;
    reg signed [31:0] wb0, wb1, wb2, wb3;
    reg [31:0] thr_r;
    reg [63:0] nacc_r;
    reg [31:0] lfsr_r;
    reg [31:0] fft_mask_r;
    reg [47:0] fft_mask48_r;
    reg [31:0] fft_lfsr_r;
    reg [47:0] fft_lfsr48_r;
    reg [31:0] inv_scale_r;
    reg        inv_r;
    reg        accum_r;
    reg        bitrev_en_r;
    reg [1:0]  req_step_r;
    reg [1:0]  req_mask_r;
    reg [1:0]  recv_cnt0_r;
    reg [1:0]  recv_cnt1_r;
    reg        stream_scale_r;
    reg [MEM_AW-1:0] stream_src_base_r;
    reg [MEM_AW-1:0] stream_dst_base_r;
    reg [10:0] stream_pairs_r;
    reg [10:0] rd_pair_r;
    reg [10:0] wr_pair_r;
    reg [10:0] rsp_pair0_r;
    reg [10:0] rsp_pair1_r;
    reg        st_hold_r;
    reg        st_hold_wr_r;
    reg [1:0]  st_mask_r;
    reg [47:0] stream_buf0 [0:3];
    reg [47:0] stream_buf1 [0:3];
    reg [10:0] bf_total_r;
    reg [10:0] rd_bf_r;
    reg [10:0] wr_bf_r;
    reg [1:0]  rd_step_r;
    reg [1:0]  wr_step_r;
    reg [10:0] rd_i_r;
    reg [10:0] rd_j_r;
    reg [10:0] wr_i_r;
    reg [10:0] wr_j_r;
    reg [10:0] bf_rsp_bf0_r;
    reg [10:0] bf_rsp_bf1_r;
    reg [1:0]  bf_rsp_step0_r;
    reg [1:0]  bf_rsp_step1_r;
    reg        bf_hold_r;
    reg        bf_hold_wr_r;
    reg [1:0]  bf_mask_r;
    reg [47:0] bf_ur [0:3];
    reg [47:0] bf_ui [0:3];
    reg [47:0] bf_vr [0:3];
    reg [47:0] bf_vi [0:3];
    reg signed [31:0] bf_tr [0:3];
    reg signed [31:0] bf_ti [0:3];
    reg [47:0] ms_ur_s;
    reg [47:0] ms_ui_s;
    reg [47:0] ms_tr_s;
    reg [47:0] ms_ti_s;
    reg [31:0] ms_rr_s;
    reg [31:0] ms_ri_s;
    reg [1:0]  ms_calc_phase_r;
    reg [47:0] ms_p0;
    reg [47:0] ms_p1;
    reg [47:0] ms_p2;
    reg [47:0] ms_p3;
    reg [47:0] ms_p4;
    reg [47:0] ms_p5;
    reg [47:0] ms_p6;
    reg [1:0]  bf_calc_state_r;
    reg [47:0] bf_p0;
    reg [47:0] bf_p1;
    reg [47:0] bf_p2;
    reg [47:0] bf_p3;
    reg [47:0] bf_p4;
    reg [47:0] bf_p5;
    reg        st_calc_done_r;
    reg [47:0] st_p0;
    reg [47:0] st_p1;
    reg [47:0] st_pm;
    reg [10:0] tw_term [0:10];
    reg [10:0] tw_p0, tw_p1, tw_p2, tw_p3, tw_p4;
    reg [10:0] tw_q0, tw_q1;
    reg [10:0] rd_tw_mul;
    reg [9:0] rev10;
    reg         arith_valid_c;
    reg [191:0] arith_a_c;
    reg [191:0] arith_b_c;
    reg        l0_req;
    reg        l0_we;
    reg [MEM_AW-1:0] l0_addr;
    reg [31:0] l0_wdata;
    reg        l1_req;
    reg        l1_we;
    reg [MEM_AW-1:0] l1_addr;
    reg [31:0] l1_wdata;
    reg        l0_rsp_rdy;
    reg        l1_rsp_rdy;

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




    assign fft_rand_c = (fft_lfsr_r == 32'h0) ? 32'hA5A5A5A5 : fft_lfsr_r;
    assign fft_rand48_c = (fft_lfsr48_r == 48'h0) ? 48'hA5A5_5A3C_96F1 : fft_lfsr48_r;

    // Shared pair-transaction state for bitrev / multiply / norm / Gauss

    // Pipelined 2-lane copy/scale stream engine

    // 4-slot pipelined butterfly engine

    // Arithmetic-share registers for pointwise complex multiply

    // Complex arithmetic wires

    // S_M additive-share complex multiply (both operands are data shares)
    assign ms_sum_re_s = ms_ur_s + ms_tr_s - ms_ui_s - ms_ti_s;
    assign ms_sum_im_s = ms_ur_s + ms_tr_s + ms_ui_s + ms_ti_s;

    assign ms_urtr48 = ms_p0;
    assign ms_urti48 = ms_p1;
    assign ms_uitr48 = ms_p2;
    assign ms_uiti48 = ms_p3;
    assign ms_msumre48 = ms_p4;
    assign ms_msumim48 = ms_p5;

    assign ms_re_share = (((ms_urtr48 - ms_msumre48) - ms_uiti48) >> 16) + fft_mask_r;
    assign ms_im_share = ((((ms_urti48 - ms_msumim48) + ms_uitr48 +
                           (ms_p6 << 1)) >> 16)) + fft_mask_r;
    assign ms_rr_share32 = ms_rr_s - fft_mask48_r[31:0] + fft_mask_r;
    assign ms_ri_share32 = ms_ri_s - fft_mask48_r[31:0] + fft_mask_r;
    assign ms_mul_re_plain = ms_re_share - fft_mask_r;
    assign ms_mul_im_plain = ms_im_share - fft_mask_r;
    // Two mask subtracts fold into a single doubled-mask term, saving one
    // 32-bit subtractor on the shared-coefficient accumulate path.
    assign ms_acc_re_plain = ms_re_share + ms_rr_share32 - {fft_mask_r[30:0], 1'b0};
    assign ms_acc_im_plain = ms_im_share + ms_ri_share32 - {fft_mask_r[30:0], 1'b0};

    // Pipelined butterfly writer slot selection (data is additive-shared)
    assign w_ur_s = bf_ur[wr_bf_r[1:0]];
    assign w_ui_s = bf_ui[wr_bf_r[1:0]];
    assign w_vr_s = bf_vr[wr_bf_r[1:0]];
    assign w_vi_s = bf_vi[wr_bf_r[1:0]];
    assign w_tr = bf_tr[wr_bf_r[1:0]];
    assign w_ti = bf_ti[wr_bf_r[1:0]];
    assign w_tr48 = {{16{w_tr[31]}}, w_tr};
    assign w_ti48 = {{16{w_ti[31]}}, w_ti};
    assign w_ti_eff48 = inv_r ? (48'd0 - w_ti48) : w_ti48;

    assign w_sum_re_s = w_ur_s[31:0] + w_vr_s[31:0] - fft_mask48_r[31:0];
    assign w_sum_im_s = w_ui_s[31:0] + w_vi_s[31:0] - fft_mask48_r[31:0];
    assign w_dif_re_s = w_ur_s - w_vr_s + fft_mask48_r;
    assign w_dif_im_s = w_ui_s - w_vi_s + fft_mask48_r;

    assign bf_p_drtr48 = bf_p0;
    assign bf_p_diti48 = bf_p1;
    assign bf_p_drti48 = bf_p2;
    assign bf_p_ditr48 = bf_p3;
    assign bf_p_mtr48 = bf_p4;
    assign bf_p_mti48 = bf_p5;

    // Balanced add tree: two 2-input 48-bit sums combined once, instead of a
    // 4-deep serial add/sub chain.
    assign w_t_re_lo = bf_p_drtr48 - bf_p_mtr48;
    assign w_t_re_hi = bf_p_mti48 - bf_p_diti48;
    assign w_t_im_lo = bf_p_drti48 - bf_p_mtr48;
    assign w_t_im_hi = bf_p_ditr48 - bf_p_mti48;
    assign w_fft_p_re_share = (w_t_re_lo + w_t_re_hi + {fft_mask_r, 16'd0}) >> 16;
    assign w_fft_p_im_share = (w_t_im_lo + w_t_im_hi + {fft_mask_r, 16'd0}) >> 16;
    assign w_sum_re_share = w_sum_re_s - fft_mask48_r[31:0] + fft_mask_r;
    assign w_sum_im_share = w_sum_im_s - fft_mask48_r[31:0] + fft_mask_r;
    assign w_sum_re_plain = w_sum_re_share - fft_mask_r;
    assign w_sum_im_plain = w_sum_im_share - fft_mask_r;
    assign w_fft_p_re_plain = w_fft_p_re_share - fft_mask_r;
    assign w_fft_p_im_plain = w_fft_p_im_share - fft_mask_r;

    // Butterfly read/write coordinates
    assign rd_k0 = rd_i_r + rd_j_r;
    assign rd_k1 = rd_k0 + half_r;
    assign wr_k0 = wr_i_r + wr_j_r;
    assign wr_k1 = wr_k0 + half_r;
    // Balanced tree over the eleven stride-weighted terms; the former serial
    // loop built an eleven-deep 22-bit adder chain on the twiddle address.
    always @(*)
    begin
        for (twi = 0; twi < LP_ITER_11; twi = twi + 1)
            tw_term[twi] = stride_r[twi] ? (rd_j_r << twi) : 11'd0;
        tw_p0 = tw_term[0] + tw_term[1];
        tw_p1 = tw_term[2] + tw_term[3];
        tw_p2 = tw_term[4] + tw_term[5];
        tw_p3 = tw_term[6] + tw_term[7];
        tw_p4 = tw_term[8] + tw_term[9];
        tw_q0 = tw_p0 + tw_p1;
        tw_q1 = tw_p2 + tw_p3;
        rd_tw_mul = tw_q0 + tw_q1 + tw_p4 + tw_term[10];
    end

    assign rd_addr_k0_re = r_base_r + {1'b0, rd_k0, 1'b0};
    assign rd_addr_k0_im = r_base_r + {1'b0, rd_k0, 1'b0} + 1'b1;
    assign rd_addr_k1_re = r_base_r + {1'b0, rd_k1, 1'b0};
    assign rd_addr_k1_im = r_base_r + {1'b0, rd_k1, 1'b0} + 1'b1;
    assign rd_addr_tw_re = b_base_r + {rd_tw_mul, 1'b0};
    assign rd_addr_tw_im = b_base_r + {rd_tw_mul, 1'b0} + 1'b1;
    assign wr_addr_k0_re = r_base_r + {1'b0, wr_k0, 1'b0};
    assign wr_addr_k0_im = r_base_r + {1'b0, wr_k0, 1'b0} + 1'b1;
    assign wr_addr_k1_re = r_base_r + {1'b0, wr_k1, 1'b0};
    assign wr_addr_k1_im = r_base_r + {1'b0, wr_k1, 1'b0} + 1'b1;

    // Bit reversal helper for complex index idx_r
    always @(*)
    begin
        rev10 = 10'd0;
        for (rb = 0; rb < LP_ITER_10; rb = rb + 1)
            rev10[rb] = idx_r[9 - rb];
    end
    assign bitrev_res = rev10 >> (4'd10 - logn_r);

    assign n_dec = (s_cmd_len == 10'd0) ? 11'd1024 : {1'b0, s_cmd_len};

    assign total_dec = {n_dec, 1'b0};

    // Gaussian sampler LFSR and one/two-step sample generation
    assign lfsr_nxt1 = {lfsr_r[30:0],
                        lfsr_r[31] ^ lfsr_r[21] ^ lfsr_r[1] ^ lfsr_r[0]};
    assign lfsr_nxt2 = {lfsr_nxt1[30:0],
                        lfsr_nxt1[31] ^ lfsr_nxt1[21] ^ lfsr_nxt1[1] ^ lfsr_nxt1[0]};

    assign pop12_0 = lfsr_r[0] + lfsr_r[1] + lfsr_r[2] + lfsr_r[3] +
                     lfsr_r[4] + lfsr_r[5] + lfsr_r[6] + lfsr_r[7] +
                     lfsr_r[8] + lfsr_r[9] + lfsr_r[10] + lfsr_r[11];
    assign pop12_1 = lfsr_nxt1[0] + lfsr_nxt1[1] + lfsr_nxt1[2] + lfsr_nxt1[3] +
                     lfsr_nxt1[4] + lfsr_nxt1[5] + lfsr_nxt1[6] + lfsr_nxt1[7] +
                     lfsr_nxt1[8] + lfsr_nxt1[9] + lfsr_nxt1[10] + lfsr_nxt1[11];
    assign gauss0_c = ($signed({28'b0, pop12_0}) <<< 1) - 32'sd12;
    assign gauss1_c = ($signed({28'b0, pop12_1}) <<< 1) - 32'sd12;

    // Lane response data and additive shares
    assign l0_rsp_data = m_mem_rsp_rdata[31:0];
    assign l1_rsp_data = m_mem_rsp_rdata[63:32];
    assign l0_rsp_sext48 = {{16{l0_rsp_data[31]}}, l0_rsp_data};
    assign l1_rsp_sext48 = {{16{l1_rsp_data[31]}}, l1_rsp_data};
    assign l0_rsp_share48 = l0_rsp_sext48 + fft_mask48_r;
    assign l1_rsp_share48 = l1_rsp_sext48 + fft_mask48_r;

    // Stream copy/scale arithmetic-domain formulas
    assign inv_scale48 = {16'd0, inv_scale_r};
    assign stream_s0_cur = stream_buf0[wr_pair_r[1:0]];
    assign stream_s1_cur = stream_buf1[wr_pair_r[1:0]];
    assign st_prod0_48 = st_p0;
    assign st_prod1_48 = st_p1;
    assign st_mscale48 = st_pm;
    assign st_scale_share0 = (st_prod0_48 - st_mscale48 + {fft_mask_r, 16'd0}) >> 16;
    assign st_scale_share1 = (st_prod1_48 - st_mscale48 + {fft_mask_r, 16'd0}) >> 16;
    assign st_scale_plain0 = st_scale_share0 - fft_mask_r;
    assign st_scale_plain1 = st_scale_share1 - fft_mask_r;
    assign st_copy_share0 = stream_s0_cur[31:0] - fft_mask48_r[31:0] + fft_mask_r;
    assign st_copy_share1 = stream_s1_cur[31:0] - fft_mask48_r[31:0] + fft_mask_r;
    assign st_copy_plain0 = st_copy_share0 - fft_mask_r;
    assign st_copy_plain1 = st_copy_share1 - fft_mask_r;
    assign stream_wr0_plain = stream_scale_r ? st_scale_plain0 : st_copy_plain0;
    assign stream_wr1_plain = stream_scale_r ? st_scale_plain1 : st_copy_plain1;

    // Scheduler control wires
    assign st_wr_base_ready = (wr_pair_r < rsp_pair0_r) &&
                              (wr_pair_r < rsp_pair1_r) &&
                              (wr_pair_r < stream_pairs_r);
    assign st_wr_ready = st_wr_base_ready &&
                         ((!stream_scale_r) || st_calc_done_r);
    assign st_rd_ready = (rd_pair_r < stream_pairs_r) &&
                         ((rd_pair_r - wr_pair_r) < 11'd4);
    assign st_sel_wr = (state == S_STREAM) && (st_hold_r ? st_hold_wr_r : st_wr_ready);
    assign st_sel_rd = (state == S_STREAM) &&
        (st_hold_r ? (!st_hold_wr_r) : ((!st_wr_ready) && st_rd_ready));
    assign st_mask_base = st_hold_r ? st_mask_r : 2'b00;

    assign bf_wr_base_ready = (wr_bf_r < bf_total_r) &&
                              (bf_rsp_bf0_r > wr_bf_r) &&
                              (bf_rsp_bf1_r > wr_bf_r);
    assign bf_wr_ready = bf_wr_base_ready &&
                         ((wr_step_r == 2'd0) || (bf_calc_state_r == 2'd2));
    assign bf_rd_room = (rd_step_r != 2'd0) ||
                        ((rd_bf_r < bf_total_r) &&
                         ((rd_bf_r - wr_bf_r) < 11'd4));
    assign bf_sel_wr = (state == S_F_RUN) && (bf_hold_r ? bf_hold_wr_r : bf_wr_ready);
    assign bf_sel_rd = (state == S_F_RUN) &&
        (bf_hold_r ? (!bf_hold_wr_r) : ((!bf_wr_ready) && bf_rd_room));
    assign bf_mask_base = bf_hold_r ? bf_mask_r : 2'b00;

    assign m_target_c = accum_r ? 3'd3 : 3'd2;
    assign g_need_c = (idx_r + 11'd1 < n_r) ? 2'b11 : 2'b01;

    // Shared arithmetic fabric request generation
    assign bf_calc_cond = (state == S_F_RUN) && bf_wr_base_ready &&
                          (wr_step_r == 2'd1) && (bf_calc_state_r != 2'd2);
    assign st_calc_cond = (state == S_STREAM) && stream_scale_r &&
                          (!st_calc_done_r) && st_wr_base_ready;

    always @(*)
    begin
        arith_valid_c = 1'b0;
        arith_a_c     = 192'd0;
        arith_b_c     = 192'd0;
        if (state == S_M_CALC) begin
            arith_valid_c = 1'b1;
            if (ms_calc_phase_r == 2'd0) begin
                arith_a_c[47:0] = ms_ur_s;
                arith_b_c[47:0] = ms_tr_s;
                arith_a_c[95:48] = ms_ur_s;
                arith_b_c[95:48] = ms_ti_s;
                arith_a_c[143:96] = ms_ui_s;
                arith_b_c[143:96] = ms_tr_s;
                arith_a_c[191:144] = ms_ui_s;
                arith_b_c[191:144] = ms_ti_s;
            end else begin
                arith_a_c[47:0] = fft_mask48_r;
                arith_b_c[47:0] = ms_sum_re_s;
                arith_a_c[95:48] = fft_mask48_r;
                arith_b_c[95:48] = ms_sum_im_s;
                arith_a_c[143:96] = fft_mask48_r;
                arith_b_c[143:96] = fft_mask48_r;
            end
        end else if (bf_calc_cond) begin
            arith_valid_c = 1'b1;
            if (bf_calc_state_r == 2'd0) begin
                arith_a_c[47:0] = w_dif_re_s;
                arith_b_c[47:0] = w_tr48;
                arith_a_c[95:48] = w_dif_im_s;
                arith_b_c[95:48] = w_ti_eff48;
                arith_a_c[143:96] = w_dif_re_s;
                arith_b_c[143:96] = w_ti_eff48;
                arith_a_c[191:144] = w_dif_im_s;
                arith_b_c[191:144] = w_tr48;
            end else begin
                arith_a_c[47:0] = fft_mask48_r;
                arith_b_c[47:0] = w_tr48;
                arith_a_c[95:48] = fft_mask48_r;
                arith_b_c[95:48] = w_ti_eff48;
            end
        end else if (st_calc_cond) begin
            arith_valid_c = 1'b1;
            arith_a_c[47:0] = stream_s0_cur;
            arith_b_c[47:0] = inv_scale48;
            arith_a_c[95:48] = stream_s1_cur;
            arith_b_c[95:48] = inv_scale48;
            arith_a_c[143:96] = fft_mask48_r;
            arith_b_c[143:96] = inv_scale48;
        end else if (state == S_N_ACC) begin
            arith_valid_c = 1'b1;
            arith_a_c[47:0] = {{16{ur[31]}}, ur};
            arith_b_c[47:0] = {{16{ur[31]}}, ur};
            arith_a_c[95:48] = {{16{ui[31]}}, ui};
            arith_b_c[95:48] = {{16{ui[31]}}, ui};
        end
    end
    assign arith_req_valid = arith_valid_c;
    assign arith_op_c = (state == S_N_ACC) ? 4'd0 : 4'd4;
    assign arith_op        = arith_op_c;
    assign arith_mod_sel   = 2'd0;
    assign arith_aux_d     = 4'd0;
    assign arith_a         = arith_a_c;
    assign arith_b         = arith_b_c;

    // Lane request generation

    always @(*)
    begin
        l0_req     = 1'b0;
        l0_we      = 1'b0;
        l0_addr    = {MEM_AW{1'b0}};
        l0_wdata   = 32'h0;
        l1_req     = 1'b0;
        l1_we      = 1'b0;
        l1_addr    = {MEM_AW{1'b0}};
        l1_wdata   = 32'h0;
        l0_rsp_rdy = 1'b0;
        l1_rsp_rdy = 1'b0;
        case (state)
        S_STREAM:
        begin
            l0_rsp_rdy = (rsp_pair0_r < stream_pairs_r);
            l1_rsp_rdy = (rsp_pair1_r < stream_pairs_r);
            if (st_sel_wr)
            begin
                if (!st_mask_base[0])
                begin
                    l0_req   = 1'b1;
                    l0_we    = 1'b1;
                    l0_addr  = stream_dst_base_r + {wr_pair_r[10:0], 1'b0};
                    l0_wdata = stream_wr0_plain;
                end
                if (!st_mask_base[1])
                begin
                    l1_req   = 1'b1;
                    l1_we    = 1'b1;
                    l1_addr  = stream_dst_base_r + {wr_pair_r[10:0], 1'b0} + 1'b1;
                    l1_wdata = stream_wr1_plain;
                end
            end
            else if (st_sel_rd)
            begin
                if (!st_mask_base[0])
                begin
                    l0_req  = 1'b1;
                    l0_addr = stream_src_base_r + {rd_pair_r[10:0], 1'b0};
                end
                if (!st_mask_base[1])
                begin
                    l1_req  = 1'b1;
                    l1_addr = stream_src_base_r + {rd_pair_r[10:0], 1'b0} + 1'b1;
                end
            end
        end
        S_F_RUN:
        begin
            l0_rsp_rdy = (bf_rsp_bf0_r < bf_total_r);
            l1_rsp_rdy = (bf_rsp_bf1_r < bf_total_r);
            if (bf_sel_wr)
            begin
                if (!bf_mask_base[0])
                begin
                    l0_req = 1'b1;
                    l0_we  = 1'b1;
                    if (wr_step_r == 2'd0)
                    begin
                        l0_addr  = wr_addr_k0_re;
                        l0_wdata = w_sum_re_plain;
                    end
                    else
                    begin
                        l0_addr  = wr_addr_k1_re;
                        l0_wdata = w_fft_p_re_plain;
                    end
                end
                if (!bf_mask_base[1])
                begin
                    l1_req = 1'b1;
                    l1_we  = 1'b1;
                    if (wr_step_r == 2'd0)
                    begin
                        l1_addr  = wr_addr_k0_im;
                        l1_wdata = w_sum_im_plain;
                    end
                    else
                    begin
                        l1_addr  = wr_addr_k1_im;
                        l1_wdata = w_fft_p_im_plain;
                    end
                end
            end
            else if (bf_sel_rd)
            begin
                if (!bf_mask_base[0])
                begin
                    l0_req = 1'b1;
                    case (rd_step_r)
                    2'd0:
                    begin
                        l0_addr = rd_addr_k0_re;
                    end
                    2'd1:
                    begin
                        l0_addr = rd_addr_k1_re;
                    end
                    default:
                    begin
                        l0_addr = rd_addr_tw_re;
                    end
                    endcase
                end
                if (!bf_mask_base[1])
                begin
                    l1_req = 1'b1;
                    case (rd_step_r)
                    2'd0:
                    begin
                        l1_addr = rd_addr_k0_im;
                    end
                    2'd1:
                    begin
                        l1_addr = rd_addr_k1_im;
                    end
                    default:
                    begin
                        l1_addr = rd_addr_tw_im;
                    end
                    endcase
                end
            end
        end
        S_BRV_RD:
        begin
            if (!req_mask_r[0])
            begin
                l0_req = 1'b1;
                if (req_step_r == 2'd0)
                begin
                    l0_addr = r_base_r + {1'b0, idx_r, 1'b0};
                end
                else
                begin
                    l0_addr = r_base_r + {1'b0, bitrev_j_r, 1'b0};
                end
            end
            if (!req_mask_r[1])
            begin
                l1_req = 1'b1;
                if (req_step_r == 2'd0)
                begin
                    l1_addr = r_base_r + {1'b0, idx_r, 1'b0} + 1'b1;
                end
                else
                begin
                    l1_addr = r_base_r + {1'b0, bitrev_j_r, 1'b0} + 1'b1;
                end
            end
        end
        S_BRV_RSP:
        begin
            l0_rsp_rdy = (recv_cnt0_r < 2'd2);
            l1_rsp_rdy = (recv_cnt1_r < 2'd2);
        end
        S_BRV_WR:
        begin
            if (!req_mask_r[0])
            begin
                l0_req = 1'b1;
                l0_we  = 1'b1;
                if (req_step_r == 2'd0)
                begin
                    l0_addr  = r_base_r + {1'b0, idx_r, 1'b0};
                    l0_wdata = wb2;
                end
                else
                begin
                    l0_addr  = r_base_r + {1'b0, bitrev_j_r, 1'b0};
                    l0_wdata = wb0;
                end
            end
            if (!req_mask_r[1])
            begin
                l1_req = 1'b1;
                l1_we  = 1'b1;
                if (req_step_r == 2'd0)
                begin
                    l1_addr  = r_base_r + {1'b0, idx_r, 1'b0} + 1'b1;
                    l1_wdata = wb3;
                end
                else
                begin
                    l1_addr  = r_base_r + {1'b0, bitrev_j_r, 1'b0} + 1'b1;
                    l1_wdata = wb1;
                end
            end
        end
        S_M_RD:
        begin
            if (!req_mask_r[0])
            begin
                l0_req = 1'b1;
                case (req_step_r)
                2'd0:
                begin
                    l0_addr = a_base_r + {1'b0, idx_r, 1'b0};
                end
                2'd1:
                begin
                    l0_addr = b_base_r + {1'b0, idx_r, 1'b0};
                end
                default:
                begin
                    l0_addr = r_base_r + {1'b0, idx_r, 1'b0};
                end
                endcase
            end
            if (!req_mask_r[1])
            begin
                l1_req = 1'b1;
                case (req_step_r)
                2'd0:
                begin
                    l1_addr = a_base_r + {1'b0, idx_r, 1'b0} + 1'b1;
                end
                2'd1:
                begin
                    l1_addr = b_base_r + {1'b0, idx_r, 1'b0} + 1'b1;
                end
                default:
                begin
                    l1_addr = r_base_r + {1'b0, idx_r, 1'b0} + 1'b1;
                end
                endcase
            end
        end
        S_M_RSP:
        begin
            l0_rsp_rdy = ({1'b0, recv_cnt0_r} < m_target_c);
            l1_rsp_rdy = ({1'b0, recv_cnt1_r} < m_target_c);
        end
        S_M_WR:
        begin
            if (!req_mask_r[0])
            begin
                l0_req   = 1'b1;
                l0_we    = 1'b1;
                l0_addr  = r_base_r + {1'b0, idx_r, 1'b0};
                l0_wdata = accum_r ? ms_acc_re_plain : ms_mul_re_plain;
            end
            if (!req_mask_r[1])
            begin
                l1_req   = 1'b1;
                l1_we    = 1'b1;
                l1_addr  = r_base_r + {1'b0, idx_r, 1'b0} + 1'b1;
                l1_wdata = accum_r ? ms_acc_im_plain : ms_mul_im_plain;
            end
        end
        S_G_RUN:
        begin
            if (idx_r < n_r)
            begin
                if (!req_mask_r[0])
                begin
                    l0_req   = 1'b1;
                    l0_we    = 1'b1;
                    l0_addr  = r_base_r + idx_r;
                    l0_wdata = gauss0_c;
                end
                if ((idx_r + 11'd1 < n_r) && (!req_mask_r[1]))
                begin
                    l1_req   = 1'b1;
                    l1_we    = 1'b1;
                    l1_addr  = r_base_r + idx_r + 1'b1;
                    l1_wdata = gauss1_c;
                end
            end
        end
        S_N_RD:
        begin
            if (!req_mask_r[0])
            begin
                l0_req  = 1'b1;
                l0_addr = a_base_r + {1'b0, idx_r, 1'b0};
            end
            if (!req_mask_r[1])
            begin
                l1_req  = 1'b1;
                l1_addr = a_base_r + {1'b0, idx_r, 1'b0} + 1'b1;
            end
        end
        S_N_RSP:
        begin
            l0_rsp_rdy = (recv_cnt0_r < 2'd1);
            l1_rsp_rdy = (recv_cnt1_r < 2'd1);
        end
        S_N_RD_T:
        begin
            if (!req_mask_r[0])
            begin
                l0_req  = 1'b1;
                l0_addr = b_base_r;
            end
        end
        S_N_RSP_T:
        begin
            l0_rsp_rdy = (recv_cnt0_r < 2'd1);
        end
        S_N_WR:
        begin
            if (!req_mask_r[0])
            begin
                l0_req   = 1'b1;
                l0_we    = 1'b1;
                l0_addr  = r_base_r;
                l0_wdata = (nacc_r <= {32'b0, thr_r}) ? 32'd1 : 32'd0;
            end
        end
        default:
        begin
            l0_req = 1'b0;
            l1_req = 1'b0;
        end
        endcase
    end

    assign l0_req_hs = l0_req && m_mem_req_ready[0];
    assign l1_req_hs = l1_req && m_mem_req_ready[1];

    assign req_mask_next = req_mask_r | {l1_req_hs, l0_req_hs};
    assign pair_req_done = (req_mask_next == 2'b11);
    assign single_req_done = (req_mask_next == 2'b01);

    assign st_mask_next = st_mask_base | {l1_req_hs, l0_req_hs};
    assign st_req_done = (st_mask_next == 2'b11);

    assign bf_mask_next = bf_mask_base | {l1_req_hs, l0_req_hs};
    assign bf_req_done = (bf_mask_next == 2'b11);

    assign l0_rsp_hs = m_mem_rsp_valid[0] && l0_rsp_rdy;
    assign l1_rsp_hs = m_mem_rsp_valid[1] && l1_rsp_rdy;
    assign recv0_next = {1'b0, recv_cnt0_r} + (l0_rsp_hs ? 3'd1 : 3'd0);
    assign recv1_next = {1'b0, recv_cnt1_r} + (l1_rsp_hs ? 3'd1 : 3'd0);

    generate
        for (gi = 0; gi < FFT_LANES; gi = gi + 1) begin : g_fft_lane
            if (gi == 0) begin : g_lane0
                assign m_mem_req_valid[gi] = l0_req;
                assign m_mem_we[gi]  = l0_we;
                assign m_mem_addr[gi*MEM_AW + MEM_AW - 1 : gi*MEM_AW] = l0_addr;
                assign m_mem_be[gi*4 + 3 : gi*4] = 4'hF;
                assign m_mem_wdata[gi*32 + 31 : gi*32] = l0_wdata;
                assign m_mem_rsp_ready[gi] = l0_rsp_rdy;
            end else if (gi == 1) begin : g_lane1
                assign m_mem_req_valid[gi] = l1_req;
                assign m_mem_we[gi]  = l1_we;
                assign m_mem_addr[gi*MEM_AW + MEM_AW - 1 : gi*MEM_AW] = l1_addr;
                assign m_mem_be[gi*4 + 3 : gi*4] = 4'hF;
                assign m_mem_wdata[gi*32 + 31 : gi*32] = l1_wdata;
                assign m_mem_rsp_ready[gi] = l1_rsp_rdy;
            end else begin : g_lane_other
                assign m_mem_req_valid[gi] = 1'b0;
                assign m_mem_we[gi]  = 1'b0;
                assign m_mem_addr[gi*MEM_AW + MEM_AW - 1 : gi*MEM_AW] = {MEM_AW{1'b0}};
                assign m_mem_be[gi*4 + 3 : gi*4] = 4'h0;
                assign m_mem_wdata[gi*32 + 31 : gi*32] = 32'h0;
                assign m_mem_rsp_ready[gi] = 1'b0;
            end
        end
    endgenerate

    assign s_cmd_ready = (state == S_IDLE);
    assign m_rsp_done  = done_r;
    assign m_rsp_error = error_r;
    assign m_fault     = fault_r;

    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            state        <= S_IDLE;
            error_r      <= 2'b00;
            done_r       <= 1'b0;
            fault_r      <= 4'h0;
            n_r          <= 11'd512;
            total_r      <= 11'd512;
            idx_r        <= 11'd0;
            stage_len_r  <= 11'd0;
            half_r       <= 11'd0;
            stride_r     <= 11'd1;
            bitrev_j_r   <= 11'd0;
            logn_r       <= 5'd9;
            a_base_r     <= {MEM_AW{1'b0}};
            b_base_r     <= {MEM_AW{1'b0}};
            r_base_r     <= {MEM_AW{1'b0}};
            ur           <= 32'sd0;
            ui           <= 32'sd0;
            wb0          <= 32'sd0;
            wb1          <= 32'sd0;
            wb2          <= 32'sd0;
            wb3          <= 32'sd0;
            thr_r        <= 32'h0;
            nacc_r       <= 64'h0;
            lfsr_r       <= 32'hACE1_2468;
            fft_mask_r   <= 32'h5A3C96F1;
            fft_mask48_r <= 48'h5A3C_96F1_7E2D;
            fft_lfsr_r   <= 32'h5A3C96F1;
            fft_lfsr48_r <= 48'h5A3C_96F1_7E2D;
            ms_ur_s      <= 48'h0;
            ms_ui_s      <= 48'h0;
            ms_tr_s      <= 48'h0;
            ms_ti_s      <= 48'h0;
            ms_rr_s      <= 32'h0;
            ms_ri_s      <= 32'h0;
            ms_calc_phase_r <= 2'd0;
            ms_p0 <= 48'd0; ms_p1 <= 48'd0; ms_p2 <= 48'd0; ms_p3 <= 48'd0;
            ms_p4 <= 48'd0; ms_p5 <= 48'd0; ms_p6 <= 48'd0;
            bf_calc_state_r <= 2'd0;
            bf_p0 <= 48'd0; bf_p1 <= 48'd0; bf_p2 <= 48'd0;
            bf_p3 <= 48'd0; bf_p4 <= 48'd0; bf_p5 <= 48'd0;
            st_calc_done_r <= 1'b0;
            st_p0 <= 48'd0; st_p1 <= 48'd0; st_pm <= 48'd0;
            inv_scale_r  <= 32'h0001_0000;
            inv_r        <= 1'b0;
            accum_r      <= 1'b0;
            bitrev_en_r  <= 1'b1;
            req_step_r   <= 2'd0;
            req_mask_r   <= 2'b00;
            recv_cnt0_r  <= 2'd0;
            recv_cnt1_r  <= 2'd0;
            stream_scale_r <= 1'b0;
            stream_src_base_r <= {MEM_AW{1'b0}};
            stream_dst_base_r <= {MEM_AW{1'b0}};
            stream_pairs_r <= 11'd0;
            rd_pair_r    <= 11'd0;
            wr_pair_r    <= 11'd0;
            rsp_pair0_r  <= 11'd0;
            rsp_pair1_r  <= 11'd0;
            st_hold_r    <= 1'b0;
            st_hold_wr_r <= 1'b0;
            st_mask_r    <= 2'b00;
            bf_total_r   <= 11'd0;
            rd_bf_r      <= 11'd0;
            wr_bf_r      <= 11'd0;
            rd_step_r    <= 2'd0;
            wr_step_r    <= 2'd0;
            rd_i_r       <= 11'd0;
            rd_j_r       <= 11'd0;
            wr_i_r       <= 11'd0;
            wr_j_r       <= 11'd0;
            bf_rsp_bf0_r <= 11'd0;
            bf_rsp_bf1_r <= 11'd0;
            bf_rsp_step0_r <= 2'd0;
            bf_rsp_step1_r <= 2'd0;
            bf_hold_r    <= 1'b0;
            bf_hold_wr_r <= 1'b0;
            bf_mask_r    <= 2'b00;
            for (ri = 0; ri < LP_ITER_4; ri = ri + 1)
            begin
                stream_buf0[ri] <= 48'h0;
                stream_buf1[ri] <= 48'h0;
                bf_ur[ri] <= 48'h0;
                bf_ui[ri] <= 48'h0;
                bf_vr[ri] <= 48'h0;
                bf_vi[ri] <= 48'h0;
                bf_tr[ri] <= 32'sd0;
                bf_ti[ri] <= 32'sd0;
            end
        end
        else
        begin
            done_r <= 1'b0;
            fft_lfsr_r <= {fft_lfsr_r[30:0],
                           fft_lfsr_r[31] ^ fft_lfsr_r[21] ^
                           fft_lfsr_r[1] ^ fft_lfsr_r[0]};
            fft_lfsr48_r <= {fft_lfsr48_r[46:0],
                             fft_lfsr48_r[47] ^ fft_lfsr48_r[45] ^
                             fft_lfsr48_r[21] ^ fft_lfsr48_r[0]};

            case (state)
            S_IDLE:
            begin
                if (s_cmd_valid)
                begin
                    fft_mask_r  <= fft_rand_c;
                    fft_mask48_r <= fft_rand48_c;
                    a_base_r    <= s_cmd_opa;
                    b_base_r    <= s_cmd_opb;
                    r_base_r    <= s_cmd_opr;
                    n_r         <= n_dec;
                    total_r     <= total_dec[11:1];
                    idx_r       <= 11'd0;
                    error_r     <= 2'b00;
                    inv_r       <= s_cmd_param[0];
                    accum_r     <= s_cmd_param[3];
                    bitrev_en_r <= ~s_cmd_param[4];
                    req_step_r  <= 2'd0;
                    req_mask_r  <= 2'b00;
                    recv_cnt0_r <= 2'd0;
                    recv_cnt1_r <= 2'd0;
                    ms_calc_phase_r <= 2'd0;
                        st_calc_done_r <= 1'b0;
                    if (n_dec == 11'd512)
                    begin
                        logn_r <= 5'd9;
                    end
                    else if (n_dec == 11'd1024)
                    begin
                        logn_r <= 5'd10;
                    end
                    else
                    begin
                        logn_r <= 5'd8;
                    end

                    if ((s_cmd_op == 3'd0) || (s_cmd_op == 3'd1) ||
                        (s_cmd_op == 3'd2) || (s_cmd_op == 3'd3))
                    begin
                        if ((s_cmd_op == 3'd0) &&
                            (n_dec != 11'd512) && (n_dec != 11'd1024))
                        begin
                            error_r <= 2'b10;
                            state   <= S_DONE;
                        end
                        else if ((s_cmd_op != 3'd0) && (s_cmd_len == 10'd0))
                        begin
                            error_r <= 2'b10;
                            state   <= S_DONE;
                        end
                        else if (s_cmd_op == 3'd0)
                        begin
                            if (s_cmd_opa != s_cmd_opr)
                            begin
                                stream_scale_r    <= 1'b0;
                                stream_src_base_r <= s_cmd_opa;
                                stream_dst_base_r <= s_cmd_opr;
                                stream_pairs_r    <= total_dec[11:1];
                                rd_pair_r         <= 11'd0;
                                wr_pair_r         <= 11'd0;
                                rsp_pair0_r       <= 11'd0;
                                rsp_pair1_r       <= 11'd0;
                                st_hold_r         <= 1'b0;
                                st_hold_wr_r      <= 1'b0;
                                st_mask_r         <= 2'b00;
                                state             <= S_STREAM;
                            end
                            else
                            begin
                                stage_len_r  <= n_dec;
                                half_r       <= n_dec >> 1;
                                stride_r     <= 11'd1;
                                bf_total_r   <= n_dec >> 1;
                                rd_bf_r      <= 11'd0;
                                wr_bf_r      <= 11'd0;
                                rd_step_r    <= 2'd0;
                                wr_step_r    <= 2'd0;
                                rd_i_r       <= 11'd0;
                                rd_j_r       <= 11'd0;
                                wr_i_r       <= 11'd0;
                                wr_j_r       <= 11'd0;
                                bf_rsp_bf0_r <= 11'd0;
                                bf_rsp_bf1_r <= 11'd0;
                                bf_rsp_step0_r <= 2'd0;
                                bf_rsp_step1_r <= 2'd0;
                                bf_hold_r    <= 1'b0;
                                bf_hold_wr_r <= 1'b0;
                                bf_mask_r    <= 2'b00;
                                bf_calc_state_r <= 2'd0;
                                fft_mask_r   <= fft_rand_c;
                                fft_mask48_r <= fft_rand48_c;
                                state        <= S_F_RUN;
                            end
                        end
                        else if (s_cmd_op == 3'd1)
                        begin
                            state <= S_M_RD;
                        end
                        else if (s_cmd_op == 3'd2)
                        begin
                            lfsr_r <= 32'hACE1_2468 ^ {20'h0, s_cmd_param, 4'h5};
                            state  <= S_G_RUN;
                        end
                        else
                        begin
                            nacc_r <= 64'h0;
                            state  <= S_N_RD;
                        end
                    end
                    else
                    begin
                        error_r <= 2'b01;
                        state   <= S_DONE;
                    end

                    if (({2'b0, s_cmd_opa} + total_dec > (1 << MEM_AW)) ||
                        ({2'b0, s_cmd_opr} + total_dec > (1 << MEM_AW)) ||
                        ((s_cmd_op == 3'd1) &&
                         ({2'b0, s_cmd_opb} + total_dec > (1 << MEM_AW))))
                    begin
                        error_r <= 2'b11;
                        state   <= S_DONE;
                    end
                end
            end

            S_STREAM:
            begin
                if (st_calc_cond && arith_req_ready) begin
                    st_p0 <= arith_rsp_data[47:0];
                    st_p1 <= arith_rsp_data[143:96];
                    st_pm <= arith_rsp_data[239:192];
                    st_calc_done_r <= 1'b1;
                end
                if (l0_rsp_hs)
                begin
                    stream_buf0[rsp_pair0_r[1:0]] <= l0_rsp_share48;
                    rsp_pair0_r <= rsp_pair0_r + 11'd1;
                end
                if (l1_rsp_hs)
                begin
                    stream_buf1[rsp_pair1_r[1:0]] <= l1_rsp_share48;
                    rsp_pair1_r <= rsp_pair1_r + 11'd1;
                end

                if (st_sel_wr)
                begin
                    if (st_req_done)
                    begin
                        st_hold_r    <= 1'b0;
                        st_hold_wr_r <= 1'b0;
                        st_mask_r    <= 2'b00;
                        wr_pair_r    <= wr_pair_r + 11'd1;
                        st_calc_done_r <= 1'b0;
                        if ((wr_pair_r + 11'd1) >= stream_pairs_r)
                        begin
                            if (!stream_scale_r)
                            begin
                                stage_len_r  <= n_r;
                                half_r       <= n_r >> 1;
                                stride_r     <= 11'd1;
                                bf_total_r   <= n_r >> 1;
                                rd_bf_r      <= 11'd0;
                                wr_bf_r      <= 11'd0;
                                rd_step_r    <= 2'd0;
                                wr_step_r    <= 2'd0;
                                rd_i_r       <= 11'd0;
                                rd_j_r       <= 11'd0;
                                wr_i_r       <= 11'd0;
                                wr_j_r       <= 11'd0;
                                bf_rsp_bf0_r <= 11'd0;
                                bf_rsp_bf1_r <= 11'd0;
                                bf_rsp_step0_r <= 2'd0;
                                bf_rsp_step1_r <= 2'd0;
                                bf_hold_r    <= 1'b0;
                                bf_hold_wr_r <= 1'b0;
                                bf_mask_r    <= 2'b00;
                                bf_calc_state_r <= 2'd0;
                                state        <= S_F_RUN;
                            end
                            else if (bitrev_en_r)
                            begin
                                idx_r <= 11'd1;
                                state <= S_BRV_LOOP;
                            end
                            else
                            begin
                                state <= S_DONE;
                            end
                        end
                    end
                    else
                    begin
                        st_hold_r    <= 1'b1;
                        st_hold_wr_r <= 1'b1;
                        st_mask_r    <= st_mask_next;
                    end
                end
                else if (st_sel_rd)
                begin
                    if (st_req_done)
                    begin
                        st_hold_r    <= 1'b0;
                        st_hold_wr_r <= 1'b0;
                        st_mask_r    <= 2'b00;
                        rd_pair_r    <= rd_pair_r + 11'd1;
                    end
                    else
                    begin
                        st_hold_r    <= 1'b1;
                        st_hold_wr_r <= 1'b0;
                        st_mask_r    <= st_mask_next;
                    end
                end
            end

            S_F_RUN:
            begin
                if (bf_calc_cond && arith_req_ready) begin
                    if (bf_calc_state_r == 2'd0) begin
                        bf_p0 <= arith_rsp_data[47:0];
                        bf_p1 <= arith_rsp_data[143:96];
                        bf_p2 <= arith_rsp_data[239:192];
                        bf_p3 <= arith_rsp_data[335:288];
                        bf_calc_state_r <= 2'd1;
                    end else begin
                        bf_p4 <= arith_rsp_data[47:0];
                        bf_p5 <= arith_rsp_data[143:96];
                        bf_calc_state_r <= 2'd2;
                    end
                end
                // Response capture into 4-slot ring, per lane ordered ur/vr/tr or ui/vi/ti
                if (l0_rsp_hs)
                begin
                    case (bf_rsp_step0_r)
                    2'd0:
                    begin
                        bf_ur[bf_rsp_bf0_r[1:0]] <= l0_rsp_share48;
                    end
                    2'd1:
                    begin
                        bf_vr[bf_rsp_bf0_r[1:0]] <= l0_rsp_share48;
                    end
                    default:
                    begin
                        bf_tr[bf_rsp_bf0_r[1:0]] <= l0_rsp_data;
                    end
                    endcase
                    if (bf_rsp_step0_r == 2'd2)
                    begin
                        bf_rsp_step0_r <= 2'd0;
                        bf_rsp_bf0_r   <= bf_rsp_bf0_r + 11'd1;
                    end
                    else
                    begin
                        bf_rsp_step0_r <= bf_rsp_step0_r + 2'd1;
                    end
                end
                if (l1_rsp_hs)
                begin
                    case (bf_rsp_step1_r)
                    2'd0:
                    begin
                        bf_ui[bf_rsp_bf1_r[1:0]] <= l1_rsp_share48;
                    end
                    2'd1:
                    begin
                        bf_vi[bf_rsp_bf1_r[1:0]] <= l1_rsp_share48;
                    end
                    default:
                    begin
                        bf_ti[bf_rsp_bf1_r[1:0]] <= l1_rsp_data;
                    end
                    endcase
                    if (bf_rsp_step1_r == 2'd2)
                    begin
                        bf_rsp_step1_r <= 2'd0;
                        bf_rsp_bf1_r   <= bf_rsp_bf1_r + 11'd1;
                    end
                    else
                    begin
                        bf_rsp_step1_r <= bf_rsp_step1_r + 2'd1;
                    end
                end

                if (bf_sel_wr)
                begin
                    if (bf_req_done)
                    begin
                        bf_hold_r    <= 1'b0;
                        bf_hold_wr_r <= 1'b0;
                        bf_mask_r    <= 2'b00;
                        if (wr_step_r == 2'd0) begin
                            wr_step_r <= 2'd1;
                            bf_calc_state_r <= 2'd0;
                        end else
                        begin
                            wr_step_r <= 2'd0;
                            bf_calc_state_r <= 2'd0;
                            if ((wr_bf_r + 11'd1) >= bf_total_r)
                            begin
                                if (stage_len_r == 11'd2)
                                begin
                                    if (inv_r)
                                    begin
                                        inv_scale_r       <= (32'd65536 >> logn_r);
                                        stream_scale_r    <= 1'b1;
                                        stream_src_base_r <= r_base_r;
                                        stream_dst_base_r <= r_base_r;
                                        stream_pairs_r    <= total_r;
                                        rd_pair_r         <= 11'd0;
                                        wr_pair_r         <= 11'd0;
                                        rsp_pair0_r       <= 11'd0;
                                        rsp_pair1_r       <= 11'd0;
                                        st_hold_r         <= 1'b0;
                                        st_hold_wr_r      <= 1'b0;
                                        st_mask_r         <= 2'b00;
                                        st_calc_done_r    <= 1'b0;
                                        fft_mask_r        <= fft_rand_c;
                                        fft_mask48_r      <= fft_rand48_c;
                                        state             <= S_STREAM;
                                    end
                                    else if (bitrev_en_r)
                                    begin
                                        idx_r <= 11'd1;
                                        state <= S_BRV_LOOP;
                                    end
                                    else
                                    begin
                                        state <= S_DONE;
                                    end
                                end
                                else
                                begin
                                    stage_len_r  <= stage_len_r >> 1;
                                    half_r       <= stage_len_r >> 2;
                                    stride_r     <= stride_r << 1;
                                    rd_bf_r      <= 11'd0;
                                    wr_bf_r      <= 11'd0;
                                    rd_step_r    <= 2'd0;
                                    wr_step_r    <= 2'd0;
                                    rd_i_r       <= 11'd0;
                                    rd_j_r       <= 11'd0;
                                    wr_i_r       <= 11'd0;
                                    wr_j_r       <= 11'd0;
                                    bf_rsp_bf0_r <= 11'd0;
                                    bf_rsp_bf1_r <= 11'd0;
                                    bf_rsp_step0_r <= 2'd0;
                                    bf_rsp_step1_r <= 2'd0;
                                    bf_hold_r    <= 1'b0;
                                    bf_hold_wr_r <= 1'b0;
                                    bf_mask_r    <= 2'b00;
                                    bf_calc_state_r <= 2'd0;
                                    fft_mask_r   <= fft_rand_c;
                                    fft_mask48_r <= fft_rand48_c;
                                end
                            end
                            else
                            begin
                                wr_bf_r <= wr_bf_r + 11'd1;
                                if ((wr_j_r + 11'd1) < half_r)
                                begin
                                    wr_j_r <= wr_j_r + 11'd1;
                                end
                                else
                                begin
                                    wr_j_r <= 11'd0;
                                    wr_i_r <= wr_i_r + stage_len_r;
                                end
                            end
                        end
                    end
                    else
                    begin
                        bf_hold_r    <= 1'b1;
                        bf_hold_wr_r <= 1'b1;
                        bf_mask_r    <= bf_mask_next;
                    end
                end
                else if (bf_sel_rd)
                begin
                    if (bf_req_done)
                    begin
                        bf_hold_r    <= 1'b0;
                        bf_hold_wr_r <= 1'b0;
                        bf_mask_r    <= 2'b00;
                        if (rd_step_r == 2'd2)
                        begin
                            rd_step_r <= 2'd0;
                            rd_bf_r   <= rd_bf_r + 11'd1;
                            if ((rd_j_r + 11'd1) < half_r)
                            begin
                                rd_j_r <= rd_j_r + 11'd1;
                            end
                            else
                            begin
                                rd_j_r <= 11'd0;
                                rd_i_r <= rd_i_r + stage_len_r;
                            end
                        end
                        else
                        begin
                            rd_step_r <= rd_step_r + 2'd1;
                        end
                    end
                    else
                    begin
                        bf_hold_r    <= 1'b1;
                        bf_hold_wr_r <= 1'b0;
                        bf_mask_r    <= bf_mask_next;
                    end
                end
            end

            S_BRV_LOOP:
            begin
                if (idx_r >= n_r)
                begin
                    state <= S_DONE;
                end
                else if (idx_r < {1'b0, bitrev_res})
                begin
                    bitrev_j_r  <= {1'b0, bitrev_res};
                    req_step_r  <= 2'd0;
                    req_mask_r  <= 2'b00;
                    recv_cnt0_r <= 2'd0;
                    recv_cnt1_r <= 2'd0;
                    state       <= S_BRV_RD;
                end
                else
                begin
                    idx_r <= idx_r + 11'd1;
                end
            end

            S_BRV_RD:
            begin
                if (pair_req_done)
                begin
                    req_mask_r <= 2'b00;
                    if (req_step_r == 2'd0)
                    begin
                        req_step_r <= 2'd1;
                    end
                    else
                    begin
                        req_step_r  <= 2'd0;
                        recv_cnt0_r <= 2'd0;
                        recv_cnt1_r <= 2'd0;
                        state       <= S_BRV_RSP;
                    end
                end
                else
                begin
                    req_mask_r <= req_mask_next;
                end
            end

            S_BRV_RSP:
            begin
                if (l0_rsp_hs)
                begin
                    if (recv_cnt0_r == 2'd0)
                    begin
                        wb0 <= l0_rsp_data;
                    end
                    else
                    begin
                        wb2 <= l0_rsp_data;
                    end
                    recv_cnt0_r <= recv_cnt0_r + 2'd1;
                end
                if (l1_rsp_hs)
                begin
                    if (recv_cnt1_r == 2'd0)
                    begin
                        wb1 <= l1_rsp_data;
                    end
                    else
                    begin
                        wb3 <= l1_rsp_data;
                    end
                    recv_cnt1_r <= recv_cnt1_r + 2'd1;
                end
                if ((recv0_next == 3'd2) && (recv1_next == 3'd2))
                begin
                    req_step_r <= 2'd0;
                    req_mask_r <= 2'b00;
                    state      <= S_BRV_WR;
                end
            end

            S_BRV_WR:
            begin
                if (pair_req_done)
                begin
                    req_mask_r <= 2'b00;
                    if (req_step_r == 2'd0)
                    begin
                        req_step_r <= 2'd1;
                    end
                    else
                    begin
                        req_step_r <= 2'd0;
                        idx_r      <= idx_r + 11'd1;
                        state      <= S_BRV_LOOP;
                    end
                end
                else
                begin
                    req_mask_r <= req_mask_next;
                end
            end

            S_M_RD:
            begin
                if (pair_req_done)
                begin
                    req_mask_r <= 2'b00;
                    if (((req_step_r == 2'd1) && (!accum_r)) ||
                        (req_step_r == 2'd2))
                    begin
                        req_step_r  <= 2'd0;
                        recv_cnt0_r <= 2'd0;
                        recv_cnt1_r <= 2'd0;
                        state       <= S_M_RSP;
                    end
                    else
                    begin
                        req_step_r <= req_step_r + 2'd1;
                    end
                end
                else
                begin
                    req_mask_r <= req_mask_next;
                end
            end

            S_M_RSP:
            begin
                if (l0_rsp_hs)
                begin
                    case (recv_cnt0_r)
                    2'd0:
                    begin
                        ms_ur_s <= l0_rsp_share48;
                    end
                    2'd1:
                    begin
                        ms_tr_s <= l0_rsp_share48;
                    end
                    default:
                    begin
                        ms_rr_s <= l0_rsp_share48[31:0];
                    end
                    endcase
                    recv_cnt0_r <= recv_cnt0_r + 2'd1;
                end
                if (l1_rsp_hs)
                begin
                    case (recv_cnt1_r)
                    2'd0:
                    begin
                        ms_ui_s <= l1_rsp_share48;
                    end
                    2'd1:
                    begin
                        ms_ti_s <= l1_rsp_share48;
                    end
                    default:
                    begin
                        ms_ri_s <= l1_rsp_share48[31:0];
                    end
                    endcase
                    recv_cnt1_r <= recv_cnt1_r + 2'd1;
                end
                if ((recv0_next == m_target_c) && (recv1_next == m_target_c))
                begin
                    req_mask_r <= 2'b00;
                    ms_calc_phase_r <= 2'd0;
                    state      <= S_M_CALC;
                end
            end

            S_M_CALC:
            begin
                if (arith_req_ready) begin
                    if (ms_calc_phase_r == 2'd0) begin
                        ms_p0 <= arith_rsp_data[47:0];
                        ms_p1 <= arith_rsp_data[143:96];
                        ms_p2 <= arith_rsp_data[239:192];
                        ms_p3 <= arith_rsp_data[335:288];
                        ms_calc_phase_r <= 2'd1;
                    end else begin
                        ms_p4 <= arith_rsp_data[47:0];
                        ms_p5 <= arith_rsp_data[143:96];
                        ms_p6 <= arith_rsp_data[239:192];
                        ms_calc_phase_r <= 2'd0;
                        state <= S_M_WR;
                    end
                end
            end

            S_M_WR:
            begin
                if (pair_req_done)
                begin
                    req_mask_r <= 2'b00;
                    if (idx_r + 11'd1 >= n_r)
                    begin
                        state <= S_DONE;
                    end
                    else
                    begin
                        idx_r      <= idx_r + 11'd1;
                        req_step_r <= 2'd0;
                        state      <= S_M_RD;
                    end
                end
                else
                begin
                    req_mask_r <= req_mask_next;
                end
            end

            S_G_RUN:
            begin
                if (idx_r >= n_r)
                begin
                    state <= S_DONE;
                end
                else if (req_mask_next == g_need_c)
                begin
                    req_mask_r <= 2'b00;
                    if (idx_r + 11'd1 < n_r)
                    begin
                        idx_r  <= idx_r + 11'd2;
                        lfsr_r <= lfsr_nxt2;
                    end
                    else
                    begin
                        idx_r  <= idx_r + 11'd1;
                        lfsr_r <= lfsr_nxt1;
                    end
                end
                else
                begin
                    req_mask_r <= req_mask_next;
                end
            end

            S_N_RD:
            begin
                if (pair_req_done)
                begin
                    req_mask_r  <= 2'b00;
                    recv_cnt0_r <= 2'd0;
                    recv_cnt1_r <= 2'd0;
                    state       <= S_N_RSP;
                end
                else
                begin
                    req_mask_r <= req_mask_next;
                end
            end

            S_N_RSP:
            begin
                if (l0_rsp_hs)
                begin
                    ur <= l0_rsp_data;
                    recv_cnt0_r <= 2'd1;
                end
                if (l1_rsp_hs)
                begin
                    ui <= l1_rsp_data;
                    recv_cnt1_r <= 2'd1;
                end
                if (((recv_cnt0_r != 2'd0) || l0_rsp_hs) &&
                    ((recv_cnt1_r != 2'd0) || l1_rsp_hs))
                begin
                    req_mask_r <= 2'b00;
                    state      <= S_N_ACC;
                end
            end

            S_N_ACC:
            begin
                if (arith_req_ready) begin
                    nacc_r <= nacc_r + arith_rsp_data[63:0] +
                              arith_rsp_data[159:96];
                    if (idx_r + 11'd1 >= n_r)
                    begin
                        state <= S_N_RD_T;
                    end
                    else
                    begin
                        idx_r      <= idx_r + 11'd1;
                        req_mask_r <= 2'b00;
                        state      <= S_N_RD;
                    end
                end
            end

            S_N_RD_T:
            begin
                if (single_req_done)
                begin
                    req_mask_r  <= 2'b00;
                    recv_cnt0_r <= 2'd0;
                    recv_cnt1_r <= 2'd0;
                    state       <= S_N_RSP_T;
                end
                else
                begin
                    req_mask_r <= req_mask_next;
                end
            end

            S_N_RSP_T:
            begin
                if (l0_rsp_hs)
                begin
                    thr_r       <= l0_rsp_data;
                    recv_cnt0_r <= 2'd1;
                    req_mask_r  <= 2'b00;
                    state       <= S_N_WR;
                end
            end

            S_N_WR:
            begin
                if (single_req_done)
                begin
                    req_mask_r <= 2'b00;
                    state      <= S_DONE;
                end
                else
                begin
                    req_mask_r <= req_mask_next;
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

endmodule
