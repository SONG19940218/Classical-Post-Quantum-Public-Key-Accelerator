//==============================================================================
// Copyright K.K.
//
// Module      : pka_pqc_ext_ctrl
// Description : PQC extension controller for GF(2) polynomial arithmetic,
//               binary-field arithmetic, soft-decision RM(1,7) / RS syndrome
//               control, SLH-DSA hash-chain and Merkle scheduling, Falcon RCDT
//               sampling and FFT scheduling, and SQIsign isogeny-map microcode
//               scheduling. All operations reuse the shared scalar memory port.
//
//==============================================================================

module pka_pqc_ext_ctrl #(
    parameter ACC_AW  = 16,
    parameter VEC_LANES = 4
) (
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire                   s_cmd_valid,
    input  wire [5:0]             s_cmd_op,
    input  wire [ACC_AW-1:0]      s_cmd_opa,
    input  wire [ACC_AW-1:0]      s_cmd_opb,
    input  wire [ACC_AW-1:0]      s_cmd_opr,
    input  wire [ACC_AW-1:0]      s_cmd_opext,
    input  wire [11:0]            s_cmd_len,
    input  wire [13:0]            s_cmd_bits,

    output wire                   m_done,
    output wire [1:0]             m_error,

    output wire [VEC_LANES-1:0]   m_vec_req_valid,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [VEC_LANES-1:0]   m_vec_req_ready,
    /* verilator lint_on UNUSEDSIGNAL */
    output wire [VEC_LANES-1:0]   m_vec_we,
    output wire [VEC_LANES*ACC_AW-1:0] m_vec_addr,
    output wire [VEC_LANES*4-1:0] m_vec_be,
    output wire [VEC_LANES*32-1:0] m_vec_wdata,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [VEC_LANES-1:0]   m_vec_rsp_valid,
    /* verilator lint_on UNUSEDSIGNAL */
    output wire [VEC_LANES-1:0]   m_vec_rsp_ready,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [VEC_LANES*32-1:0] m_vec_rsp_rdata
    /* verilator lint_on UNUSEDSIGNAL */
);

    localparam [5:0] OP_GF2    = 6'd58;
    localparam [5:0] OP_BINF   = 6'd59;
    localparam [5:0] OP_DEC    = 6'd60;
    localparam [5:0] OP_HASH   = 6'd61;
    localparam [5:0] OP_FALCON = 6'd62;
    localparam [5:0] OP_SQIS   = 6'd63;

    localparam [7:0] S_IDLE         = 8'd0;
    localparam [7:0] S_REQ          = 8'd1;
    localparam [7:0] S_RSP          = 8'd2;
    localparam [7:0] S_FIN          = 8'd3;

    localparam [7:0] S_XOR_LOOP     = 8'd10;
    localparam [7:0] S_XOR_GOT_A    = 8'd11;
    localparam [7:0] S_XOR_GOT_B    = 8'd12;
    localparam [7:0] S_XOR_NEXT     = 8'd13;

    localparam [7:0] S_CL_ZERO      = 8'd16;
    localparam [7:0] S_CL_ZERO_NEXT = 8'd17;
    localparam [7:0] S_CL_RD_A      = 8'd18;
    localparam [7:0] S_CL_GOT_A     = 8'd19;
    localparam [7:0] S_CL_RD_B      = 8'd20;
    localparam [7:0] S_CL_GOT_B     = 8'd21;
    localparam [7:0] S_CL_RD_LO     = 8'd22;
    localparam [7:0] S_CL_GOT_LO    = 8'd23;
    localparam [7:0] S_CL_WR_LO     = 8'd24;
    localparam [7:0] S_CL_RD_HI     = 8'd25;
    localparam [7:0] S_CL_GOT_HI    = 8'd26;
    localparam [7:0] S_CL_WR_HI     = 8'd27;
    localparam [7:0] S_CL_NEXT_PAIR = 8'd28;

    localparam [7:0] S_PAR_LOOP     = 8'd30;
    localparam [7:0] S_PAR_GOT_A    = 8'd31;
    localparam [7:0] S_PAR_GOT_B    = 8'd32;

    localparam [7:0] S_WT_LOOP      = 8'd34;
    localparam [7:0] S_WT_GOT       = 8'd35;

    localparam [7:0] S_BM_LOOP      = 8'd40;
    localparam [7:0] S_BM_GOT_A     = 8'd41;
    localparam [7:0] S_BM_GOT_B     = 8'd42;
    localparam [7:0] S_BM_WR        = 8'd43;
    localparam [7:0] S_BM_NEXT      = 8'd44;

    localparam [7:0] S_BI_LOOP      = 8'd46;
    localparam [7:0] S_BI_GOT       = 8'd47;
    localparam [7:0] S_BI_ACC       = 8'd48;
    localparam [7:0] S_BI_SQ        = 8'd49;
    localparam [7:0] S_BI_WR        = 8'd50;
    localparam [7:0] S_BI_NEXT      = 8'd51;

    localparam [7:0] S_BX_LOOP      = 8'd53;
    localparam [7:0] S_BX_GOT_A     = 8'd54;
    localparam [7:0] S_BX_GOT_B     = 8'd55;
    localparam [7:0] S_BX_NEXT      = 8'd56;

    localparam [7:0] S_RM_COPY      = 8'd60;
    localparam [7:0] S_RM_COPY_GOT  = 8'd61;
    localparam [7:0] S_RM_COPY_NEXT = 8'd62;
    localparam [7:0] S_RM_FHT_U     = 8'd63;
    localparam [7:0] S_RM_FHT_GOT_U = 8'd64;
    localparam [7:0] S_RM_FHT_V     = 8'd65;
    localparam [7:0] S_RM_FHT_GOT_V = 8'd66;
    localparam [7:0] S_RM_FHT_WR_U  = 8'd67;
    localparam [7:0] S_RM_FHT_WR_V  = 8'd68;
    localparam [7:0] S_RM_FHT_ADV   = 8'd69;
    localparam [7:0] S_RM_SCAN      = 8'd70;
    localparam [7:0] S_RM_SCAN_GOT  = 8'd71;
    localparam [7:0] S_RM_OUT       = 8'd72;
    localparam [7:0] S_RM_OUT_NEXT  = 8'd73;

    localparam [7:0] S_SYN_LOOP     = 8'd76;
    localparam [7:0] S_SYN_GOT      = 8'd77;
    localparam [7:0] S_SYN_MUL1     = 8'd78;
    localparam [7:0] S_SYN_MUL2     = 8'd79;
    localparam [7:0] S_SYN_WR       = 8'd80;
    localparam [7:0] S_SYN_AFTER    = 8'd81;

    localparam [7:0] S_H_CH_WR      = 8'd84;
    localparam [7:0] S_H_CH_NEXT    = 8'd85;
    localparam [7:0] S_H_MK_WR      = 8'd86;
    localparam [7:0] S_H_MK_NEXT    = 8'd87;

    localparam [7:0] S_FA_HDR_GOT   = 8'd90;
    localparam [7:0] S_FA_BEGIN     = 8'd91;
    localparam [7:0] S_FA_GEN       = 8'd92;
    localparam [7:0] S_FA_SCH       = 8'd93;
    localparam [7:0] S_FA_RD_LO_GOT = 8'd94;
    localparam [7:0] S_FA_RD_HI_GOT = 8'd95;
    localparam [7:0] S_FA_FIN_LO    = 8'd96;
    localparam [7:0] S_FA_FIN_GOT   = 8'd97;
    localparam [7:0] S_FA_NEXT      = 8'd98;

    localparam [7:0] S_FS_WR        = 8'd100;
    localparam [7:0] S_FS_NEXT      = 8'd101;

    localparam [7:0] S_SQ_CFG       = 8'd104;
    localparam [7:0] S_SQ_CFG_GOT   = 8'd105;
    localparam [7:0] S_SQ_WR        = 8'd106;
    localparam [7:0] S_SQ_NEXT      = 8'd107;

    localparam integer LP_ITER_32 = 32;
    localparam integer LP_ITER_10 = 10;
    integer ci;
    integer si;

    wire rst_s;
    reg  [2:0] rst_sync_r;
    assign rst_s = ~rst_sync_r[2];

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

    reg  [7:0] state;
    reg  [7:0] mem_ret_r;
    reg        mem_we_r;
    reg [ACC_AW-1:0] mem_addr_r;
    reg  [31:0] mem_wdata_r;
    reg  [31:0] rd_data_r;
    reg         done_r;
    reg  [1:0]  error_r;

    reg [ACC_AW-1:0] opa_r, opb_r, opr_r;
    reg  [11:0] len_r;
    reg  [9:0]  bits_r;
    reg  [11:0] idx_r;
    reg  [12:0] idx2_r;
    reg  [31:0] a_r;
    reg  [31:0] u_r;
    reg  [31:0] sum_r;
    reg  [31:0] dif_r;
    reg  [63:0] prod_r;
    reg  [31:0] tmp_r;
    reg         par_r;
    reg  [31:0] count_r;
    reg  [10:0] i_r;
    reg  [10:0] j_r;
    reg  [10:0] len_w_r;

    reg  [15:0] gf_x_r;
    reg  [15:0] gf_y_r;
    reg  [15:0] gf_acc_r;
    reg  [15:0] gf_exp_r;
    reg  [5:0]  gf_m_r;
    reg  [15:0] gf_low_r;
    reg  [4:0]  gf_iter_r;
    wire [15:0] gf_prod_c;
    reg  [15:0] gf_mask_c;
    reg  [15:0] gf_exp_init_c;

    wire [63:0] clmul_c;
    reg  [5:0]  popcnt_c;

    reg  [31:0] best_abs_r;
    reg  [31:0] best_sgn_r;
    reg  [6:0]  best_idx_r;
    reg         best_v_r;
    reg  [3:0]  stage_r;
    reg  [7:0]  stride_r;
    reg  [7:0]  base_r;
    reg  [7:0]  jj_r;
    reg  [2:0]  widx_r;
    reg  [7:0]  scan_r;
    reg  [31:0] abs_c;
    reg  [31:0] rm_word_c;

    reg  [7:0]  nsym_r;
    reg  [7:0]  syn_j_r;
    reg  [7:0]  cbyte_r;
    reg  [7:0]  p_r;
    reg  [7:0]  powj_r;
    reg  [7:0]  syn_acc_r;
    reg  [7:0]  syn_term_r;
    wire [7:0]  rs_mul_c;
    reg  [7:0]  rs_low_r;
    reg  [7:0]  xt8_c;

    reg  [7:0]  height_r;
    reg  [7:0]  level_r;
    reg  [15:0] num_nodes_r;
    reg  [15:0] out_base_r;
    reg  [15:0] child_pair_r;
    reg  [15:0] out_node_r;
    reg  [15:0] desc_addr_r;
    reg  [15:0] cur_in_r;
    reg  [15:0] cur_out_r;
    reg  [15:0] stride16_r;
    reg  [31:0] sched_word_c;
    reg  [31:0] fft_word_c;

    reg  [63:0] lfsr_r;
    reg  [63:0] rnd_r;
    reg  [7:0]  table_len_r;
    reg  [8:0]  lo_r;
    reg  [8:0]  hi_r;
    reg  [8:0]  mid_r;
    reg  [31:0] thr_lo_r;
    reg  [7:0]  retry_r;
    reg  [11:0] samp_idx_r;
    reg  [63:0] lfsr_next_c;
    reg  [7:0]  logn_r;

    reg [15:0]  cfg_r [0:9];
    reg  [3:0]  cfg_idx_r;
    reg  [15:0] sq_round_r;
    reg  [15:0] sq_idx_r;
    reg  [15:0] sq_pt_r;
    reg  [15:0] sq_pt_stride_r;
    reg  [15:0] sq_curve_stride_r;
    reg  [15:0] sq_kern_stride_r;
    reg  [15:0] sq_points_r;
    reg  [15:0] sq_rounds_r;
    reg  [15:0] sq_cur_curve_r;
    reg  [15:0] sq_cur_kern_r;
    reg  [15:0] sq_cur_pt_r;
    reg  [31:0] sq_word_c;
    wire [63:0] seed_cmd_w;

    wire [16:0] mem_words_w;
    wire [16:0] end_a_w;
    wire [16:0] end_b_w;
    wire [16:0] end_r_w;
    wire [16:0] end_r2_w;
    wire [16:0] span_w;
    wire [16:0] leaf_span_w;
    wire [16:0] fal_span_w;
    wire [12:0] leaf_test_w;
    wire        req_ready_w;
    wire        rsp_valid_w;
    wire [31:0] rsp_data_w;
    reg         gf_mul_mode_c;
    reg  [31:0] gf_mul_a_c;
    reg  [31:0] gf_mul_b_c;
    reg  [5:0]  gf_mul_m_c;
    reg  [15:0] gf_mul_poly_c;
    wire [63:0] gf_mul_prod_c;

    assign mem_words_w = (17'd1 << ACC_AW);
    assign end_a_w = {5'b0, s_cmd_opa} + {5'b0, s_cmd_len};
    assign end_b_w = {5'b0, s_cmd_opb} + {5'b0, s_cmd_len};
    assign end_r_w = {5'b0, s_cmd_opr} + {5'b0, s_cmd_len};
    assign end_r2_w = {5'b0, s_cmd_opr} + {4'b0, s_cmd_len, 1'b0};
    assign span_w = {5'b0, s_cmd_opa} + {3'b0, s_cmd_len, 2'b0} + {4'b0, s_cmd_len, 1'b0};
    assign leaf_span_w = {5'b0, s_cmd_opa} + {3'b0, (s_cmd_len - 12'd1), 2'b0} +
                         {4'b0, (s_cmd_len - 12'd1), 1'b0};
    assign leaf_test_w = 13'h0001 << s_cmd_bits[11:4];
    assign fal_span_w = {5'b0, s_cmd_opa} + ((s_cmd_len == 12'd1024) ? 17'd60 : 17'd54);

    assign req_ready_w = m_vec_req_ready[0];
    assign rsp_valid_w = m_vec_rsp_valid[0];
    assign rsp_data_w  = m_vec_rsp_rdata[31:0];

    assign m_done = done_r;
    assign m_error = error_r;

    assign m_vec_req_valid = {3'b000, (state == S_REQ)};
    assign m_vec_we        = {3'b000, ((state == S_REQ) ? mem_we_r : 1'b0)};
    assign m_vec_addr      = {{(3*ACC_AW){1'b0}}, mem_addr_r};
    assign m_vec_be        = {12'h0, 4'hF};
    assign m_vec_wdata     = {96'h0, mem_wdata_r};
    assign m_vec_rsp_ready = {3'b000, (state == S_RSP)};

    // Shared GF(2) multiplier operand selection. The single pka_gf_mul
    // instance serves CLMUL32, GF(2^m) vector multiply/inverse and RS GF(2^8).
    always @(*)
    begin
        gf_mul_mode_c = 1'b0;
        gf_mul_a_c    = a_r;
        gf_mul_b_c    = rd_data_r;
        gf_mul_m_c    = gf_m_r;
        gf_mul_poly_c = gf_low_r;
        case (state)
        S_BM_WR:
        begin
            gf_mul_mode_c = 1'b1;
            gf_mul_a_c    = {16'd0, gf_x_r};
            gf_mul_b_c    = {16'd0, gf_y_r};
        end
        S_BI_ACC:
        begin
            gf_mul_mode_c = 1'b1;
            gf_mul_a_c    = {16'd0, gf_acc_r};
            gf_mul_b_c    = {16'd0, gf_x_r};
        end
        S_BI_SQ:
        begin
            gf_mul_mode_c = 1'b1;
            gf_mul_a_c    = {16'd0, gf_x_r};
            gf_mul_b_c    = {16'd0, gf_x_r};
        end
        S_SYN_MUL1:
        begin
            gf_mul_mode_c = 1'b1;
            gf_mul_a_c    = {24'd0, cbyte_r};
            gf_mul_b_c    = {24'd0, p_r};
            gf_mul_m_c    = 6'd8;
            gf_mul_poly_c = {8'd0, rs_low_r};
        end
        S_SYN_MUL2:
        begin
            gf_mul_mode_c = 1'b1;
            gf_mul_a_c    = {24'd0, p_r};
            gf_mul_b_c    = {24'd0, powj_r};
            gf_mul_m_c    = 6'd8;
            gf_mul_poly_c = {8'd0, rs_low_r};
        end
        default:
        begin
            gf_mul_mode_c = 1'b0;
            gf_mul_a_c    = a_r;
            gf_mul_b_c    = rd_data_r;
            gf_mul_m_c    = gf_m_r;
            gf_mul_poly_c = gf_low_r;
        end
        endcase
    end

    pka_gf_mul u_gf_mul (
        .gf_mode (gf_mul_mode_c),
        .a       (gf_mul_a_c),
        .b       (gf_mul_b_c),
        .m       (gf_mul_m_c),
        .poly    (gf_mul_poly_c),
        .product (gf_mul_prod_c)
    );

    assign clmul_c  = gf_mul_prod_c;
    assign gf_prod_c = gf_mul_prod_c[15:0];
    assign rs_mul_c = gf_mul_prod_c[7:0];

    // Population count for weight/parity helpers.
    always @(*)
    begin
        popcnt_c = 6'd0;
        for (si = 0; si < LP_ITER_32; si = si + 1)
        begin
            popcnt_c = popcnt_c + {5'b0, rd_data_r[si]};
        end
    end

    // GF(2^m) field mask (m in 1..16).
    always @(*)
    begin
        gf_mask_c = 16'hFFFF >> (6'd16 - gf_m_r);
    end

    // RS alpha^8 step.
    always @(*)
    begin
        xt8_c = powj_r[7] ? ({powj_r[6:0], 1'b0} ^ rs_low_r) : {powj_r[6:0], 1'b0};
    end

    // Absolute value for RM scan.
    always @(*)
    begin
        if (rd_data_r[31])
        begin
            abs_c = (~rd_data_r) + 32'd1;
        end
        else
        begin
            abs_c = rd_data_r;
        end
    end

    // RM summary word selector.
    always @(*)
    begin
        case (widx_r)
        3'd0:
        begin
            rm_word_c = {24'h0, best_idx_r[6:0], best_sgn_r[31]};
        end
        3'd1:
        begin
            rm_word_c = {25'h0, best_idx_r[6:0]};
        end
        3'd2:
        begin
            rm_word_c = best_sgn_r;
        end
        default:
        begin
            rm_word_c = best_abs_r;
        end
        endcase
    end

    // Descriptor word selector for hash scheduler.
    always @(*)
    begin
        case (widx_r)
        3'd0:
        begin
            sched_word_c = (bits_r[3:0] == 4'd0) ? 32'h0000_0001 : 32'h0000_0002;
        end
        3'd1:
        begin
            if ((bits_r[3:0] == 4'd0))
            begin
                sched_word_c = {20'h0, idx_r};
            end
            else
            begin
                sched_word_c = {8'h0, level_r, 4'h0, idx_r[11:0]};
            end
        end
        3'd2:
        begin
            if ((bits_r[3:0] == 4'd0))
            begin
                sched_word_c = {16'h0, cur_in_r};
            end
            else
            begin
                sched_word_c = {16'h0, child_pair_r};
            end
        end
        3'd3:
        begin
            if ((bits_r[3:0] == 4'd0))
            begin
                sched_word_c = 32'h0;
            end
            else
            begin
                sched_word_c = {16'h0, child_pair_r + stride16_r};
            end
        end
        3'd4:
        begin
            if ((bits_r[3:0] == 4'd0))
            begin
                sched_word_c = {16'h0, cur_out_r};
            end
            else
            begin
                sched_word_c = {16'h0, out_node_r};
            end
        end
        default:
        begin
            sched_word_c = 32'h0;
        end
        endcase
    end

    // Falcon FFT stage descriptor word selector.
    always @(*)
    begin
        case (widx_r)
        3'd0:
        begin
            fft_word_c = 32'h0000_0003;
        end
        3'd1:
        begin
            fft_word_c = {20'h0, logn_r[3:0], 4'h0, stage_r[3:0]};
        end
        3'd2:
        begin
            fft_word_c = {16'h0, opb_r};
        end
        3'd3:
        begin
            fft_word_c = {16'h0, stride16_r};
        end
        3'd4:
        begin
            fft_word_c = {20'h0, len_r};
        end
        default:
        begin
            fft_word_c = 32'h0;
        end
        endcase
    end

    // SQIsign isogeny microcode descriptor word selector.
    always @(*)
    begin
        case (widx_r)
        3'd0:
        begin
            sq_word_c = 32'h0000_0004;
        end
        3'd1:
        begin
            sq_word_c = {sq_round_r, sq_idx_r};
        end
        3'd2:
        begin
            sq_word_c = {16'h0, sq_cur_curve_r};
        end
        3'd3:
        begin
            sq_word_c = {16'h0, sq_cur_kern_r};
        end
        3'd4:
        begin
            sq_word_c = {16'h0, sq_cur_pt_r};
        end
        3'd5:
        begin
            sq_word_c = {16'h0, sq_cur_pt_r};
        end
        3'd6:
        begin
            sq_word_c = {16'h0, cfg_r[3]};
        end
        default:
        begin
            sq_word_c = 32'h0;
        end
        endcase
    end

    // Falcon sampler seeds and LFSR feedback.
    assign seed_cmd_w = {16'hFACC, s_cmd_bits, 2'b11, 16'h2468, s_cmd_opext[15:0]};
    always @(*)
    begin
        lfsr_next_c = {lfsr_r[62:0], lfsr_r[63] ^ lfsr_r[62] ^ lfsr_r[60] ^ lfsr_r[59]};
        if (bits_r[9:4] == 6'd16)
        begin
            gf_exp_init_c = 16'hFFFE;
        end
        else
        begin
            gf_exp_init_c = (16'h0001 << bits_r[9:4]) - 16'd2;
        end
    end

    always @(posedge clk or posedge rst_s)
    begin
        if (rst_s)
        begin
            state        <= S_IDLE;
            mem_ret_r    <= S_IDLE;
            mem_we_r     <= 1'b0;
            mem_addr_r   <= {ACC_AW{1'b0}};
            mem_wdata_r  <= 32'h0;
            rd_data_r    <= 32'h0;
            done_r       <= 1'b0;
            error_r      <= 2'b00;
            opa_r        <= {ACC_AW{1'b0}};
            opb_r        <= {ACC_AW{1'b0}};
            opr_r        <= {ACC_AW{1'b0}};
            len_r        <= 12'd0;
            bits_r       <= 10'd0;
            idx_r        <= 12'd0;
            idx2_r       <= 13'd0;
            a_r          <= 32'h0;
            u_r          <= 32'h0;
            sum_r        <= 32'h0;
            dif_r        <= 32'h0;
            prod_r       <= 64'h0;
            tmp_r        <= 32'h0;
            par_r        <= 1'b0;
            count_r      <= 32'h0;
            i_r          <= 12'd0;
            j_r          <= 12'd0;
            len_w_r      <= 12'd0;
            gf_x_r       <= 16'h0;
            gf_y_r       <= 16'h0;
            gf_acc_r     <= 16'h0;
            gf_exp_r     <= 16'h0;
            gf_m_r       <= 6'd8;
            gf_low_r     <= 16'h0;
            gf_iter_r    <= 5'd0;
            best_abs_r   <= 32'h0;
            best_sgn_r   <= 32'h0;
            best_idx_r   <= 7'd0;
            best_v_r     <= 1'b0;
            stage_r      <= 4'd0;
            stride_r     <= 8'd1;
            base_r       <= 8'd0;
            jj_r         <= 8'd0;
            widx_r       <= 3'd0;
            scan_r       <= 8'd0;
            nsym_r       <= 8'd0;
            syn_j_r      <= 8'd1;
            cbyte_r      <= 8'h0;
            p_r          <= 8'h1;
            powj_r       <= 8'h2;
            syn_acc_r    <= 8'h0;
            syn_term_r   <= 8'h0;
            rs_low_r     <= 8'h1D;
            height_r     <= 8'd0;
            level_r      <= 8'd1;
            num_nodes_r  <= 16'd0;
            out_base_r   <= 16'd0;
            child_pair_r <= 16'd0;
            out_node_r   <= 16'd0;
            desc_addr_r  <= 16'd0;
            cur_in_r     <= 16'd0;
            cur_out_r    <= 16'd0;
            stride16_r   <= 16'd0;
            lfsr_r       <= 64'h9E37_79B9_7F4A_7C15;
            rnd_r        <= 64'h0;
            thr_lo_r     <= 32'h0;
                table_len_r  <= 8'd0;
            lo_r         <= 9'd0;
            hi_r         <= 9'd0;
            mid_r        <= 9'd0;
            retry_r      <= 8'd0;
            samp_idx_r   <= 12'd0;
            logn_r       <= 8'd9;
            cfg_idx_r    <= 4'd0;
            sq_round_r   <= 16'd0;
            sq_idx_r     <= 16'd0;
            sq_pt_r      <= 16'd0;
            sq_pt_stride_r <= 16'd0;
            sq_curve_stride_r <= 16'd0;
            sq_kern_stride_r <= 16'd0;
            sq_points_r  <= 16'd0;
            sq_rounds_r  <= 16'd0;
            sq_cur_curve_r <= 16'd0;
            sq_cur_kern_r <= 16'd0;
            sq_cur_pt_r  <= 16'd0;
            for (ci = 0; ci < LP_ITER_10; ci = ci + 1)
            begin
                cfg_r[ci] <= 16'h0;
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
                    opa_r    <= s_cmd_opa;
                    opb_r    <= s_cmd_opb;
                    opr_r    <= s_cmd_opr;
                    len_r    <= s_cmd_len;
                    bits_r   <= s_cmd_bits[9:0];
                    error_r  <= 2'b00;
                    idx_r    <= 12'd0;
                    i_r      <= 12'd0;
                    j_r      <= 12'd0;
                    widx_r   <= 3'd0;

                    if (s_cmd_op == OP_GF2)
                    begin
                        case (s_cmd_bits[3:0])
                        4'd0:
                        begin
                            if ((s_cmd_len == 12'd0) ||
                                (end_a_w > mem_words_w) || (end_b_w > mem_words_w) ||
                                (end_r_w > mem_words_w))
                            begin
                                error_r <= 2'b11;
                                state   <= S_FIN;
                            end
                            else
                            begin
                                state <= S_XOR_LOOP;
                            end
                        end
                        4'd1:
                        begin
                            len_w_r <= s_cmd_len[11:0];
                            idx2_r   <= 13'd0;
                            if ((s_cmd_len == 12'd0) ||
                                (end_a_w > mem_words_w) || (end_b_w > mem_words_w) ||
                                (end_r2_w > mem_words_w))
                            begin
                                error_r <= 2'b11;
                                state   <= S_FIN;
                            end
                            else
                            begin
                                state <= S_CL_ZERO;
                            end
                        end
                        4'd2:
                        begin
                            if ((s_cmd_len == 12'd0) || (end_a_w > mem_words_w) ||
                                (end_b_w > mem_words_w) ||
                                (({5'b0, s_cmd_opr} + 17'd1) > mem_words_w))
                            begin
                                error_r <= 2'b11;
                                state   <= S_FIN;
                            end
                            else
                            begin
                                par_r <= 1'b0;
                                state <= S_PAR_LOOP;
                            end
                        end
                        4'd3:
                        begin
                            if ((s_cmd_len == 12'd0) || (end_a_w > mem_words_w) ||
                                (({5'b0, s_cmd_opr} + 17'd1) > mem_words_w))
                            begin
                                error_r <= 2'b11;
                                state   <= S_FIN;
                            end
                            else
                            begin
                                count_r <= 32'h0;
                                state   <= S_WT_LOOP;
                            end
                        end
                        default:
                        begin
                            error_r <= 2'b01;
                            state   <= S_FIN;
                        end
                        endcase
                    end
                    else if (s_cmd_op == OP_BINF)
                    begin
                        gf_m_r   <= s_cmd_bits[9:4];
                        gf_low_r <= s_cmd_opext[15:0];
                        if ((s_cmd_bits[9:4] == 6'd0) || (s_cmd_bits[9:4] > 6'd16) ||
                            (s_cmd_bits[3:0] > 4'd2))
                        begin
                            error_r <= 2'b01;
                            state   <= S_FIN;
                        end
                        else if ((s_cmd_len == 12'd0) || (end_a_w > mem_words_w) ||
                                 (end_b_w > mem_words_w) || (end_r_w > mem_words_w))
                        begin
                            error_r <= 2'b11;
                            state   <= S_FIN;
                        end
                        else if (s_cmd_bits[3:0] == 4'd0)
                        begin
                            state <= S_BM_LOOP;
                        end
                        else if (s_cmd_bits[3:0] == 4'd1)
                        begin
                            state <= S_BI_LOOP;
                        end
                        else
                        begin
                            state <= S_BX_LOOP;
                        end
                    end
                    else if (s_cmd_op == OP_DEC)
                    begin
                        if (s_cmd_bits[3:0] == 4'd0)
                        begin
                            if ((({5'b0, s_cmd_opa} + 17'd128) > mem_words_w) ||
                                (({5'b0, s_cmd_opb} + 17'd128) > mem_words_w) ||
                                (({5'b0, s_cmd_opr} + 17'd4) > mem_words_w))
                            begin
                                error_r <= 2'b11;
                                state   <= S_FIN;
                            end
                            else
                            begin
                                state <= S_RM_COPY;
                            end
                        end
                        else if (s_cmd_bits[3:0] == 4'd1)
                        begin
                            nsym_r <= s_cmd_bits[11:4];
                            gf_m_r <= 6'd8;
                            if (s_cmd_opext[7:0] == 8'h00)
                            begin
                                rs_low_r <= 8'h1D;
                            end
                            else
                            begin
                                rs_low_r <= s_cmd_opext[7:0];
                            end
                            gf_low_r <= {8'h0, ((s_cmd_opext[7:0] == 8'h00) ? 8'h1D : s_cmd_opext[7:0])};
                            if ((s_cmd_len == 12'd0) || (s_cmd_bits[11:4] == 8'd0) ||
                                (end_a_w > mem_words_w) ||
                                (({5'b0, s_cmd_opb} + {9'b0, s_cmd_bits[11:4]}) > mem_words_w))
                            begin
                                error_r <= 2'b11;
                                state   <= S_FIN;
                            end
                            else
                            begin
                                syn_j_r   <= 8'd1;
                                syn_acc_r <= 8'h00;
                                p_r       <= 8'h01;
                                powj_r    <= 8'h02;
                                state     <= S_SYN_LOOP;
                            end
                        end
                        else
                        begin
                            error_r <= 2'b01;
                            state   <= S_FIN;
                        end
                    end
                    else if (s_cmd_op == OP_HASH)
                    begin
                        stride16_r <= {8'h0, s_cmd_opext[7:0]};
                        if (s_cmd_bits[3:0] == 4'd0)
                        begin
                            if ((s_cmd_len == 12'd0) || (s_cmd_opext[7:0] == 8'd0) ||
                                (span_w > mem_words_w))
                            begin
                                error_r <= 2'b11;
                                state   <= S_FIN;
                            end
                            else
                            begin
                                cur_in_r    <= s_cmd_opb;
                                cur_out_r   <= s_cmd_opr;
                                desc_addr_r <= s_cmd_opa;
                                idx_r       <= 12'd0;
                                widx_r      <= 3'd0;
                                state       <= S_H_CH_WR;
                            end
                        end
                        else if (s_cmd_bits[3:0] == 4'd1)
                        begin
                            height_r <= s_cmd_bits[11:4];
                            if ((s_cmd_bits[11:4] == 8'd0) || (s_cmd_bits[11:4] > 8'd12) ||
                                (s_cmd_len == 12'd0) || (s_cmd_opext[7:0] == 8'd0) ||
                                ({3'b0, s_cmd_len} != leaf_test_w) || (leaf_span_w > mem_words_w))
                            begin
                                error_r <= 2'b11;
                                state   <= S_FIN;
                            end
                            else
                            begin
                                level_r      <= 8'd1;
                                num_nodes_r  <= {4'b0, s_cmd_len} >> 1;
                                child_pair_r <= s_cmd_opb;
                                out_node_r   <= s_cmd_opr;
                                out_base_r   <= s_cmd_opr;
                                desc_addr_r  <= s_cmd_opa;
                                idx_r        <= 12'd0;
                                widx_r       <= 3'd0;
                                state        <= S_H_MK_WR;
                            end
                        end
                        else
                        begin
                            error_r <= 2'b01;
                            state   <= S_FIN;
                        end
                    end
                    else if (s_cmd_op == OP_FALCON)
                    begin
                        if (s_cmd_bits[3:0] == 4'd0)
                        begin
                            if ((s_cmd_len == 12'd0) || (end_b_w > mem_words_w) ||
                                (({5'b0, s_cmd_opa} + 17'd1) > mem_words_w))
                            begin
                                error_r <= 2'b11;
                                state   <= S_FIN;
                            end
                            else
                            begin
                                lfsr_r <= (seed_cmd_w == 64'h0) ? 64'h9E37_79B9_7F4A_7C15 : seed_cmd_w;
                                state  <= S_FA_HDR_GOT;
                                mem_addr_r <= s_cmd_opa;
                                mem_we_r   <= 1'b0;
                                mem_ret_r  <= S_FA_HDR_GOT;
                                state      <= S_REQ;
                            end
                        end
                        else if (s_cmd_bits[3:0] == 4'd1)
                        begin
                            if ((s_cmd_len == 12'd512) || (s_cmd_len == 12'd1024))
                            begin
                                if (s_cmd_len == 12'd512)
                                begin
                                    logn_r <= 8'd9;
                                end
                                else
                                begin
                                    logn_r <= 8'd10;
                                end
                                if (fal_span_w > mem_words_w)
                                begin
                                    error_r <= 2'b11;
                                    state   <= S_FIN;
                                end
                                else
                                begin
                                    stage_r    <= 4'd0;
                                    stride16_r <= 16'd1;
                                    desc_addr_r <= s_cmd_opa;
                                    widx_r     <= 3'd0;
                                    state      <= S_FS_WR;
                                end
                            end
                            else
                            begin
                                error_r <= 2'b11;
                                state   <= S_FIN;
                            end
                        end
                        else
                        begin
                            error_r <= 2'b01;
                            state   <= S_FIN;
                        end
                    end
                    else if (s_cmd_op == OP_SQIS)
                    begin
                        if (s_cmd_bits[3:0] != 4'd0)
                        begin
                            error_r <= 2'b01;
                            state   <= S_FIN;
                        end
                        else if (({5'b0, s_cmd_opa} + 17'd10) > mem_words_w)
                        begin
                            error_r <= 2'b11;
                            state   <= S_FIN;
                        end
                        else
                        begin
                            cfg_idx_r <= 4'd0;
                            state     <= S_SQ_CFG;
                        end
                    end
                    else
                    begin
                        error_r <= 2'b01;
                        state   <= S_FIN;
                    end
                end
            end

            S_REQ:
            begin
                if (req_ready_w)
                begin
                    if (mem_we_r)
                    begin
                        state <= mem_ret_r;
                    end
                    else
                    begin
                        state <= S_RSP;
                    end
                end
            end

            S_RSP:
            begin
                if (rsp_valid_w)
                begin
                    rd_data_r <= rsp_data_w;
                    state     <= mem_ret_r;
                end
            end

            S_FIN:
            begin
                done_r <= 1'b1;
                state  <= S_IDLE;
            end

            // GF(2) XOR
            S_XOR_LOOP:
            begin
                mem_addr_r <= opa_r + idx_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_XOR_GOT_A;
                state      <= S_REQ;
            end
            S_XOR_GOT_A:
            begin
                a_r        <= rd_data_r;
                mem_addr_r <= opb_r + idx_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_XOR_GOT_B;
                state      <= S_REQ;
            end
            S_XOR_GOT_B:
            begin
                mem_addr_r  <= opr_r + idx_r;
                mem_wdata_r <= a_r ^ rd_data_r;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_XOR_NEXT;
                state       <= S_REQ;
            end
            S_XOR_NEXT:
            begin
                if ((idx_r + 12'd1) >= len_r)
                begin
                    state <= S_FIN;
                end
                else
                begin
                    idx_r <= idx_r + 12'd1;
                    state <= S_XOR_LOOP;
                end
            end

            // GF(2) carryless polynomial multiply (zero output then accumulate)
            S_CL_ZERO:
            begin
                if (idx2_r < {len_r, 1'b0})
                begin
                    mem_addr_r  <= opr_r + {3'b0, idx2_r};
                    mem_wdata_r <= 32'h0;
                    mem_we_r    <= 1'b1;
                    mem_ret_r   <= S_CL_ZERO_NEXT;
                    state       <= S_REQ;
                end
                else
                begin
                    i_r   <= 12'd0;
                    j_r   <= 12'd0;
                    state <= S_CL_RD_A;
                end
            end
            S_CL_ZERO_NEXT:
            begin
                idx2_r <= idx2_r + 13'd1;
                state  <= S_CL_ZERO;
            end
            S_CL_RD_A:
            begin
                mem_addr_r <= opa_r + i_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_CL_GOT_A;
                state      <= S_REQ;
            end
            S_CL_GOT_A:
            begin
                a_r   <= rd_data_r;
                state <= S_CL_RD_B;
            end
            S_CL_RD_B:
            begin
                mem_addr_r <= opb_r + j_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_CL_GOT_B;
                state      <= S_REQ;
            end
            S_CL_GOT_B:
            begin
                prod_r <= clmul_c;
                state  <= S_CL_RD_LO;
            end
            S_CL_RD_LO:
            begin
                mem_addr_r <= opr_r + i_r + j_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_CL_GOT_LO;
                state      <= S_REQ;
            end
            S_CL_GOT_LO:
            begin
                tmp_r <= rd_data_r ^ prod_r[31:0];
                state <= S_CL_WR_LO;
            end
            S_CL_WR_LO:
            begin
                mem_addr_r  <= opr_r + i_r + j_r;
                mem_wdata_r <= tmp_r;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_CL_RD_HI;
                state       <= S_REQ;
            end
            S_CL_RD_HI:
            begin
                mem_addr_r <= opr_r + i_r + j_r + 12'd1;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_CL_GOT_HI;
                state      <= S_REQ;
            end
            S_CL_GOT_HI:
            begin
                tmp_r <= rd_data_r ^ prod_r[63:32];
                state <= S_CL_WR_HI;
            end
            S_CL_WR_HI:
            begin
                mem_addr_r  <= opr_r + i_r + j_r + 11'd1;
                mem_wdata_r <= tmp_r;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_CL_NEXT_PAIR;
                state       <= S_REQ;
            end
            S_CL_NEXT_PAIR:
            begin
                if ((j_r + 12'd1) >= len_w_r)
                begin
                    j_r <= 12'd0;
                    if ((i_r + 12'd1) >= len_w_r)
                    begin
                        state <= S_FIN;
                    end
                    else
                    begin
                        i_r   <= i_r + 12'd1;
                        state <= S_CL_RD_A;
                    end
                end
                else
                begin
                    j_r   <= j_r + 12'd1;
                    state <= S_CL_RD_B;
                end
            end

            // GF(2) dot-parity
            S_PAR_LOOP:
            begin
                if (idx_r < len_r)
                begin
                    mem_addr_r <= opa_r + idx_r;
                    mem_we_r   <= 1'b0;
                    mem_ret_r  <= S_PAR_GOT_A;
                    state      <= S_REQ;
                end
                else
                begin
                    mem_addr_r  <= opr_r;
                    mem_wdata_r <= {31'h0, par_r};
                    mem_we_r    <= 1'b1;
                    mem_ret_r   <= S_FIN;
                    state       <= S_REQ;
                end
            end
            S_PAR_GOT_A:
            begin
                a_r        <= rd_data_r;
                mem_addr_r <= opb_r + idx_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_PAR_GOT_B;
                state      <= S_REQ;
            end
            S_PAR_GOT_B:
            begin
                par_r <= par_r ^ (^ (a_r & rd_data_r));
                idx_r <= idx_r + 12'd1;
                state <= S_PAR_LOOP;
            end

            // GF(2) weight
            S_WT_LOOP:
            begin
                if (idx_r < len_r)
                begin
                    mem_addr_r <= opa_r + idx_r;
                    mem_we_r   <= 1'b0;
                    mem_ret_r  <= S_WT_GOT;
                    state      <= S_REQ;
                end
                else
                begin
                    tmp_r       <= count_r;
                    mem_addr_r  <= opr_r;
                    mem_wdata_r <= count_r;
                    mem_we_r    <= 1'b1;
                    mem_ret_r   <= S_FIN;
                    state       <= S_REQ;
                end
            end
            S_WT_GOT:
            begin
                count_r <= count_r + {26'h0, popcnt_c};
                idx_r   <= idx_r + 12'd1;
                state   <= S_WT_LOOP;
            end

            // GF(2^m) multiply vector
            S_BM_LOOP:
            begin
                if (idx_r < len_r)
                begin
                    mem_addr_r <= opa_r + idx_r;
                    mem_we_r   <= 1'b0;
                    mem_ret_r  <= S_BM_GOT_A;
                    state      <= S_REQ;
                end
                else
                begin
                    state <= S_FIN;
                end
            end
            S_BM_GOT_A:
            begin
                gf_x_r     <= rd_data_r[15:0];
                mem_addr_r <= opb_r + idx_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_BM_GOT_B;
                state      <= S_REQ;
            end
            S_BM_GOT_B:
            begin
                gf_y_r <= rd_data_r[15:0];
                state  <= S_BM_WR;
            end
            S_BM_WR:
            begin
                mem_addr_r  <= opr_r + idx_r;
                mem_wdata_r <= {16'h0, gf_prod_c};
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_BM_NEXT;
                state       <= S_REQ;
            end
            S_BM_NEXT:
            begin
                idx_r <= idx_r + 12'd1;
                state <= S_BM_LOOP;
            end

            // GF(2^m) inverse vector
            S_BI_LOOP:
            begin
                if (idx_r < len_r)
                begin
                    mem_addr_r <= opa_r + idx_r;
                    mem_we_r   <= 1'b0;
                    mem_ret_r  <= S_BI_GOT;
                    state      <= S_REQ;
                end
                else
                begin
                    state <= S_FIN;
                end
            end
            S_BI_GOT:
            begin
                if ((rd_data_r[15:0] & gf_mask_c) == 16'h0)
                begin
                    gf_acc_r <= 16'h0;
                    state    <= S_BI_WR;
                end
                else
                begin
                    gf_x_r    <= rd_data_r[15:0] & gf_mask_c;
                    gf_acc_r  <= 16'h0001;
                    gf_exp_r  <= gf_exp_init_c;
                    gf_iter_r <= 5'd0;
                    state     <= S_BI_ACC;
                end
            end
            S_BI_ACC:
            begin
                if (gf_exp_r[0])
                begin
                    gf_acc_r <= gf_prod_c;
                end
                state <= S_BI_SQ;
            end
            S_BI_SQ:
            begin
                gf_x_r   <= gf_prod_c;
                gf_exp_r <= gf_exp_r >> 1;
                if (gf_iter_r == 5'd15)
                begin
                    state <= S_BI_WR;
                end
                else
                begin
                    gf_iter_r <= gf_iter_r + 5'd1;
                    state     <= S_BI_ACC;
                end
            end
            S_BI_WR:
            begin
                mem_addr_r  <= opr_r + idx_r;
                mem_wdata_r <= {16'h0, gf_acc_r};
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_BI_NEXT;
                state       <= S_REQ;
            end
            S_BI_NEXT:
            begin
                idx_r <= idx_r + 12'd1;
                state <= S_BI_LOOP;
            end

            // GF(2^m) masked XOR vector
            S_BX_LOOP:
            begin
                if (idx_r < len_r)
                begin
                    mem_addr_r <= opa_r + idx_r;
                    mem_we_r   <= 1'b0;
                    mem_ret_r  <= S_BX_GOT_A;
                    state      <= S_REQ;
                end
                else
                begin
                    state <= S_FIN;
                end
            end
            S_BX_GOT_A:
            begin
                a_r        <= rd_data_r;
                mem_addr_r <= opb_r + idx_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_BX_GOT_B;
                state      <= S_REQ;
            end
            S_BX_GOT_B:
            begin
                mem_addr_r  <= opr_r + idx_r;
                mem_wdata_r <= {16'h0, ((a_r[15:0] ^ rd_data_r[15:0]) & gf_mask_c)};
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_BX_NEXT;
                state       <= S_REQ;
            end
            S_BX_NEXT:
            begin
                idx_r <= idx_r + 12'd1;
                state <= S_BX_LOOP;
            end

            // RM(1,7) soft decoder: copy input to work buffer
            S_RM_COPY:
            begin
                mem_addr_r <= opa_r + idx_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_RM_COPY_GOT;
                state      <= S_REQ;
            end
            S_RM_COPY_GOT:
            begin
                mem_addr_r  <= opb_r + idx_r;
                mem_wdata_r <= rd_data_r;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_RM_COPY_NEXT;
                state       <= S_REQ;
            end
            S_RM_COPY_NEXT:
            begin
                if ((idx_r + 12'd1) == 12'd128)
                begin
                    stage_r  <= 4'd0;
                    stride_r <= 8'd1;
                    base_r   <= 8'd0;
                    jj_r     <= 8'd0;
                    state    <= S_RM_FHT_U;
                end
                else
                begin
                    idx_r <= idx_r + 12'd1;
                    state <= S_RM_COPY;
                end
            end
            S_RM_FHT_U:
            begin
                mem_addr_r <= opb_r + base_r + jj_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_RM_FHT_GOT_U;
                state      <= S_REQ;
            end
            S_RM_FHT_GOT_U:
            begin
                u_r   <= rd_data_r;
                state <= S_RM_FHT_V;
            end
            S_RM_FHT_V:
            begin
                mem_addr_r <= opb_r + base_r + jj_r + stride_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_RM_FHT_GOT_V;
                state      <= S_REQ;
            end
            S_RM_FHT_GOT_V:
            begin
                sum_r <= u_r + rd_data_r;
                dif_r <= u_r - rd_data_r;
                state <= S_RM_FHT_WR_U;
            end
            S_RM_FHT_WR_U:
            begin
                mem_addr_r  <= opb_r + base_r + jj_r;
                mem_wdata_r <= sum_r;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_RM_FHT_WR_V;
                state       <= S_REQ;
            end
            S_RM_FHT_WR_V:
            begin
                mem_addr_r  <= opb_r + base_r + jj_r + stride_r;
                mem_wdata_r <= dif_r;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_RM_FHT_ADV;
                state       <= S_REQ;
            end
            S_RM_FHT_ADV:
            begin
                if ((jj_r + 8'd1) >= stride_r)
                begin
                    jj_r <= 8'd0;
                    if (({1'b0, base_r} + {1'b0, stride_r} + {1'b0, stride_r}) >= 9'd128)
                    begin
                        base_r <= 8'd0;
                        if (stage_r == 4'd6)
                        begin
                            scan_r     <= 8'd0;
                            best_abs_r <= 32'h0;
                            best_sgn_r <= 32'h0;
                            best_idx_r <= 7'd0;
                            best_v_r   <= 1'b0;
                            state      <= S_RM_SCAN;
                        end
                        else
                        begin
                            stage_r  <= stage_r + 4'd1;
                            stride_r <= stride_r << 1;
                            state    <= S_RM_FHT_U;
                        end
                    end
                    else
                    begin
                        base_r <= base_r + stride_r + stride_r;
                        state  <= S_RM_FHT_U;
                    end
                end
                else
                begin
                    jj_r  <= jj_r + 8'd1;
                    state <= S_RM_FHT_U;
                end
            end
            S_RM_SCAN:
            begin
                mem_addr_r <= opb_r + scan_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_RM_SCAN_GOT;
                state      <= S_REQ;
            end
            S_RM_SCAN_GOT:
            begin
                if ((!best_v_r) || (abs_c > best_abs_r))
                begin
                    best_abs_r <= abs_c;
                    best_sgn_r <= rd_data_r;
                    best_idx_r <= scan_r[6:0];
                    best_v_r   <= 1'b1;
                end
                if ((scan_r + 8'd1) == 8'd127)
                begin
                    // Wait one state so the final update is visible in output.
                    scan_r <= 8'd0;
                    widx_r <= 3'd0;
                    state  <= S_RM_OUT;
                end
                else
                begin
                    scan_r <= scan_r + 8'd1;
                    state  <= S_RM_SCAN;
                end
            end
            S_RM_OUT:
            begin
                mem_addr_r  <= opr_r + {13'h0, widx_r};
                mem_wdata_r <= rm_word_c;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_RM_OUT_NEXT;
                state       <= S_REQ;
            end
            S_RM_OUT_NEXT:
            begin
                if (widx_r == 3'd3)
                begin
                    state <= S_FIN;
                end
                else
                begin
                    widx_r <= widx_r + 3'd1;
                    state  <= S_RM_OUT;
                end
            end

            // RS syndrome computation
            S_SYN_LOOP:
            begin
                mem_addr_r <= opa_r + idx_r;
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_SYN_GOT;
                state      <= S_REQ;
            end
            S_SYN_GOT:
            begin
                cbyte_r <= rd_data_r[7:0];
                state   <= S_SYN_MUL1;
            end
            S_SYN_MUL1:
            begin
                syn_term_r <= rs_mul_c;
                state      <= S_SYN_MUL2;
            end
            S_SYN_MUL2:
            begin
                syn_acc_r <= syn_acc_r ^ syn_term_r;
                p_r       <= rs_mul_c;
                if ((idx_r + 12'd1) >= len_r)
                begin
                    state <= S_SYN_WR;
                end
                else
                begin
                    idx_r <= idx_r + 12'd1;
                    state <= S_SYN_LOOP;
                end
            end
            S_SYN_WR:
            begin
                mem_addr_r  <= opb_r + {8'h0, syn_j_r} - 16'd1;
                mem_wdata_r <= {24'h0, syn_acc_r};
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_SYN_AFTER;
                state       <= S_REQ;
            end
            S_SYN_AFTER:
            begin
                if (syn_j_r >= nsym_r)
                begin
                    state <= S_FIN;
                end
                else
                begin
                    syn_j_r   <= syn_j_r + 8'd1;
                    powj_r    <= xt8_c;
                    syn_acc_r <= 8'h00;
                    p_r       <= 8'h01;
                    idx_r     <= 12'd0;
                    state     <= S_SYN_LOOP;
                end
            end

            // SLH-DSA chain scheduler
            S_H_CH_WR:
            begin
                mem_addr_r  <= desc_addr_r + {13'h0, widx_r};
                mem_wdata_r <= sched_word_c;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_H_CH_NEXT;
                state       <= S_REQ;
            end
            S_H_CH_NEXT:
            begin
                if (widx_r == 3'd5)
                begin
                    widx_r <= 3'd0;
                    if ((idx_r + 12'd1) >= len_r)
                    begin
                        state <= S_FIN;
                    end
                    else
                    begin
                        idx_r       <= idx_r + 12'd1;
                        cur_in_r    <= cur_in_r + stride16_r;
                        cur_out_r   <= cur_out_r + stride16_r;
                        desc_addr_r <= desc_addr_r + 16'd6;
                        state       <= S_H_CH_WR;
                    end
                end
                else
                begin
                    widx_r <= widx_r + 3'd1;
                    state  <= S_H_CH_WR;
                end
            end

            // SLH-DSA Merkle scheduler
            S_H_MK_WR:
            begin
                mem_addr_r  <= desc_addr_r + {13'h0, widx_r};
                mem_wdata_r <= sched_word_c;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_H_MK_NEXT;
                state       <= S_REQ;
            end
            S_H_MK_NEXT:
            begin
                if (widx_r == 3'd5)
                begin
                    widx_r <= 3'd0;
                    if ((idx_r + 12'd1) >= num_nodes_r)
                    begin
                        if (level_r == height_r)
                        begin
                            state <= S_FIN;
                        end
                        else
                        begin
                            level_r      <= level_r + 8'd1;
                            num_nodes_r  <= num_nodes_r >> 1;
                            out_base_r   <= out_node_r + stride16_r;
                            child_pair_r <= out_base_r;
                            out_node_r   <= out_node_r + stride16_r;
                            desc_addr_r  <= desc_addr_r + 16'd6;
                            idx_r        <= 12'd0;
                            state        <= S_H_MK_WR;
                        end
                    end
                    else
                    begin
                        idx_r        <= idx_r + 12'd1;
                        child_pair_r <= child_pair_r + {stride16_r[14:0], 1'b0};
                        out_node_r   <= out_node_r + stride16_r;
                        desc_addr_r  <= desc_addr_r + 16'd6;
                        state        <= S_H_MK_WR;
                    end
                end
                else
                begin
                    widx_r <= widx_r + 3'd1;
                    state  <= S_H_MK_WR;
                end
            end

            // Falcon RCDT sampler
            S_FA_HDR_GOT:
            begin
                table_len_r <= rd_data_r[7:0];
                if ((rd_data_r[7:0] == 8'd0))
                begin
                    error_r <= 2'b10;
                    state   <= S_FIN;
                end
                else
                begin
                    samp_idx_r <= 12'd0;
                    state      <= S_FA_BEGIN;
                end
            end
            S_FA_BEGIN:
            begin
                if (samp_idx_r >= len_r)
                begin
                    state <= S_FIN;
                end
                else
                begin
                    retry_r <= 8'd0;
                    state   <= S_FA_GEN;
                end
            end
            S_FA_GEN:
            begin
                lfsr_r <= lfsr_next_c;
                rnd_r  <= lfsr_next_c;
                lo_r   <= 9'd0;
                hi_r   <= {1'b0, table_len_r};
                state  <= S_FA_SCH;
            end
            S_FA_SCH:
            begin
                if ({1'b0, hi_r} > ({1'b0, lo_r} + 10'd1))
                begin
                    mid_r <= (lo_r + hi_r) >> 1;
                    mem_addr_r <= opa_r + 16'd1 + {6'h0, ((lo_r + hi_r) >> 1), 1'b0};
                    mem_we_r   <= 1'b0;
                    mem_ret_r  <= S_FA_RD_LO_GOT;
                    state      <= S_REQ;
                end
                else
                begin
                    mem_addr_r <= opa_r + 16'd1 + {6'h0, lo_r, 1'b0};
                    mem_we_r   <= 1'b0;
                    mem_ret_r  <= S_FA_FIN_LO;
                    state      <= S_REQ;
                end
            end
            S_FA_RD_LO_GOT:
            begin
                thr_lo_r   <= rd_data_r;
                mem_addr_r <= opa_r + 16'd2 + {6'h0, mid_r, 1'b0};
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_FA_RD_HI_GOT;
                state      <= S_REQ;
            end
            S_FA_RD_HI_GOT:
            begin
                if (rnd_r < {rd_data_r, thr_lo_r})
                begin
                    hi_r <= mid_r;
                end
                else
                begin
                    lo_r <= mid_r + 9'd1;
                end
                state <= S_FA_SCH;
            end
            S_FA_FIN_LO:
            begin
                thr_lo_r   <= rd_data_r;
                mem_addr_r <= opa_r + 16'd2 + {6'h0, lo_r, 1'b0};
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_FA_FIN_GOT;
                state      <= S_REQ;
            end
            S_FA_FIN_GOT:
            begin
                if (rnd_r >= {rd_data_r, thr_lo_r})
                begin
                    if (retry_r == 8'hFF)
                    begin
                        error_r <= 2'b10;
                        state   <= S_FIN;
                    end
                    else
                    begin
                        retry_r <= retry_r + 8'd1;
                        state   <= S_FA_GEN;
                    end
                end
                else
                begin
                    mem_addr_r <= opb_r + samp_idx_r;
                    if ((lo_r == 9'd0) || (!lfsr_r[63]))
                    begin
                        mem_wdata_r <= {23'h0, lo_r[8:0]};
                    end
                    else
                    begin
                        mem_wdata_r <= 32'h0 - {23'h0, lo_r[8:0]};
                    end
                    mem_we_r    <= 1'b1;
                    mem_ret_r   <= S_FA_NEXT;
                    state       <= S_REQ;
                end
            end
            S_FA_NEXT:
            begin
                samp_idx_r <= samp_idx_r + 12'd1;
                state      <= S_FA_BEGIN;
            end

            // Falcon FFT stage schedule
            S_FS_WR:
            begin
                mem_addr_r  <= desc_addr_r + {13'h0, widx_r};
                mem_wdata_r <= fft_word_c;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_FS_NEXT;
                state       <= S_REQ;
            end
            S_FS_NEXT:
            begin
                if (widx_r == 3'd5)
                begin
                    widx_r <= 3'd0;
                    if ({4'h0, stage_r} + 8'd1 >= logn_r)
                    begin
                        state <= S_FIN;
                    end
                    else
                    begin
                        stage_r     <= stage_r + 4'd1;
                        stride16_r  <= stride16_r << 1;
                        desc_addr_r <= desc_addr_r + 16'd6;
                        state       <= S_FS_WR;
                    end
                end
                else
                begin
                    widx_r <= widx_r + 3'd1;
                    state  <= S_FS_WR;
                end
            end

            // SQIsign isogeny-map microcode schedule
            S_SQ_CFG:
            begin
                mem_addr_r <= opa_r + {12'h0, cfg_idx_r};
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_SQ_CFG_GOT;
                state      <= S_REQ;
            end
            S_SQ_CFG_GOT:
            begin
                cfg_r[cfg_idx_r] <= rd_data_r[15:0];
                if (cfg_idx_r == 4'd9)
                begin
                    sq_points_r     <= cfg_r[4];
                    sq_rounds_r     <= cfg_r[5];
                    sq_pt_stride_r  <= cfg_r[6];
                    sq_curve_stride_r <= cfg_r[7];
                    sq_kern_stride_r <= cfg_r[8];
                    if ((cfg_r[4] == 16'd0) || (cfg_r[5] == 16'd0) ||
                        (cfg_r[6] == 16'd0) || (cfg_r[7] == 16'd0) ||
                        (cfg_r[8] == 16'd0))
                    begin
                        error_r <= 2'b10;
                        state   <= S_FIN;
                    end
                    else
                    begin
                        sq_round_r    <= 16'd0;
                        sq_idx_r      <= 16'd0;
                        sq_cur_curve_r <= cfg_r[0];
                        sq_cur_kern_r <= cfg_r[1];
                        sq_cur_pt_r   <= cfg_r[2];
                        sq_pt_r       <= cfg_r[2];
                        desc_addr_r   <= opb_r;
                        widx_r        <= 3'd0;
                        state         <= S_SQ_WR;
                    end
                end
                else
                begin
                    cfg_idx_r <= cfg_idx_r + 4'd1;
                    state     <= S_SQ_CFG;
                end
            end
            S_SQ_WR:
            begin
                mem_addr_r  <= desc_addr_r + {13'h0, widx_r};
                mem_wdata_r <= sq_word_c;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_SQ_NEXT;
                state       <= S_REQ;
            end
            S_SQ_NEXT:
            begin
                if (widx_r == 3'd7)
                begin
                    widx_r <= 3'd0;
                    desc_addr_r <= desc_addr_r + 16'd8;
                    if ((sq_idx_r + 16'd1) >= sq_points_r)
                    begin
                        sq_idx_r <= 16'd0;
                        sq_cur_pt_r <= sq_pt_r;
                        if ((sq_round_r + 16'd1) >= sq_rounds_r)
                        begin
                            state <= S_FIN;
                        end
                        else
                        begin
                            sq_round_r    <= sq_round_r + 16'd1;
                            sq_cur_curve_r <= sq_cur_curve_r + sq_curve_stride_r;
                            sq_cur_kern_r <= sq_cur_kern_r + sq_kern_stride_r;
                            state         <= S_SQ_WR;
                        end
                    end
                    else
                    begin
                        sq_idx_r    <= sq_idx_r + 16'd1;
                        sq_cur_pt_r <= sq_cur_pt_r + sq_pt_stride_r;
                        state       <= S_SQ_WR;
                    end
                end
                else
                begin
                    widx_r <= widx_r + 3'd1;
                    state  <= S_SQ_WR;
                end
            end

            default:
            begin
                state <= S_IDLE;
            end
            endcase
        end
    end

endmodule
