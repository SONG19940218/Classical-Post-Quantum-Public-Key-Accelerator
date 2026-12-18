//==============================================================================
// Copyright K.K.
//
// Module      : pka_ecc_ctrl
// Description : Weierstrass, Jacobian, Curve25519, Ed25519 and SM2
//               elliptic-curve point controller. Supports affine point
//               add/double/scalar multiplication, Jacobian point add/double/
//               scalar multiplication and Jacobian-to-affine conversion,
//               Curve25519 X25519 ladder scalar multiplication, Ed25519
//               extended-coordinate point add/double/scalar/base-point
//               multiplication and conversion, and SM2 fixed-curve point
//               add/double/scalar/base-point multiplication and conversion.
//               Field arithmetic is delegated to the shared pka_mont_mul and
//               pka_mod_inv engines through the scalar cluster. Coordinates are
//               held in Montgomery domain internally; no dedicated multiplier,
//               divider or modulo operator exists in this module.
//
//                 40=ECC_PADD, 41=ECC_PDBL, 42=ECC_PMULT (affine Weierstrass)
//                 43=ECC_JAC_PADD, 44=ECC_JAC_PDBL, 45=ECC_JAC_PMULT,
//                 46=ECC_JAC2AFF
//                 47=C25519_XMUL
//                 48=ED25519_PADD, 49=ED25519_PDBL, 50=ED25519_PMULT,
//                 51=ED25519_BASEMUL, 52=ED25519_TO_AFF
//                 53=SM2_PADD, 54=SM2_PDBL, 55=SM2_PMULT,
//                 56=SM2_BASEMUL, 57=SM2_TO_AFF
//               Op 40..42 descriptor (12 words at s_cmd_opa):
//                 [0] p, [1] a, [2] R^2 mod p, [3] Px, [4] Py,
//                 [5] Qx, [6] Qy, [7] k, [8] outX, [9] outY,
//                 [10] scratch base (20 slots x wlen words), [11] kbits.
//               Op 43..46 descriptor (16 words):
//                 [0] p, [1] a, [2] R^2 mod p, [3] X1/Px, [4] Y1/Py,
//                 [5] Z1, [6] X2, [7] Y2, [8] Z2, [9] outX, [10] outY,
//                 [11] outZ, [12] scratch base (32 slots x wlen words),
//                 [13] kbits, [14] k pointer, [15] reserved.
//               Op 47..57 descriptor (16 words, wlen=8 fixed curves):
//                 [3] P/input pointer, [4] Q pointer, [5] output pointer,
//                 [12] scratch base (32 slots x 8 words),
//                 [13] kbits, [14] k pointer.
//==============================================================================

module pka_ecc_ctrl #(
    parameter ACC_AW              = 16,
    parameter ECC_MAX_WORDS       = 257,
    parameter VEC_LANES           = 4
) (
    input  wire                        clk,
    input  wire                        rst_n,

    input  wire                        s_cmd_valid,
    input  wire [5:0]                  s_cmd_op,
    input  wire [ACC_AW-1:0]           s_cmd_opa,
    input  wire [8:0]                  s_cmd_wlen,

    output wire                        m_done,
    output wire [1:0]                  m_error,

    // shared field engines
    output wire                        mmul_valid,
    output wire [3:0]                  mmul_op,
    output wire [ACC_AW-1:0]           mmul_opa,
    output wire [ACC_AW-1:0]           mmul_opb,
    output wire [ACC_AW-1:0]           mmul_opm,
    output wire [ACC_AW-1:0]           mmul_opr,
    output wire [11:0]                 mmul_len,
    output wire [13:0]                 mmul_bits,
    input  wire                        mmul_done,
    input  wire [1:0]                  mmul_error,

    output wire                        inv_valid,
    output wire [ACC_AW-1:0]           inv_opa,
    output wire [ACC_AW-1:0]           inv_opb,
    output wire [ACC_AW-1:0]           inv_opr,
    output wire [8:0]                  inv_wlen,
    input  wire                        inv_done,
    input  wire [1:0]                  inv_error,

    // own lane-0 vector access (descriptor/scratch copies)
    output wire [VEC_LANES-1:0]        m_vec_req_valid,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [VEC_LANES-1:0]        m_vec_req_ready,
    /* verilator lint_on UNUSEDSIGNAL */
    output wire [VEC_LANES-1:0]        m_vec_we,
    output wire [VEC_LANES*ACC_AW-1:0] m_vec_addr,
    output wire [VEC_LANES*4-1:0]      m_vec_be,
    output wire [VEC_LANES*32-1:0]     m_vec_wdata,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [VEC_LANES-1:0]        m_vec_rsp_valid,
    /* verilator lint_on UNUSEDSIGNAL */
    output wire [VEC_LANES-1:0]        m_vec_rsp_ready,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [VEC_LANES*32-1:0]     m_vec_rsp_rdata,
    /* verilator lint_on UNUSEDSIGNAL */
    // ownership hint for cluster vector mux
    output wire                        use_mmul,
    output wire                        use_inv
);

    localparam [5:0] S_IDLE        = 6'd0;
    localparam [5:0] S_DESC_REQ    = 6'd1;
    localparam [5:0] S_DESC_WAIT   = 6'd2;
    localparam [5:0] S_SLOT_PREP   = 6'd3;
    localparam [5:0] S_SLOT_LOOP   = 6'd4;
    localparam [5:0] S_INIT_NEXT   = 6'd5;
    localparam [5:0] S_CP_RD_REQ   = 6'd6;
    localparam [5:0] S_CP_RD_WAIT  = 6'd7;
    localparam [5:0] S_CP_WR_REQ   = 6'd8;
    localparam [5:0] S_UC_DISPATCH = 6'd9;
    localparam [5:0] S_UC_MMUL_REQ = 6'd10;
    localparam [5:0] S_UC_MMUL_WAIT= 6'd11;
    localparam [5:0] S_UC_INV_REQ  = 6'd12;
    localparam [5:0] S_UC_INV_WAIT = 6'd13;
    localparam [5:0] S_UC_CHK_REQ  = 6'd14;
    localparam [5:0] S_UC_CHK_WAIT = 6'd15;
    localparam [5:0] S_START_ROUTINE = 6'd16;
    localparam [5:0] S_OUT_XFORM   = 6'd17;
    localparam [5:0] S_OUT_COPY0   = 6'd18;
    localparam [5:0] S_OUT_COPY1   = 6'd19;
    localparam [5:0] S_OUT_COPY2   = 6'd20;
    localparam [5:0] S_PM_BIT_REQ  = 6'd21;
    localparam [5:0] S_PM_BIT_WAIT = 6'd22;
    localparam [5:0] S_PM_DISPATCH = 6'd23;
    localparam [5:0] S_PM_AFTER_DBL= 6'd24;
    localparam [5:0] S_PM_AFTER_ADD= 6'd25;
    localparam [5:0] S_PM_Q1       = 6'd26;
    localparam [5:0] S_PM_Q2       = 6'd27;
    localparam [5:0] S_PM_QDONE    = 6'd28;
    localparam [5:0] S_PM_ADV      = 6'd29;
    localparam [5:0] S_DONE        = 6'd30;
    localparam [5:0] S_ERR         = 6'd31;

    localparam [5:0] S_DESC_DECODE  = 6'd32;
    localparam [5:0] S_JAC_INIT     = 6'd33;
    localparam [5:0] S_DED_INIT     = 6'd34;
    localparam [5:0] S_CONST_WR_REQ = 6'd35;
    localparam [5:0] S_OUT_NEW_START= 6'd36;
    localparam [5:0] S_OUT_NEW_NEXT = 6'd37;
    localparam [5:0] S_XL_BIT_REQ   = 6'd38;
    localparam [5:0] S_XL_BIT_WAIT  = 6'd39;
    localparam [5:0] S_XL_SWAP_PRE  = 6'd40;
    localparam [5:0] S_XL_LADDER    = 6'd41;
    localparam [5:0] S_XL_SWAP_POST = 6'd42;
    localparam [5:0] S_XL_ADV       = 6'd43;
    localparam [5:0] S_EPM_BIT_REQ  = 6'd44;
    localparam [5:0] S_EPM_BIT_WAIT = 6'd45;
    localparam [5:0] S_EPM_DBL      = 6'd46;
    localparam [5:0] S_EPM_AFTER_DBL= 6'd47;
    localparam [5:0] S_EPM_ADV      = 6'd48;
    localparam [5:0] S_SM_INIT      = 6'd49;

    localparam [4:0] SL_P    = 5'd0;
    localparam [4:0] SL_A    = 5'd1;
    localparam [4:0] SL_R2   = 5'd2;
    localparam [4:0] SL_QX   = 5'd3;
    localparam [4:0] SL_QY   = 5'd4;
    localparam [4:0] SL_RX   = 5'd5;
    localparam [4:0] SL_RY   = 5'd6;
    localparam [4:0] SL_T0   = 5'd7;
    localparam [4:0] SL_T1   = 5'd8;
    localparam [4:0] SL_T2   = 5'd9;
    localparam [4:0] SL_T3   = 5'd10;
    localparam [4:0] SL_T4   = 5'd11;
    localparam [4:0] SL_T5   = 5'd12;
    localparam [4:0] SL_T6   = 5'd13;
    localparam [4:0] SL_ZERO = 5'd17;
    localparam [4:0] SL_ONE  = 5'd18;
    localparam [4:0] SL_K    = 5'd19;

    // Shared aliases used by the Jacobian / Curve25519 / Ed25519 microcode.
    localparam [4:0] R2      = 5'd2;
    localparam [4:0] ZERO    = 5'd17;
    localparam [4:0] ONE     = 5'd18;
    localparam [4:0] A24     = 5'd1;
    localparam [4:0] D_CONST = 5'd1;

    // Jacobian working slots (32-slot scratch for op 43..46).
    localparam [4:0] JAX  = 5'd3;
    localparam [4:0] JAY  = 5'd4;
    localparam [4:0] JAZ  = 5'd5;
    localparam [4:0] JBX  = 5'd6;
    localparam [4:0] JBY  = 5'd7;
    localparam [4:0] JBZ  = 5'd8;
    localparam [4:0] JW0  = 5'd9;
    localparam [4:0] JW1  = 5'd10;
    localparam [4:0] JW2  = 5'd11;
    localparam [4:0] JW3  = 5'd12;
    localparam [4:0] JW4  = 5'd13;
    localparam [4:0] JW5  = 5'd14;
    localparam [4:0] JW6  = 5'd15;
    localparam [4:0] JW7  = 5'd16;
    localparam [4:0] JW8  = 5'd20;
    localparam [4:0] JW9  = 5'd21;
    localparam [4:0] JW10 = 5'd22;
    localparam [4:0] JW11 = 5'd23;
    localparam [4:0] JW12 = 5'd24;
    localparam [4:0] JW13 = 5'd25;
    localparam [4:0] JW14 = 5'd26;
    localparam [4:0] JW15 = 5'd27;

    // Curve25519 X25519 working slots.
    localparam [4:0] XL_X1 = 5'd3;
    localparam [4:0] XL_X2 = 5'd4;
    localparam [4:0] XL_Z2 = 5'd5;
    localparam [4:0] XL_X3 = 5'd6;
    localparam [4:0] XL_Z3 = 5'd7;
    localparam [4:0] XT0   = 5'd8;
    localparam [4:0] XT1   = 5'd9;
    localparam [4:0] XT2   = 5'd10;
    localparam [4:0] XT3   = 5'd11;
    localparam [4:0] XT4   = 5'd12;
    localparam [4:0] XT5   = 5'd13;
    localparam [4:0] XT6   = 5'd14;
    localparam [4:0] XT7   = 5'd15;
    localparam [4:0] XT8   = 5'd16;
    localparam [4:0] XT9   = 5'd20;
    localparam [4:0] XT10  = 5'd21;
    localparam [4:0] XT11  = 5'd22;
    localparam [4:0] XT12  = 5'd23;
    localparam [4:0] XT13  = 5'd24;
    localparam [4:0] XT14  = 5'd25;

    // Ed25519 extended-coordinate working slots.
    localparam [4:0] EA0  = 5'd3;
    localparam [4:0] EA1  = 5'd4;
    localparam [4:0] EA2  = 5'd5;
    localparam [4:0] EA3  = 5'd6;
    localparam [4:0] EB0  = 5'd7;
    localparam [4:0] EB1  = 5'd8;
    localparam [4:0] EB2  = 5'd9;
    localparam [4:0] EB3  = 5'd10;
    localparam [4:0] EW0  = 5'd11;
    localparam [4:0] EW1  = 5'd12;
    localparam [4:0] EW2  = 5'd13;
    localparam [4:0] EW3  = 5'd14;
    localparam [4:0] EW4  = 5'd15;
    localparam [4:0] EW5  = 5'd16;
    localparam [4:0] EW6  = 5'd20;
    localparam [4:0] EW7  = 5'd21;
    localparam [4:0] EW8  = 5'd22;
    localparam [4:0] EW9  = 5'd23;
    localparam [4:0] EW10 = 5'd24;
    localparam [4:0] EW11 = 5'd25;
    localparam [4:0] EW12 = 5'd26;

    // Output staging slots (normal domain, ready for memory copy).
    localparam [4:0] SL_O0 = 5'd28;
    localparam [4:0] SL_O1 = 5'd29;
    localparam [4:0] SL_O2 = 5'd30;
    localparam [4:0] SL_O3 = 5'd31;

    localparam [2:0] UOP_RET   = 3'd0;
    localparam [2:0] UOP_MUL   = 3'd1;
    localparam [2:0] UOP_ADD   = 3'd2;
    localparam [2:0] UOP_SUB   = 3'd3;
    localparam [2:0] UOP_INV   = 3'd4;
    localparam [2:0] UOP_CHKZ  = 3'd5;
    localparam [2:0] UOP_INF   = 3'd6;
    localparam [2:0] UOP_ERR   = 3'd7;

    localparam [8:0] PC_ADD        = 9'd0;
    localparam [8:0] PC_ADD_XEQ    = 9'd20;
    localparam [8:0] PC_DBL        = 9'd30;
    localparam [8:0] PC_XF_PADD    = 9'd70;
    localparam [8:0] PC_XF_PDBL    = 9'd80;
    localparam [8:0] PC_XF_PMULT   = 9'd90;
    localparam [8:0] PC_CONV_OUT   = 9'd100;
    localparam [8:0] PC_JAC_XF_A   = 9'd105;
    localparam [8:0] PC_JAC_XFORM_PADD  = 9'd110;
    localparam [8:0] PC_JAC_XFORM3      = 9'd120;
    localparam [8:0] PC_JAC_ADD         = 9'd140;
    localparam [8:0] PC_JAC_DBL         = 9'd200;
    localparam [8:0] PC_JAC_AFF_CONV    = 9'd240;
    localparam [8:0] PC_JAC_OUT_CONV    = 9'd254;
    localparam [8:0] PC_JAC_SET         = 9'd260;
    localparam [8:0] PC_XL_INIT         = 9'd270;
    localparam [8:0] PC_XL_SWAP         = 9'd280;
    localparam [8:0] PC_XL_LADDER       = 9'd290;
    localparam [8:0] PC_XL_FINAL        = 9'd315;
    localparam [8:0] PC_ED_XFORM_A4     = 9'd335;
    localparam [8:0] PC_ED_XFORM_AB     = 9'd345;
    localparam [8:0] PC_ED_PM_INIT      = 9'd358;
    localparam [8:0] PC_ED_ADD          = 9'd375;
    localparam [8:0] PC_ED_DBL          = 9'd405;
    localparam [8:0] PC_ED_OUT_CONV     = 9'd435;
    localparam [8:0] PC_ED_AFF_CONV     = 9'd445;

    localparam [4:0] RET_INIT_XF   = 4'd0;
    localparam [4:0] RET_ROUTINE   = 4'd1;
    localparam [4:0] RET_OUT       = 4'd2;
    localparam [4:0] RET_PM_DBL    = 4'd3;
    localparam [4:0] RET_PM_ADD    = 4'd4;
    localparam [4:0] RET_PM_SET    = 4'd5;
    localparam [4:0] RET_XL_SWAP_PRE  = 4'd6;
    localparam [4:0] RET_XL_LADDER    = 4'd7;
    localparam [4:0] RET_XL_SWAP_POST = 4'd8;
    localparam [4:0] RET_XL_DONE      = 4'd9;
    localparam [4:0] RET_ED_DBL       = 4'd10;
    localparam [4:0] RET_ED_ADD       = 4'd11;
    localparam [4:0] RET_XL_START     = 5'd12;
    localparam [4:0] RET_ED_PM_START  = 5'd13;
    localparam [4:0] RET_OUT_NEW      = 5'd14;
    localparam [4:0] RET_XF_JADD      = 5'd15;
    localparam [4:0] RET_XF_JDBL      = 5'd16;
    localparam [4:0] RET_XF_J2AFF     = 5'd17;
    localparam [4:0] RET_XF_JPM       = 5'd18;
    localparam [4:0] RET_ED_XF_ADD    = 5'd19;
    localparam [4:0] RET_ED_XF_DBL    = 5'd20;
    localparam [4:0] RET_ED_XF_AFF    = 5'd21;

    reg  [5:0]  st;
    reg  [5:0]  op_r;
    reg  [ACC_AW-1:0] desc_addr;
    reg  [3:0]  desc_idx;
    reg  [8:0]  wlen;
    reg  [4:0]  slot_idx;
    reg  [4:0]  slot_last;
    reg  [ACC_AW-1:0] slot_calc;
    reg  [ACC_AW-1:0] slot_base [0:31];
    reg  [ACC_AW-1:0] dw [0:15];

    reg  [ACC_AW-1:0] p_ptr, a_ptr, r2_ptr, px_ptr, py_ptr;
    reg  [ACC_AW-1:0] qx_ptr, qy_ptr, k_ptr, ox_ptr, oy_ptr;
    reg  [ACC_AW-1:0] in0_ptr, in1_ptr, in2_ptr, in3_ptr, in4_ptr, in5_ptr;
    reg  [ACC_AW-1:0] out0_ptr, out1_ptr, out2_ptr;
    reg  [ACC_AW-1:0] out_dst_addr;
    reg  [4:0]  out_c, out_ncoords;
    reg  [ACC_AW-1:0] work_base;
    reg  [13:0] kbits;

    reg  [5:0]  init_step;
    reg  [ACC_AW-1:0] cp_src;
    reg  [ACC_AW-1:0] cp_dst;
    reg  [8:0]  cp_idx;
    reg  [8:0]  cp_len;
    reg  [5:0]  cp_ret;
    reg         cp_fill_en;
    reg  [31:0] cp_fill_val;
    reg  [31:0] cp_data;
    reg  [1:0]  cp_mask_mode;

    reg  [31:0] const_word_c;
    reg  [3:0]  const_sel;
    reg  [2:0]  const_idx;
    reg  [ACC_AW-1:0] const_dst_addr;
    reg  [5:0]  const_ret;

    reg  [8:0]  uc_pc;
    reg  [2:0]  uc_op;
    reg  [4:0]  uc_dst;
    reg  [4:0]  uc_a;
    reg  [4:0]  uc_b;
    reg  [8:0]  uc_tgt;
    reg  [4:0]  ret_code;
    reg  [8:0]  chk_idx;

    reg  [13:0] bit_idx;
    reg         cur_bit;
    reg         acc_inf;
    reg         done_r;
    reg  [1:0]  err_r;
    reg  [2:0]  rst_sync_r;
    integer     ji;

    wire        rst_n_s;
    wire [31:0] rsp_word;
    wire [13:0] bits_c;
    wire [ACC_AW-1:0] slot_a_addr;
    wire [ACC_AW-1:0] slot_b_addr;
    wire [ACC_AW-1:0] slot_d_addr;
    wire [ACC_AW-1:0] slot_p_addr;
    wire [ACC_AW-1:0] slot_chk_addr;
    wire [ACC_AW-1:0] pm_k_addr;
    wire [ACC_AW-1:0] cp_rd_addr;
    wire [ACC_AW-1:0] cp_wr_addr;
    wire [ACC_AW-1:0] desc_rd_addr;
    wire [ACC_AW-1:0] wlen_ext;
    wire [ACC_AW-1:0] in0_o0, in0_o1, in0_o2, in0_o3;
    wire [ACC_AW-1:0] in1_o0, in1_o1, in1_o2, in1_o3;
    wire [3:0] desc_last_c;

    reg         req_valid_c;
    reg         req_we_c;
    reg  [ACC_AW-1:0] req_addr_c;
    reg  [31:0] req_wdata_c;
    reg         rsp_ready_c;

    assign slot_a_addr   = slot_base[uc_a];
    assign slot_b_addr   = slot_base[uc_b];
    assign slot_d_addr   = slot_base[uc_dst];
    assign slot_p_addr   = slot_base[SL_P];
    assign slot_chk_addr = slot_base[uc_a] + {{(ACC_AW-9){1'b0}}, chk_idx};
    assign pm_k_addr     = slot_base[SL_K] + {{(ACC_AW-9){1'b0}}, bit_idx[13:5]};
    assign cp_rd_addr    = cp_src + {{(ACC_AW-9){1'b0}}, cp_idx};
    assign cp_wr_addr    = cp_dst + {{(ACC_AW-9){1'b0}}, cp_idx};
    assign desc_rd_addr  = desc_addr + {{(ACC_AW-4){1'b0}}, desc_idx};
    assign wlen_ext      = {{(ACC_AW-9){1'b0}}, wlen};
    assign in0_o0        = in0_ptr;
    assign in0_o1        = in0_ptr + wlen_ext;
    assign in0_o2        = in0_ptr + wlen_ext + wlen_ext;
    assign in0_o3        = in0_ptr + wlen_ext + wlen_ext + wlen_ext;
    assign in1_o0        = in1_ptr;
    assign in1_o1        = in1_ptr + wlen_ext;
    assign in1_o2        = in1_ptr + wlen_ext + wlen_ext;
    assign in1_o3        = in1_ptr + wlen_ext + wlen_ext + wlen_ext;
    assign desc_last_c   = ((op_r == 6'd40) || (op_r == 6'd41) || (op_r == 6'd42)) ? 4'd11 : 4'd15;
    assign bits_c        = {wlen, 5'd0};
    assign rsp_word      = m_vec_rsp_rdata[31:0];

    assign use_mmul = (st == S_UC_MMUL_REQ) || (st == S_UC_MMUL_WAIT);
    assign use_inv  = (st == S_UC_INV_REQ)  || (st == S_UC_INV_WAIT);

    assign mmul_valid = (st == S_UC_MMUL_REQ);
    assign mmul_op    = (uc_op == UOP_ADD) ? 4'd1 :
                        (uc_op == UOP_SUB) ? 4'd2 : 4'd0;
    assign mmul_opa   = slot_a_addr;
    assign mmul_opb   = slot_b_addr;
    assign mmul_opm   = slot_p_addr;
    assign mmul_opr   = slot_d_addr;
    assign mmul_len   = {3'd0, wlen};
    assign mmul_bits  = bits_c;

    assign inv_valid  = (st == S_UC_INV_REQ);
    assign inv_opa    = slot_a_addr;
    assign inv_opb    = slot_p_addr;
    assign inv_opr    = slot_d_addr;
    assign inv_wlen   = wlen;

    assign m_vec_req_valid = {{(VEC_LANES-1){1'b0}}, req_valid_c};
    assign m_vec_we        = {{(VEC_LANES-1){1'b0}}, req_we_c};
    assign m_vec_rsp_ready = {{(VEC_LANES-1){1'b0}}, rsp_ready_c};
    assign m_vec_be        = {16{1'b1}};
    genvar gv_l;
generate
    for (gv_l = 0; gv_l < VEC_LANES; gv_l = gv_l + 1) begin : g_vec_lane
        if (gv_l == 0) begin : g_l0
            assign m_vec_addr[ACC_AW-1:0] = req_addr_c;
            assign m_vec_wdata[31:0] = req_wdata_c;
        end else begin : g_lh
            assign m_vec_addr[gv_l*ACC_AW + ACC_AW - 1 : gv_l*ACC_AW] = {ACC_AW{1'b0}};
            assign m_vec_wdata[gv_l*32 + 31 : gv_l*32] = 32'h0;
        end
    end
endgenerate

assign m_done  = done_r;
assign m_error = err_r;

// --------------------------- microcode table ---------------------------
always @(*)
begin
    uc_op  = UOP_RET;
    uc_dst = 5'd0;
    uc_a   = 5'd0;
    uc_b   = 5'd0;
    uc_tgt = 9'd0;
    case (uc_pc)
    // ADD: (RX,RY) + (QX,QY) -> (RX,RY), all Montgomery domain
    9'd0:  begin uc_op=UOP_SUB; uc_dst=SL_T0; uc_a=SL_RX; uc_b=SL_QX; end
    9'd1:  begin uc_op=UOP_SUB; uc_dst=SL_T1; uc_a=SL_RY; uc_b=SL_QY; end
    9'd2:  begin uc_op=UOP_CHKZ; uc_a=SL_T0; uc_tgt=PC_ADD_XEQ; end
    9'd3:  begin uc_op=UOP_INV; uc_dst=SL_T0; uc_a=SL_T0; end
    9'd4:  begin uc_op=UOP_MUL; uc_dst=SL_T0; uc_a=SL_T0; uc_b=SL_R2; end
    9'd5:  begin uc_op=UOP_MUL; uc_dst=SL_T0; uc_a=SL_T0; uc_b=SL_R2; end
    9'd6:  begin uc_op=UOP_MUL; uc_dst=SL_T2; uc_a=SL_T1; uc_b=SL_T0; end
    9'd7:  begin uc_op=UOP_MUL; uc_dst=SL_T3; uc_a=SL_T2; uc_b=SL_T2; end
    9'd8:  begin uc_op=UOP_SUB; uc_dst=SL_T3; uc_a=SL_T3; uc_b=SL_RX; end
    9'd9:  begin uc_op=UOP_SUB; uc_dst=SL_T3; uc_a=SL_T3; uc_b=SL_QX; end
    9'd10: begin uc_op=UOP_SUB; uc_dst=SL_T4; uc_a=SL_RX; uc_b=SL_T3; end
    9'd11: begin uc_op=UOP_MUL; uc_dst=SL_T5; uc_a=SL_T2; uc_b=SL_T4; end
    9'd12: begin uc_op=UOP_SUB; uc_dst=SL_T5; uc_a=SL_T5; uc_b=SL_RY; end
    9'd13: begin uc_op=UOP_ADD; uc_dst=SL_RX; uc_a=SL_T3; uc_b=SL_ZERO; end
    9'd14: begin uc_op=UOP_ADD; uc_dst=SL_RY; uc_a=SL_T5; uc_b=SL_ZERO; end
    9'd15: begin uc_op=UOP_RET; end
    // x-equality branch: if dy==0 -> double, else error (inverse/infinity)
    9'd20: begin uc_op=UOP_CHKZ; uc_a=SL_T1; uc_tgt=PC_DBL; end
    9'd21: begin uc_op=UOP_INF; end
    // DOUBLE: 2*(RX,RY) -> (RX,RY)
    9'd30: begin uc_op=UOP_MUL; uc_dst=SL_T0; uc_a=SL_RX; uc_b=SL_RX; end
    9'd31: begin uc_op=UOP_ADD; uc_dst=SL_T1; uc_a=SL_T0; uc_b=SL_T0; end
    9'd32: begin uc_op=UOP_ADD; uc_dst=SL_T1; uc_a=SL_T1; uc_b=SL_T0; end
    9'd33: begin uc_op=UOP_ADD; uc_dst=SL_T1; uc_a=SL_T1; uc_b=SL_A;  end
    9'd34: begin uc_op=UOP_ADD; uc_dst=SL_T2; uc_a=SL_RY; uc_b=SL_RY; end
    9'd35: begin uc_op=UOP_CHKZ; uc_a=SL_T2; uc_tgt=9'd61; end
    9'd36: begin uc_op=UOP_INV; uc_dst=SL_T2; uc_a=SL_T2; end
    9'd37: begin uc_op=UOP_MUL; uc_dst=SL_T2; uc_a=SL_T2; uc_b=SL_R2; end
    9'd38: begin uc_op=UOP_MUL; uc_dst=SL_T2; uc_a=SL_T2; uc_b=SL_R2; end
    9'd39: begin uc_op=UOP_MUL; uc_dst=SL_T3; uc_a=SL_T1; uc_b=SL_T2; end
    9'd40: begin uc_op=UOP_MUL; uc_dst=SL_T4; uc_a=SL_T3; uc_b=SL_T3; end
    9'd41: begin uc_op=UOP_SUB; uc_dst=SL_T4; uc_a=SL_T4; uc_b=SL_RX; end
    9'd42: begin uc_op=UOP_SUB; uc_dst=SL_T4; uc_a=SL_T4; uc_b=SL_RX; end
    9'd43: begin uc_op=UOP_SUB; uc_dst=SL_T5; uc_a=SL_RX; uc_b=SL_T4; end
    9'd44: begin uc_op=UOP_MUL; uc_dst=SL_T6; uc_a=SL_T3; uc_b=SL_T5; end
    9'd45: begin uc_op=UOP_SUB; uc_dst=SL_T6; uc_a=SL_T6; uc_b=SL_RY; end
    9'd46: begin uc_op=UOP_ADD; uc_dst=SL_RX; uc_a=SL_T4; uc_b=SL_ZERO; end
    9'd47: begin uc_op=UOP_ADD; uc_dst=SL_RY; uc_a=SL_T6; uc_b=SL_ZERO; end
    9'd48: begin uc_op=UOP_RET; end
    // error
    9'd60: begin uc_op=UOP_ERR; end
    9'd61: begin uc_op=UOP_INF; end
    // input to Montgomery transforms (curve coefficient a included)
    9'd70: begin uc_op=UOP_MUL; uc_dst=SL_A;  uc_a=SL_A;  uc_b=SL_R2; end
    9'd71: begin uc_op=UOP_MUL; uc_dst=SL_RX; uc_a=SL_RX; uc_b=SL_R2; end
    9'd72: begin uc_op=UOP_MUL; uc_dst=SL_RY; uc_a=SL_RY; uc_b=SL_R2; end
    9'd73: begin uc_op=UOP_MUL; uc_dst=SL_QX; uc_a=SL_QX; uc_b=SL_R2; end
    9'd74: begin uc_op=UOP_MUL; uc_dst=SL_QY; uc_a=SL_QY; uc_b=SL_R2; end
    9'd75: begin uc_op=UOP_RET; end
    9'd80: begin uc_op=UOP_MUL; uc_dst=SL_A;  uc_a=SL_A;  uc_b=SL_R2; end
    9'd81: begin uc_op=UOP_MUL; uc_dst=SL_RX; uc_a=SL_RX; uc_b=SL_R2; end
    9'd82: begin uc_op=UOP_MUL; uc_dst=SL_RY; uc_a=SL_RY; uc_b=SL_R2; end
    9'd83: begin uc_op=UOP_RET; end
    9'd90: begin uc_op=UOP_MUL; uc_dst=SL_A;  uc_a=SL_A;  uc_b=SL_R2; end
    9'd91: begin uc_op=UOP_MUL; uc_dst=SL_QX; uc_a=SL_QX; uc_b=SL_R2; end
    9'd92: begin uc_op=UOP_MUL; uc_dst=SL_QY; uc_a=SL_QY; uc_b=SL_R2; end
    9'd93: begin uc_op=UOP_RET; end
    // Montgomery to normal transform
    9'd100: begin uc_op=UOP_MUL; uc_dst=SL_RX; uc_a=SL_RX; uc_b=SL_ONE; end
    9'd101: begin uc_op=UOP_MUL; uc_dst=SL_RY; uc_a=SL_RY; uc_b=SL_ONE; end
    9'd102: begin uc_op=UOP_RET; end
    /* PC_JAC_XF_A */ 9'd105: begin uc_op=UOP_MUL; uc_dst=SL_A; uc_a=SL_A; uc_b=SL_R2; end
    /* PC_JAC_XF_A */ 9'd106: begin uc_op=UOP_RET; end
    /* PC_JAC_XFORM_PADD */ 9'd110: begin uc_op=UOP_MUL; uc_dst=JAX; uc_a=JAX; uc_b=R2; end
    /* PC_JAC_XFORM_PADD */ 9'd111: begin uc_op=UOP_MUL; uc_dst=JAY; uc_a=JAY; uc_b=R2; end
    /* PC_JAC_XFORM_PADD */ 9'd112: begin uc_op=UOP_MUL; uc_dst=JAZ; uc_a=JAZ; uc_b=R2; end
    /* PC_JAC_XFORM_PADD */ 9'd113: begin uc_op=UOP_MUL; uc_dst=JBX; uc_a=JBX; uc_b=R2; end
    /* PC_JAC_XFORM_PADD */ 9'd114: begin uc_op=UOP_MUL; uc_dst=JBY; uc_a=JBY; uc_b=R2; end
    /* PC_JAC_XFORM_PADD */ 9'd115: begin uc_op=UOP_MUL; uc_dst=JBZ; uc_a=JBZ; uc_b=R2; end
    /* PC_JAC_XFORM_PADD */ 9'd116: begin uc_op=UOP_RET; end
    /* PC_JAC_XFORM3 */ 9'd120: begin uc_op=UOP_MUL; uc_dst=JAX; uc_a=JAX; uc_b=R2; end
    /* PC_JAC_XFORM3 */ 9'd121: begin uc_op=UOP_MUL; uc_dst=JAY; uc_a=JAY; uc_b=R2; end
    /* PC_JAC_XFORM3 */ 9'd122: begin uc_op=UOP_MUL; uc_dst=JAZ; uc_a=JAZ; uc_b=R2; end
    /* PC_JAC_XFORM3 */ 9'd123: begin uc_op=UOP_RET; end
    /* PC_JAC_XFORM3B */ 9'd126: begin uc_op=UOP_MUL; uc_dst=JBX; uc_a=JBX; uc_b=R2; end
    /* PC_JAC_XFORM3B */ 9'd127: begin uc_op=UOP_MUL; uc_dst=JBY; uc_a=JBY; uc_b=R2; end
    /* PC_JAC_XFORM3B */ 9'd128: begin uc_op=UOP_MUL; uc_dst=JBZ; uc_a=JBZ; uc_b=R2; end
    /* PC_JAC_XFORM3B */ 9'd129: begin uc_op=UOP_RET; end
    /* PC_JAC_ADD */ 9'd140: begin uc_op=UOP_CHKZ; uc_a=JAZ; uc_tgt=9'd178; end
    /* PC_JAC_ADD */ 9'd141: begin uc_op=UOP_CHKZ; uc_a=JBZ; uc_tgt=9'd183; end
    /* PC_JAC_ADD */ 9'd142: begin uc_op=UOP_MUL; uc_dst=JW0; uc_a=JAZ; uc_b=JAZ; end
    /* PC_JAC_ADD */ 9'd143: begin uc_op=UOP_MUL; uc_dst=JW1; uc_a=JBZ; uc_b=JBZ; end
    /* PC_JAC_ADD */ 9'd144: begin uc_op=UOP_MUL; uc_dst=JW2; uc_a=JAX; uc_b=JW1; end
    /* PC_JAC_ADD */ 9'd145: begin uc_op=UOP_MUL; uc_dst=JW3; uc_a=JBX; uc_b=JW0; end
    /* PC_JAC_ADD */ 9'd146: begin uc_op=UOP_MUL; uc_dst=JW4; uc_a=JW0; uc_b=JAZ; end
    /* PC_JAC_ADD */ 9'd147: begin uc_op=UOP_MUL; uc_dst=JW5; uc_a=JW1; uc_b=JBZ; end
    /* PC_JAC_ADD */ 9'd148: begin uc_op=UOP_MUL; uc_dst=JW6; uc_a=JAY; uc_b=JW5; end
    /* PC_JAC_ADD */ 9'd149: begin uc_op=UOP_MUL; uc_dst=JW7; uc_a=JBY; uc_b=JW4; end
    /* PC_JAC_ADD */ 9'd150: begin uc_op=UOP_SUB; uc_dst=JW8; uc_a=JW3; uc_b=JW2; end
    /* PC_JAC_ADD */ 9'd151: begin uc_op=UOP_SUB; uc_dst=JW9; uc_a=JW7; uc_b=JW6; end
    /* PC_JAC_ADD */ 9'd152: begin uc_op=UOP_CHKZ; uc_a=JW8; uc_tgt=9'd185; end
    /* PC_JAC_ADD */ 9'd153: begin uc_op=UOP_MUL; uc_dst=JW10; uc_a=JW8; uc_b=JW8; end
    /* PC_JAC_ADD */ 9'd154: begin uc_op=UOP_MUL; uc_dst=JW11; uc_a=JW10; uc_b=JW8; end
    /* PC_JAC_ADD */ 9'd155: begin uc_op=UOP_MUL; uc_dst=JW12; uc_a=JW2; uc_b=JW10; end
    /* PC_JAC_ADD */ 9'd156: begin uc_op=UOP_MUL; uc_dst=JW13; uc_a=JW9; uc_b=JW9; end
    /* PC_JAC_ADD */ 9'd157: begin uc_op=UOP_SUB; uc_dst=JW13; uc_a=JW13; uc_b=JW11; end
    /* PC_JAC_ADD */ 9'd158: begin uc_op=UOP_SUB; uc_dst=JW13; uc_a=JW13; uc_b=JW12; end
    /* PC_JAC_ADD */ 9'd159: begin uc_op=UOP_SUB; uc_dst=JW13; uc_a=JW13; uc_b=JW12; end
    /* PC_JAC_ADD */ 9'd160: begin uc_op=UOP_SUB; uc_dst=JW14; uc_a=JW12; uc_b=JW13; end
    /* PC_JAC_ADD */ 9'd161: begin uc_op=UOP_MUL; uc_dst=JW14; uc_a=JW9; uc_b=JW14; end
    /* PC_JAC_ADD */ 9'd162: begin uc_op=UOP_MUL; uc_dst=JW15; uc_a=JW6; uc_b=JW11; end
    /* PC_JAC_ADD */ 9'd163: begin uc_op=UOP_SUB; uc_dst=JW15; uc_a=JW14; uc_b=JW15; end
    /* PC_JAC_ADD */ 9'd164: begin uc_op=UOP_MUL; uc_dst=JW4; uc_a=JAZ; uc_b=JBZ; end
    /* PC_JAC_ADD */ 9'd165: begin uc_op=UOP_MUL; uc_dst=JW4; uc_a=JW4; uc_b=JW8; end
    /* PC_JAC_ADD */ 9'd166: begin uc_op=UOP_ADD; uc_dst=JAX; uc_a=JW13; uc_b=ZERO; end
    /* PC_JAC_ADD */ 9'd167: begin uc_op=UOP_ADD; uc_dst=JAY; uc_a=JW15; uc_b=ZERO; end
    /* PC_JAC_ADD */ 9'd168: begin uc_op=UOP_ADD; uc_dst=JAZ; uc_a=JW4; uc_b=ZERO; end
    /* PC_JAC_ADD */ 9'd169: begin uc_op=UOP_RET; end
    /* PC_JAC_AINF */ 9'd178: begin uc_op=UOP_ADD; uc_dst=JAX; uc_a=JBX; uc_b=ZERO; end
    /* PC_JAC_AINF */ 9'd179: begin uc_op=UOP_ADD; uc_dst=JAY; uc_a=JBY; uc_b=ZERO; end
    /* PC_JAC_AINF */ 9'd180: begin uc_op=UOP_ADD; uc_dst=JAZ; uc_a=JBZ; uc_b=ZERO; end
    /* PC_JAC_AINF */ 9'd181: begin uc_op=UOP_RET; end
    /* PC_JAC_BINF */ 9'd183: begin uc_op=UOP_RET; end
    /* PC_JAC_H0 */ 9'd185: begin uc_op=UOP_CHKZ; uc_a=JW9; uc_tgt=9'd200; end
    /* PC_JAC_H0 */ 9'd186: begin uc_op=UOP_ADD; uc_dst=JAX; uc_a=ZERO; uc_b=ZERO; end
    /* PC_JAC_H0 */ 9'd187: begin uc_op=UOP_ADD; uc_dst=JAY; uc_a=ZERO; uc_b=ZERO; end
    /* PC_JAC_H0 */ 9'd188: begin uc_op=UOP_ADD; uc_dst=JAZ; uc_a=ZERO; uc_b=ZERO; end
    /* PC_JAC_H0 */ 9'd189: begin uc_op=UOP_RET; end
    /* PC_JAC_DBL */ 9'd200: begin uc_op=UOP_MUL; uc_dst=JW0; uc_a=JAX; uc_b=JAX; end
    /* PC_JAC_DBL */ 9'd201: begin uc_op=UOP_MUL; uc_dst=JW1; uc_a=JAY; uc_b=JAY; end
    /* PC_JAC_DBL */ 9'd202: begin uc_op=UOP_MUL; uc_dst=JW2; uc_a=JW1; uc_b=JW1; end
    /* PC_JAC_DBL */ 9'd203: begin uc_op=UOP_MUL; uc_dst=JW3; uc_a=JAZ; uc_b=JAZ; end
    /* PC_JAC_DBL */ 9'd204: begin uc_op=UOP_MUL; uc_dst=JW4; uc_a=JW3; uc_b=JW3; end
    /* PC_JAC_DBL */ 9'd205: begin uc_op=UOP_ADD; uc_dst=JW5; uc_a=JW0; uc_b=JW0; end
    /* PC_JAC_DBL */ 9'd206: begin uc_op=UOP_ADD; uc_dst=JW5; uc_a=JW5; uc_b=JW0; end
    /* PC_JAC_DBL */ 9'd207: begin uc_op=UOP_MUL; uc_dst=JW6; uc_a=JW4; uc_b=SL_A; end
    /* PC_JAC_DBL */ 9'd208: begin uc_op=UOP_ADD; uc_dst=JW6; uc_a=JW5; uc_b=JW6; end
    /* PC_JAC_DBL */ 9'd209: begin uc_op=UOP_ADD; uc_dst=JW7; uc_a=JAX; uc_b=JW1; end
    /* PC_JAC_DBL */ 9'd210: begin uc_op=UOP_MUL; uc_dst=JW7; uc_a=JW7; uc_b=JW7; end
    /* PC_JAC_DBL */ 9'd211: begin uc_op=UOP_SUB; uc_dst=JW7; uc_a=JW7; uc_b=JW0; end
    /* PC_JAC_DBL */ 9'd212: begin uc_op=UOP_SUB; uc_dst=JW7; uc_a=JW7; uc_b=JW2; end
    /* PC_JAC_DBL */ 9'd213: begin uc_op=UOP_ADD; uc_dst=JW7; uc_a=JW7; uc_b=JW7; end
    /* PC_JAC_DBL */ 9'd214: begin uc_op=UOP_MUL; uc_dst=JW8; uc_a=JW6; uc_b=JW6; end
    /* PC_JAC_DBL */ 9'd215: begin uc_op=UOP_SUB; uc_dst=JW8; uc_a=JW8; uc_b=JW7; end
    /* PC_JAC_DBL */ 9'd216: begin uc_op=UOP_SUB; uc_dst=JW8; uc_a=JW8; uc_b=JW7; end
    /* PC_JAC_DBL */ 9'd217: begin uc_op=UOP_SUB; uc_dst=JW9; uc_a=JW7; uc_b=JW8; end
    /* PC_JAC_DBL */ 9'd218: begin uc_op=UOP_MUL; uc_dst=JW9; uc_a=JW6; uc_b=JW9; end
    /* PC_JAC_DBL */ 9'd219: begin uc_op=UOP_ADD; uc_dst=JW10; uc_a=JW2; uc_b=JW2; end
    /* PC_JAC_DBL */ 9'd220: begin uc_op=UOP_ADD; uc_dst=JW10; uc_a=JW10; uc_b=JW10; end
    /* PC_JAC_DBL */ 9'd221: begin uc_op=UOP_ADD; uc_dst=JW10; uc_a=JW10; uc_b=JW10; end
    /* PC_JAC_DBL */ 9'd222: begin uc_op=UOP_SUB; uc_dst=JW9; uc_a=JW9; uc_b=JW10; end
    /* PC_JAC_DBL */ 9'd223: begin uc_op=UOP_MUL; uc_dst=JW11; uc_a=JAY; uc_b=JAZ; end
    /* PC_JAC_DBL */ 9'd224: begin uc_op=UOP_ADD; uc_dst=JW11; uc_a=JW11; uc_b=JW11; end
    /* PC_JAC_DBL */ 9'd225: begin uc_op=UOP_ADD; uc_dst=JAX; uc_a=JW8; uc_b=ZERO; end
    /* PC_JAC_DBL */ 9'd226: begin uc_op=UOP_ADD; uc_dst=JAY; uc_a=JW9; uc_b=ZERO; end
    /* PC_JAC_DBL */ 9'd227: begin uc_op=UOP_ADD; uc_dst=JAZ; uc_a=JW11; uc_b=ZERO; end
    /* PC_JAC_DBL */ 9'd228: begin uc_op=UOP_RET; end
    /* PC_JAC_AFF_CONV */ 9'd240: begin uc_op=UOP_CHKZ; uc_a=JAZ; uc_tgt=9'd60; end
    /* PC_JAC_AFF_CONV */ 9'd241: begin uc_op=UOP_INV; uc_dst=JW0; uc_a=JAZ; end
    /* PC_JAC_AFF_CONV */ 9'd242: begin uc_op=UOP_MUL; uc_dst=JW0; uc_a=JW0; uc_b=R2; end
    /* PC_JAC_AFF_CONV */ 9'd243: begin uc_op=UOP_MUL; uc_dst=JW0; uc_a=JW0; uc_b=R2; end
    /* PC_JAC_AFF_CONV */ 9'd244: begin uc_op=UOP_MUL; uc_dst=JW1; uc_a=JW0; uc_b=JW0; end
    /* PC_JAC_AFF_CONV */ 9'd245: begin uc_op=UOP_MUL; uc_dst=JW2; uc_a=JW1; uc_b=JW0; end
    /* PC_JAC_AFF_CONV */ 9'd246: begin uc_op=UOP_MUL; uc_dst=SL_O0; uc_a=JAX; uc_b=JW1; end
    /* PC_JAC_AFF_CONV */ 9'd247: begin uc_op=UOP_MUL; uc_dst=SL_O1; uc_a=JAY; uc_b=JW2; end
    /* PC_JAC_AFF_CONV */ 9'd248: begin uc_op=UOP_MUL; uc_dst=SL_O0; uc_a=SL_O0; uc_b=ONE; end
    /* PC_JAC_AFF_CONV */ 9'd249: begin uc_op=UOP_MUL; uc_dst=SL_O1; uc_a=SL_O1; uc_b=ONE; end
    /* PC_JAC_AFF_CONV */ 9'd250: begin uc_op=UOP_RET; end
    /* PC_JAC_OUT_CONV */ 9'd254: begin uc_op=UOP_MUL; uc_dst=SL_O0; uc_a=JAX; uc_b=ONE; end
    /* PC_JAC_OUT_CONV */ 9'd255: begin uc_op=UOP_MUL; uc_dst=SL_O1; uc_a=JAY; uc_b=ONE; end
    /* PC_JAC_OUT_CONV */ 9'd256: begin uc_op=UOP_MUL; uc_dst=SL_O2; uc_a=JAZ; uc_b=ONE; end
    /* PC_JAC_OUT_CONV */ 9'd257: begin uc_op=UOP_RET; end
    /* PC_JAC_SET */ 9'd260: begin uc_op=UOP_ADD; uc_dst=JAX; uc_a=JBX; uc_b=ZERO; end
    /* PC_JAC_SET */ 9'd261: begin uc_op=UOP_ADD; uc_dst=JAY; uc_a=JBY; uc_b=ZERO; end
    /* PC_JAC_SET */ 9'd262: begin uc_op=UOP_ADD; uc_dst=JAZ; uc_a=JBZ; uc_b=ZERO; end
    /* PC_JAC_SET */ 9'd263: begin uc_op=UOP_RET; end
    /* PC_XL_INIT */ 9'd270: begin uc_op=UOP_MUL; uc_dst=XL_X1; uc_a=XL_X1; uc_b=R2; end
    /* PC_XL_INIT */ 9'd271: begin uc_op=UOP_MUL; uc_dst=XT0; uc_a=ONE; uc_b=R2; end
    /* PC_XL_INIT */ 9'd272: begin uc_op=UOP_ADD; uc_dst=XL_X2; uc_a=XT0; uc_b=ZERO; end
    /* PC_XL_INIT */ 9'd273: begin uc_op=UOP_ADD; uc_dst=XL_Z2; uc_a=ZERO; uc_b=ZERO; end
    /* PC_XL_INIT */ 9'd274: begin uc_op=UOP_ADD; uc_dst=XL_X3; uc_a=XL_X1; uc_b=ZERO; end
    /* PC_XL_INIT */ 9'd275: begin uc_op=UOP_ADD; uc_dst=XL_Z3; uc_a=XT0; uc_b=ZERO; end
    /* PC_XL_INIT */ 9'd276: begin uc_op=UOP_RET; end
    /* PC_XL_SWAP */ 9'd280: begin uc_op=UOP_ADD; uc_dst=XT0; uc_a=XL_X2; uc_b=ZERO; end
    /* PC_XL_SWAP */ 9'd281: begin uc_op=UOP_ADD; uc_dst=XL_X2; uc_a=XL_X3; uc_b=ZERO; end
    /* PC_XL_SWAP */ 9'd282: begin uc_op=UOP_ADD; uc_dst=XL_X3; uc_a=XT0; uc_b=ZERO; end
    /* PC_XL_SWAP */ 9'd283: begin uc_op=UOP_ADD; uc_dst=XT0; uc_a=XL_Z2; uc_b=ZERO; end
    /* PC_XL_SWAP */ 9'd284: begin uc_op=UOP_ADD; uc_dst=XL_Z2; uc_a=XL_Z3; uc_b=ZERO; end
    /* PC_XL_SWAP */ 9'd285: begin uc_op=UOP_ADD; uc_dst=XL_Z3; uc_a=XT0; uc_b=ZERO; end
    /* PC_XL_SWAP */ 9'd286: begin uc_op=UOP_RET; end
    /* PC_XL_LADDER */ 9'd290: begin uc_op=UOP_ADD; uc_dst=XT0; uc_a=XL_X2; uc_b=XL_Z2; end
    /* PC_XL_LADDER */ 9'd291: begin uc_op=UOP_MUL; uc_dst=XT1; uc_a=XT0; uc_b=XT0; end
    /* PC_XL_LADDER */ 9'd292: begin uc_op=UOP_SUB; uc_dst=XT2; uc_a=XL_X2; uc_b=XL_Z2; end
    /* PC_XL_LADDER */ 9'd293: begin uc_op=UOP_MUL; uc_dst=XT3; uc_a=XT2; uc_b=XT2; end
    /* PC_XL_LADDER */ 9'd294: begin uc_op=UOP_SUB; uc_dst=XT4; uc_a=XT1; uc_b=XT3; end
    /* PC_XL_LADDER */ 9'd295: begin uc_op=UOP_ADD; uc_dst=XT5; uc_a=XL_X3; uc_b=XL_Z3; end
    /* PC_XL_LADDER */ 9'd296: begin uc_op=UOP_SUB; uc_dst=XT6; uc_a=XL_X3; uc_b=XL_Z3; end
    /* PC_XL_LADDER */ 9'd297: begin uc_op=UOP_MUL; uc_dst=XT7; uc_a=XT6; uc_b=XT0; end
    /* PC_XL_LADDER */ 9'd298: begin uc_op=UOP_MUL; uc_dst=XT8; uc_a=XT5; uc_b=XT2; end
    /* PC_XL_LADDER */ 9'd299: begin uc_op=UOP_ADD; uc_dst=XT9; uc_a=XT7; uc_b=XT8; end
    /* PC_XL_LADDER */ 9'd300: begin uc_op=UOP_MUL; uc_dst=XT9; uc_a=XT9; uc_b=XT9; end
    /* PC_XL_LADDER */ 9'd301: begin uc_op=UOP_SUB; uc_dst=XT10; uc_a=XT7; uc_b=XT8; end
    /* PC_XL_LADDER */ 9'd302: begin uc_op=UOP_MUL; uc_dst=XT10; uc_a=XT10; uc_b=XT10; end
    /* PC_XL_LADDER */ 9'd303: begin uc_op=UOP_MUL; uc_dst=XT11; uc_a=XL_X1; uc_b=XT10; end
    /* PC_XL_LADDER */ 9'd304: begin uc_op=UOP_MUL; uc_dst=XT12; uc_a=XT1; uc_b=XT3; end
    /* PC_XL_LADDER */ 9'd305: begin uc_op=UOP_MUL; uc_dst=XT13; uc_a=A24; uc_b=XT4; end
    /* PC_XL_LADDER */ 9'd306: begin uc_op=UOP_ADD; uc_dst=XT13; uc_a=XT1; uc_b=XT13; end
    /* PC_XL_LADDER */ 9'd307: begin uc_op=UOP_MUL; uc_dst=XT14; uc_a=XT4; uc_b=XT13; end
    /* PC_XL_LADDER */ 9'd308: begin uc_op=UOP_ADD; uc_dst=XL_X3; uc_a=XT9; uc_b=ZERO; end
    /* PC_XL_LADDER */ 9'd309: begin uc_op=UOP_ADD; uc_dst=XL_Z3; uc_a=XT11; uc_b=ZERO; end
    /* PC_XL_LADDER */ 9'd310: begin uc_op=UOP_ADD; uc_dst=XL_X2; uc_a=XT12; uc_b=ZERO; end
    /* PC_XL_LADDER */ 9'd311: begin uc_op=UOP_ADD; uc_dst=XL_Z2; uc_a=XT14; uc_b=ZERO; end
    /* PC_XL_LADDER */ 9'd312: begin uc_op=UOP_RET; end
    /* PC_XL_FINAL */ 9'd315: begin uc_op=UOP_CHKZ; uc_a=XL_Z2; uc_tgt=9'd325; end
    /* PC_XL_FINAL */ 9'd316: begin uc_op=UOP_INV; uc_dst=XT0; uc_a=XL_Z2; end
    /* PC_XL_FINAL */ 9'd317: begin uc_op=UOP_MUL; uc_dst=XT0; uc_a=XT0; uc_b=R2; end
    /* PC_XL_FINAL */ 9'd318: begin uc_op=UOP_MUL; uc_dst=XT0; uc_a=XT0; uc_b=R2; end
    /* PC_XL_FINAL */ 9'd319: begin uc_op=UOP_MUL; uc_dst=XT1; uc_a=XL_X2; uc_b=XT0; end
    /* PC_XL_FINAL */ 9'd320: begin uc_op=UOP_MUL; uc_dst=SL_O0; uc_a=XT1; uc_b=ONE; end
    /* PC_XL_FINAL */ 9'd321: begin uc_op=UOP_RET; end
    /* PC_XL_ZERO */ 9'd325: begin uc_op=UOP_ADD; uc_dst=SL_O0; uc_a=ZERO; uc_b=ZERO; end
    /* PC_XL_ZERO */ 9'd326: begin uc_op=UOP_RET; end
    /* PC_ED_XFORM_A4 */ 9'd335: begin uc_op=UOP_MUL; uc_dst=EA0; uc_a=EA0; uc_b=R2; end
    /* PC_ED_XFORM_A4 */ 9'd336: begin uc_op=UOP_MUL; uc_dst=EA1; uc_a=EA1; uc_b=R2; end
    /* PC_ED_XFORM_A4 */ 9'd337: begin uc_op=UOP_MUL; uc_dst=EA2; uc_a=EA2; uc_b=R2; end
    /* PC_ED_XFORM_A4 */ 9'd338: begin uc_op=UOP_MUL; uc_dst=EA3; uc_a=EA3; uc_b=R2; end
    /* PC_ED_XFORM_A4 */ 9'd339: begin uc_op=UOP_RET; end
    /* PC_ED_XFORM_AB */ 9'd345: begin uc_op=UOP_MUL; uc_dst=EA0; uc_a=EA0; uc_b=R2; end
    /* PC_ED_XFORM_AB */ 9'd346: begin uc_op=UOP_MUL; uc_dst=EA1; uc_a=EA1; uc_b=R2; end
    /* PC_ED_XFORM_AB */ 9'd347: begin uc_op=UOP_MUL; uc_dst=EA2; uc_a=EA2; uc_b=R2; end
    /* PC_ED_XFORM_AB */ 9'd348: begin uc_op=UOP_MUL; uc_dst=EA3; uc_a=EA3; uc_b=R2; end
    /* PC_ED_XFORM_AB */ 9'd349: begin uc_op=UOP_MUL; uc_dst=EB0; uc_a=EB0; uc_b=R2; end
    /* PC_ED_XFORM_AB */ 9'd350: begin uc_op=UOP_MUL; uc_dst=EB1; uc_a=EB1; uc_b=R2; end
    /* PC_ED_XFORM_AB */ 9'd351: begin uc_op=UOP_MUL; uc_dst=EB2; uc_a=EB2; uc_b=R2; end
    /* PC_ED_XFORM_AB */ 9'd352: begin uc_op=UOP_MUL; uc_dst=EB3; uc_a=EB3; uc_b=R2; end
    /* PC_ED_XFORM_AB */ 9'd353: begin uc_op=UOP_RET; end
    /* PC_ED_PM_INIT */ 9'd358: begin uc_op=UOP_MUL; uc_dst=EB0; uc_a=EB0; uc_b=R2; end
    /* PC_ED_PM_INIT */ 9'd359: begin uc_op=UOP_MUL; uc_dst=EB1; uc_a=EB1; uc_b=R2; end
    /* PC_ED_PM_INIT */ 9'd360: begin uc_op=UOP_MUL; uc_dst=EB2; uc_a=EB2; uc_b=R2; end
    /* PC_ED_PM_INIT */ 9'd361: begin uc_op=UOP_MUL; uc_dst=EB3; uc_a=EB3; uc_b=R2; end
    /* PC_ED_PM_INIT */ 9'd362: begin uc_op=UOP_MUL; uc_dst=EW12; uc_a=ONE; uc_b=R2; end
    /* PC_ED_PM_INIT */ 9'd363: begin uc_op=UOP_ADD; uc_dst=EA0; uc_a=ZERO; uc_b=ZERO; end
    /* PC_ED_PM_INIT */ 9'd364: begin uc_op=UOP_ADD; uc_dst=EA1; uc_a=EW12; uc_b=ZERO; end
    /* PC_ED_PM_INIT */ 9'd365: begin uc_op=UOP_ADD; uc_dst=EA2; uc_a=EW12; uc_b=ZERO; end
    /* PC_ED_PM_INIT */ 9'd366: begin uc_op=UOP_ADD; uc_dst=EA3; uc_a=ZERO; uc_b=ZERO; end
    /* PC_ED_PM_INIT */ 9'd367: begin uc_op=UOP_RET; end
    /* PC_ED_ADD */ 9'd375: begin uc_op=UOP_MUL; uc_dst=EW0; uc_a=EA0; uc_b=EB0; end
    /* PC_ED_ADD */ 9'd376: begin uc_op=UOP_MUL; uc_dst=EW1; uc_a=EA1; uc_b=EB1; end
    /* PC_ED_ADD */ 9'd377: begin uc_op=UOP_MUL; uc_dst=EW2; uc_a=EA3; uc_b=D_CONST; end
    /* PC_ED_ADD */ 9'd378: begin uc_op=UOP_MUL; uc_dst=EW2; uc_a=EW2; uc_b=EB3; end
    /* PC_ED_ADD */ 9'd379: begin uc_op=UOP_MUL; uc_dst=EW3; uc_a=EA2; uc_b=EB2; end
    /* PC_ED_ADD */ 9'd380: begin uc_op=UOP_ADD; uc_dst=EW4; uc_a=EA0; uc_b=EA1; end
    /* PC_ED_ADD */ 9'd381: begin uc_op=UOP_ADD; uc_dst=EW5; uc_a=EB0; uc_b=EB1; end
    /* PC_ED_ADD */ 9'd382: begin uc_op=UOP_MUL; uc_dst=EW4; uc_a=EW4; uc_b=EW5; end
    /* PC_ED_ADD */ 9'd383: begin uc_op=UOP_SUB; uc_dst=EW4; uc_a=EW4; uc_b=EW0; end
    /* PC_ED_ADD */ 9'd384: begin uc_op=UOP_SUB; uc_dst=EW4; uc_a=EW4; uc_b=EW1; end
    /* PC_ED_ADD */ 9'd385: begin uc_op=UOP_SUB; uc_dst=EW5; uc_a=EW3; uc_b=EW2; end
    /* PC_ED_ADD */ 9'd386: begin uc_op=UOP_ADD; uc_dst=EW6; uc_a=EW3; uc_b=EW2; end
    /* PC_ED_ADD */ 9'd387: begin uc_op=UOP_ADD; uc_dst=EW7; uc_a=EW1; uc_b=EW0; end
    /* PC_ED_ADD */ 9'd388: begin uc_op=UOP_MUL; uc_dst=EW8; uc_a=EW4; uc_b=EW5; end
    /* PC_ED_ADD */ 9'd389: begin uc_op=UOP_MUL; uc_dst=EW9; uc_a=EW6; uc_b=EW7; end
    /* PC_ED_ADD */ 9'd390: begin uc_op=UOP_MUL; uc_dst=EW10; uc_a=EW5; uc_b=EW6; end
    /* PC_ED_ADD */ 9'd391: begin uc_op=UOP_MUL; uc_dst=EW11; uc_a=EW4; uc_b=EW7; end
    /* PC_ED_ADD */ 9'd392: begin uc_op=UOP_ADD; uc_dst=EA0; uc_a=EW8; uc_b=ZERO; end
    /* PC_ED_ADD */ 9'd393: begin uc_op=UOP_ADD; uc_dst=EA1; uc_a=EW9; uc_b=ZERO; end
    /* PC_ED_ADD */ 9'd394: begin uc_op=UOP_ADD; uc_dst=EA2; uc_a=EW10; uc_b=ZERO; end
    /* PC_ED_ADD */ 9'd395: begin uc_op=UOP_ADD; uc_dst=EA3; uc_a=EW11; uc_b=ZERO; end
    /* PC_ED_ADD */ 9'd396: begin uc_op=UOP_RET; end
    /* PC_ED_DBL */ 9'd405: begin uc_op=UOP_MUL; uc_dst=EW0; uc_a=EA0; uc_b=EA0; end
    /* PC_ED_DBL */ 9'd406: begin uc_op=UOP_MUL; uc_dst=EW1; uc_a=EA1; uc_b=EA1; end
    /* PC_ED_DBL */ 9'd407: begin uc_op=UOP_MUL; uc_dst=EW2; uc_a=EA3; uc_b=D_CONST; end
    /* PC_ED_DBL */ 9'd408: begin uc_op=UOP_MUL; uc_dst=EW2; uc_a=EW2; uc_b=EA3; end
    /* PC_ED_DBL */ 9'd409: begin uc_op=UOP_MUL; uc_dst=EW3; uc_a=EA2; uc_b=EA2; end
    /* PC_ED_DBL */ 9'd410: begin uc_op=UOP_ADD; uc_dst=EW4; uc_a=EA0; uc_b=EA1; end
    /* PC_ED_DBL */ 9'd411: begin uc_op=UOP_MUL; uc_dst=EW4; uc_a=EW4; uc_b=EW4; end
    /* PC_ED_DBL */ 9'd412: begin uc_op=UOP_SUB; uc_dst=EW4; uc_a=EW4; uc_b=EW0; end
    /* PC_ED_DBL */ 9'd413: begin uc_op=UOP_SUB; uc_dst=EW4; uc_a=EW4; uc_b=EW1; end
    /* PC_ED_DBL */ 9'd414: begin uc_op=UOP_SUB; uc_dst=EW5; uc_a=EW3; uc_b=EW2; end
    /* PC_ED_DBL */ 9'd415: begin uc_op=UOP_ADD; uc_dst=EW6; uc_a=EW3; uc_b=EW2; end
    /* PC_ED_DBL */ 9'd416: begin uc_op=UOP_ADD; uc_dst=EW7; uc_a=EW1; uc_b=EW0; end
    /* PC_ED_DBL */ 9'd417: begin uc_op=UOP_MUL; uc_dst=EW8; uc_a=EW4; uc_b=EW5; end
    /* PC_ED_DBL */ 9'd418: begin uc_op=UOP_MUL; uc_dst=EW9; uc_a=EW6; uc_b=EW7; end
    /* PC_ED_DBL */ 9'd419: begin uc_op=UOP_MUL; uc_dst=EW10; uc_a=EW5; uc_b=EW6; end
    /* PC_ED_DBL */ 9'd420: begin uc_op=UOP_MUL; uc_dst=EW11; uc_a=EW4; uc_b=EW7; end
    /* PC_ED_DBL */ 9'd421: begin uc_op=UOP_ADD; uc_dst=EA0; uc_a=EW8; uc_b=ZERO; end
    /* PC_ED_DBL */ 9'd422: begin uc_op=UOP_ADD; uc_dst=EA1; uc_a=EW9; uc_b=ZERO; end
    /* PC_ED_DBL */ 9'd423: begin uc_op=UOP_ADD; uc_dst=EA2; uc_a=EW10; uc_b=ZERO; end
    /* PC_ED_DBL */ 9'd424: begin uc_op=UOP_ADD; uc_dst=EA3; uc_a=EW11; uc_b=ZERO; end
    /* PC_ED_DBL */ 9'd425: begin uc_op=UOP_RET; end
    /* PC_ED_OUT_CONV */ 9'd435: begin uc_op=UOP_MUL; uc_dst=SL_O0; uc_a=EA0; uc_b=ONE; end
    /* PC_ED_OUT_CONV */ 9'd436: begin uc_op=UOP_MUL; uc_dst=SL_O1; uc_a=EA1; uc_b=ONE; end
    /* PC_ED_OUT_CONV */ 9'd437: begin uc_op=UOP_MUL; uc_dst=SL_O2; uc_a=EA2; uc_b=ONE; end
    /* PC_ED_OUT_CONV */ 9'd438: begin uc_op=UOP_MUL; uc_dst=SL_O3; uc_a=EA3; uc_b=ONE; end
    /* PC_ED_OUT_CONV */ 9'd439: begin uc_op=UOP_RET; end
    /* PC_ED_AFF_CONV */ 9'd445: begin uc_op=UOP_CHKZ; uc_a=EA2; uc_tgt=9'd60; end
    /* PC_ED_AFF_CONV */ 9'd446: begin uc_op=UOP_INV; uc_dst=EW0; uc_a=EA2; end
    /* PC_ED_AFF_CONV */ 9'd447: begin uc_op=UOP_MUL; uc_dst=EW0; uc_a=EW0; uc_b=R2; end
    /* PC_ED_AFF_CONV */ 9'd448: begin uc_op=UOP_MUL; uc_dst=EW0; uc_a=EW0; uc_b=R2; end
    /* PC_ED_AFF_CONV */ 9'd449: begin uc_op=UOP_MUL; uc_dst=SL_O0; uc_a=EA0; uc_b=EW0; end
    /* PC_ED_AFF_CONV */ 9'd450: begin uc_op=UOP_MUL; uc_dst=SL_O1; uc_a=EA1; uc_b=EW0; end
    /* PC_ED_AFF_CONV */ 9'd451: begin uc_op=UOP_MUL; uc_dst=SL_O0; uc_a=SL_O0; uc_b=ONE; end
    /* PC_ED_AFF_CONV */ 9'd452: begin uc_op=UOP_MUL; uc_dst=SL_O1; uc_a=SL_O1; uc_b=ONE; end
    /* PC_ED_AFF_CONV */ 9'd453: begin uc_op=UOP_RET; end
    default: begin uc_op = UOP_ERR; end
    endcase
end


// --------------------------- fixed-curve constant ROM ---------------------------
// 8-word little-endian constants used by X25519 and Ed25519.
always @(*)
begin
    const_word_c = 32'h0;
    case (const_sel)
    4'd0: begin // p = 2^255 - 19
        case (const_idx)
        3'd0: const_word_c = 32'hffffffed;
        3'd1: const_word_c = 32'hffffffff;
        3'd2: const_word_c = 32'hffffffff;
        3'd3: const_word_c = 32'hffffffff;
        3'd4: const_word_c = 32'hffffffff;
        3'd5: const_word_c = 32'hffffffff;
        3'd6: const_word_c = 32'hffffffff;
        3'd7: const_word_c = 32'h7fffffff;
        default: const_word_c = 32'h0;
        endcase
    end
    4'd1: begin // R^2 mod p = 0x5a4
        case (const_idx)
        3'd0: const_word_c = 32'h000005a4;
        default: const_word_c = 32'h0;
        endcase
    end
    4'd2: begin // a24 in Montgomery domain = 121665 * R mod p = 0x00468ba6
        case (const_idx)
        3'd0: const_word_c = 32'h00468ba6;
        default: const_word_c = 32'h0;
        endcase
    end
    4'd3: begin // d in Montgomery domain
        case (const_idx)
        3'd0: const_word_c = 32'hdf47e9fa;
        3'd1: const_word_c = 32'h80ed8bfe;
        3'd2: const_word_c = 32'hafc62973;
        3'd3: const_word_c = 32'h10a18777;
        3'd4: const_word_c = 32'hbc188690;
        3'd5: const_word_c = 32'he5939207;
        3'd6: const_word_c = 32'h729fc526;
        3'd7: const_word_c = 32'h2c822b5a;
        default: const_word_c = 32'h0;
        endcase
    end
    4'd4: begin // Ed25519 base point Bx (normal domain)
        case (const_idx)
        3'd0: const_word_c = 32'h8f25d51a;
        3'd1: const_word_c = 32'hc9562d60;
        3'd2: const_word_c = 32'h9525a7b2;
        3'd3: const_word_c = 32'h692cc760;
        3'd4: const_word_c = 32'hfdd6dc5c;
        3'd5: const_word_c = 32'hc0a4e231;
        3'd6: const_word_c = 32'hcd6e53fe;
        3'd7: const_word_c = 32'h216936d3;
        default: const_word_c = 32'h0;
        endcase
    end
    4'd5: begin // Ed25519 base point By (normal domain)
        case (const_idx)
        3'd0: const_word_c = 32'h66666658;
        3'd1: const_word_c = 32'h66666666;
        3'd2: const_word_c = 32'h66666666;
        3'd3: const_word_c = 32'h66666666;
        3'd4: const_word_c = 32'h66666666;
        3'd5: const_word_c = 32'h66666666;
        3'd6: const_word_c = 32'h66666666;
        3'd7: const_word_c = 32'h66666666;
        default: const_word_c = 32'h0;
        endcase
    end
    4'd6: begin // Ed25519 base point BZ = 1 (normal domain)
        case (const_idx)
        3'd0: const_word_c = 32'h00000001;
        default: const_word_c = 32'h0;
        endcase
    end
    4'd8: begin // SM2 p
        case (const_idx)
        3'd0: const_word_c = 32'hffffffff;
        3'd1: const_word_c = 32'hffffffff;
        3'd2: const_word_c = 32'h00000000;
        3'd3: const_word_c = 32'hffffffff;
        3'd4: const_word_c = 32'hffffffff;
        3'd5: const_word_c = 32'hffffffff;
        3'd6: const_word_c = 32'hffffffff;
        3'd7: const_word_c = 32'hfffffffe;
        default: const_word_c = 32'h0;
        endcase
    end
    4'd9: begin // SM2 R^2 mod p
        case (const_idx)
        3'd0: const_word_c = 32'h00000003;
        3'd1: const_word_c = 32'h00000002;
        3'd2: const_word_c = 32'hffffffff;
        3'd3: const_word_c = 32'h00000002;
        3'd4: const_word_c = 32'h00000001;
        3'd5: const_word_c = 32'h00000001;
        3'd6: const_word_c = 32'h00000002;
        3'd7: const_word_c = 32'h00000004;
        default: const_word_c = 32'h0;
        endcase
    end
    4'd10: begin // SM2 a (normal domain)
        case (const_idx)
        3'd0: const_word_c = 32'hfffffffc;
        3'd1: const_word_c = 32'hffffffff;
        3'd2: const_word_c = 32'h00000000;
        3'd3: const_word_c = 32'hffffffff;
        3'd4: const_word_c = 32'hffffffff;
        3'd5: const_word_c = 32'hffffffff;
        3'd6: const_word_c = 32'hffffffff;
        3'd7: const_word_c = 32'hfffffffe;
        default: const_word_c = 32'h0;
        endcase
    end
    4'd11: begin // SM2 base point Gx (normal domain)
        case (const_idx)
        3'd0: const_word_c = 32'h334c74c7;
        3'd1: const_word_c = 32'h715a4589;
        3'd2: const_word_c = 32'hf2660be1;
        3'd3: const_word_c = 32'h8fe30bbf;
        3'd4: const_word_c = 32'h6a39c994;
        3'd5: const_word_c = 32'h5f990446;
        3'd6: const_word_c = 32'h1f198119;
        3'd7: const_word_c = 32'h32c4ae2c;
        default: const_word_c = 32'h0;
        endcase
    end
    4'd12: begin // SM2 base point Gy (normal domain)
        case (const_idx)
        3'd0: const_word_c = 32'h2139f0a0;
        3'd1: const_word_c = 32'h02df32e5;
        3'd2: const_word_c = 32'hc62a4740;
        3'd3: const_word_c = 32'hd0a9877c;
        3'd4: const_word_c = 32'h6b692153;
        3'd5: const_word_c = 32'h59bdcee3;
        3'd6: const_word_c = 32'hf4f6779c;
        3'd7: const_word_c = 32'hbc3736a2;
        default: const_word_c = 32'h0;
        endcase
    end
    4'd7: begin // Ed25519 base point Bx*By mod p (normal domain)
        case (const_idx)
        3'd0: const_word_c = 32'ha5b7dda3;
        3'd1: const_word_c = 32'h6dde8ab3;
        3'd2: const_word_c = 32'h775152f5;
        3'd3: const_word_c = 32'h20f09f80;
        3'd4: const_word_c = 32'h64abe37d;
        3'd5: const_word_c = 32'h66ea4e8e;
        3'd6: const_word_c = 32'hd78b7665;
        3'd7: const_word_c = 32'h67875f0f;
        default: const_word_c = 32'h0;
        endcase
    end
    default: const_word_c = 32'h0;
    endcase
end

// --------------------------- vector request mux ---------------------------
always @(*)
begin
    req_valid_c = 1'b0;
    req_we_c    = 1'b0;
    req_addr_c  = {ACC_AW{1'b0}};
    req_wdata_c = 32'h0;
    rsp_ready_c = 1'b0;
    case (st)
    S_DESC_REQ: begin req_valid_c = 1'b1; req_addr_c = desc_rd_addr; end
    S_DESC_WAIT: begin rsp_ready_c = 1'b1; end
    S_CP_RD_REQ: begin
        if (!cp_fill_en) begin req_valid_c = 1'b1; req_addr_c = cp_rd_addr; end
    end
    S_CP_RD_WAIT: begin rsp_ready_c = 1'b1; end
    S_CP_WR_REQ: begin
        req_valid_c = 1'b1; req_we_c = 1'b1;
        req_addr_c = cp_wr_addr; req_wdata_c = cp_data;
    end
    S_CONST_WR_REQ: begin
        req_valid_c = 1'b1; req_we_c = 1'b1;
        req_addr_c = const_dst_addr; req_wdata_c = const_word_c;
    end
    S_UC_CHK_REQ: begin req_valid_c = 1'b1; req_addr_c = slot_chk_addr; end
    S_UC_CHK_WAIT: begin rsp_ready_c = 1'b1; end
    S_PM_BIT_REQ, S_XL_BIT_REQ, S_EPM_BIT_REQ: begin
        req_valid_c = 1'b1; req_addr_c = pm_k_addr;
    end
    S_PM_BIT_WAIT, S_XL_BIT_WAIT, S_EPM_BIT_WAIT: begin rsp_ready_c = 1'b1; end
    default: begin
        req_valid_c = 1'b0; req_we_c = 1'b0;
        req_addr_c = {ACC_AW{1'b0}}; req_wdata_c = 32'h0; rsp_ready_c = 1'b0;
    end
    endcase
end

/* verilator lint_off SYNCASYNCNET */
always @(posedge clk or negedge rst_n)
begin
    if (!rst_n) begin
        rst_sync_r <= 3'b000;
    end else begin
        rst_sync_r <= {rst_sync_r[1:0], 1'b1};
    end
end
assign rst_n_s = rst_sync_r[2];
/* verilator lint_on SYNCASYNCNET */

// ------------------------------- main FSM -------------------------------
always @(posedge clk or negedge rst_n_s) begin
    if (!rst_n_s) begin
        st          <= S_IDLE;
        op_r        <= 6'd0;
        desc_addr   <= {ACC_AW{1'b0}};
        desc_idx    <= 4'd0;
        wlen        <= 9'd0;
        slot_idx    <= 5'd0;
        slot_last   <= 5'd19;
        slot_calc   <= {ACC_AW{1'b0}};
        p_ptr       <= {ACC_AW{1'b0}};
        a_ptr       <= {ACC_AW{1'b0}};
        r2_ptr      <= {ACC_AW{1'b0}};
        px_ptr      <= {ACC_AW{1'b0}};
        py_ptr      <= {ACC_AW{1'b0}};
        qx_ptr      <= {ACC_AW{1'b0}};
        qy_ptr      <= {ACC_AW{1'b0}};
        k_ptr       <= {ACC_AW{1'b0}};
        ox_ptr      <= {ACC_AW{1'b0}};
        oy_ptr      <= {ACC_AW{1'b0}};
        in0_ptr     <= {ACC_AW{1'b0}};
        in1_ptr     <= {ACC_AW{1'b0}};
        in2_ptr     <= {ACC_AW{1'b0}};
        in3_ptr     <= {ACC_AW{1'b0}};
        in4_ptr     <= {ACC_AW{1'b0}};
        in5_ptr     <= {ACC_AW{1'b0}};
        out0_ptr    <= {ACC_AW{1'b0}};
        out1_ptr    <= {ACC_AW{1'b0}};
        out2_ptr    <= {ACC_AW{1'b0}};
        out_dst_addr<= {ACC_AW{1'b0}};
        out_c       <= 5'd0;
        out_ncoords <= 5'd0;
        work_base   <= {ACC_AW{1'b0}};
        kbits       <= 14'd0;
        init_step   <= 6'd0;
        cp_src      <= {ACC_AW{1'b0}};
        cp_dst      <= {ACC_AW{1'b0}};
        cp_idx      <= 9'd0;
        cp_len      <= 9'd0;
        cp_ret      <= S_IDLE;
        cp_fill_en  <= 1'b0;
        cp_fill_val <= 32'h0;
        cp_data     <= 32'h0;
        cp_mask_mode<= 2'd0;
        const_sel   <= 4'd0;
        const_idx   <= 3'd0;
        const_dst_addr <= {ACC_AW{1'b0}};
        const_ret   <= S_IDLE;
        uc_pc       <= 9'd0;
        ret_code    <= 5'd0;
        chk_idx     <= 9'd0;
        bit_idx     <= 14'd0;
        cur_bit     <= 1'b0;
        acc_inf     <= 1'b0;
        done_r      <= 1'b0;
        err_r       <= 2'b00;
        for (ji = 0; ji < 32; ji = ji + 1) begin
            slot_base[ji] <= {ACC_AW{1'b0}};
        end
        for (ji = 0; ji < 16; ji = ji + 1) begin
            dw[ji] <= {ACC_AW{1'b0}};
        end
    end else begin
        done_r <= 1'b0;
        case (st)
        S_IDLE: begin
            if (s_cmd_valid) begin
                err_r     <= 2'b00;
                op_r      <= s_cmd_op;
                desc_addr <= s_cmd_opa;
                wlen      <= s_cmd_wlen;
                desc_idx  <= 4'd0;
                if ((s_cmd_op < 6'd40) || (s_cmd_op > 6'd57) ||
                    (s_cmd_wlen == 9'd0) ||
                    (s_cmd_wlen > ECC_MAX_WORDS)) begin
                    err_r <= 2'b10; st <= S_ERR;
                end else if (((s_cmd_op >= 6'd47) && (s_cmd_op <= 6'd57)) &&
                             (s_cmd_wlen != 9'd8)) begin
                    err_r <= 2'b10; st <= S_ERR;
                end else begin
                    st <= S_DESC_REQ;
                end
            end
        end
        S_DESC_REQ: begin
            if (m_vec_req_ready[0]) begin
                st <= S_DESC_WAIT;
            end
        end
        S_DESC_WAIT: begin
            if (m_vec_rsp_valid[0]) begin
                dw[desc_idx] <= rsp_word[ACC_AW-1:0];
                if ((op_r == 6'd40) || (op_r == 6'd41) || (op_r == 6'd42)) begin
                    case (desc_idx)
                    4'd0:  p_ptr  <= rsp_word[ACC_AW-1:0];
                    4'd1:  a_ptr  <= rsp_word[ACC_AW-1:0];
                    4'd2:  r2_ptr <= rsp_word[ACC_AW-1:0];
                    4'd3:  px_ptr <= rsp_word[ACC_AW-1:0];
                    4'd4:  py_ptr <= rsp_word[ACC_AW-1:0];
                    4'd5:  qx_ptr <= rsp_word[ACC_AW-1:0];
                    4'd6:  qy_ptr <= rsp_word[ACC_AW-1:0];
                    4'd7:  k_ptr  <= rsp_word[ACC_AW-1:0];
                    4'd8:  ox_ptr <= rsp_word[ACC_AW-1:0];
                    4'd9:  oy_ptr <= rsp_word[ACC_AW-1:0];
                    4'd10: work_base <= rsp_word[ACC_AW-1:0];
                    4'd11: kbits <= rsp_word[13:0];
                    default: begin end
                    endcase
                end
                if (desc_idx == desc_last_c) begin
                    if (op_r >= 6'd43) begin
                        st <= S_DESC_DECODE;
                    end
                    else begin
                        st <= S_SLOT_PREP;
                    end
                end else begin
                    desc_idx <= desc_idx + 4'd1;
                    st <= S_DESC_REQ;
                end
            end
        end
        S_DESC_DECODE: begin
            if ((op_r >= 6'd43) && (op_r <= 6'd46)) begin
                p_ptr<=dw[0]; a_ptr<=dw[1]; r2_ptr<=dw[2];
                in0_ptr<=dw[3]; in1_ptr<=dw[4]; in2_ptr<=dw[5];
                in3_ptr<=dw[6]; in4_ptr<=dw[7]; in5_ptr<=dw[8];
                out0_ptr<=dw[9]; out1_ptr<=dw[10]; out2_ptr<=dw[11];
                work_base<=dw[12]; kbits<=dw[13][13:0]; k_ptr<=dw[14];
                if ((op_r == 6'd43) || (op_r == 6'd44)) begin
                    out_ncoords <= 5'd3;
                end
                else begin
                    out_ncoords <= 5'd2;
                end
            end else begin
                in0_ptr<=dw[3]; in1_ptr<=dw[4]; out0_ptr<=dw[5];
                work_base<=dw[12]; kbits<=dw[13][13:0]; k_ptr<=dw[14];
                if (op_r == 6'd47) begin
                    out_ncoords <= 5'd1;
                end
                else if ((op_r >= 6'd48) && (op_r <= 6'd51)) begin
                    out_ncoords <= 5'd4;
                end
                else if ((op_r == 6'd53) || (op_r == 6'd54)) begin
                    out_ncoords <= 5'd3;
                end
                else begin
                    out_ncoords <= 5'd2;
                end
            end
            st <= S_SLOT_PREP;
        end
        S_SLOT_PREP: begin
            slot_calc <= work_base;
            slot_idx  <= 5'd0;
            if (op_r <= 6'd42) begin
                slot_last <= 5'd19;
            end
            else begin
                slot_last <= 5'd31;
            end
            st <= S_SLOT_LOOP;
        end
        S_SLOT_LOOP: begin
            slot_base[slot_idx] <= slot_calc;
            slot_calc <= slot_calc + {{(ACC_AW-9){1'b0}}, wlen};
            if (slot_idx == slot_last) begin
                init_step <= 6'd0;
                if (op_r <= 6'd42) begin
                    st <= S_INIT_NEXT;
                end
                else if (op_r <= 6'd46) begin
                    st <= S_JAC_INIT;
                end
                else if (op_r >= 6'd53) begin
                    st <= S_SM_INIT;
                end
                else begin
                    st <= S_DED_INIT;
                end
            end else begin
                slot_idx <= slot_idx + 5'd1;
            end
        end
        S_INIT_NEXT: begin
            init_step <= init_step + 6'd1;
            case (init_step)
            6'd0: begin
                cp_src<=p_ptr; cp_dst<=slot_base[SL_P]; cp_idx<=9'd0;
                cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                cp_ret<=S_INIT_NEXT; st<=S_CP_RD_REQ;
            end
            6'd1: begin
                cp_src<=a_ptr; cp_dst<=slot_base[SL_A]; cp_idx<=9'd0;
                cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                cp_ret<=S_INIT_NEXT; st<=S_CP_RD_REQ;
            end
            6'd2: begin
                cp_src<=r2_ptr; cp_dst<=slot_base[SL_R2]; cp_idx<=9'd0;
                cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                cp_ret<=S_INIT_NEXT; st<=S_CP_RD_REQ;
            end
            6'd3: begin
                cp_dst<=slot_base[SL_ZERO]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b1; cp_fill_val<=32'h0; cp_mask_mode<=2'd0;
                cp_ret<=S_INIT_NEXT; st<=S_CP_RD_REQ;
            end
            6'd4: begin
                cp_dst<=slot_base[SL_ONE]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b1; cp_fill_val<=32'h0; cp_mask_mode<=2'd0;
                cp_ret<=S_INIT_NEXT; st<=S_CP_RD_REQ;
            end
            6'd5: begin
                cp_dst<=slot_base[SL_ONE]; cp_idx<=9'd0; cp_len<=9'd1;
                cp_fill_en<=1'b1; cp_fill_val<=32'h1; cp_mask_mode<=2'd0;
                cp_ret<=S_INIT_NEXT; st<=S_CP_RD_REQ;
            end
            6'd6: begin
                cp_src<=px_ptr; cp_idx<=9'd0; cp_len<=wlen; cp_fill_en<=1'b0;
                cp_mask_mode<=2'd0; cp_ret<=S_INIT_NEXT; st<=S_CP_RD_REQ;
                if (op_r == 6'd42) begin
                    cp_dst<=slot_base[SL_QX];
                end
                else begin
                    cp_dst<=slot_base[SL_RX];
                end
            end
            6'd7: begin
                cp_src<=py_ptr; cp_idx<=9'd0; cp_len<=wlen; cp_fill_en<=1'b0;
                cp_mask_mode<=2'd0; cp_ret<=S_INIT_NEXT; st<=S_CP_RD_REQ;
                if (op_r == 6'd42) begin
                    cp_dst<=slot_base[SL_QY];
                end
                else begin
                    cp_dst<=slot_base[SL_RY];
                end
            end
            6'd8: begin
                if (op_r == 6'd40) begin
                    cp_src<=qx_ptr; cp_dst<=slot_base[SL_QX];
                    cp_idx<=9'd0; cp_len<=wlen; cp_fill_en<=1'b0;
                    cp_mask_mode<=2'd0; cp_ret<=S_INIT_NEXT; st<=S_CP_RD_REQ;
                end
            end
            6'd9: begin
                if (op_r == 6'd40) begin
                    cp_src<=qy_ptr; cp_dst<=slot_base[SL_QY];
                    cp_idx<=9'd0; cp_len<=wlen; cp_fill_en<=1'b0;
                    cp_mask_mode<=2'd0; cp_ret<=S_INIT_NEXT; st<=S_CP_RD_REQ;
                end
            end
            6'd10: begin
                if (op_r == 6'd42) begin
                    cp_src<=k_ptr; cp_dst<=slot_base[SL_K];
                    cp_idx<=9'd0; cp_len<=wlen; cp_fill_en<=1'b0;
                    cp_mask_mode<=2'd0; cp_ret<=S_INIT_NEXT; st<=S_CP_RD_REQ;
                end
            end
            6'd11: begin
                if (op_r == 6'd40) begin
                    uc_pc <= PC_XF_PADD;
                end else if (op_r == 6'd41) begin
                    uc_pc <= PC_XF_PDBL;
                end else begin
                    uc_pc <= PC_XF_PMULT;
                end
                ret_code <= RET_INIT_XF; st <= S_UC_DISPATCH;
            end
            default: st <= S_ERR;
            endcase
        end
        S_JAC_INIT: begin
            init_step <= init_step + 6'd1;
            case (init_step)
            6'd0: begin
                cp_src<=p_ptr; cp_dst<=slot_base[SL_P]; cp_idx<=9'd0;
                cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
            end
            6'd1: begin
                cp_src<=a_ptr; cp_dst<=slot_base[SL_A]; cp_idx<=9'd0;
                cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
            end
            6'd2: begin
                cp_src<=r2_ptr; cp_dst<=slot_base[SL_R2]; cp_idx<=9'd0;
                cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
            end
            6'd3: begin
                cp_dst<=slot_base[SL_ZERO]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b1; cp_fill_val<=32'h0; cp_mask_mode<=2'd0;
                cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
            end
            6'd4: begin
                cp_dst<=slot_base[SL_ONE]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b1; cp_fill_val<=32'h0; cp_mask_mode<=2'd0;
                cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
            end
            6'd5: begin
                cp_dst<=slot_base[SL_ONE]; cp_idx<=9'd0; cp_len<=9'd1;
                cp_fill_en<=1'b1; cp_fill_val<=32'h1; cp_mask_mode<=2'd0;
                cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
            end
            6'd6: begin
                cp_src<=in0_ptr; cp_dst<=slot_base[JAX]; cp_idx<=9'd0;
                cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
            end
            6'd7: begin
                cp_src<=in1_ptr; cp_dst<=slot_base[JAY]; cp_idx<=9'd0;
                cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
            end
            6'd8: begin
                if (op_r == 6'd45) begin
                    cp_src<=slot_base[SL_ONE]; cp_dst<=slot_base[JAZ];
                end else begin
                    cp_src<=in2_ptr; cp_dst<=slot_base[JAZ];
                end
                cp_idx<=9'd0; cp_len<=wlen; cp_fill_en<=1'b0;
                cp_mask_mode<=2'd0; cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
            end
            6'd9: begin
                if (op_r == 6'd43) begin
                    cp_src<=in3_ptr; cp_dst<=slot_base[JBX]; cp_idx<=9'd0;
                    cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                    cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
                end else if (op_r == 6'd45) begin
                    cp_src<=in0_ptr; cp_dst<=slot_base[JBX]; cp_idx<=9'd0;
                    cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                    cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
                end
            end
            6'd10: begin
                if (op_r == 6'd43) begin
                    cp_src<=in4_ptr; cp_dst<=slot_base[JBY]; cp_idx<=9'd0;
                    cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                    cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
                end else if (op_r == 6'd45) begin
                    cp_src<=in1_ptr; cp_dst<=slot_base[JBY]; cp_idx<=9'd0;
                    cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                    cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
                end
            end
            6'd11: begin
                if ((op_r == 6'd43) || (op_r == 6'd45)) begin
                    if (op_r == 6'd43) begin
                        cp_src<=in5_ptr;
                    end
                    else begin
                        cp_src<=slot_base[SL_ONE];
                    end
                    cp_dst<=slot_base[JBZ]; cp_idx<=9'd0;
                    cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                    cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
                end
            end
            6'd12: begin
                if (op_r == 6'd45) begin
                    cp_src<=k_ptr; cp_dst<=slot_base[SL_K]; cp_idx<=9'd0;
                    cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                    cp_ret<=S_JAC_INIT; st<=S_CP_RD_REQ;
                end
            end
            6'd13: begin
                uc_pc <= PC_JAC_XF_A;
                ret_code <= RET_INIT_XF;
                st <= S_UC_DISPATCH;
            end
            default: st <= S_ERR;
            endcase
        end
        S_SM_INIT: begin
            init_step <= init_step + 6'd1;
            case (init_step)
            6'd0: begin
                const_sel<=4'd8; const_idx<=3'd0; const_dst_addr<=slot_base[SL_P];
                const_ret<=S_SM_INIT; st<=S_CONST_WR_REQ;
            end
            6'd1: begin
                const_sel<=4'd9; const_idx<=3'd0; const_dst_addr<=slot_base[SL_R2];
                const_ret<=S_SM_INIT; st<=S_CONST_WR_REQ;
            end
            6'd2: begin
                const_sel<=4'd10; const_idx<=3'd0; const_dst_addr<=slot_base[SL_A];
                const_ret<=S_SM_INIT; st<=S_CONST_WR_REQ;
            end
            6'd3: begin
                cp_dst<=slot_base[SL_ZERO]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b1; cp_fill_val<=32'h0; cp_mask_mode<=2'd0;
                cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd4: begin
                cp_dst<=slot_base[SL_ONE]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b1; cp_fill_val<=32'h0; cp_mask_mode<=2'd0;
                cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd5: begin
                cp_dst<=slot_base[SL_ONE]; cp_idx<=9'd0; cp_len<=9'd1;
                cp_fill_en<=1'b1; cp_fill_val<=32'h1; cp_mask_mode<=2'd0;
                cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd6: begin
                cp_idx<=9'd0; cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                cp_ret<=S_SM_INIT;
                if (op_r == 6'd53) begin
                    cp_src<=in0_o0; cp_dst<=slot_base[JAX]; init_step<=6'd20;
                    st<=S_CP_RD_REQ;
                end else if (op_r == 6'd54) begin
                    cp_src<=in0_o0; cp_dst<=slot_base[JAX]; init_step<=6'd30;
                    st<=S_CP_RD_REQ;
                end else if (op_r == 6'd55) begin
                    cp_src<=in0_o0; cp_dst<=slot_base[JAX]; init_step<=6'd40;
                    st<=S_CP_RD_REQ;
                end else if (op_r == 6'd56) begin
                    const_sel<=4'd11; const_idx<=3'd0;
                    const_dst_addr<=slot_base[JAX]; const_ret<=S_SM_INIT;
                    init_step<=6'd50; st<=S_CONST_WR_REQ;
                end else if (op_r == 6'd57) begin
                    cp_src<=in0_o0; cp_dst<=slot_base[JAX]; init_step<=6'd60;
                    st<=S_CP_RD_REQ;
                end else begin
                    err_r<=2'b10; st<=S_ERR;
                end
            end
            6'd20: begin
                cp_src<=in0_o1; cp_dst<=slot_base[JAY]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd21: begin
                cp_src<=slot_base[SL_ONE]; cp_dst<=slot_base[JAZ]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd22: begin
                cp_src<=in1_o0; cp_dst<=slot_base[JBX]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd23: begin
                cp_src<=in1_o1; cp_dst<=slot_base[JBY]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd24: begin
                cp_src<=slot_base[SL_ONE]; cp_dst<=slot_base[JBZ]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd25: begin
                uc_pc<=PC_JAC_XF_A; ret_code<=RET_INIT_XF; st<=S_UC_DISPATCH;
            end
            6'd30: begin
                cp_src<=in0_o1; cp_dst<=slot_base[JAY]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd31: begin
                cp_src<=slot_base[SL_ONE]; cp_dst<=slot_base[JAZ]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd32: begin
                uc_pc<=PC_JAC_XF_A; ret_code<=RET_INIT_XF; st<=S_UC_DISPATCH;
            end
            6'd40: begin
                cp_src<=in0_o1; cp_dst<=slot_base[JAY]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd41: begin
                cp_src<=slot_base[SL_ONE]; cp_dst<=slot_base[JAZ]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd42: begin
                cp_src<=in0_o0; cp_dst<=slot_base[JBX]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd43: begin
                cp_src<=in0_o1; cp_dst<=slot_base[JBY]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd44: begin
                cp_src<=slot_base[SL_ONE]; cp_dst<=slot_base[JBZ]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd45: begin
                cp_src<=k_ptr; cp_dst<=slot_base[SL_K]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd46: begin
                uc_pc<=PC_JAC_XF_A; ret_code<=RET_INIT_XF; st<=S_UC_DISPATCH;
            end
            6'd50: begin
                const_sel<=4'd12; const_idx<=3'd0;
                const_dst_addr<=slot_base[JAY]; const_ret<=S_SM_INIT; st<=S_CONST_WR_REQ;
            end
            6'd51: begin
                cp_src<=slot_base[SL_ONE]; cp_dst<=slot_base[JAZ]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd52: begin
                const_sel<=4'd11; const_idx<=3'd0;
                const_dst_addr<=slot_base[JBX]; const_ret<=S_SM_INIT; st<=S_CONST_WR_REQ;
            end
            6'd53: begin
                const_sel<=4'd12; const_idx<=3'd0;
                const_dst_addr<=slot_base[JBY]; const_ret<=S_SM_INIT; st<=S_CONST_WR_REQ;
            end
            6'd54: begin
                cp_src<=slot_base[SL_ONE]; cp_dst<=slot_base[JBZ]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd55: begin
                cp_src<=k_ptr; cp_dst<=slot_base[SL_K]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd56: begin
                uc_pc<=PC_JAC_XF_A; ret_code<=RET_INIT_XF; st<=S_UC_DISPATCH;
            end
            6'd60: begin
                cp_src<=in0_o1; cp_dst<=slot_base[JAY]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd61: begin
                cp_src<=in0_o2; cp_dst<=slot_base[JAZ]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_SM_INIT; st<=S_CP_RD_REQ;
            end
            6'd62: begin
                uc_pc<=PC_JAC_XF_A; ret_code<=RET_INIT_XF; st<=S_UC_DISPATCH;
            end
            default: begin
                err_r <= 2'b10;
                st <= S_ERR;
            end
            endcase
        end
        S_DED_INIT: begin
            init_step <= init_step + 6'd1;
            case (init_step)
            6'd0: begin
                const_sel<=4'd0; const_idx<=3'd0; const_dst_addr<=slot_base[SL_P];
                const_ret<=S_DED_INIT; st<=S_CONST_WR_REQ;
            end
            6'd1: begin
                const_sel<=4'd1; const_idx<=3'd0; const_dst_addr<=slot_base[SL_R2];
                const_ret<=S_DED_INIT; st<=S_CONST_WR_REQ;
            end
            6'd2: begin
                cp_dst<=slot_base[SL_ZERO]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b1; cp_fill_val<=32'h0; cp_mask_mode<=2'd0;
                cp_ret<=S_DED_INIT; st<=S_CP_RD_REQ;
            end
            6'd3: begin
                cp_dst<=slot_base[SL_ONE]; cp_idx<=9'd0; cp_len<=wlen;
                cp_fill_en<=1'b1; cp_fill_val<=32'h0; cp_mask_mode<=2'd0;
                cp_ret<=S_DED_INIT; st<=S_CP_RD_REQ;
            end
            6'd4: begin
                cp_dst<=slot_base[SL_ONE]; cp_idx<=9'd0; cp_len<=9'd1;
                cp_fill_en<=1'b1; cp_fill_val<=32'h1; cp_mask_mode<=2'd0;
                cp_ret<=S_DED_INIT; st<=S_CP_RD_REQ;
            end
            6'd5: begin
                if (op_r == 6'd47) begin
                    cp_src<=k_ptr; cp_dst<=slot_base[SL_K]; cp_idx<=9'd0;
                    cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd1;
                    cp_ret<=S_DED_INIT; init_step<=6'd10; st<=S_CP_RD_REQ;
                end else if (op_r == 6'd51) begin
                    const_sel<=4'd4; const_idx<=3'd0;
                    const_dst_addr<=slot_base[EB0]; const_ret<=S_DED_INIT;
                    init_step<=6'd10; st<=S_CONST_WR_REQ;
                end else begin
                    cp_src<=in0_o0; cp_idx<=9'd0; cp_len<=wlen;
                    cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_DED_INIT;
                    if (op_r == 6'd50) begin
                        cp_dst<=slot_base[EB0];
                    end
                    else begin
                        cp_dst<=slot_base[EA0];
                    end
                    init_step<=6'd10; st<=S_CP_RD_REQ;
                end
            end
            6'd10: begin
                if (op_r == 6'd47) begin
                    cp_src<=in0_ptr; cp_dst<=slot_base[XL_X1]; cp_idx<=9'd0;
                    cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd2;
                    cp_ret<=S_DED_INIT; init_step<=6'd11; st<=S_CP_RD_REQ;
                end else if (op_r == 6'd51) begin
                    const_sel<=4'd5; const_idx<=3'd0;
                    const_dst_addr<=slot_base[EB1]; const_ret<=S_DED_INIT;
                    init_step<=6'd11; st<=S_CONST_WR_REQ;
                end else begin
                    cp_src<=in0_o1; cp_idx<=9'd0; cp_len<=wlen;
                    cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_DED_INIT;
                    if (op_r == 6'd50) begin
                        cp_dst<=slot_base[EB1];
                    end
                    else begin
                        cp_dst<=slot_base[EA1];
                    end
                    init_step<=6'd11; st<=S_CP_RD_REQ;
                end
            end
            6'd11: begin
                if (op_r == 6'd47) begin
                    const_sel<=4'd2; const_idx<=3'd0;
                    const_dst_addr<=slot_base[SL_A]; const_ret<=S_DED_INIT;
                    init_step<=6'd12; st<=S_CONST_WR_REQ;
                end else if (op_r == 6'd51) begin
                    const_sel<=4'd6; const_idx<=3'd0;
                    const_dst_addr<=slot_base[EB2]; const_ret<=S_DED_INIT;
                    init_step<=6'd12; st<=S_CONST_WR_REQ;
                end else begin
                    cp_src<=in0_o2; cp_idx<=9'd0; cp_len<=wlen;
                    cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_DED_INIT;
                    if (op_r == 6'd50) begin
                        cp_dst<=slot_base[EB2];
                    end
                    else begin
                        cp_dst<=slot_base[EA2];
                    end
                    init_step<=6'd12; st<=S_CP_RD_REQ;
                end
            end
            6'd12: begin
                if (op_r == 6'd47) begin
                    cp_mask_mode<=2'd0; st<=S_START_ROUTINE;
                end else if (op_r == 6'd51) begin
                    const_sel<=4'd7; const_idx<=3'd0;
                    const_dst_addr<=slot_base[EB3]; const_ret<=S_DED_INIT;
                    init_step<=6'd13; st<=S_CONST_WR_REQ;
                end else begin
                    cp_src<=in0_o3; cp_idx<=9'd0; cp_len<=wlen;
                    cp_fill_en<=1'b0; cp_mask_mode<=2'd0; cp_ret<=S_DED_INIT;
                    if (op_r == 6'd50) begin
                        cp_dst<=slot_base[EB3];
                    end
                    else begin
                        cp_dst<=slot_base[EA3];
                    end
                    init_step<=6'd13; st<=S_CP_RD_REQ;
                end
            end
            6'd13: begin
                if (op_r == 6'd48) begin
                    cp_src<=in1_o0; cp_dst<=slot_base[EB0]; cp_idx<=9'd0;
                    cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                    cp_ret<=S_DED_INIT; init_step<=6'd14; st<=S_CP_RD_REQ;
                end else if ((op_r == 6'd49) || (op_r == 6'd50) ||
                             (op_r == 6'd51)) begin
                    const_sel<=4'd3; const_idx<=3'd0;
                    const_dst_addr<=slot_base[SL_A]; const_ret<=S_DED_INIT;
                    init_step<=6'd14; st<=S_CONST_WR_REQ;
                end else begin
                    st <= S_START_ROUTINE;
                end
            end
            6'd14: begin
                if (op_r == 6'd48) begin
                    cp_src<=in1_o1; cp_dst<=slot_base[EB1]; cp_idx<=9'd0;
                    cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                    cp_ret<=S_DED_INIT; init_step<=6'd15; st<=S_CP_RD_REQ;
                end else if ((op_r == 6'd50) || (op_r == 6'd51)) begin
                    cp_src<=k_ptr; cp_dst<=slot_base[SL_K]; cp_idx<=9'd0;
                    cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                    cp_ret<=S_DED_INIT; init_step<=6'd15; st<=S_CP_RD_REQ;
                end else begin
                    st <= S_START_ROUTINE;
                end
            end
            6'd15: begin
                if (op_r == 6'd48) begin
                    cp_src<=in1_o2; cp_dst<=slot_base[EB2]; cp_idx<=9'd0;
                    cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                    cp_ret<=S_DED_INIT; init_step<=6'd16; st<=S_CP_RD_REQ;
                end else begin
                    st <= S_START_ROUTINE;
                end
            end
            6'd16: begin
                cp_src<=in1_o3; cp_dst<=slot_base[EB3]; cp_idx<=9'd0;
                cp_len<=wlen; cp_fill_en<=1'b0; cp_mask_mode<=2'd0;
                cp_ret<=S_DED_INIT; init_step<=6'd17; st<=S_CP_RD_REQ;
            end
            6'd17: begin
                const_sel<=4'd3; const_idx<=3'd0;
                const_dst_addr<=slot_base[SL_A]; const_ret<=S_DED_INIT;
                init_step<=6'd18; st<=S_CONST_WR_REQ;
            end
            6'd18: st <= S_START_ROUTINE;
            default: begin
                err_r <= 2'b10;
                st <= S_ERR;
            end
            endcase
        end
        S_CONST_WR_REQ: begin
            if (m_vec_req_ready[0]) begin
                if (({6'd0, const_idx} + 9'd1) == wlen) begin
                    st <= const_ret;
                end else begin
                    const_idx <= const_idx + 3'd1;
                    const_dst_addr <= const_dst_addr + {{(ACC_AW-1){1'b0}}, 1'b1};
                end
            end
        end
        S_CP_RD_REQ: begin
            if (cp_fill_en) begin cp_data <= cp_fill_val; st <= S_CP_WR_REQ; end
            else if (m_vec_req_ready[0]) begin
                st <= S_CP_RD_WAIT;
            end
        end
        S_CP_RD_WAIT: begin
            if (m_vec_rsp_valid[0]) begin
                if ((cp_mask_mode == 2'd1) && (cp_idx == 9'd0))
                    cp_data <= rsp_word & 32'hfffffff8;
                else if ((cp_mask_mode == 2'd1) && (cp_idx == 9'd7))
                    cp_data <= (rsp_word & 32'h7fffffff) | 32'h40000000;
                else if ((cp_mask_mode == 2'd2) && (cp_idx == 9'd7))
                    cp_data <= rsp_word & 32'h7fffffff;
                else begin
                    cp_data <= rsp_word;
                end
                st <= S_CP_WR_REQ;
            end
        end
        S_CP_WR_REQ: begin
            if (m_vec_req_ready[0]) begin
                if (cp_idx == (cp_len - 9'd1)) begin
                    cp_mask_mode <= 2'd0; st <= cp_ret;
                end else begin
                    cp_idx <= cp_idx + 9'd1; st <= S_CP_RD_REQ;
                end
            end
        end
        S_UC_DISPATCH: begin
            case (uc_op)
            UOP_RET: begin
                case (ret_code)
                RET_INIT_XF:  st <= S_START_ROUTINE;
                RET_ROUTINE:  st <= S_OUT_XFORM;
                RET_OUT:      st <= S_OUT_COPY0;
                RET_OUT_NEW:  st <= S_OUT_NEW_START;
                RET_PM_DBL:   st <= S_PM_AFTER_DBL;
                RET_PM_ADD:   st <= S_PM_AFTER_ADD;
                RET_PM_SET: begin
                    acc_inf <= 1'b0; st <= S_PM_ADV;
                end
                RET_XL_SWAP_PRE:  st <= S_XL_LADDER;
                RET_XL_LADDER:    st <= S_XL_SWAP_POST;
                RET_XL_SWAP_POST: st <= S_XL_ADV;
                RET_XL_DONE:      st <= S_OUT_NEW_START;
                RET_ED_DBL:       st <= S_EPM_AFTER_DBL;
                RET_ED_ADD:       st <= S_EPM_ADV;
                RET_XL_START: begin
                    bit_idx <= 14'd254; st <= S_XL_BIT_REQ;
                end
                RET_ED_PM_START: begin
                    bit_idx <= kbits - 14'd1; st <= S_EPM_BIT_REQ;
                end
                RET_XF_JADD: begin
                    uc_pc <= PC_JAC_ADD; ret_code <= RET_ROUTINE;
                    st <= S_UC_DISPATCH;
                end
                RET_XF_JDBL: begin
                    uc_pc <= PC_JAC_DBL; ret_code <= RET_ROUTINE;
                    st <= S_UC_DISPATCH;
                end
                RET_XF_J2AFF: begin
                    uc_pc <= PC_JAC_AFF_CONV; ret_code <= RET_OUT_NEW;
                    st <= S_UC_DISPATCH;
                end
                RET_XF_JPM: begin
                    bit_idx <= kbits - 14'd1;
                    acc_inf <= 1'b1;
                    st <= S_PM_BIT_REQ;
                end
                RET_ED_XF_ADD: begin
                    uc_pc <= PC_ED_ADD; ret_code <= RET_ROUTINE;
                    st <= S_UC_DISPATCH;
                end
                RET_ED_XF_DBL: begin
                    uc_pc <= PC_ED_DBL; ret_code <= RET_ROUTINE;
                    st <= S_UC_DISPATCH;
                end
                RET_ED_XF_AFF: begin
                    uc_pc <= PC_ED_AFF_CONV; ret_code <= RET_OUT_NEW;
                    st <= S_UC_DISPATCH;
                end
                default: st <= S_ERR;
                endcase
            end
            UOP_INF: begin
                if (ret_code == RET_PM_DBL) begin
                    acc_inf <= 1'b1; st <= S_PM_DISPATCH;
                end else if (ret_code == RET_PM_ADD) begin
                    acc_inf <= 1'b1; st <= S_PM_AFTER_ADD;
                end else begin
                    err_r <= 2'b11; st <= S_ERR;
                end
            end
            UOP_CHKZ: begin chk_idx <= 9'd0; st <= S_UC_CHK_REQ; end
            UOP_INV: begin st <= S_UC_INV_REQ; end
            UOP_ERR: begin err_r <= 2'b11; st <= S_ERR; end
            default: begin st <= S_UC_MMUL_REQ; end
            endcase
        end
        S_UC_MMUL_REQ: st <= S_UC_MMUL_WAIT;
        S_UC_MMUL_WAIT: begin
            if (mmul_done) begin
                if (mmul_error != 2'b00) begin
                    err_r <= mmul_error; st <= S_ERR;
                end else begin
                    uc_pc <= uc_pc + 9'd1; st <= S_UC_DISPATCH;
                end
            end
        end
        S_UC_INV_REQ: st <= S_UC_INV_WAIT;
        S_UC_INV_WAIT: begin
            if (inv_done) begin
                if (inv_error != 2'b00) begin
                    err_r <= inv_error; st <= S_ERR;
                end else begin
                    uc_pc <= uc_pc + 9'd1; st <= S_UC_DISPATCH;
                end
            end
        end
        S_UC_CHK_REQ: begin
            if (m_vec_req_ready[0]) begin
                st <= S_UC_CHK_WAIT;
            end
        end
        S_UC_CHK_WAIT: begin
            if (m_vec_rsp_valid[0]) begin
                if (rsp_word != 32'h0) begin
                    uc_pc <= uc_pc + 9'd1; st <= S_UC_DISPATCH;
                end else if (chk_idx == (wlen - 9'd1)) begin
                    uc_pc <= uc_tgt; st <= S_UC_DISPATCH;
                end else begin
                    chk_idx <= chk_idx + 9'd1; st <= S_UC_CHK_REQ;
                end
            end
        end
        S_START_ROUTINE: begin
            case (op_r)
            6'd40: begin uc_pc<=PC_ADD; ret_code<=RET_ROUTINE; st<=S_UC_DISPATCH; end
            6'd41: begin uc_pc<=PC_DBL; ret_code<=RET_ROUTINE; st<=S_UC_DISPATCH; end
            6'd42: begin
                if ((kbits == 14'd0) || (kbits > {wlen, 5'd0})) begin
                    err_r <= 2'b10; st <= S_ERR;
                end else begin
                    bit_idx <= kbits - 14'd1;
                    acc_inf <= 1'b1; st <= S_PM_BIT_REQ;
                end
            end
            6'd43: begin
                uc_pc<=PC_JAC_XFORM_PADD; ret_code<=RET_XF_JADD; st<=S_UC_DISPATCH;
            end
            6'd44: begin
                uc_pc<=PC_JAC_XFORM3; ret_code<=RET_XF_JDBL; st<=S_UC_DISPATCH;
            end
            6'd45: begin
                if ((kbits == 14'd0) || (kbits > {wlen, 5'd0})) begin
                    err_r <= 2'b10; st <= S_ERR;
                end else begin
                    uc_pc<=PC_JAC_XFORM_PADD; ret_code<=RET_XF_JPM; st<=S_UC_DISPATCH;
                end
            end
            6'd46: begin
                uc_pc<=PC_JAC_XFORM3; ret_code<=RET_XF_J2AFF; st<=S_UC_DISPATCH;
            end
            6'd47: begin
                uc_pc<=PC_XL_INIT; ret_code<=RET_XL_START; st<=S_UC_DISPATCH;
            end
            6'd48: begin
                uc_pc<=PC_ED_XFORM_AB; ret_code<=RET_ED_XF_ADD; st<=S_UC_DISPATCH;
            end
            6'd49: begin
                uc_pc<=PC_ED_XFORM_A4; ret_code<=RET_ED_XF_DBL; st<=S_UC_DISPATCH;
            end
            6'd50: begin
                if ((kbits == 14'd0) || (kbits > 14'd256)) begin
                    err_r <= 2'b10; st <= S_ERR;
                end else begin
                    uc_pc<=PC_ED_PM_INIT; ret_code<=RET_ED_PM_START; st<=S_UC_DISPATCH;
                end
            end
            6'd51: begin
                if ((kbits == 14'd0) || (kbits > 14'd256)) begin
                    err_r <= 2'b10; st <= S_ERR;
                end else begin
                    uc_pc<=PC_ED_PM_INIT; ret_code<=RET_ED_PM_START; st<=S_UC_DISPATCH;
                end
            end
            6'd52: begin
                uc_pc<=PC_ED_XFORM_A4; ret_code<=RET_ED_XF_AFF; st<=S_UC_DISPATCH;
            end
            6'd53: begin
                uc_pc<=PC_JAC_XFORM_PADD; ret_code<=RET_XF_JADD; st<=S_UC_DISPATCH;
            end
            6'd54: begin
                uc_pc<=PC_JAC_XFORM3; ret_code<=RET_XF_JDBL; st<=S_UC_DISPATCH;
            end
            6'd55: begin
                if ((kbits == 14'd0) || (kbits > 14'd256)) begin
                    err_r <= 2'b10; st <= S_ERR;
                end else begin
                    uc_pc<=PC_JAC_XFORM_PADD; ret_code<=RET_XF_JPM; st<=S_UC_DISPATCH;
                end
            end
            6'd56: begin
                if ((kbits == 14'd0) || (kbits > 14'd256)) begin
                    err_r <= 2'b10; st <= S_ERR;
                end else begin
                    uc_pc<=PC_JAC_XFORM_PADD; ret_code<=RET_XF_JPM; st<=S_UC_DISPATCH;
                end
            end
            6'd57: begin
                uc_pc<=PC_JAC_XFORM3; ret_code<=RET_XF_J2AFF; st<=S_UC_DISPATCH;
            end
            default: begin err_r <= 2'b10; st <= S_ERR; end
            endcase
        end
        S_OUT_XFORM: begin
            if (op_r <= 6'd42) begin
                uc_pc <= PC_CONV_OUT; ret_code <= RET_OUT; st <= S_UC_DISPATCH;
            end else if ((op_r == 6'd43) || (op_r == 6'd44) ||
                         (op_r == 6'd53) || (op_r == 6'd54)) begin
                uc_pc <= PC_JAC_OUT_CONV; ret_code <= RET_OUT_NEW; st <= S_UC_DISPATCH;
            end else if ((op_r == 6'd45) || (op_r == 6'd46) ||
                         (op_r == 6'd55) || (op_r == 6'd56)) begin
                uc_pc <= PC_JAC_AFF_CONV; ret_code <= RET_OUT_NEW; st <= S_UC_DISPATCH;
            end else if ((op_r >= 6'd48) && (op_r <= 6'd51)) begin
                uc_pc <= PC_ED_OUT_CONV; ret_code <= RET_OUT_NEW; st <= S_UC_DISPATCH;
            end else begin
                err_r <= 2'b10; st <= S_ERR;
            end
        end
        S_OUT_NEW_START: begin
            out_c <= 5'd0;
            out_dst_addr <= out0_ptr;
            cp_src <= slot_base[SL_O0];
            cp_dst <= out0_ptr;
            cp_idx <= 9'd0; cp_len <= wlen;
            cp_fill_en <= 1'b0; cp_mask_mode <= 2'd0;
            cp_ret <= S_OUT_NEW_NEXT; st <= S_CP_RD_REQ;
        end
        S_OUT_NEW_NEXT: begin
            if ((out_c + 5'd1) == out_ncoords) begin
                st <= S_DONE;
            end else begin
                out_c <= out_c + 5'd1;
                cp_src <= slot_base[SL_O0 + out_c + 5'd1];
                if (op_r <= 6'd46) begin
                    if (out_c == 5'd0) begin
                        cp_dst <= out1_ptr;
                    end
                    else begin
                        cp_dst <= out2_ptr;
                    end
                end else begin
                    cp_dst <= out_dst_addr + wlen_ext;
                    out_dst_addr <= out_dst_addr + wlen_ext;
                end
                cp_idx <= 9'd0; cp_len <= wlen;
                cp_fill_en <= 1'b0; cp_mask_mode <= 2'd0;
                cp_ret <= S_OUT_NEW_NEXT; st <= S_CP_RD_REQ;
            end
        end
        S_OUT_COPY0: begin
            cp_src <= slot_base[SL_RX]; cp_dst <= ox_ptr;
            cp_idx <= 9'd0; cp_len <= wlen; cp_fill_en <= 1'b0;
            cp_mask_mode <= 2'd0; cp_ret <= S_OUT_COPY1; st <= S_CP_RD_REQ;
        end
        S_OUT_COPY1: begin
            cp_src <= slot_base[SL_RY]; cp_dst <= oy_ptr;
            cp_idx <= 9'd0; cp_len <= wlen; cp_fill_en <= 1'b0;
            cp_mask_mode <= 2'd0; cp_ret <= S_OUT_COPY2; st <= S_CP_RD_REQ;
        end
        S_OUT_COPY2: st <= S_DONE;
        S_PM_BIT_REQ: begin
            if (m_vec_req_ready[0]) begin
                st <= S_PM_BIT_WAIT;
            end
        end
        S_PM_BIT_WAIT: begin
            if (m_vec_rsp_valid[0]) begin
                cur_bit <= (rsp_word >> bit_idx[4:0]) & 32'h1;
                st <= S_PM_DISPATCH;
            end
        end
        S_PM_DISPATCH: begin
            if (acc_inf) begin
                if (cur_bit) begin
                    if ((op_r == 6'd45) || (op_r == 6'd55) || (op_r == 6'd56)) begin
                        uc_pc <= PC_JAC_SET; ret_code <= RET_PM_SET;
                        st <= S_UC_DISPATCH;
                    end else st <= S_PM_Q1;
                end else st <= S_PM_ADV;
            end else begin
                if ((op_r == 6'd45) || (op_r == 6'd55) || (op_r == 6'd56)) begin
                    uc_pc <= PC_JAC_DBL;
                end else begin
                    uc_pc <= PC_DBL;
                end
                ret_code <= RET_PM_DBL; st <= S_UC_DISPATCH;
            end
        end
        S_PM_AFTER_DBL: begin
            if (cur_bit) begin
                if ((op_r == 6'd45) || (op_r == 6'd55) || (op_r == 6'd56)) begin
                    uc_pc <= PC_JAC_ADD;
                end else begin
                    uc_pc <= PC_ADD;
                end
                ret_code <= RET_PM_ADD; st <= S_UC_DISPATCH;
            end else st <= S_PM_ADV;
        end
        S_PM_AFTER_ADD: st <= S_PM_ADV;
        S_PM_Q1: begin
            cp_src <= slot_base[SL_QX]; cp_dst <= slot_base[SL_RX];
            cp_idx <= 9'd0; cp_len <= wlen; cp_fill_en <= 1'b0;
            cp_mask_mode <= 2'd0; cp_ret <= S_PM_Q2; st <= S_CP_RD_REQ;
        end
        S_PM_Q2: begin
            cp_src <= slot_base[SL_QY]; cp_dst <= slot_base[SL_RY];
            cp_idx <= 9'd0; cp_len <= wlen; cp_fill_en <= 1'b0;
            cp_mask_mode <= 2'd0; cp_ret <= S_PM_QDONE; st <= S_CP_RD_REQ;
        end
        S_PM_QDONE: begin acc_inf <= 1'b0; st <= S_PM_ADV; end
        S_PM_ADV: begin
            if (bit_idx == 14'd0) begin
                if (acc_inf) begin err_r <= 2'b11; st <= S_ERR; end
                else begin
                    st <= S_OUT_XFORM;
                end
            end else begin
                bit_idx <= bit_idx - 14'd1; st <= S_PM_BIT_REQ;
            end
        end
        S_XL_BIT_REQ: begin
            if (m_vec_req_ready[0]) begin
                st <= S_XL_BIT_WAIT;
            end
        end
        S_XL_BIT_WAIT: begin
            if (m_vec_rsp_valid[0]) begin
                cur_bit <= (rsp_word >> bit_idx[4:0]) & 32'h1;
                if (((rsp_word >> bit_idx[4:0]) & 32'h1) != 32'h0)
                    st <= S_XL_SWAP_PRE;
                else begin
                    st <= S_XL_LADDER;
                end
            end
        end
        S_XL_SWAP_PRE: begin
            uc_pc <= PC_XL_SWAP; ret_code <= RET_XL_SWAP_PRE; st <= S_UC_DISPATCH;
        end
        S_XL_LADDER: begin
            uc_pc <= PC_XL_LADDER; ret_code <= RET_XL_LADDER; st <= S_UC_DISPATCH;
        end
        S_XL_SWAP_POST: begin
            if (cur_bit) begin
                uc_pc <= PC_XL_SWAP; ret_code <= RET_XL_SWAP_POST;
                st <= S_UC_DISPATCH;
            end else st <= S_XL_ADV;
        end
        S_XL_ADV: begin
            if (bit_idx == 14'd0) begin
                uc_pc <= PC_XL_FINAL; ret_code <= RET_XL_DONE; st <= S_UC_DISPATCH;
            end else begin
                bit_idx <= bit_idx - 14'd1; st <= S_XL_BIT_REQ;
            end
        end
        S_EPM_BIT_REQ: begin
            if (m_vec_req_ready[0]) begin
                st <= S_EPM_BIT_WAIT;
            end
        end
        S_EPM_BIT_WAIT: begin
            if (m_vec_rsp_valid[0]) begin
                cur_bit <= (rsp_word >> bit_idx[4:0]) & 32'h1;
                st <= S_EPM_DBL;
            end
        end
        S_EPM_DBL: begin
            uc_pc <= PC_ED_DBL; ret_code <= RET_ED_DBL; st <= S_UC_DISPATCH;
        end
        S_EPM_AFTER_DBL: begin
            if (cur_bit) begin
                uc_pc <= PC_ED_ADD; ret_code <= RET_ED_ADD; st <= S_UC_DISPATCH;
            end else st <= S_EPM_ADV;
        end
        S_EPM_ADV: begin
            if (bit_idx == 14'd0) begin
                st <= S_OUT_XFORM;
            end
            else begin bit_idx <= bit_idx - 14'd1; st <= S_EPM_BIT_REQ; end
        end
        S_DONE: begin done_r <= 1'b1; st <= S_IDLE; end
        S_ERR: begin done_r <= 1'b1; st <= S_IDLE; end
        default: st <= S_IDLE;
        endcase
    end
end

endmodule
