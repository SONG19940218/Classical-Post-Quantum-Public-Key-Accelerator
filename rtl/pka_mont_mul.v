//==============================================================================
// Copyright K.K.
//
// Module      : pka_mont_mul
// Description : RAM-centric single-lane Montgomery/truncated multiplier.
//               Operands a/b/m and process values t/u are held in 1R1W SRAM
//               banks and streamed one 32-bit word per cycle through the
//               shared arithmetic fabric and shared word add/sub primitive.
//               Supports MUL, FADD, FSUB, MCONST and truncated low-half MUL
//               for 1..257 words. No divider, modulo operator or multiplier
//               is instantiated locally.
//
//==============================================================================

module pka_mont_mul #(
    parameter ACC_MAX_WORDS       = 257,
    parameter ACC_AW              = 16,
    parameter VEC_LANES           = 4
) (
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire                   s_cmd_valid,
    input  wire [3:0]             s_cmd_op,
    input  wire [ACC_AW-1:0]      s_cmd_opa,
    input  wire [ACC_AW-1:0]      s_cmd_opb,
    input  wire [ACC_AW-1:0]      s_cmd_opm,
    input  wire [ACC_AW-1:0]      s_cmd_opr,
    input  wire [11:0]            s_cmd_len,
    input  wire [13:0]            s_cmd_bits,

    output wire                   m_done,
    output wire [1:0]             m_error,

    output wire [VEC_LANES-1:0]   m_vec_req_valid,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [VEC_LANES-1:0]   m_vec_req_ready,
    output wire [VEC_LANES-1:0]   m_vec_we,
    output wire [VEC_LANES*ACC_AW-1:0] m_vec_addr,
    output wire [VEC_LANES*4-1:0] m_vec_be,
    output wire [VEC_LANES*32-1:0] m_vec_wdata,
    input  wire [VEC_LANES-1:0]   m_vec_rsp_valid,
    /* verilator lint_on UNUSEDSIGNAL */
    output wire [VEC_LANES-1:0]   m_vec_rsp_ready,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [VEC_LANES*32-1:0] m_vec_rsp_rdata,
    /* verilator lint_on UNUSEDSIGNAL */

    output wire                   arith_req_valid,
    input  wire                   arith_req_ready,
    output wire [3:0]             arith_op,
    output wire [1:0]             arith_mod_sel,
    output wire [3:0]             arith_aux_d,
    output wire [4*48-1:0]        arith_a,
    output wire [4*48-1:0]        arith_b,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [4*96-1:0]        arith_rsp_data,
    /* verilator lint_on UNUSEDSIGNAL */

    output wire                   wadd_mode,
    output wire [31:0]            wadd_a,
    output wire [31:0]            wadd_b,
    output wire                   wadd_cin,
    input  wire [31:0]            wadd_res,
    input  wire                   wadd_cout,
    output wire [95:0]            wmac_a,
    output wire [95:0]            wmac_b,
    output wire [95:0]            wmac_c,
    output wire [95:0]            wmac_d,
    output wire [95:0]            wmac_e,
    input  wire [95:0]            wmac_sum
);

    localparam WORDS = ACC_MAX_WORDS;
    localparam RAM_DEPTH = WORDS + 2;
    localparam RAM_AW = 9;
    localparam integer LP_SRAM = 5;

    localparam [3:0] OP_FADD   = 4'd1;
    localparam [3:0] OP_FSUB   = 4'd2;
    localparam [3:0] OP_MCONST = 4'd3;
    localparam [3:0] OP_TRUNC  = 4'd10;

    localparam [2:0] RAM_A = 3'd0;
    localparam [2:0] RAM_B = 3'd1;
    localparam [2:0] RAM_M = 3'd2;
    localparam [2:0] RAM_T = 3'd3;
    localparam [2:0] RAM_U = 3'd4;

    localparam [5:0] S_IDLE        = 6'd0;
    localparam [5:0] S_LD_REQ      = 6'd1;
    localparam [5:0] S_LD_WAIT     = 6'd2;
    localparam [5:0] S_ZERO_T      = 6'd3;
    localparam [5:0] S_N0_A        = 6'd4;
    localparam [5:0] S_N0_B        = 6'd5;
    localparam [5:0] S_MCW_WR      = 6'd6;
    localparam [5:0] S_BI_RD       = 6'd7;
    localparam [5:0] S_BI_GET      = 6'd8;
    localparam [5:0] S_P1_RD       = 6'd9;
    localparam [5:0] S_P1_MUL      = 6'd10;
    localparam [5:0] S_P1E_RD      = 6'd11;
    localparam [5:0] S_P1E_W0      = 6'd12;
    localparam [5:0] S_P1E_W1      = 6'd13;
    localparam [5:0] S_P2_RD0      = 6'd14;
    localparam [5:0] S_P2_MUL0     = 6'd15;
    localparam [5:0] S_P2C         = 6'd16;
    localparam [5:0] S_P2_RD       = 6'd17;
    localparam [5:0] S_P2_MUL      = 6'd18;
    localparam [5:0] S_P2E_RD0     = 6'd19;
    localparam [5:0] S_P2E_W0      = 6'd20;
    localparam [5:0] S_P2E_RD1     = 6'd21;
    localparam [5:0] S_P2E_W1      = 6'd22;
    localparam [5:0] S_NXT         = 6'd23;
    localparam [5:0] S_AS_RD       = 6'd24;
    localparam [5:0] S_AS_CALC     = 6'd25;
    localparam [5:0] S_ADDM_RD     = 6'd26;
    localparam [5:0] S_ADDM_CALC   = 6'd27;
    localparam [5:0] S_SUB_PRE_RD  = 6'd28;
    localparam [5:0] S_SUB_PRE     = 6'd29;
    localparam [5:0] S_SUB_RD      = 6'd30;
    localparam [5:0] S_SUB_CALC    = 6'd31;
    localparam [5:0] S_WR_RD       = 6'd32;
    localparam [5:0] S_WR_REQ      = 6'd33;

    genvar gv;
    integer gi;

    reg [2:0] rst_sync_r;
    reg [5:0] st;
    reg [3:0] op_r;
    reg [ACC_AW-1:0] opa_r;
    reg [ACC_AW-1:0] opb_r;
    reg [ACC_AW-1:0] opm_r;
    reg [ACC_AW-1:0] opr_r;
    reg [8:0] wlen_r;
    reg [1:0] ld_bank_r;
    reg [8:0] ld_idx_r;
    reg [8:0] zero_idx_r;
    reg [8:0] oi_r;
    reg [8:0] jj_r;
    reg [8:0] wc_r;
    reg [31:0] bi_r;
    reg [31:0] m0_r;
    reg [31:0] n0_r;
    reg [31:0] nw_x_r;
    reg [31:0] nw_p1_r;
    reg [31:0] n_val_r;
    reg [31:0] n_r;
    reg [31:0] t0_r;
    reg [31:0] carry_r;
    reg [2:0] n0_cnt_r;
    reg as_carry_r;
    reg add_carry_r;
    reg p1e_carry_r;
    reg p2e_carry_r;
    reg sub_bor_r;
    reg t_hi_bit_r;
    reg use_u_r;
    reg done_r;
    reg [1:0] err_r;

    reg        ram_we [0:LP_SRAM-1];
    reg [8:0]  ram_waddr [0:LP_SRAM-1];
    reg [31:0] ram_wdata [0:LP_SRAM-1];
    reg        ram_re [0:LP_SRAM-1];
    reg [8:0]  ram_raddr [0:LP_SRAM-1];
    wire [31:0] ram_rdata [0:LP_SRAM-1];

    wire rst_n_s;
    wire is_trunc_w;
    wire [8:0] row_lim_c;
    wire [8:0] t_row_idx_c;
    wire [31:0] a_rd;
    wire [31:0] b_rd;
    wire [31:0] m_rd;
    wire [31:0] t_rd;
    wire [31:0] u_rd;
    wire [31:0] rsp_word;
    wire [31:0] arith_b_aux_c;
    wire req_valid_c;
    wire req_we_c;
    wire [ACC_AW-1:0] req_addr_c;
    wire [31:0] req_wdata_c;
    wire rsp_ready_c;
    wire [15:0] cmd_words_c;
    wire [15:0] trunc_words_c;

    reg [191:0] arith_a_c;
    reg [191:0] arith_b_c;
    reg wadd_mode_c;
    reg [31:0] wadd_a_c;
    reg [31:0] wadd_b_c;
    reg wadd_cin_c;
    reg [95:0] wmac_a_c;
    reg [95:0] wmac_b_c;
    reg [95:0] wmac_c_c;
    reg [95:0] wmac_d_c;
    reg [95:0] wmac_e_c;

    assign rst_n_s = rst_sync_r[2];
    assign is_trunc_w = (op_r == OP_TRUNC);
    assign row_lim_c = is_trunc_w ? (wlen_r - oi_r) : wlen_r;
    assign t_row_idx_c = is_trunc_w ? (jj_r + oi_r) : jj_r;
    assign a_rd = ram_rdata[RAM_A];
    assign b_rd = ram_rdata[RAM_B];
    assign m_rd = ram_rdata[RAM_M];
    assign t_rd = ram_rdata[RAM_T];
    assign u_rd = ram_rdata[RAM_U];
    assign rsp_word = m_vec_rsp_rdata[31:0];

    assign cmd_words_c = {7'd0, s_cmd_bits[13:5]} +
                         {15'd0, (s_cmd_bits[4:0] != 5'd0)};
    assign trunc_words_c = {4'd0, s_cmd_len};

    assign arith_b_aux_c = 32'd2 - nw_p1_r;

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

generate
    for (gv = 0; gv < LP_SRAM; gv = gv + 1) begin : g_mont_ram
        pka_sram_1r1w #(
            .DATA_W (32),
            .DEPTH  (RAM_DEPTH),
            .ADDR_W (RAM_AW)
        ) u_mont_ram (
            .clk   (clk),
            .we    (ram_we[gv]),
            .waddr (ram_waddr[gv]),
            .wdata (ram_wdata[gv]),
            .re    (ram_re[gv]),
            .raddr (ram_raddr[gv]),
            .rdata (ram_rdata[gv])
        );
    end
endgenerate

assign m_done  = done_r;
assign m_error = err_r;

//------------------------------------------------------------------------------
// Shared arithmetic fabric request generation (lane 0 only, 32x32 products)
//------------------------------------------------------------------------------
always @(*)
begin
    arith_a_c = 192'd0;
    arith_b_c = 192'd0;
    case (st)
    S_N0_A:
    begin
        arith_a_c[47:0] = {16'd0, m0_r};
        arith_b_c[47:0] = {16'd0, nw_x_r};
    end
    S_N0_B:
    begin
        arith_a_c[47:0] = {16'd0, nw_x_r};
        arith_b_c[47:0] = {16'd0, arith_b_aux_c};
    end
    S_P1_MUL:
    begin
        arith_a_c[47:0] = {16'd0, a_rd};
        arith_b_c[47:0] = {16'd0, bi_r};
    end
    S_P2_MUL0:
    begin
        arith_a_c[47:0] = {16'd0, t_rd};
        arith_b_c[47:0] = {16'd0, n0_r};
    end
    S_P2C:
    begin
        arith_a_c[47:0] = {16'd0, n_val_r};
        arith_b_c[47:0] = {16'd0, m0_r};
    end
    S_P2_MUL:
    begin
        arith_a_c[47:0] = {16'd0, m_rd};
        arith_b_c[47:0] = {16'd0, n_r};
    end
    default:
    begin
        arith_a_c = 192'd0;
        arith_b_c = 192'd0;
    end
    endcase
end

assign arith_req_valid = (st == S_N0_A) || (st == S_N0_B) ||
                         (st == S_P1_MUL) || (st == S_P2_MUL0) ||
                         (st == S_P2C) || (st == S_P2_MUL);
assign arith_op      = 4'd0;
assign arith_mod_sel = 2'd0;
assign arith_aux_d   = 4'd0;
assign arith_a       = arith_a_c;
assign arith_b       = arith_b_c;

//------------------------------------------------------------------------------
// Shared word add/sub issue for FADD/FSUB and conditional +/- m reduction
//------------------------------------------------------------------------------
always @(*)
begin
    wadd_mode_c = 1'b0;
    wadd_a_c    = 32'h0;
    wadd_b_c    = 32'h0;
    wadd_cin_c  = 1'b0;
    case (st)
    S_AS_CALC:
    begin
        wadd_mode_c = (op_r == OP_FSUB);
        wadd_a_c    = a_rd;
        wadd_b_c    = b_rd;
        wadd_cin_c  = as_carry_r;
    end
    S_ADDM_CALC:
    begin
        wadd_mode_c = 1'b0;
        wadd_a_c    = t_rd;
        wadd_b_c    = m_rd;
        wadd_cin_c  = add_carry_r;
    end
    S_SUB_CALC:
    begin
        wadd_mode_c = 1'b1;
        wadd_a_c    = t_rd;
        wadd_b_c    = m_rd;
        wadd_cin_c  = sub_bor_r;
    end
    default:
    begin
        wadd_mode_c = 1'b0;
        wadd_a_c    = 32'h0;
        wadd_b_c    = 32'h0;
        wadd_cin_c  = 1'b0;
    end
    endcase
end

assign wadd_mode = wadd_mode_c;
assign wadd_a    = wadd_a_c;
assign wadd_b    = wadd_b_c;
assign wadd_cin  = wadd_cin_c;

//------------------------------------------------------------------------------
// Shared 96-bit word MAC/accumulate primitive issue
//------------------------------------------------------------------------------
always @(*)
begin
    wmac_a_c = 96'd0;
    wmac_b_c = 96'd0;
    wmac_c_c = 96'd0;
    wmac_d_c = 96'd0;
    wmac_e_c = 96'd0;
    case (st)
    S_P1_MUL, S_P2_MUL:
    begin
        wmac_a_c = {64'd0, t_rd};
        wmac_b_c = {32'd0, arith_rsp_data[63:0]};
        wmac_c_c = {64'd0, carry_r};
    end
    S_P1E_W0, S_P2E_W0:
    begin
        wmac_a_c = {64'd0, t_rd};
        wmac_b_c = {64'd0, carry_r};
    end
    S_P2C:
    begin
        wmac_a_c = {64'd0, t0_r};
        wmac_b_c = {32'd0, arith_rsp_data[63:0]};
    end
    S_P2E_W1:
    begin
        wmac_a_c = {64'd0, t_rd};
        wmac_b_c = {95'd0, p2e_carry_r};
    end
    default:
    begin
        wmac_a_c = 96'd0;
        wmac_b_c = 96'd0;
        wmac_c_c = 96'd0;
        wmac_d_c = 96'd0;
        wmac_e_c = 96'd0;
    end
    endcase
end

assign wmac_a = wmac_a_c;
assign wmac_b = wmac_b_c;
assign wmac_c = wmac_c_c;
assign wmac_d = wmac_d_c;
assign wmac_e = wmac_e_c;

//------------------------------------------------------------------------------
// External memory request / response (lane 0 single-word streaming)
//------------------------------------------------------------------------------
assign req_valid_c = (st == S_LD_REQ) || (st == S_WR_REQ);
assign req_we_c    = (st == S_WR_REQ);
assign req_addr_c  = (st == S_WR_REQ) ?
                     (opr_r + {{(ACC_AW-9){1'b0}}, wc_r}) :
                     ((ld_bank_r == 2'd0) ?
                      (opa_r + {{(ACC_AW-9){1'b0}}, ld_idx_r}) :
                      (ld_bank_r == 2'd1) ?
                      (opb_r + {{(ACC_AW-9){1'b0}}, ld_idx_r}) :
                      (opm_r + {{(ACC_AW-9){1'b0}}, ld_idx_r}));
assign req_wdata_c = (st == S_WR_REQ) ? (use_u_r ? u_rd : t_rd) : 32'h0;
assign rsp_ready_c = (st == S_LD_WAIT);

generate
    for (gv = 0; gv < VEC_LANES; gv = gv + 1) begin : g_mont_vec
        if (gv == 0) begin : g_lane0
            assign m_vec_req_valid[0] = req_valid_c;
            assign m_vec_we[0]        = req_we_c;
            assign m_vec_addr[ACC_AW-1:0] = req_addr_c;
            assign m_vec_wdata[31:0]  = req_wdata_c;
            assign m_vec_rsp_ready[0] = rsp_ready_c;
        end else begin : g_lane_hi
            assign m_vec_req_valid[gv] = 1'b0;
            assign m_vec_we[gv]        = 1'b0;
            assign m_vec_addr[gv*ACC_AW + ACC_AW - 1 : gv*ACC_AW] = {ACC_AW{1'b0}};
            assign m_vec_wdata[gv*32 + 31 : gv*32] = 32'h0;
            assign m_vec_rsp_ready[gv] = 1'b0;
        end
    end
endgenerate
assign m_vec_be = {(VEC_LANES*4){1'b1}};

//------------------------------------------------------------------------------
// SRAM port control mux
//------------------------------------------------------------------------------
always @(*)
begin
    for (gi = 0; gi < LP_SRAM; gi = gi + 1)
    begin
        ram_we[gi]    = 1'b0;
        ram_waddr[gi] = 9'd0;
        ram_wdata[gi] = 32'h0;
        ram_re[gi]    = 1'b0;
        ram_raddr[gi] = 9'd0;
    end

    case (st)
    S_LD_WAIT:
    begin
        if (m_vec_rsp_valid[0])
        begin
            if (ld_bank_r == 2'd0)
            begin
                ram_we[RAM_A] = 1'b1;
                ram_waddr[RAM_A] = ld_idx_r;
                ram_wdata[RAM_A] = rsp_word;
            end
            else if (ld_bank_r == 2'd1)
            begin
                ram_we[RAM_B] = 1'b1;
                ram_waddr[RAM_B] = ld_idx_r;
                ram_wdata[RAM_B] = rsp_word;
            end
            else
            begin
                ram_we[RAM_M] = 1'b1;
                ram_waddr[RAM_M] = ld_idx_r;
                ram_wdata[RAM_M] = rsp_word;
            end
        end
    end
    S_ZERO_T:
    begin
        ram_we[RAM_T] = 1'b1;
        ram_waddr[RAM_T] = zero_idx_r;
        ram_wdata[RAM_T] = 32'h0;
    end
    S_MCW_WR:
    begin
        ram_we[RAM_T] = 1'b1;
        ram_waddr[RAM_T] = 9'd0;
        ram_wdata[RAM_T] = n0_r;
    end
    S_BI_RD:
    begin
        ram_re[RAM_B] = 1'b1;
        ram_raddr[RAM_B] = oi_r;
    end
    S_P1_RD:
    begin
        ram_re[RAM_A] = 1'b1;
        ram_raddr[RAM_A] = jj_r;
        ram_re[RAM_T] = 1'b1;
        ram_raddr[RAM_T] = t_row_idx_c;
    end
    S_P1_MUL:
    begin
        if (arith_req_ready)
        begin
            ram_we[RAM_T] = 1'b1;
            ram_waddr[RAM_T] = t_row_idx_c;
            ram_wdata[RAM_T] = wmac_sum[31:0];
        end
    end
    S_P1E_RD:
    begin
        ram_re[RAM_T] = 1'b1;
        ram_raddr[RAM_T] = wlen_r;
    end
    S_P1E_W0:
    begin
        ram_we[RAM_T] = 1'b1;
        ram_waddr[RAM_T] = wlen_r;
        ram_wdata[RAM_T] = wmac_sum[31:0];
    end
    S_P1E_W1:
    begin
        ram_we[RAM_T] = 1'b1;
        ram_waddr[RAM_T] = wlen_r + 9'd1;
        ram_wdata[RAM_T] = {31'd0, p1e_carry_r};
    end
    S_P2_RD0:
    begin
        ram_re[RAM_T] = 1'b1;
        ram_raddr[RAM_T] = 9'd0;
    end
    S_P2_RD:
    begin
        ram_re[RAM_M] = 1'b1;
        ram_raddr[RAM_M] = jj_r;
        ram_re[RAM_T] = 1'b1;
        ram_raddr[RAM_T] = jj_r;
    end
    S_P2_MUL:
    begin
        if (arith_req_ready)
        begin
            ram_we[RAM_T] = 1'b1;
            ram_waddr[RAM_T] = jj_r - 9'd1;
            ram_wdata[RAM_T] = wmac_sum[31:0];
        end
    end
    S_P2E_RD0:
    begin
        ram_re[RAM_T] = 1'b1;
        ram_raddr[RAM_T] = wlen_r;
    end
    S_P2E_W0:
    begin
        ram_we[RAM_T] = 1'b1;
        ram_waddr[RAM_T] = wlen_r - 9'd1;
        ram_wdata[RAM_T] = wmac_sum[31:0];
    end
    S_P2E_RD1:
    begin
        ram_re[RAM_T] = 1'b1;
        ram_raddr[RAM_T] = wlen_r + 9'd1;
    end
    S_P2E_W1:
    begin
        ram_we[RAM_T] = 1'b1;
        ram_waddr[RAM_T] = wlen_r;
        ram_wdata[RAM_T] = wmac_sum[31:0];
    end
    S_AS_RD:
    begin
        ram_re[RAM_A] = 1'b1;
        ram_raddr[RAM_A] = wc_r;
        ram_re[RAM_B] = 1'b1;
        ram_raddr[RAM_B] = wc_r;
    end
    S_AS_CALC:
    begin
        ram_we[RAM_T] = 1'b1;
        ram_waddr[RAM_T] = wc_r;
        ram_wdata[RAM_T] = wadd_res;
    end
    S_ADDM_RD:
    begin
        ram_re[RAM_T] = 1'b1;
        ram_raddr[RAM_T] = wc_r;
        ram_re[RAM_M] = 1'b1;
        ram_raddr[RAM_M] = wc_r;
    end
    S_ADDM_CALC:
    begin
        ram_we[RAM_T] = 1'b1;
        ram_waddr[RAM_T] = wc_r;
        ram_wdata[RAM_T] = wadd_res;
    end
    S_SUB_PRE_RD:
    begin
        ram_re[RAM_T] = 1'b1;
        ram_raddr[RAM_T] = wlen_r;
    end
    S_SUB_RD:
    begin
        ram_re[RAM_T] = 1'b1;
        ram_raddr[RAM_T] = wc_r;
        ram_re[RAM_M] = 1'b1;
        ram_raddr[RAM_M] = wc_r;
    end
    S_SUB_CALC:
    begin
        ram_we[RAM_U] = 1'b1;
        ram_waddr[RAM_U] = wc_r;
        ram_wdata[RAM_U] = wadd_res;
    end
    S_WR_RD:
    begin
        if (use_u_r)
        begin
            ram_re[RAM_U] = 1'b1;
            ram_raddr[RAM_U] = wc_r;
        end
        else
        begin
            ram_re[RAM_T] = 1'b1;
            ram_raddr[RAM_T] = wc_r;
        end
    end
    default:
    begin
    end
    endcase
end

//------------------------------------------------------------------------------
// Main control sequencer
//------------------------------------------------------------------------------
always @(posedge clk or negedge rst_n_s)
begin
    if (!rst_n_s)
    begin
        st          <= S_IDLE;
        op_r        <= 4'd0;
        opa_r       <= {ACC_AW{1'b0}};
        opb_r       <= {ACC_AW{1'b0}};
        opm_r       <= {ACC_AW{1'b0}};
        opr_r       <= {ACC_AW{1'b0}};
        wlen_r      <= 9'd0;
        ld_bank_r   <= 2'd0;
        ld_idx_r    <= 9'd0;
        zero_idx_r  <= 9'd0;
        oi_r        <= 9'd0;
        jj_r        <= 9'd0;
        wc_r        <= 9'd0;
        bi_r        <= 32'd0;
        m0_r        <= 32'd0;
        n0_r        <= 32'd0;
        nw_x_r      <= 32'd0;
        nw_p1_r     <= 32'd0;
        n_val_r     <= 32'd0;
        n_r         <= 32'd0;
        t0_r        <= 32'd0;
        carry_r     <= 32'd0;
        n0_cnt_r    <= 3'd0;
        as_carry_r  <= 1'b0;
        add_carry_r <= 1'b0;
        p1e_carry_r <= 1'b0;
        p2e_carry_r <= 1'b0;
        sub_bor_r   <= 1'b0;
        t_hi_bit_r  <= 1'b0;
        use_u_r     <= 1'b0;
        done_r      <= 1'b0;
        err_r       <= 2'b00;
    end
    else
    begin
        done_r <= 1'b0;
        case (st)
        S_IDLE:
        begin
            err_r   <= 2'b00;
            use_u_r <= 1'b0;
            if (s_cmd_valid)
            begin
                op_r      <= s_cmd_op;
                opa_r     <= s_cmd_opa;
                opb_r     <= s_cmd_opb;
                opm_r     <= s_cmd_opm;
                opr_r     <= s_cmd_opr;
                ld_bank_r <= 2'd0;
                ld_idx_r  <= 9'd0;
                if (s_cmd_op == OP_TRUNC)
                begin
                    if ((s_cmd_len == 12'd0) ||
                        (trunc_words_c > WORDS))
                    begin
                        err_r  <= 2'b10;
                        done_r <= 1'b1;
                        st     <= S_IDLE;
                    end
                    else
                    begin
                        wlen_r <= trunc_words_c[8:0];
                        st     <= S_LD_REQ;
                    end
                end
                else
                begin
                    if ((s_cmd_bits == 14'd0) ||
                        (cmd_words_c > WORDS))
                    begin
                        err_r  <= 2'b01;
                        done_r <= 1'b1;
                        st     <= S_IDLE;
                    end
                    else
                    begin
                        wlen_r <= cmd_words_c[8:0];
                        st     <= S_LD_REQ;
                    end
                end
            end
        end
        S_LD_REQ:
        begin
            if (m_vec_req_ready[0])
            begin
                st <= S_LD_WAIT;
            end
        end
        S_LD_WAIT:
        begin
            if (m_vec_rsp_valid[0])
            begin
                if ((ld_bank_r == 2'd2) && (ld_idx_r == 9'd0))
                begin
                    m0_r <= rsp_word;
                end
                if (ld_idx_r == (wlen_r - 9'd1))
                begin
                    if (ld_bank_r == 2'd0)
                    begin
                        ld_bank_r <= 2'd1;
                        ld_idx_r  <= 9'd0;
                        st        <= S_LD_REQ;
                    end
                    else if (ld_bank_r == 2'd1)
                    begin
                        if (is_trunc_w)
                        begin
                            zero_idx_r <= 9'd0;
                            st         <= S_ZERO_T;
                        end
                        else
                        begin
                            ld_bank_r <= 2'd2;
                            ld_idx_r  <= 9'd0;
                            st        <= S_LD_REQ;
                        end
                    end
                    else
                    begin
                        if ((op_r == OP_FADD) || (op_r == OP_FSUB))
                        begin
                            wc_r       <= 9'd0;
                            as_carry_r <= 1'b0;
                            st         <= S_AS_RD;
                        end
                        else
                        begin
                            zero_idx_r <= 9'd0;
                            st         <= S_ZERO_T;
                        end
                    end
                end
                else
                begin
                    ld_idx_r <= ld_idx_r + 9'd1;
                    st       <= S_LD_REQ;
                end
            end
        end
        S_ZERO_T:
        begin
            if (zero_idx_r == (wlen_r + 9'd1))
            begin
                if (is_trunc_w)
                begin
                    oi_r <= 9'd0;
                    st   <= S_BI_RD;
                end
                else
                begin
                    nw_x_r   <= 32'd1;
                    n0_cnt_r <= 3'd0;
                    nw_p1_r  <= 32'd0;
                    st       <= S_N0_A;
                end
            end
            else
            begin
                zero_idx_r <= zero_idx_r + 9'd1;
            end
        end
        S_N0_A:
        begin
            if (arith_req_ready)
            begin
                nw_p1_r <= arith_rsp_data[31:0];
                st      <= S_N0_B;
            end
        end
        S_N0_B:
        begin
            if (arith_req_ready)
            begin
                if (n0_cnt_r == 3'd4)
                begin
                    n0_r <= 32'd0 - arith_rsp_data[31:0];
                    if (op_r == OP_MCONST)
                    begin
                        st <= S_MCW_WR;
                    end
                    else
                    begin
                        oi_r <= 9'd0;
                        st   <= S_BI_RD;
                    end
                end
                else
                begin
                    nw_x_r   <= arith_rsp_data[31:0];
                    n0_cnt_r <= n0_cnt_r + 3'd1;
                    st       <= S_N0_A;
                end
            end
        end
        S_MCW_WR:
        begin
            use_u_r <= 1'b0;
            wc_r    <= 9'd0;
            st      <= S_WR_RD;
        end
        S_BI_RD:
        begin
            st <= S_BI_GET;
        end
        S_BI_GET:
        begin
            bi_r    <= b_rd;
            carry_r <= 32'd0;
            jj_r    <= 9'd0;
            st      <= S_P1_RD;
        end
        S_P1_RD:
        begin
            st <= S_P1_MUL;
        end
        S_P1_MUL:
        begin
            if (arith_req_ready)
            begin
                carry_r <= wmac_sum[63:32];
                if (jj_r == (row_lim_c - 9'd1))
                begin
                    if (is_trunc_w)
                    begin
                        if (oi_r == (wlen_r - 9'd1))
                        begin
                            use_u_r <= 1'b0;
                            wc_r    <= 9'd0;
                            st      <= S_WR_RD;
                        end
                        else
                        begin
                            oi_r <= oi_r + 9'd1;
                            st   <= S_BI_RD;
                        end
                    end
                    else
                    begin
                        st <= S_P1E_RD;
                    end
                end
                else
                begin
                    jj_r <= jj_r + 9'd1;
                    st   <= S_P1_RD;
                end
            end
        end
        S_P1E_RD:
        begin
            st <= S_P1E_W0;
        end
        S_P1E_W0:
        begin
            p1e_carry_r <= wmac_sum[32];
            st          <= S_P1E_W1;
        end
        S_P1E_W1:
        begin
            st <= S_P2_RD0;
        end
        S_P2_RD0:
        begin
            st <= S_P2_MUL0;
        end
        S_P2_MUL0:
        begin
            if (arith_req_ready)
            begin
                t0_r    <= t_rd;
                n_val_r <= arith_rsp_data[31:0];
                st      <= S_P2C;
            end
        end
        S_P2C:
        begin
            if (arith_req_ready)
            begin
                n_r     <= n_val_r;
                carry_r <= wmac_sum[63:32];
                if (wlen_r == 9'd1)
                begin
                    st <= S_P2E_RD0;
                end
                else
                begin
                    jj_r <= 9'd1;
                    st   <= S_P2_RD;
                end
            end
        end
        S_P2_RD:
        begin
            st <= S_P2_MUL;
        end
        S_P2_MUL:
        begin
            if (arith_req_ready)
            begin
                carry_r <= wmac_sum[63:32];
                if (jj_r == (wlen_r - 9'd1))
                begin
                    st <= S_P2E_RD0;
                end
                else
                begin
                    jj_r <= jj_r + 9'd1;
                    st   <= S_P2_RD;
                end
            end
        end
        S_P2E_RD0:
        begin
            st <= S_P2E_W0;
        end
        S_P2E_W0:
        begin
            p2e_carry_r <= wmac_sum[32];
            st          <= S_P2E_RD1;
        end
        S_P2E_RD1:
        begin
            st <= S_P2E_W1;
        end
        S_P2E_W1:
        begin
            st <= S_NXT;
        end
        S_NXT:
        begin
            if (oi_r == (wlen_r - 9'd1))
            begin
                sub_bor_r <= 1'b0;
                wc_r      <= 9'd0;
                st        <= S_SUB_PRE_RD;
            end
            else
            begin
                oi_r <= oi_r + 9'd1;
                st   <= S_BI_RD;
            end
        end
        S_AS_RD:
        begin
            st <= S_AS_CALC;
        end
        S_AS_CALC:
        begin
            as_carry_r <= wadd_cout;
            if (wc_r == (wlen_r - 9'd1))
            begin
                if (op_r == OP_FSUB)
                begin
                    if (wadd_cout)
                    begin
                        add_carry_r <= 1'b0;
                        wc_r        <= 9'd0;
                        st          <= S_ADDM_RD;
                    end
                    else
                    begin
                        use_u_r <= 1'b0;
                        wc_r    <= 9'd0;
                        st      <= S_WR_RD;
                    end
                end
                else
                begin
                    sub_bor_r <= 1'b0;
                    wc_r      <= 9'd0;
                    st        <= S_SUB_RD;
                end
            end
            else
            begin
                wc_r <= wc_r + 9'd1;
                st   <= S_AS_RD;
            end
        end
        S_ADDM_RD:
        begin
            st <= S_ADDM_CALC;
        end
        S_ADDM_CALC:
        begin
            add_carry_r <= wadd_cout;
            if (wc_r == (wlen_r - 9'd1))
            begin
                use_u_r <= 1'b0;
                wc_r    <= 9'd0;
                st      <= S_WR_RD;
            end
            else
            begin
                wc_r <= wc_r + 9'd1;
                st   <= S_ADDM_RD;
            end
        end
        S_SUB_PRE_RD:
        begin
            st <= S_SUB_PRE;
        end
        S_SUB_PRE:
        begin
            t_hi_bit_r <= t_rd[0];
            wc_r       <= 9'd0;
            sub_bor_r  <= 1'b0;
            st         <= S_SUB_RD;
        end
        S_SUB_RD:
        begin
            st <= S_SUB_CALC;
        end
        S_SUB_CALC:
        begin
            sub_bor_r <= wadd_cout;
            if (wc_r == (wlen_r - 9'd1))
            begin
                if (op_r == OP_FADD)
                begin
                    use_u_r <= as_carry_r | (~wadd_cout);
                end
                else
                begin
                    use_u_r <= t_hi_bit_r | (~wadd_cout);
                end
                wc_r <= 9'd0;
                st   <= S_WR_RD;
            end
            else
            begin
                wc_r <= wc_r + 9'd1;
                st   <= S_SUB_RD;
            end
        end
        S_WR_RD:
        begin
            st <= S_WR_REQ;
        end
        S_WR_REQ:
        begin
            if (m_vec_req_ready[0])
            begin
                if (wc_r == (wlen_r - 9'd1))
                begin
                    done_r <= 1'b1;
                    st     <= S_IDLE;
                end
                else
                begin
                    wc_r <= wc_r + 9'd1;
                    st   <= S_WR_RD;
                end
            end
        end
        default:
        begin
            st <= S_IDLE;
        end
        endcase
    end
end

endmodule
