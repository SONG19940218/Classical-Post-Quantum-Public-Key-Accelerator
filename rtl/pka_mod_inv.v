//==============================================================================
// Copyright K.K.
//
// Module      : pka_mod_inv
// Description : RAM-centric modular inverse engine. Operands and all process
//               values (u, v, x1, x2, y1, y2, temporary) are held in 1R1W
//               SRAM banks and processed one 32-bit word per cycle through the
//               shared word-level add/sub, compare and shift primitives of
//               pka_bignum_basic_unit. Supports odd and even moduli and
//               operand widths up to 257 x 32-bit words. No divider, modulo
//               operator, multiplier or wide register array is used.
//
//==============================================================================

module pka_mod_inv #(
    parameter ACC_AW              = 16,
    parameter MODINV_WORDS        = 257,
    parameter VEC_LANES           = 4
) (
    input  wire                        clk,
    input  wire                        rst_n,

    input  wire                        s_cmd_valid,
    input  wire [ACC_AW-1:0]           s_cmd_opa,
    input  wire [ACC_AW-1:0]           s_cmd_opb,
    input  wire [ACC_AW-1:0]           s_cmd_opr,
    input  wire [8:0]                  s_cmd_wlen,

    output wire                        m_done,
    output wire [1:0]                  m_error,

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

    output wire                        wadd_mode,
    output wire [31:0]                 wadd_a,
    output wire [31:0]                 wadd_b,
    output wire                        wadd_cin,
    input  wire [31:0]                 wadd_res,
    input  wire                        wadd_cout,
    output wire [1:0]                  wcmp_state_in,
    output wire [31:0]                 wcmp_a,
    output wire [31:0]                 wcmp_b,
    input  wire [1:0]                  wcmp_state_out,
    output wire [63:0]                 wsh_in,
    output wire [4:0]                  wsh_amt,
    output wire                        wsh_dir,
    input  wire [31:0]                 wsh_out
);

    localparam CW_WORDS = MODINV_WORDS + 1;
    localparam RAM_DEPTH = CW_WORDS;
    localparam RAM_AW = 9;
    localparam integer LP_SRAM = 9;

    localparam [3:0] RAM_A   = 4'd0;
    localparam [3:0] RAM_M   = 4'd1;
    localparam [3:0] RAM_U   = 4'd2;
    localparam [3:0] RAM_V   = 4'd3;
    localparam [3:0] RAM_X1  = 4'd4;
    localparam [3:0] RAM_X2  = 4'd5;
    localparam [3:0] RAM_Y1  = 4'd6;
    localparam [3:0] RAM_Y2  = 4'd7;
    localparam [3:0] RAM_TMP = 4'd8;

    localparam [2:0] TGT_U   = 3'd0;
    localparam [2:0] TGT_V   = 3'd1;
    localparam [2:0] TGT_X1  = 3'd2;
    localparam [2:0] TGT_X2  = 3'd3;
    localparam [2:0] TGT_Y1  = 3'd4;
    localparam [2:0] TGT_Y2  = 3'd5;
    localparam [2:0] TGT_TMP = 3'd6;

    localparam [3:0] SRC_NONE = 4'd0;
    localparam [3:0] SRC_M    = 4'd1;
    localparam [3:0] SRC_A    = 4'd2;
    localparam [3:0] SRC_U    = 4'd3;
    localparam [3:0] SRC_V    = 4'd4;
    localparam [3:0] SRC_X1   = 4'd5;
    localparam [3:0] SRC_X2   = 4'd6;
    localparam [3:0] SRC_Y1   = 4'd7;
    localparam [3:0] SRC_Y2   = 4'd8;

    localparam [3:0] NXT_STEP      = 4'd0;
    localparam [3:0] NXT_USUB_X    = 4'd1;
    localparam [3:0] NXT_USUB_Y    = 4'd2;
    localparam [3:0] NXT_VSUB_X    = 4'd3;
    localparam [3:0] NXT_VSUB_Y    = 4'd4;
    localparam [3:0] NXT_UE_Y      = 4'd5;
    localparam [3:0] NXT_UE_U      = 4'd6;
    localparam [3:0] NXT_VE_Y      = 4'd7;
    localparam [3:0] NXT_VE_U      = 4'd8;
    localparam [3:0] NXT_FIX_CHK   = 4'd9;

    localparam [4:0] S_IDLE         = 5'd0;
    localparam [4:0] S_INIT_ZERO    = 5'd1;
    localparam [4:0] S_LDA_REQ      = 5'd2;
    localparam [4:0] S_LDA_WAIT     = 5'd3;
    localparam [4:0] S_LDM_REQ      = 5'd4;
    localparam [4:0] S_LDM_WAIT     = 5'd5;
    localparam [4:0] S_INIT_DONE    = 5'd6;
    localparam [4:0] S_CHK          = 5'd7;
    localparam [4:0] S_CMP_RD       = 5'd8;
    localparam [4:0] S_CMP_LOOP     = 5'd9;
    localparam [4:0] S_OP_RD        = 5'd10;
    localparam [4:0] S_OP_RUN       = 5'd11;
    localparam [4:0] S_OP_FLUSH     = 5'd12;
    localparam [4:0] S_OP_DONE      = 5'd13;
    localparam [4:0] S_FIX_COPY_RD  = 5'd14;
    localparam [4:0] S_FIX_COPY_LOOP= 5'd15;
    localparam [4:0] S_FIX_CHK      = 5'd16;
    localparam [4:0] S_FIX_CMP_RD   = 5'd17;
    localparam [4:0] S_FIX_CMP_LOOP = 5'd18;
    localparam [4:0] S_ST_RD        = 5'd19;
    localparam [4:0] S_ST_REQ       = 5'd20;
    localparam [4:0] S_DONE         = 5'd21;
    localparam [4:0] S_ERR          = 5'd22;

    genvar gr;
    genvar gv;
    integer gi;

    reg [2:0] rst_sync_r;
    reg [4:0] st;
    reg [ACC_AW-1:0] a_base_r;
    reg [ACC_AW-1:0] m_base_r;
    reg [ACC_AW-1:0] r_base_r;
    reg [8:0] wlen_r;
    reg [8:0] uw_r;
    reg [8:0] xw_r;
    reg [8:0] ld_r;
    reg [8:0] z_idx_r;
    reg [8:0] cmp_idx_r;
    reg [8:0] copy_idx_r;
    reg [8:0] fix_idx_r;
    reg [15:0] iter_cnt_r;
    reg [15:0] iter_lim_r;
    reg [3:0] fix_cnt_r;
    reg fin_sel_r;
    reg fix_neg_r;
    reg k_r;
    reg done_r;
    reg [1:0] err_r;
    reg [31:0] a_w0_r;
    reg [31:0] m_w0_r;
    reg [31:0] u_w0_r;
    reg [31:0] v_w0_r;
    reg [31:0] x1_w0_r;
    reg [31:0] x2_w0_r;
    reg [31:0] y1_w0_r;
    reg [31:0] y2_w0_r;
    reg a_nz_r;
    reg m_nz_r;
    reg a_hi_nz_r;
    reg m_hi_nz_r;
    reg u_one_r;
    reg v_one_r;
    reg [1:0] wcmp_state_r;

    reg [2:0] op_tgt_r;
    reg [3:0] op_src_r;
    reg [3:0] op_next_r;
    reg op_shift_r;
    reg op_mode_r;
    reg op_arith_r;
    reg [8:0] op_words_r;
    reg [8:0] op_idx_r;
    reg op_carry_r;
    reg [31:0] op_prev_sum_r;
    reg [31:0] pass_w0_r;
    reg pass_hi_nz_r;

    reg        ram_we [0:LP_SRAM-1];
    reg [8:0]  ram_waddr [0:LP_SRAM-1];
    reg [31:0] ram_wdata [0:LP_SRAM-1];
    reg        ram_re [0:LP_SRAM-1];
    reg [8:0]  ram_raddr [0:LP_SRAM-1];
    wire [31:0] ram_rdata [0:LP_SRAM-1];

    wire rst_n_s;
    wire [31:0] rsp_word;
    wire req_valid_c;
    wire req_we_c;
    wire [ACC_AW-1:0] req_addr_c;
    wire [31:0] req_wdata_c;
    wire rsp_ready_c;

    wire [8:0] op_raddr_c;
    wire op_we_c;
    wire [8:0] op_waddr_c;
    wire [31:0] op_wdata_c;
    wire [31:0] tgt_data_c;
    wire [31:0] src_data_c;
    wire [31:0] src_eff_c;
    wire [31:0] flush_cur_c;
    wire [31:0] copy_data_c;
    wire [31:0] fix_m_word_c;
    wire [31:0] fin_w0_c;
    wire fin_hi_c;
    wire wadd_mode_c;
    wire [31:0] wadd_a_c;
    wire [31:0] wadd_b_c;
    wire wadd_cin_c;
    wire [1:0] wcmp_state_in_c;
    wire [31:0] wcmp_a_c;
    wire [31:0] wcmp_b_c;
    wire [63:0] wsh_in_c;
    wire [4:0] wsh_amt_c;
    wire wsh_dir_c;

    assign rst_n_s = rst_sync_r[2];
    assign rsp_word = m_vec_rsp_rdata[31:0];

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
    for (gr = 0; gr < LP_SRAM; gr = gr + 1) begin : g_work_ram
        pka_sram_1r1w #(
            .DATA_W (32),
            .DEPTH  (RAM_DEPTH),
            .ADDR_W (RAM_AW)
        ) u_work_ram (
            .clk   (clk),
            .we    (ram_we[gr]),
            .waddr (ram_waddr[gr]),
            .wdata (ram_wdata[gr]),
            .re    (ram_re[gr]),
            .raddr (ram_raddr[gr]),
            .rdata (ram_rdata[gr])
        );
    end
endgenerate

assign m_done  = done_r;
assign m_error = err_r;

//------------------------------------------------------------------------------
// External operand memory request / response
//------------------------------------------------------------------------------
assign req_valid_c = (st == S_LDA_REQ) || (st == S_LDM_REQ) ||
                     (st == S_ST_REQ);
assign req_we_c    = (st == S_ST_REQ);
assign req_addr_c  = (st == S_LDA_REQ) ? (a_base_r + {{(ACC_AW-9){1'b0}}, ld_r}) :
                     (st == S_LDM_REQ) ? (m_base_r + {{(ACC_AW-9){1'b0}}, ld_r}) :
                     (st == S_ST_REQ)  ? (r_base_r + {{(ACC_AW-9){1'b0}}, ld_r}) :
                     {ACC_AW{1'b0}};
assign req_wdata_c = (st == S_ST_REQ) ? ram_rdata[RAM_TMP] : 32'h0;
assign rsp_ready_c = (st == S_LDA_WAIT) || (st == S_LDM_WAIT);

generate
    for (gv = 0; gv < VEC_LANES; gv = gv + 1) begin : g_vec_port
        if (gv == 0) begin : g_vec_lane0
            assign m_vec_req_valid[0] = req_valid_c;
            assign m_vec_we[0]        = req_we_c;
            assign m_vec_addr[ACC_AW-1:0] = req_addr_c;
            assign m_vec_wdata[31:0]  = req_wdata_c;
            assign m_vec_rsp_ready[0] = rsp_ready_c;
        end else begin : g_vec_lane_hi
            assign m_vec_req_valid[gv] = 1'b0;
            assign m_vec_we[gv]        = 1'b0;
            assign m_vec_addr[gv*ACC_AW + ACC_AW - 1 : gv*ACC_AW] = {ACC_AW{1'b0}};
            assign m_vec_wdata[gv*32 + 31 : gv*32] = 32'h0;
            assign m_vec_rsp_ready[gv] = 1'b0;
        end
    end
endgenerate
assign m_vec_be = {16{1'b1}};

//------------------------------------------------------------------------------
// Word-level shared basic-unit routing
//------------------------------------------------------------------------------
assign op_raddr_c = (st == S_OP_RD) ? 9'd0 :
                    ((op_idx_r + 9'd1) < op_words_r) ?
                    (op_idx_r + 9'd1) : 9'd0;

assign tgt_data_c = (op_tgt_r == TGT_U)   ? ram_rdata[RAM_U] :
                    (op_tgt_r == TGT_V)   ? ram_rdata[RAM_V] :
                    (op_tgt_r == TGT_X1)  ? ram_rdata[RAM_X1] :
                    (op_tgt_r == TGT_X2)  ? ram_rdata[RAM_X2] :
                    (op_tgt_r == TGT_Y1)  ? ram_rdata[RAM_Y1] :
                    (op_tgt_r == TGT_Y2)  ? ram_rdata[RAM_Y2] :
                    (op_tgt_r == TGT_TMP) ? ram_rdata[RAM_TMP] : 32'h0;

assign src_data_c = (op_src_r == SRC_M)  ? ram_rdata[RAM_M] :
                    (op_src_r == SRC_A)  ? ram_rdata[RAM_A] :
                    (op_src_r == SRC_U)  ? ram_rdata[RAM_U] :
                    (op_src_r == SRC_V)  ? ram_rdata[RAM_V] :
                    (op_src_r == SRC_X1) ? ram_rdata[RAM_X1] :
                    (op_src_r == SRC_X2) ? ram_rdata[RAM_X2] :
                    (op_src_r == SRC_Y1) ? ram_rdata[RAM_Y1] :
                    (op_src_r == SRC_Y2) ? ram_rdata[RAM_Y2] : 32'h0;

assign src_eff_c = ((op_src_r == SRC_M) || (op_src_r == SRC_A)) ?
                   ((op_idx_r < wlen_r) ? src_data_c : 32'h0) : src_data_c;

assign flush_cur_c = op_arith_r ? {32{op_prev_sum_r[31]}} : 32'h0;

assign wadd_mode_c = op_mode_r && (op_src_r != SRC_NONE);
assign wadd_a_c    = tgt_data_c;
assign wadd_b_c    = (op_src_r == SRC_NONE) ? 32'h0 : src_eff_c;
assign wadd_cin_c  = op_carry_r;

assign wsh_in_c  = (st == S_OP_FLUSH) ? {flush_cur_c, op_prev_sum_r} :
                   {wadd_res, op_prev_sum_r};
assign wsh_amt_c = 5'd1;
assign wsh_dir_c = 1'b0;

assign fix_m_word_c = (fix_idx_r < wlen_r) ? ram_rdata[RAM_M] : 32'h0;

assign wcmp_state_in_c = wcmp_state_r;
assign wcmp_a_c = (st == S_FIX_CMP_LOOP) ? ram_rdata[RAM_TMP] :
                  ram_rdata[RAM_U];
assign wcmp_b_c = (st == S_FIX_CMP_LOOP) ? fix_m_word_c :
                  ram_rdata[RAM_V];

assign wadd_mode   = wadd_mode_c;
assign wadd_a      = wadd_a_c;
assign wadd_b      = wadd_b_c;
assign wadd_cin    = wadd_cin_c;
assign wcmp_state_in = wcmp_state_in_c;
assign wcmp_a      = wcmp_a_c;
assign wcmp_b      = wcmp_b_c;
assign wsh_in      = wsh_in_c;
assign wsh_amt     = wsh_amt_c;
assign wsh_dir     = wsh_dir_c;

//------------------------------------------------------------------------------
// Generic word serial operation writeback and finish flags
//------------------------------------------------------------------------------
assign op_we_c = ((st == S_OP_RUN) && (op_shift_r ? (op_idx_r != 9'd0) : 1'b1)) ||
                 (st == S_OP_FLUSH);
assign op_waddr_c = (st == S_OP_FLUSH) ? (op_words_r - 9'd1) :
                    (op_shift_r ? (op_idx_r - 9'd1) : op_idx_r);
assign op_wdata_c = (st == S_OP_FLUSH) ? wsh_out :
                    (op_shift_r ? wsh_out : wadd_res);

assign fin_w0_c = (op_we_c && (op_waddr_c == 9'd0)) ? op_wdata_c : pass_w0_r;
assign fin_hi_c = pass_hi_nz_r |
                  ((op_we_c && (op_waddr_c != 9'd0)) &&
                   (op_wdata_c != 32'h0));

assign copy_data_c = fin_sel_r ? ram_rdata[RAM_X2] : ram_rdata[RAM_X1];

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
    S_INIT_ZERO:
    begin
        ram_we[RAM_U]  = 1'b1;
        ram_waddr[RAM_U] = z_idx_r;
        ram_we[RAM_V]  = 1'b1;
        ram_waddr[RAM_V] = z_idx_r;
        ram_we[RAM_X1] = 1'b1;
        ram_waddr[RAM_X1] = z_idx_r;
        ram_wdata[RAM_X1] = (z_idx_r == 9'd0) ? 32'd1 : 32'd0;
        ram_we[RAM_X2] = 1'b1;
        ram_waddr[RAM_X2] = z_idx_r;
        ram_we[RAM_Y1] = 1'b1;
        ram_waddr[RAM_Y1] = z_idx_r;
        ram_we[RAM_Y2] = 1'b1;
        ram_waddr[RAM_Y2] = z_idx_r;
        ram_wdata[RAM_Y2] = (z_idx_r == 9'd0) ? 32'd1 : 32'd0;
    end
    S_LDA_WAIT:
    begin
        if (m_vec_rsp_valid[0])
        begin
            ram_we[RAM_A] = 1'b1;
            ram_waddr[RAM_A] = ld_r;
            ram_wdata[RAM_A] = rsp_word;
            ram_we[RAM_U] = 1'b1;
            ram_waddr[RAM_U] = ld_r;
            ram_wdata[RAM_U] = rsp_word;
        end
    end
    S_LDM_WAIT:
    begin
        if (m_vec_rsp_valid[0])
        begin
            ram_we[RAM_M] = 1'b1;
            ram_waddr[RAM_M] = ld_r;
            ram_wdata[RAM_M] = rsp_word;
            ram_we[RAM_V] = 1'b1;
            ram_waddr[RAM_V] = ld_r;
            ram_wdata[RAM_V] = rsp_word;
        end
    end
    S_CMP_RD:
    begin
        ram_re[RAM_U] = 1'b1;
        ram_raddr[RAM_U] = 9'd0;
        ram_re[RAM_V] = 1'b1;
        ram_raddr[RAM_V] = 9'd0;
    end
    S_CMP_LOOP:
    begin
        if ((cmp_idx_r + 9'd1) < uw_r)
        begin
            ram_re[RAM_U] = 1'b1;
            ram_raddr[RAM_U] = cmp_idx_r + 9'd1;
            ram_re[RAM_V] = 1'b1;
            ram_raddr[RAM_V] = cmp_idx_r + 9'd1;
        end
    end
    S_OP_RD:
    begin
        case (op_tgt_r)
        TGT_U:   begin ram_re[RAM_U] = 1'b1;   ram_raddr[RAM_U] = 9'd0;   end
        TGT_V:   begin ram_re[RAM_V] = 1'b1;   ram_raddr[RAM_V] = 9'd0;   end
        TGT_X1:  begin ram_re[RAM_X1] = 1'b1;  ram_raddr[RAM_X1] = 9'd0;  end
        TGT_X2:  begin ram_re[RAM_X2] = 1'b1;  ram_raddr[RAM_X2] = 9'd0;  end
        TGT_Y1:  begin ram_re[RAM_Y1] = 1'b1;  ram_raddr[RAM_Y1] = 9'd0;  end
        TGT_Y2:  begin ram_re[RAM_Y2] = 1'b1;  ram_raddr[RAM_Y2] = 9'd0;  end
        default: begin ram_re[RAM_TMP] = 1'b1; ram_raddr[RAM_TMP] = 9'd0; end
        endcase
        case (op_src_r)
        SRC_M:   begin ram_re[RAM_M] = 1'b1;   ram_raddr[RAM_M] = 9'd0;   end
        SRC_A:   begin ram_re[RAM_A] = 1'b1;   ram_raddr[RAM_A] = 9'd0;   end
        SRC_U:   begin ram_re[RAM_U] = 1'b1;   ram_raddr[RAM_U] = 9'd0;   end
        SRC_V:   begin ram_re[RAM_V] = 1'b1;   ram_raddr[RAM_V] = 9'd0;   end
        SRC_X1:  begin ram_re[RAM_X1] = 1'b1;  ram_raddr[RAM_X1] = 9'd0;  end
        SRC_X2:  begin ram_re[RAM_X2] = 1'b1;  ram_raddr[RAM_X2] = 9'd0;  end
        SRC_Y1:  begin ram_re[RAM_Y1] = 1'b1;  ram_raddr[RAM_Y1] = 9'd0;  end
        SRC_Y2:  begin ram_re[RAM_Y2] = 1'b1;  ram_raddr[RAM_Y2] = 9'd0;  end
        default: begin end
        endcase
    end
    S_OP_RUN:
    begin
        if ((op_idx_r + 9'd1) < op_words_r)
        begin
            case (op_tgt_r)
            TGT_U:   begin ram_re[RAM_U] = 1'b1;   ram_raddr[RAM_U] = op_raddr_c;   end
            TGT_V:   begin ram_re[RAM_V] = 1'b1;   ram_raddr[RAM_V] = op_raddr_c;   end
            TGT_X1:  begin ram_re[RAM_X1] = 1'b1;  ram_raddr[RAM_X1] = op_raddr_c;  end
            TGT_X2:  begin ram_re[RAM_X2] = 1'b1;  ram_raddr[RAM_X2] = op_raddr_c;  end
            TGT_Y1:  begin ram_re[RAM_Y1] = 1'b1;  ram_raddr[RAM_Y1] = op_raddr_c;  end
            TGT_Y2:  begin ram_re[RAM_Y2] = 1'b1;  ram_raddr[RAM_Y2] = op_raddr_c;  end
            default: begin ram_re[RAM_TMP] = 1'b1; ram_raddr[RAM_TMP] = op_raddr_c; end
            endcase
            case (op_src_r)
            SRC_M:   begin ram_re[RAM_M] = 1'b1;   ram_raddr[RAM_M] = op_raddr_c;   end
            SRC_A:   begin ram_re[RAM_A] = 1'b1;   ram_raddr[RAM_A] = op_raddr_c;   end
            SRC_U:   begin ram_re[RAM_U] = 1'b1;   ram_raddr[RAM_U] = op_raddr_c;   end
            SRC_V:   begin ram_re[RAM_V] = 1'b1;   ram_raddr[RAM_V] = op_raddr_c;   end
            SRC_X1:  begin ram_re[RAM_X1] = 1'b1;  ram_raddr[RAM_X1] = op_raddr_c;  end
            SRC_X2:  begin ram_re[RAM_X2] = 1'b1;  ram_raddr[RAM_X2] = op_raddr_c;  end
            SRC_Y1:  begin ram_re[RAM_Y1] = 1'b1;  ram_raddr[RAM_Y1] = op_raddr_c;  end
            SRC_Y2:  begin ram_re[RAM_Y2] = 1'b1;  ram_raddr[RAM_Y2] = op_raddr_c;  end
            default: begin end
            endcase
        end
        if (op_we_c)
        begin
            case (op_tgt_r)
            TGT_U:   begin ram_we[RAM_U] = 1'b1;   ram_waddr[RAM_U] = op_waddr_c;   ram_wdata[RAM_U] = op_wdata_c;   end
            TGT_V:   begin ram_we[RAM_V] = 1'b1;   ram_waddr[RAM_V] = op_waddr_c;   ram_wdata[RAM_V] = op_wdata_c;   end
            TGT_X1:  begin ram_we[RAM_X1] = 1'b1;  ram_waddr[RAM_X1] = op_waddr_c;  ram_wdata[RAM_X1] = op_wdata_c;  end
            TGT_X2:  begin ram_we[RAM_X2] = 1'b1;  ram_waddr[RAM_X2] = op_waddr_c;  ram_wdata[RAM_X2] = op_wdata_c;  end
            TGT_Y1:  begin ram_we[RAM_Y1] = 1'b1;  ram_waddr[RAM_Y1] = op_waddr_c;  ram_wdata[RAM_Y1] = op_wdata_c;  end
            TGT_Y2:  begin ram_we[RAM_Y2] = 1'b1;  ram_waddr[RAM_Y2] = op_waddr_c;  ram_wdata[RAM_Y2] = op_wdata_c;  end
            default: begin ram_we[RAM_TMP] = 1'b1; ram_waddr[RAM_TMP] = op_waddr_c; ram_wdata[RAM_TMP] = op_wdata_c; end
            endcase
        end
    end
    S_OP_FLUSH:
    begin
        case (op_tgt_r)
        TGT_U:   begin ram_we[RAM_U] = 1'b1;   ram_waddr[RAM_U] = op_waddr_c;   ram_wdata[RAM_U] = op_wdata_c;   end
        TGT_V:   begin ram_we[RAM_V] = 1'b1;   ram_waddr[RAM_V] = op_waddr_c;   ram_wdata[RAM_V] = op_wdata_c;   end
        TGT_X1:  begin ram_we[RAM_X1] = 1'b1;  ram_waddr[RAM_X1] = op_waddr_c;  ram_wdata[RAM_X1] = op_wdata_c;  end
        TGT_X2:  begin ram_we[RAM_X2] = 1'b1;  ram_waddr[RAM_X2] = op_waddr_c;  ram_wdata[RAM_X2] = op_wdata_c;  end
        TGT_Y1:  begin ram_we[RAM_Y1] = 1'b1;  ram_waddr[RAM_Y1] = op_waddr_c;  ram_wdata[RAM_Y1] = op_wdata_c;  end
        TGT_Y2:  begin ram_we[RAM_Y2] = 1'b1;  ram_waddr[RAM_Y2] = op_waddr_c;  ram_wdata[RAM_Y2] = op_wdata_c;  end
        default: begin ram_we[RAM_TMP] = 1'b1; ram_waddr[RAM_TMP] = op_waddr_c; ram_wdata[RAM_TMP] = op_wdata_c; end
        endcase
    end
    S_FIX_COPY_RD:
    begin
        if (fin_sel_r)
        begin
            ram_re[RAM_X2] = 1'b1;
            ram_raddr[RAM_X2] = 9'd0;
        end
        else
        begin
            ram_re[RAM_X1] = 1'b1;
            ram_raddr[RAM_X1] = 9'd0;
        end
    end
    S_FIX_COPY_LOOP:
    begin
        if ((copy_idx_r + 9'd1) < xw_r)
        begin
            if (fin_sel_r)
            begin
                ram_re[RAM_X2] = 1'b1;
                ram_raddr[RAM_X2] = copy_idx_r + 9'd1;
            end
            else
            begin
                ram_re[RAM_X1] = 1'b1;
                ram_raddr[RAM_X1] = copy_idx_r + 9'd1;
            end
        end
        ram_we[RAM_TMP] = 1'b1;
        ram_waddr[RAM_TMP] = copy_idx_r;
        ram_wdata[RAM_TMP] = copy_data_c;
    end
    S_FIX_CMP_RD:
    begin
        ram_re[RAM_TMP] = 1'b1;
        ram_raddr[RAM_TMP] = 9'd0;
        ram_re[RAM_M] = 1'b1;
        ram_raddr[RAM_M] = 9'd0;
    end
    S_FIX_CMP_LOOP:
    begin
        if ((fix_idx_r + 9'd1) < xw_r)
        begin
            ram_re[RAM_TMP] = 1'b1;
            ram_raddr[RAM_TMP] = fix_idx_r + 9'd1;
            ram_re[RAM_M] = 1'b1;
            ram_raddr[RAM_M] = fix_idx_r + 9'd1;
        end
    end
    S_ST_RD:
    begin
        ram_re[RAM_TMP] = 1'b1;
        ram_raddr[RAM_TMP] = ld_r;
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
        st           <= S_IDLE;
        a_base_r     <= {ACC_AW{1'b0}};
        m_base_r     <= {ACC_AW{1'b0}};
        r_base_r     <= {ACC_AW{1'b0}};
        wlen_r       <= 9'd0;
        uw_r         <= 9'd0;
        xw_r         <= 9'd0;
        ld_r         <= 9'd0;
        z_idx_r      <= 9'd0;
        cmp_idx_r    <= 9'd0;
        copy_idx_r   <= 9'd0;
        fix_idx_r    <= 9'd0;
        iter_cnt_r   <= 16'd0;
        iter_lim_r   <= 16'd0;
        fix_cnt_r    <= 4'd0;
        fin_sel_r    <= 1'b0;
        fix_neg_r    <= 1'b0;
        k_r          <= 1'b0;
        done_r       <= 1'b0;
        err_r        <= 2'b00;
        a_w0_r       <= 32'h0;
        m_w0_r       <= 32'h0;
        u_w0_r       <= 32'h0;
        v_w0_r       <= 32'h0;
        x1_w0_r      <= 32'h0;
        x2_w0_r      <= 32'h0;
        y1_w0_r      <= 32'h0;
        y2_w0_r      <= 32'h0;
        a_nz_r       <= 1'b0;
        m_nz_r       <= 1'b0;
        a_hi_nz_r    <= 1'b0;
        m_hi_nz_r    <= 1'b0;
        u_one_r      <= 1'b0;
        v_one_r      <= 1'b0;
        wcmp_state_r <= 2'b00;
        op_tgt_r     <= TGT_TMP;
        op_src_r     <= SRC_NONE;
        op_next_r    <= NXT_STEP;
        op_shift_r   <= 1'b0;
        op_mode_r    <= 1'b0;
        op_arith_r   <= 1'b0;
        op_words_r   <= 9'd0;
        op_idx_r     <= 9'd0;
        op_carry_r   <= 1'b0;
        op_prev_sum_r <= 32'h0;
        pass_w0_r    <= 32'h0;
        pass_hi_nz_r <= 1'b0;
    end
    else
    begin
        done_r <= 1'b0;

        if (op_we_c)
        begin
            if (op_waddr_c == 9'd0)
            begin
                pass_w0_r <= op_wdata_c;
            end
            if ((op_waddr_c != 9'd0) && (op_wdata_c != 32'h0))
            begin
                pass_hi_nz_r <= 1'b1;
            end
            if ((op_tgt_r == TGT_TMP) && (op_waddr_c == (xw_r - 9'd1)))
            begin
                fix_neg_r <= op_wdata_c[31];
            end
        end

        case (st)
        S_IDLE:
        begin
            err_r <= 2'b00;
            if (s_cmd_valid)
            begin
                a_base_r <= s_cmd_opa;
                m_base_r <= s_cmd_opb;
                r_base_r <= s_cmd_opr;
                wlen_r   <= s_cmd_wlen;
                uw_r     <= s_cmd_wlen;
                xw_r     <= s_cmd_wlen + 9'd1;
                if ((s_cmd_wlen == 9'd0) || (s_cmd_wlen > MODINV_WORDS))
                begin
                    err_r  <= 2'b10;
                    done_r <= 1'b1;
                    st     <= S_IDLE;
                end
                else
                begin
                    ld_r        <= 9'd0;
                    z_idx_r     <= 9'd0;
                    a_nz_r      <= 1'b0;
                    m_nz_r      <= 1'b0;
                    a_hi_nz_r   <= 1'b0;
                    m_hi_nz_r   <= 1'b0;
                    a_w0_r      <= 32'h0;
                    m_w0_r      <= 32'h0;
                    st          <= S_INIT_ZERO;
                end
            end
        end
        S_INIT_ZERO:
        begin
            if (z_idx_r == (xw_r - 9'd1))
            begin
                x1_w0_r <= 32'd1;
                x2_w0_r <= 32'd0;
                y1_w0_r <= 32'd0;
                y2_w0_r <= 32'd1;
                u_w0_r  <= 32'd0;
                v_w0_r  <= 32'd0;
                u_one_r <= 1'b0;
                v_one_r <= 1'b0;
                ld_r    <= 9'd0;
                st      <= S_LDA_REQ;
            end
            else
            begin
                z_idx_r <= z_idx_r + 9'd1;
            end
        end
        S_LDA_REQ:
        begin
            if (m_vec_req_ready[0])
            begin
                st <= S_LDA_WAIT;
            end
        end
        S_LDA_WAIT:
        begin
            if (m_vec_rsp_valid[0])
            begin
                if (rsp_word != 32'h0)
                begin
                    a_nz_r <= 1'b1;
                    if (ld_r != 9'd0)
                    begin
                        a_hi_nz_r <= 1'b1;
                    end
                end
                if (ld_r == 9'd0)
                begin
                    a_w0_r <= rsp_word;
                    u_w0_r <= rsp_word;
                end
                if (ld_r == (wlen_r - 9'd1))
                begin
                    ld_r <= 9'd0;
                    st   <= S_LDM_REQ;
                end
                else
                begin
                    ld_r <= ld_r + 9'd1;
                    st   <= S_LDA_REQ;
                end
            end
        end
        S_LDM_REQ:
        begin
            if (m_vec_req_ready[0])
            begin
                st <= S_LDM_WAIT;
            end
        end
        S_LDM_WAIT:
        begin
            if (m_vec_rsp_valid[0])
            begin
                if (rsp_word != 32'h0)
                begin
                    m_nz_r <= 1'b1;
                    if (ld_r != 9'd0)
                    begin
                        m_hi_nz_r <= 1'b1;
                    end
                end
                if (ld_r == 9'd0)
                begin
                    m_w0_r <= rsp_word;
                    v_w0_r <= rsp_word;
                end
                if (ld_r == (wlen_r - 9'd1))
                begin
                    ld_r <= 9'd0;
                    st   <= S_INIT_DONE;
                end
                else
                begin
                    ld_r <= ld_r + 9'd1;
                    st   <= S_LDM_REQ;
                end
            end
        end
        S_INIT_DONE:
        begin
            u_one_r    <= (u_w0_r == 32'd1) && (!a_hi_nz_r);
            v_one_r    <= (v_w0_r == 32'd1) && (!m_hi_nz_r);
            iter_cnt_r <= 16'd0;
            iter_lim_r <= {wlen_r, 7'd0} + 16'd64;
            if ((!a_nz_r) || (!m_nz_r))
            begin
                err_r <= 2'b10;
                st    <= S_ERR;
            end
            else if ((!m_w0_r[0]) && (!a_w0_r[0]))
            begin
                err_r <= 2'b10;
                st    <= S_ERR;
            end
            else
            begin
                st <= S_CHK;
            end
        end
        S_CHK:
        begin
            if (u_one_r)
            begin
                fin_sel_r  <= 1'b0;
                fix_cnt_r  <= 4'd0;
                copy_idx_r <= 9'd0;
                st         <= S_FIX_COPY_RD;
            end
            else if (v_one_r)
            begin
                fin_sel_r  <= 1'b1;
                fix_cnt_r  <= 4'd0;
                copy_idx_r <= 9'd0;
                st         <= S_FIX_COPY_RD;
            end
            else if (iter_cnt_r >= iter_lim_r)
            begin
                err_r <= 2'b10;
                st    <= S_ERR;
            end
            else
            begin
                iter_cnt_r <= iter_cnt_r + 16'd1;
                if (!u_w0_r[0])
                begin
                    k_r          <= x1_w0_r[0] | y1_w0_r[0];
                    op_tgt_r     <= TGT_X1;
                    op_src_r     <= (x1_w0_r[0] | y1_w0_r[0]) ? SRC_M : SRC_NONE;
                    op_next_r    <= NXT_UE_Y;
                    op_shift_r   <= 1'b1;
                    op_mode_r    <= 1'b0;
                    op_arith_r   <= 1'b1;
                    op_words_r   <= xw_r;
                    op_idx_r     <= 9'd0;
                    op_carry_r   <= 1'b0;
                    op_prev_sum_r <= 32'h0;
                    pass_w0_r    <= 32'h0;
                    pass_hi_nz_r <= 1'b0;
                    st           <= S_OP_RD;
                end
                else if (!v_w0_r[0])
                begin
                    k_r          <= x2_w0_r[0] | y2_w0_r[0];
                    op_tgt_r     <= TGT_X2;
                    op_src_r     <= (x2_w0_r[0] | y2_w0_r[0]) ? SRC_M : SRC_NONE;
                    op_next_r    <= NXT_VE_Y;
                    op_shift_r   <= 1'b1;
                    op_mode_r    <= 1'b0;
                    op_arith_r   <= 1'b1;
                    op_words_r   <= xw_r;
                    op_idx_r     <= 9'd0;
                    op_carry_r   <= 1'b0;
                    op_prev_sum_r <= 32'h0;
                    pass_w0_r    <= 32'h0;
                    pass_hi_nz_r <= 1'b0;
                    st           <= S_OP_RD;
                end
                else
                begin
                    cmp_idx_r    <= 9'd0;
                    wcmp_state_r <= 2'b00;
                    st           <= S_CMP_RD;
                end
            end
        end
        S_CMP_RD:
        begin
            st <= S_CMP_LOOP;
        end
        S_CMP_LOOP:
        begin
            wcmp_state_r <= wcmp_state_out;
            if (cmp_idx_r == (uw_r - 9'd1))
            begin
                if (wcmp_state_out == 2'b01)
                begin
                    op_tgt_r     <= TGT_V;
                    op_src_r     <= SRC_U;
                    op_next_r    <= NXT_VSUB_X;
                    op_shift_r   <= 1'b0;
                    op_mode_r    <= 1'b1;
                    op_arith_r   <= 1'b0;
                    op_words_r   <= uw_r;
                    op_idx_r     <= 9'd0;
                    op_carry_r   <= 1'b0;
                    op_prev_sum_r <= 32'h0;
                    pass_w0_r    <= 32'h0;
                    pass_hi_nz_r <= 1'b0;
                    st           <= S_OP_RD;
                end
                else
                begin
                    op_tgt_r     <= TGT_U;
                    op_src_r     <= SRC_V;
                    op_next_r    <= NXT_USUB_X;
                    op_shift_r   <= 1'b0;
                    op_mode_r    <= 1'b1;
                    op_arith_r   <= 1'b0;
                    op_words_r   <= uw_r;
                    op_idx_r     <= 9'd0;
                    op_carry_r   <= 1'b0;
                    op_prev_sum_r <= 32'h0;
                    pass_w0_r    <= 32'h0;
                    pass_hi_nz_r <= 1'b0;
                    st           <= S_OP_RD;
                end
            end
            else
            begin
                cmp_idx_r <= cmp_idx_r + 9'd1;
            end
        end
        S_OP_RD:
        begin
            st <= S_OP_RUN;
        end
        S_OP_RUN:
        begin
            op_carry_r <= wadd_cout;
            if (op_shift_r)
            begin
                op_prev_sum_r <= wadd_res;
                if (op_idx_r == (op_words_r - 9'd1))
                begin
                    st <= S_OP_FLUSH;
                end
                else
                begin
                    op_idx_r <= op_idx_r + 9'd1;
                end
            end
            else
            begin
                if (op_idx_r == (op_words_r - 9'd1))
                begin
                    if (op_tgt_r == TGT_U)
                    begin
                        u_w0_r  <= fin_w0_c;
                        u_one_r <= (fin_w0_c == 32'd1) && (!fin_hi_c);
                    end
                    else if (op_tgt_r == TGT_V)
                    begin
                        v_w0_r  <= fin_w0_c;
                        v_one_r <= (fin_w0_c == 32'd1) && (!fin_hi_c);
                    end
                    else if (op_tgt_r == TGT_X1)
                    begin
                        x1_w0_r <= fin_w0_c;
                    end
                    else if (op_tgt_r == TGT_X2)
                    begin
                        x2_w0_r <= fin_w0_c;
                    end
                    else if (op_tgt_r == TGT_Y1)
                    begin
                        y1_w0_r <= fin_w0_c;
                    end
                    else if (op_tgt_r == TGT_Y2)
                    begin
                        y2_w0_r <= fin_w0_c;
                    end
                    st <= S_OP_DONE;
                end
                else
                begin
                    op_idx_r <= op_idx_r + 9'd1;
                end
            end
        end
        S_OP_FLUSH:
        begin
            if (op_tgt_r == TGT_U)
            begin
                u_w0_r  <= fin_w0_c;
                u_one_r <= (fin_w0_c == 32'd1) && (!fin_hi_c);
            end
            else if (op_tgt_r == TGT_V)
            begin
                v_w0_r  <= fin_w0_c;
                v_one_r <= (fin_w0_c == 32'd1) && (!fin_hi_c);
            end
            else if (op_tgt_r == TGT_X1)
            begin
                x1_w0_r <= fin_w0_c;
            end
            else if (op_tgt_r == TGT_X2)
            begin
                x2_w0_r <= fin_w0_c;
            end
            else if (op_tgt_r == TGT_Y1)
            begin
                y1_w0_r <= fin_w0_c;
            end
            else if (op_tgt_r == TGT_Y2)
            begin
                y2_w0_r <= fin_w0_c;
            end
            st <= S_OP_DONE;
        end
        S_OP_DONE:
        begin
            case (op_next_r)
            NXT_STEP:
            begin
                st <= S_CHK;
            end
            NXT_USUB_X:
            begin
                op_tgt_r     <= TGT_X1;
                op_src_r     <= SRC_X2;
                op_next_r    <= NXT_USUB_Y;
                op_shift_r   <= 1'b0;
                op_mode_r    <= 1'b1;
                op_arith_r   <= 1'b0;
                op_words_r   <= xw_r;
                op_idx_r     <= 9'd0;
                op_carry_r   <= 1'b0;
                op_prev_sum_r <= 32'h0;
                pass_w0_r    <= 32'h0;
                pass_hi_nz_r <= 1'b0;
                st           <= S_OP_RD;
            end
            NXT_USUB_Y:
            begin
                op_tgt_r     <= TGT_Y1;
                op_src_r     <= SRC_Y2;
                op_next_r    <= NXT_STEP;
                op_shift_r   <= 1'b0;
                op_mode_r    <= 1'b1;
                op_arith_r   <= 1'b0;
                op_words_r   <= xw_r;
                op_idx_r     <= 9'd0;
                op_carry_r   <= 1'b0;
                op_prev_sum_r <= 32'h0;
                pass_w0_r    <= 32'h0;
                pass_hi_nz_r <= 1'b0;
                st           <= S_OP_RD;
            end
            NXT_VSUB_X:
            begin
                op_tgt_r     <= TGT_X2;
                op_src_r     <= SRC_X1;
                op_next_r    <= NXT_VSUB_Y;
                op_shift_r   <= 1'b0;
                op_mode_r    <= 1'b1;
                op_arith_r   <= 1'b0;
                op_words_r   <= xw_r;
                op_idx_r     <= 9'd0;
                op_carry_r   <= 1'b0;
                op_prev_sum_r <= 32'h0;
                pass_w0_r    <= 32'h0;
                pass_hi_nz_r <= 1'b0;
                st           <= S_OP_RD;
            end
            NXT_VSUB_Y:
            begin
                op_tgt_r     <= TGT_Y2;
                op_src_r     <= SRC_Y1;
                op_next_r    <= NXT_STEP;
                op_shift_r   <= 1'b0;
                op_mode_r    <= 1'b1;
                op_arith_r   <= 1'b0;
                op_words_r   <= xw_r;
                op_idx_r     <= 9'd0;
                op_carry_r   <= 1'b0;
                op_prev_sum_r <= 32'h0;
                pass_w0_r    <= 32'h0;
                pass_hi_nz_r <= 1'b0;
                st           <= S_OP_RD;
            end
            NXT_UE_Y:
            begin
                op_tgt_r     <= TGT_Y1;
                op_src_r     <= k_r ? SRC_A : SRC_NONE;
                op_next_r    <= NXT_UE_U;
                op_shift_r   <= 1'b1;
                op_mode_r    <= k_r;
                op_arith_r   <= 1'b1;
                op_words_r   <= xw_r;
                op_idx_r     <= 9'd0;
                op_carry_r   <= 1'b0;
                op_prev_sum_r <= 32'h0;
                pass_w0_r    <= 32'h0;
                pass_hi_nz_r <= 1'b0;
                st           <= S_OP_RD;
            end
            NXT_UE_U:
            begin
                op_tgt_r     <= TGT_U;
                op_src_r     <= SRC_NONE;
                op_next_r    <= NXT_STEP;
                op_shift_r   <= 1'b1;
                op_mode_r    <= 1'b0;
                op_arith_r   <= 1'b0;
                op_words_r   <= uw_r;
                op_idx_r     <= 9'd0;
                op_carry_r   <= 1'b0;
                op_prev_sum_r <= 32'h0;
                pass_w0_r    <= 32'h0;
                pass_hi_nz_r <= 1'b0;
                st           <= S_OP_RD;
            end
            NXT_VE_Y:
            begin
                op_tgt_r     <= TGT_Y2;
                op_src_r     <= k_r ? SRC_A : SRC_NONE;
                op_next_r    <= NXT_VE_U;
                op_shift_r   <= 1'b1;
                op_mode_r    <= k_r;
                op_arith_r   <= 1'b1;
                op_words_r   <= xw_r;
                op_idx_r     <= 9'd0;
                op_carry_r   <= 1'b0;
                op_prev_sum_r <= 32'h0;
                pass_w0_r    <= 32'h0;
                pass_hi_nz_r <= 1'b0;
                st           <= S_OP_RD;
            end
            NXT_VE_U:
            begin
                op_tgt_r     <= TGT_V;
                op_src_r     <= SRC_NONE;
                op_next_r    <= NXT_STEP;
                op_shift_r   <= 1'b1;
                op_mode_r    <= 1'b0;
                op_arith_r   <= 1'b0;
                op_words_r   <= uw_r;
                op_idx_r     <= 9'd0;
                op_carry_r   <= 1'b0;
                op_prev_sum_r <= 32'h0;
                pass_w0_r    <= 32'h0;
                pass_hi_nz_r <= 1'b0;
                st           <= S_OP_RD;
            end
            default:
            begin
                st <= S_FIX_CHK;
            end
            endcase
        end
        S_FIX_COPY_RD:
        begin
            st <= S_FIX_COPY_LOOP;
        end
        S_FIX_COPY_LOOP:
        begin
            if (copy_idx_r == (xw_r - 9'd1))
            begin
                fix_neg_r <= copy_data_c[31];
                st        <= S_FIX_CHK;
            end
            else
            begin
                copy_idx_r <= copy_idx_r + 9'd1;
            end
        end
        S_FIX_CHK:
        begin
            if (fix_neg_r)
            begin
                if (fix_cnt_r >= 4'd7)
                begin
                    err_r <= 2'b10;
                    st    <= S_ERR;
                end
                else
                begin
                    fix_cnt_r    <= fix_cnt_r + 4'd1;
                    op_tgt_r     <= TGT_TMP;
                    op_src_r     <= SRC_M;
                    op_next_r    <= NXT_FIX_CHK;
                    op_shift_r   <= 1'b0;
                    op_mode_r    <= 1'b0;
                    op_arith_r   <= 1'b0;
                    op_words_r   <= xw_r;
                    op_idx_r     <= 9'd0;
                    op_carry_r   <= 1'b0;
                    op_prev_sum_r <= 32'h0;
                    pass_w0_r    <= 32'h0;
                    pass_hi_nz_r <= 1'b0;
                    st           <= S_OP_RD;
                end
            end
            else
            begin
                fix_idx_r    <= 9'd0;
                wcmp_state_r <= 2'b00;
                st           <= S_FIX_CMP_RD;
            end
        end
        S_FIX_CMP_RD:
        begin
            st <= S_FIX_CMP_LOOP;
        end
        S_FIX_CMP_LOOP:
        begin
            wcmp_state_r <= wcmp_state_out;
            if (fix_idx_r == (xw_r - 9'd1))
            begin
                if (wcmp_state_out == 2'b01)
                begin
                    ld_r <= 9'd0;
                    st   <= S_ST_RD;
                end
                else if (fix_cnt_r >= 4'd7)
                begin
                    err_r <= 2'b10;
                    st    <= S_ERR;
                end
                else
                begin
                    fix_cnt_r    <= fix_cnt_r + 4'd1;
                    op_tgt_r     <= TGT_TMP;
                    op_src_r     <= SRC_M;
                    op_next_r    <= NXT_FIX_CHK;
                    op_shift_r   <= 1'b0;
                    op_mode_r    <= 1'b1;
                    op_arith_r   <= 1'b0;
                    op_words_r   <= xw_r;
                    op_idx_r     <= 9'd0;
                    op_carry_r   <= 1'b0;
                    op_prev_sum_r <= 32'h0;
                    pass_w0_r    <= 32'h0;
                    pass_hi_nz_r <= 1'b0;
                    st           <= S_OP_RD;
                end
            end
            else
            begin
                fix_idx_r <= fix_idx_r + 9'd1;
            end
        end
        S_ST_RD:
        begin
            st <= S_ST_REQ;
        end
        S_ST_REQ:
        begin
            if (m_vec_req_ready[0])
            begin
                if (ld_r == (wlen_r - 9'd1))
                begin
                    st <= S_DONE;
                end
                else
                begin
                    ld_r <= ld_r + 9'd1;
                    st   <= S_ST_RD;
                end
            end
        end
        S_DONE:
        begin
            done_r <= 1'b1;
            st     <= S_IDLE;
        end
        S_ERR:
        begin
            err_r  <= 2'b10;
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
