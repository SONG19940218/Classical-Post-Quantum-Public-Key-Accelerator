//==============================================================================
// Copyright K.K.
//
// Module      : pka_bigop_ctrl
// Description : CPU-callable scalar basic-operation controller for multi-word
//               compare, left/right shift, add and subtract. The controller
//               streams operand words through the shared pka_bignum_basic_unit
//               word-serial compare/shift and word add/sub primitives and uses
//               the shared vector memory port lane 0 for operand access.
//
//               Add/sub take carry/borrow-in from opext[0] and write the
//               final carry/borrow flag at opr+len. No divider, big multiplier
//               or dynamic bit slice.
//==============================================================================

module pka_bigop_ctrl #(
    parameter ACC_AW      = 16,
    parameter VEC_LANES   = 4,
    parameter BIGOP_WORDS = 257,
    parameter SHIFT_LSB_W = 13
) (
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire                   s_cmd_valid,
    input  wire [5:0]             s_cmd_op,
    input  wire [ACC_AW-1:0]      s_cmd_opa,
    input  wire [ACC_AW-1:0]      s_cmd_opb,
    input  wire [ACC_AW-1:0]      s_cmd_opr,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [ACC_AW-1:0]      s_cmd_opext,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire [7:0]             s_cmd_param,
    input  wire [11:0]            s_cmd_len,

    output wire                   m_done,
    output wire [1:0]             m_error,

    output wire [VEC_LANES-1:0]   m_vec_req_valid,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [VEC_LANES-1:0]   m_vec_req_ready,
    /* verilator lint_on UNUSEDSIGNAL */
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [VEC_LANES*32-1:0] m_vec_rsp_rdata,
    /* verilator lint_on UNUSEDSIGNAL */
    output wire [VEC_LANES-1:0]   m_vec_we,
    output wire [VEC_LANES*ACC_AW-1:0] m_vec_addr,
    output wire [VEC_LANES*4-1:0] m_vec_be,
    output wire [VEC_LANES*32-1:0] m_vec_wdata,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [VEC_LANES-1:0]   m_vec_rsp_valid,
    /* verilator lint_on UNUSEDSIGNAL */
    output wire [VEC_LANES-1:0]   m_vec_rsp_ready,

    // Shared big-number basic unit word-serial ports.
    output wire [1:0]             wcmp_state_in,
    output wire [31:0]            wcmp_a,
    output wire [31:0]            wcmp_b,
    input  wire [1:0]             wcmp_state_out,
    output wire [63:0]            wsh_in,
    output wire [4:0]             wsh_amt,
    output wire                   wsh_dir,
    input  wire [31:0]            wsh_out,
    output wire                   wadd_mode,
    output wire [31:0]            wadd_a,
    output wire [31:0]            wadd_b,
    output wire                   wadd_cin,
    input  wire [31:0]            wadd_res,
    input  wire                   wadd_cout
);

    localparam [5:0] OP_BIG_CMP = 6'd11;
    localparam [5:0] OP_BIG_SHL = 6'd12;
    localparam [5:0] OP_BIG_SHR = 6'd13;
    localparam [5:0] OP_BIG_ADD = 6'd14;
    localparam [5:0] OP_BIG_SUB = 6'd15;

    localparam [7:0] S_IDLE         = 8'd0;
    localparam [7:0] S_REQ          = 8'd1;
    localparam [7:0] S_RSP          = 8'd2;
    localparam [7:0] S_FIN          = 8'd3;

    localparam [7:0] S_CP_GOT_A     = 8'd11;
    localparam [7:0] S_CP_GOT_B     = 8'd12;

    localparam [7:0] S_SH_PREP      = 8'd20;
    localparam [7:0] S_SH_GOT_MAIN  = 8'd21;
    localparam [7:0] S_SH_GOT_NEI   = 8'd23;
    localparam [7:0] S_SH_MAKE      = 8'd24;
    localparam [7:0] S_SH_NEXT      = 8'd25;

    localparam [7:0] S_AD_PREP      = 8'd30;
    localparam [7:0] S_AD_GOT_A     = 8'd31;
    localparam [7:0] S_AD_GOT_B     = 8'd32;
    localparam [7:0] S_AD_MAKE      = 8'd33;
    localparam [7:0] S_AD_NEXT      = 8'd34;

    wire rst_s;
    reg  [2:0] rst_sync_r;

    reg  [7:0] state;
    reg  [7:0] mem_ret_r;
    reg        mem_we_r;
    reg [ACC_AW-1:0] mem_addr_r;
    reg  [31:0] mem_wdata_r;
    reg  [31:0] rd_data_r;
    reg        done_r;
    reg  [1:0] error_r;
    reg  [5:0] op_r;
    reg [ACC_AW-1:0] opa_r;
    reg [ACC_AW-1:0] opb_r;
    reg [ACC_AW-1:0] opr_r;
    reg  [11:0] len_r;
    reg  [23:0] word_off_r;
    reg  [4:0]  bit_off_r;
    reg  [11:0] idx_r;
    reg  [31:0] a_r;
    reg  [31:0] b_r;
    reg  [1:0]  cmp_state_r;
    reg         carry_r;

    wire req_ready_w;
    wire rsp_valid_w;
    wire [31:0] rsp_data_w;
    wire [23:0] idx_ext_c;
    wire [23:0] src_idx_c;
    wire [23:0] nei_idx_c;
    wire        src_valid_c;
    wire        nei_valid_c;
    wire [63:0] wsh_in_c;
    wire [23:0] shift_amt_w;
    wire [SHIFT_LSB_W+7:0] shift_packed_w;
    wire [23:0] word_off_ext_c;
    wire [23:0] len_ext_c;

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

    assign req_ready_w = m_vec_req_ready[0];
    assign rsp_valid_w = m_vec_rsp_valid[0];
    assign rsp_data_w  = m_vec_rsp_rdata[31:0];

    assign m_done  = done_r;
    assign m_error = error_r;

    assign m_vec_req_valid = {3'b000, (state == S_REQ)};
    assign m_vec_we        = {3'b000, ((state == S_REQ) ? mem_we_r : 1'b0)};
    assign m_vec_addr      = {{(3*ACC_AW){1'b0}}, mem_addr_r};
    assign m_vec_be        = {12'h0, 4'hF};
    assign m_vec_wdata     = {96'h0, mem_wdata_r};
    assign m_vec_rsp_ready = {3'b000, (state == S_RSP)};

    assign shift_packed_w = {s_cmd_param, s_cmd_opext[SHIFT_LSB_W-1:0]};
    assign shift_amt_w    = {{(16-SHIFT_LSB_W){1'b0}}, shift_packed_w};
    assign word_off_ext_c = {5'b0, shift_amt_w[23:5]};
    assign len_ext_c    = {12'd0, len_r};
    assign idx_ext_c    = {12'd0, idx_r};
    assign src_idx_c    = (op_r == OP_BIG_SHR) ?
                          (idx_ext_c + word_off_r) :
                          ((idx_ext_c >= word_off_r) ?
                           (idx_ext_c - word_off_r) : 24'hFFFFFF);
    assign src_valid_c  = (src_idx_c != 24'hFFFFFF) &&
                          (src_idx_c < len_ext_c);
    assign nei_idx_c    = (op_r == OP_BIG_SHR) ?
                          (src_idx_c + 24'd1) :
                          ((src_idx_c != 24'd0) ?
                           (src_idx_c - 24'd1) : 24'hFFFFFF);
    assign nei_valid_c  = (nei_idx_c != 24'hFFFFFF) &&
                          (nei_idx_c < len_ext_c) &&
                          (bit_off_r != 5'd0);

    assign wsh_in_c = (op_r == OP_BIG_SHR) ?
                      {b_r, a_r} : {a_r, b_r};

    assign wcmp_state_in = cmp_state_r;
    assign wcmp_a        = a_r;
    assign wcmp_b        = rd_data_r;
    assign wsh_in        = wsh_in_c;
    assign wsh_amt       = bit_off_r;
    assign wsh_dir       = (op_r == OP_BIG_SHL);
    assign wadd_mode     = (op_r == OP_BIG_SUB);
    assign wadd_a        = a_r;
    assign wadd_b        = b_r;
    assign wadd_cin      = carry_r;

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
            op_r         <= 6'd0;
            opa_r        <= {ACC_AW{1'b0}};
            opb_r        <= {ACC_AW{1'b0}};
            opr_r        <= {ACC_AW{1'b0}};
            len_r        <= 12'd0;
            word_off_r   <= 24'd0;
            bit_off_r    <= 5'd0;
            idx_r        <= 12'd0;
            a_r          <= 32'h0;
            b_r          <= 32'h0;
            cmp_state_r  <= 2'b00;
            carry_r      <= 1'b0;
        end
        else
        begin
            done_r <= 1'b0;

            case (state)
            S_IDLE:
            begin
                if (s_cmd_valid)
                begin
                    op_r        <= s_cmd_op;
                    opa_r       <= s_cmd_opa;
                    opb_r       <= s_cmd_opb;
                    opr_r       <= s_cmd_opr;
                    len_r       <= s_cmd_len;
                    word_off_r  <= word_off_ext_c;
                    bit_off_r   <= shift_amt_w[4:0];
                    idx_r       <= 12'd0;
                    cmp_state_r <= 2'b00;
                    error_r     <= 2'b00;
                    carry_r     <= s_cmd_opext[0];

                    if ((s_cmd_op != OP_BIG_CMP) &&
                        (s_cmd_op != OP_BIG_SHL) &&
                        (s_cmd_op != OP_BIG_SHR) &&
                        (s_cmd_op != OP_BIG_ADD) &&
                        (s_cmd_op != OP_BIG_SUB))
                    begin
                        error_r <= 2'b01;
                        done_r  <= 1'b1;
                    end
                    else if ((s_cmd_len == 12'd0) ||
                             ({4'b0, s_cmd_len} > BIGOP_WORDS))
                    begin
                        error_r <= 2'b10;
                        done_r  <= 1'b1;
                    end
                    else if (s_cmd_op == OP_BIG_CMP)
                    begin
                        mem_addr_r <= s_cmd_opa;
                        mem_we_r   <= 1'b0;
                        mem_ret_r  <= S_CP_GOT_A;
                        state      <= S_REQ;
                    end
                    else if ((s_cmd_op == OP_BIG_SHL) ||
                             (s_cmd_op == OP_BIG_SHR))
                    begin
                        state      <= S_SH_PREP;
                    end
                    else
                    begin
                        state      <= S_AD_PREP;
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

            S_CP_GOT_A:
            begin
                a_r        <= rd_data_r;
                mem_addr_r <= opb_r + {{(ACC_AW-12){1'b0}}, idx_r};
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_CP_GOT_B;
                state      <= S_REQ;
            end

            S_CP_GOT_B:
            begin
                cmp_state_r <= wcmp_state_out;
                if ((idx_r + 12'd1) >= len_r)
                begin
                    mem_addr_r  <= opr_r;
                    mem_wdata_r <= {30'b0, wcmp_state_out};
                    mem_we_r    <= 1'b1;
                    mem_ret_r   <= S_FIN;
                    state       <= S_REQ;
                end
                else
                begin
                    idx_r      <= idx_r + 12'd1;
                    mem_addr_r <= opa_r + {{(ACC_AW-12){1'b0}}, (idx_r + 12'd1)};
                    mem_we_r   <= 1'b0;
                    mem_ret_r  <= S_CP_GOT_A;
                    state      <= S_REQ;
                end
            end

            S_SH_PREP:
            begin
                if (!src_valid_c)
                begin
                    mem_addr_r  <= opr_r + {{(ACC_AW-12){1'b0}}, idx_r};
                    mem_wdata_r <= 32'h0;
                    mem_we_r    <= 1'b1;
                    mem_ret_r   <= S_SH_NEXT;
                    state       <= S_REQ;
                end
                else
                begin
                    mem_addr_r <= opa_r + src_idx_c[ACC_AW-1:0];
                    mem_we_r   <= 1'b0;
                    mem_ret_r  <= S_SH_GOT_MAIN;
                    state      <= S_REQ;
                end
            end

            S_SH_GOT_MAIN:
            begin
                a_r <= rd_data_r;
                if (nei_valid_c)
                begin
                    mem_addr_r <= opa_r + nei_idx_c[ACC_AW-1:0];
                    mem_we_r   <= 1'b0;
                    mem_ret_r  <= S_SH_GOT_NEI;
                    state      <= S_REQ;
                end
                else
                begin
                    b_r   <= 32'h0;
                    state <= S_SH_MAKE;
                end
            end

            S_SH_GOT_NEI:
            begin
                b_r   <= rd_data_r;
                state <= S_SH_MAKE;
            end

            S_SH_MAKE:
            begin
                mem_addr_r  <= opr_r + {{(ACC_AW-12){1'b0}}, idx_r};
                mem_wdata_r <= wsh_out;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_SH_NEXT;
                state       <= S_REQ;
            end

            S_SH_NEXT:
            begin
                if ((idx_r + 12'd1) >= len_r)
                begin
                    state <= S_FIN;
                end
                else
                begin
                    idx_r <= idx_r + 12'd1;
                    state <= S_SH_PREP;
                end
            end

            S_AD_PREP:
            begin
                mem_addr_r <= opa_r + {{(ACC_AW-12){1'b0}}, idx_r};
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_AD_GOT_A;
                state      <= S_REQ;
            end

            S_AD_GOT_A:
            begin
                a_r        <= rd_data_r;
                mem_addr_r <= opb_r + {{(ACC_AW-12){1'b0}}, idx_r};
                mem_we_r   <= 1'b0;
                mem_ret_r  <= S_AD_GOT_B;
                state      <= S_REQ;
            end

            S_AD_GOT_B:
            begin
                b_r   <= rd_data_r;
                state <= S_AD_MAKE;
            end

            S_AD_MAKE:
            begin
                mem_addr_r  <= opr_r + {{(ACC_AW-12){1'b0}}, idx_r};
                mem_wdata_r <= wadd_res;
                mem_we_r    <= 1'b1;
                mem_ret_r   <= S_AD_NEXT;
                carry_r     <= wadd_cout;
                state       <= S_REQ;
            end

            S_AD_NEXT:
            begin
                if ((idx_r + 12'd1) >= len_r)
                begin
                    mem_addr_r  <= opr_r + {{(ACC_AW-12){1'b0}}, len_r};
                    mem_wdata_r <= {31'b0, carry_r};
                    mem_we_r    <= 1'b1;
                    mem_ret_r   <= S_FIN;
                    state       <= S_REQ;
                end
                else
                begin
                    idx_r <= idx_r + 12'd1;
                    state <= S_AD_PREP;
                end
            end

            S_FIN:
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
