//==============================================================================
// Copyright K.K.
//
// Module      : pka_hensel_lift
// Description : Hensel lifting engine for inverse modulo a power of two,
//               integrated onto the shared vector memory channel (lane 0).
//
//==============================================================================

module pka_hensel_lift #(
    parameter ACC_AW              = 16,
    parameter HENSEL_WORDS        = 257,
    parameter VEC_LANES           = 4
) (
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire                   s_cmd_valid,
    input  wire [ACC_AW-1:0]      s_cmd_opa,
    input  wire [ACC_AW-1:0]      s_cmd_opr,
    input  wire [8:0]             s_cmd_wlen,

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

    localparam [3:0] S_IDLE = 4'd0;
    localparam [3:0] S_A0   = 4'd1;
    localparam [3:0] S_X0   = 4'd2;
    localparam [3:0] S_WX0  = 4'd3;
    localparam [3:0] S_RA   = 4'd4;
    localparam [3:0] S_END  = 4'd6;
    localparam [3:0] S_WX   = 4'd7;
    localparam [3:0] S_DONE = 4'd8;
    localparam [3:0] S_ACC  = 4'd9;
    localparam [3:0] S_X0B  = 4'd10;
    localparam [3:0] S_ACC2 = 4'd11;
    localparam [3:0] S_WX2  = 4'd12;

    genvar gv;

    wire [ACC_AW-1:0] a_addr;
    wire [ACC_AW-1:0] x_addr;
    wire [ACC_AW-1:0] a1_addr;
    wire [ACC_AW-1:0] x2_addr;
    wire [31:0]       rsp_word;
    wire              need_pair2;
    wire [31:0]       x0_tw_w;
    wire [95:0]       acc_p0_w;
    wire [95:0]       acc_p1_w;
    wire [95:0]       acc_csa_s_w;
    wire [95:0]       acc_csa_c_w;
    wire [3:0] rd_got_next;
    wire      rst_n_s;

    reg  [3:0]        st;
    reg  [ACC_AW-1:0] a_base, r_base;
    reg  [8:0]        wlen;
    reg  [8:0]        l_r;
    reg  [8:0]        i_r;
    reg  [2:0]        nx;
    reg  [31:0]       a0_r;
    reg  [31:0]       x0_r;
    reg  [31:0]       xl_r;
    reg  [31:0]       p0_low_r;
    reg  [63:0]       pair_r0;
    reg  [63:0]       pair_r1;
    reg  [31:0]       a_i;
    reg  [31:0]       x_j;
    reg  [31:0]       a_i1;
    reg  [31:0]       x_j1;
    reg  [3:0]        rd_sent_r;
    reg  [3:0]        rd_got_r;
    reg  [95:0]       acc;
    reg               done_r;
    reg  [1:0]        err_r;
    reg               rd_wait_r;
    reg [3:0]  req_valid_c;
    reg [3:0]  req_we_c;
    reg [3:0]  rsp_ready_c;
    reg [ACC_AW-1:0] req_addr_c;
    reg [31:0] req_wdata_c;
    reg [191:0] arith_a_c;
    reg [191:0] arith_b_c;
    reg [95:0] wmac_a_c;
    reg [95:0] wmac_b_c;
    reg [95:0] wmac_c_c;
    reg [95:0] wmac_d_c;
    reg [95:0] wmac_e_c;
    reg [2:0] rst_sync_r;

assign a_addr   = a_base + {{(ACC_AW-9){1'b0}}, i_r};
assign x_addr   = r_base + {{(ACC_AW-9){1'b0}}, (l_r - i_r)};
assign a1_addr  = a_base + {{(ACC_AW-9){1'b0}}, (i_r + 9'd1)};
assign x2_addr  = r_base + {{(ACC_AW-9){1'b0}}, (l_r - i_r - 9'd1)};
assign rsp_word = m_vec_rsp_rdata[31:0];
assign need_pair2 = (i_r < l_r);
assign x0_tw_w = 32'd2 - p0_low_r;
assign acc_p0_w    = {32'd0, pair_r0};
assign acc_p1_w    = need_pair2 ? {32'd0, pair_r1} : 96'd0;
assign acc_csa_s_w = acc ^ acc_p0_w ^ acc_p1_w;
assign acc_csa_c_w = (acc & acc_p0_w) | (acc & acc_p1_w) |
                     (acc_p0_w & acc_p1_w);
assign rd_got_next = rd_got_r | (m_vec_rsp_valid[3:0] & rsp_ready_c[3:0]);


always @(*)
begin
    wmac_a_c = 96'd0;
    wmac_b_c = 96'd0;
    wmac_c_c = 96'd0;
    wmac_d_c = 96'd0;
    wmac_e_c = 96'd0;
    case (st)
    S_ACC2:
    begin
        wmac_a_c = acc_csa_s_w;
        wmac_b_c = {acc_csa_c_w[94:0], 1'b0};
    end
    S_WX2:
    begin
        wmac_a_c = acc;
        wmac_b_c = {32'd0, arith_rsp_data[63:0]};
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

assign m_done  = done_r;
assign m_error = err_r;



always @(*)
begin
    arith_a_c = 192'd0;
    arith_b_c = 192'd0;
    case (st)
    S_X0: begin
        if (a0_r[0]) begin
            arith_a_c[47:0] = {16'd0, a0_r};
            arith_b_c[47:0] = {16'd0, x0_r};
        end
    end
    S_X0B: begin
        arith_a_c[47:0] = {16'd0, x0_r};
        arith_b_c[47:0] = {16'd0, x0_tw_w};
    end
    S_ACC: begin
        arith_a_c[47:0] = {16'd0, a_i};
        arith_b_c[47:0] = {16'd0, x_j};
        if (need_pair2) begin
            arith_a_c[95:48] = {16'd0, a_i1};
            arith_b_c[95:48] = {16'd0, x_j1};
        end
    end
    S_END: begin
        arith_a_c[47:0] = {16'd0, acc[31:0]};
        arith_b_c[47:0] = {16'd0, x0_r};
    end
    S_WX2: begin
        arith_a_c[47:0] = {16'd0, a0_r};
        arith_b_c[47:0] = {16'd0, xl_r};
    end
    default: begin
        arith_a_c = 192'd0;
        arith_b_c = 192'd0;
    end
    endcase
end

assign arith_req_valid = ((st == S_X0) && a0_r[0]) || (st == S_X0B) ||
                         (st == S_ACC) || (st == S_END) || (st == S_WX2);
assign arith_op      = 4'd0;
assign arith_mod_sel = 2'd0;
assign arith_aux_d   = 4'd0;
assign arith_a       = arith_a_c;
assign arith_b       = arith_b_c;

always @(*)
begin
    req_valid_c = 4'h0;
    req_we_c    = 4'h0;
    rsp_ready_c = 4'h0;
    req_addr_c  = {ACC_AW{1'b0}};
    req_wdata_c = 32'h0;
    case (st)
    S_A0:
    begin
        if (!rd_wait_r)
        begin
            req_valid_c[0] = 1'b1;
            req_addr_c = a_base;
        end
    end
    S_RA:
    begin
        // Dual-lane pair fetch: lane 0 reads A[i], lane 1 reads X[l-i].
        if (!rd_sent_r[0])
        begin
            req_valid_c[0] = 1'b1;
            req_addr_c = a_addr;
        end
        if (!rd_sent_r[1])
        begin
            req_valid_c[1] = 1'b1;
        end
        if (need_pair2)
        begin
            if (!rd_sent_r[2])
            begin
                req_valid_c[2] = 1'b1;
            end
            if (!rd_sent_r[3])
            begin
                req_valid_c[3] = 1'b1;
            end
        end
    end
    S_WX0:
    begin
        req_valid_c[0] = 1'b1;
        req_we_c[0]    = 1'b1;
        req_addr_c = r_base;
        req_wdata_c = x0_r;
    end
    S_WX:
    begin
        req_valid_c[0] = 1'b1;
        req_we_c[0]    = 1'b1;
        req_addr_c = r_base + {{(ACC_AW-9){1'b0}}, l_r};
        req_wdata_c = xl_r;
    end
    default:
    begin
        req_valid_c = 4'h0;
    end
    endcase
    if (st == S_A0) begin
        if (rd_wait_r)
        begin
            rsp_ready_c[0] = 1'b1;
        end
    end else if (st == S_RA) begin
        if (rd_sent_r[0] && (!rd_got_r[0]))
        begin
            rsp_ready_c[0] = 1'b1;
        end
        if (rd_sent_r[1] && (!rd_got_r[1]))
        begin
            rsp_ready_c[1] = 1'b1;
        end
        if (rd_sent_r[2] && (!rd_got_r[2]))
        begin
            rsp_ready_c[2] = 1'b1;
        end
        if (rd_sent_r[3] && (!rd_got_r[3]))
        begin
            rsp_ready_c[3] = 1'b1;
        end
    end
end

assign m_vec_req_valid = req_valid_c;
assign m_vec_we = req_we_c;
assign m_vec_rsp_ready = rsp_ready_c;
assign m_vec_be = {16{1'b1}};
generate
    for (gv = 0; gv < VEC_LANES; gv = gv + 1) begin : g_vec_hen
        if (gv == 0) begin : g_lane0
            assign m_vec_addr[ACC_AW-1:0] = req_addr_c;
            assign m_vec_wdata[31:0] = req_wdata_c;
        end else if (gv == 1) begin : g_lane1
            assign m_vec_addr[gv*ACC_AW + ACC_AW - 1 : gv*ACC_AW] = (st == S_RA) ? x_addr : {ACC_AW{1'b0}};
            assign m_vec_wdata[gv*32 + 31 : gv*32] = 32'h0;
        end else if (gv == 2) begin : g_lane2
            assign m_vec_addr[gv*ACC_AW + ACC_AW - 1 : gv*ACC_AW] = (st == S_RA) ? a1_addr : {ACC_AW{1'b0}};
            assign m_vec_wdata[gv*32 + 31 : gv*32] = 32'h0;
        end else if (gv == 3) begin : g_lane3
            assign m_vec_addr[gv*ACC_AW + ACC_AW - 1 : gv*ACC_AW] = (st == S_RA) ? x2_addr : {ACC_AW{1'b0}};
            assign m_vec_wdata[gv*32 + 31 : gv*32] = 32'h0;
        end else begin : g_lane_hi
            assign m_vec_addr[gv*ACC_AW + ACC_AW - 1 : gv*ACC_AW] = {ACC_AW{1'b0}};
            assign m_vec_wdata[gv*32 + 31 : gv*32] = 32'h0;
        end
    end
endgenerate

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

always @(posedge clk or negedge rst_n_s) begin
    if (!rst_n_s) begin
        st     <= S_IDLE;
        a_base <= {ACC_AW{1'b0}};
        r_base <= {ACC_AW{1'b0}};
        wlen   <= 9'd0;
        l_r    <= 9'd0;
        i_r    <= 9'd0;
        nx     <= 3'd0;
        a0_r   <= 32'd0;
        x0_r   <= 32'd0;
        xl_r   <= 32'd0;
        a_i    <= 32'd0;
        x_j    <= 32'd0;
        a_i1   <= 32'd0;
        x_j1   <= 32'd0;
        rd_sent_r <= 4'b0000;
        rd_got_r  <= 4'b0000;
        acc    <= 96'd0;
        done_r <= 1'b0;
        err_r  <= 2'd0;
        rd_wait_r <= 1'b0;
        p0_low_r <= 32'd0;
        pair_r0 <= 64'd0;
        pair_r1 <= 64'd0;
    end else begin
        done_r <= 1'b0;

        case (st)
        S_IDLE: begin
            rd_wait_r <= 1'b0;
            rd_sent_r <= 4'b0000;
            rd_got_r  <= 4'b0000;
            if (s_cmd_valid) begin
                err_r  <= 2'd0;
                a_base <= s_cmd_opa;
                r_base <= s_cmd_opr;
                wlen   <= s_cmd_wlen;
                l_r    <= 9'd0;
                i_r    <= 9'd0;
                acc    <= 96'd0;
                if ((s_cmd_wlen == 9'd0) || (s_cmd_wlen > HENSEL_WORDS)) begin
                    err_r  <= 2'b10;
                    done_r <= 1'b1;
                end else begin
                    st <= S_A0;
                end
            end
        end
        S_A0: begin
            if (!rd_wait_r) begin
                if (m_vec_req_ready[0])
                begin
                    rd_wait_r <= 1'b1;
                end
            end else if (m_vec_rsp_valid[0]) begin
                a0_r <= rsp_word;
                x0_r <= 32'd1;
                nx   <= 3'd0;
                rd_wait_r <= 1'b0;
                st   <= S_X0;
            end
        end
        S_X0: begin
            if (a0_r[0] == 1'b0) begin
                err_r  <= 2'b10;
                st     <= S_DONE;
            end else if (arith_req_ready) begin
                if (nx == 3'd5) begin
                    acc <= {32'd0, arith_rsp_data[63:32]};
                    st  <= S_WX0;
                end else begin
                    p0_low_r <= arith_rsp_data[31:0];
                    st <= S_X0B;
                end
            end
        end
        S_X0B: begin
            if (arith_req_ready) begin
                x0_r <= arith_rsp_data[31:0];
                nx   <= nx + 3'd1;
                st   <= S_X0;
            end
        end
        S_WX0: begin
            if (m_vec_req_ready[0]) begin
                l_r <= 9'd1;
                i_r <= 9'd1;
                rd_sent_r <= 4'b0000;
                rd_got_r  <= 4'b0000;
                st  <= (wlen == 9'd1) ? S_DONE : S_RA;
            end
        end
        S_RA: begin
            if (req_valid_c[0] && m_vec_req_ready[0])
            begin
                rd_sent_r[0] <= 1'b1;
            end
            if (req_valid_c[1] && m_vec_req_ready[1])
            begin
                rd_sent_r[1] <= 1'b1;
            end
            if (req_valid_c[2] && m_vec_req_ready[2])
            begin
                rd_sent_r[2] <= 1'b1;
            end
            if (req_valid_c[3] && m_vec_req_ready[3])
            begin
                rd_sent_r[3] <= 1'b1;
            end
            if (m_vec_rsp_valid[0] && rsp_ready_c[0]) begin
                a_i <= rsp_word;
                rd_got_r[0] <= 1'b1;
            end
            if (m_vec_rsp_valid[1] && rsp_ready_c[1]) begin
                x_j <= m_vec_rsp_rdata[63:32];
                rd_got_r[1] <= 1'b1;
            end
            if (m_vec_rsp_valid[2] && rsp_ready_c[2]) begin
                a_i1 <= m_vec_rsp_rdata[95:64];
                rd_got_r[2] <= 1'b1;
            end
            if (m_vec_rsp_valid[3] && rsp_ready_c[3]) begin
                x_j1 <= m_vec_rsp_rdata[127:96];
                rd_got_r[3] <= 1'b1;
            end
            if ((rd_got_next[0]) && (rd_got_next[1]) &&
                ((!need_pair2) || ((rd_got_next[2]) && (rd_got_next[3]))))
            begin
                st <= S_ACC;
            end
        end
        S_ACC: begin
            if (arith_req_ready) begin
                pair_r0 <= arith_rsp_data[63:0];
                pair_r1 <= arith_rsp_data[159:96];
                st <= S_ACC2;
            end
        end
        S_ACC2: begin
            acc <= wmac_sum;
            rd_sent_r <= 4'b0000;
            rd_got_r  <= 4'b0000;
            if ((i_r + (need_pair2 ? 9'd2 : 9'd1)) > l_r) begin
                st <= S_END;
            end else begin
                i_r <= i_r + (need_pair2 ? 9'd2 : 9'd1);
                st  <= S_RA;
            end
        end
        S_END: begin
            if (arith_req_ready) begin
                xl_r <= 32'd0 - arith_rsp_data[31:0];
                st   <= S_WX;
            end
        end
        S_WX: begin
            if (m_vec_req_ready[0]) begin
                st <= S_WX2;
            end
        end
        S_WX2: begin
            if (arith_req_ready) begin
                acc <= {32'd0, wmac_sum[95:32]};
                i_r <= 9'd1;
                rd_sent_r <= 4'b0000;
                rd_got_r  <= 4'b0000;
                if (l_r == (wlen - 9'd1)) begin
                    st <= S_DONE;
                end else begin
                    l_r <= l_r + 9'd1;
                    st  <= S_RA;
                end
            end
        end
        S_DONE: begin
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
