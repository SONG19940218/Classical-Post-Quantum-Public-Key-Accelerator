//==============================================================================
// Copyright K.K.
//
// Module      : pka_scalar_buf
// Description : Buffer compare, zero and copy engine for the scalar accelerator
//               cluster. Uses a four-lane decoupled vector memory interface with
//               a four-slot in-flight group queue for COPY and CMP streaming.
//
//==============================================================================

module pka_scalar_buf #(
    parameter ACC_AW              = 16,
    parameter VEC_LANES           = 4
) (
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire                   s_cmd_valid,
    input  wire [3:0]             s_cmd_op,
    input  wire [ACC_AW-1:0]      s_cmd_opa,
    input  wire [ACC_AW-1:0]      s_cmd_opb,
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
    input  wire [VEC_LANES*32-1:0] m_vec_rsp_rdata
);

    localparam [3:0] OP_CMP  = 4'd0;
    localparam [3:0] OP_ZERO = 4'd1;
    localparam [3:0] OP_COPY = 4'd2;
    localparam [1:0] KIND_NONE = 2'd0;
    localparam [1:0] KIND_RDA  = 2'd1;
    localparam [1:0] KIND_RDB  = 2'd2;
    localparam [1:0] KIND_WR   = 2'd3;

    localparam integer LP_ITER_4 = 4;
    localparam integer LP_ITER_16 = 16;
    integer ri;
    integer ri_1;
    integer ci;
    integer si;
    integer si_1;
    integer li;
    integer li_1;
    integer li_2;
    integer li_3;

    genvar gv_rsp;
    genvar gv_sel;

    wire rst_i;
    wire [31:0] vec_rsp_lane [0:VEC_LANES-1];
    wire [3:0] req_hs_c;
    wire [3:0] req_mask_next_c;
    wire       req_done_c;
    wire [ACC_AW-1:0] base_rd_c;
    wire [ACC_AW-1:0] base_wr_c;

    reg [2:0] rst_sync_r;
    reg        busy_r;
    reg        done_r;
    reg        len_err_r;
    reg        neq_r;
    reg [3:0]  op_r;
    reg [ACC_AW-1:0] opa_r;
    reg [ACC_AW-1:0] opb_r;
    reg [11:0] n_r;
    reg [10:0] groups_r;
    reg [10:0] rd_grp_r;
    reg [10:0] wr_grp_r;
    reg [1:0]  rd_kind_r;
    reg [11:0] rsp_cnt_r [0:3];
    reg        hold_r;
    reg [1:0]  hold_kind_r;
    reg [3:0]  hold_mask_r;
    reg [31:0] buf_a [0:15];
    reg [31:0] buf_b [0:15];
    reg [3:0] rd_mask_c;
    reg [3:0] wr_mask_c;
    reg [12:0] rd_rem;
    reg [12:0] wr_rem;
    reg wr_data_ready_c;
    reg cmp_ready_c;
    reg cmp_mismatch_c;
    reg [11:0] cmp_thresh_c;
    reg [1:0] sel_kind_c;
    reg [3:0] sel_active_c;
    reg [3:0] sel_mask_base_c;
    reg [3:0] sel_req_valid_c;
    reg [3:0] sel_we_c;
    reg [ACC_AW-1:0] sel_addr_arr [0:VEC_LANES-1];
    reg [3:0] sel_be_arr [0:VEC_LANES-1];
    reg [31:0] sel_wdata_arr [0:VEC_LANES-1];
    reg [3:0] sel_rsp_ready_c;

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


    assign m_done  = done_r;
    assign m_error = {1'b0, len_err_r | neq_r};

    // Active lane masks for the current read and write/compare group.
    always @(*)
    begin
        rd_rem = {1'b0, n_r} - {rd_grp_r, 2'b00};
        if (rd_rem >= 13'd4)
        begin
            rd_mask_c = 4'b1111;
        end
        else if (rd_rem == 13'd3)
        begin
            rd_mask_c = 4'b0111;
        end
        else if (rd_rem == 13'd2)
        begin
            rd_mask_c = 4'b0011;
        end
        else if (rd_rem == 13'd1)
        begin
            rd_mask_c = 4'b0001;
        end
        else
        begin
            rd_mask_c = 4'b0000;
        end

        wr_rem = {1'b0, n_r} - {wr_grp_r, 2'b00};
        if (wr_rem >= 13'd4)
        begin
            wr_mask_c = 4'b1111;
        end
        else if (wr_rem == 13'd3)
        begin
            wr_mask_c = 4'b0111;
        end
        else if (wr_rem == 13'd2)
        begin
            wr_mask_c = 4'b0011;
        end
        else if (wr_rem == 13'd1)
        begin
            wr_mask_c = 4'b0001;
        end
        else
        begin
            wr_mask_c = 4'b0000;
        end
    end

    // Writer/compare readiness based on ordered per-lane response counters.
    always @(*)
    begin
        wr_data_ready_c = 1'b0;
        cmp_ready_c     = 1'b0;
        cmp_mismatch_c  = 1'b0;
        cmp_thresh_c    = {wr_grp_r, 1'b0} + 12'd1;

        if (wr_mask_c != 4'b0000)
        begin
            if ((op_r == OP_ZERO) || ((op_r != OP_CMP) && (op_r != OP_COPY)))
            begin
                wr_data_ready_c = 1'b1;
            end
            else if (op_r == OP_COPY)
            begin
                wr_data_ready_c = 1'b1;
                for (ri = 0; ri < LP_ITER_4; ri = ri + 1)
                begin
                    if (wr_mask_c[ri] &&
                        (rsp_cnt_r[ri] <= {1'b0, wr_grp_r}))
                    begin
                        wr_data_ready_c = 1'b0;
                    end
                end
            end

            if (op_r == OP_CMP)
            begin
                cmp_ready_c = 1'b1;
                for (ri_1 = 0; ri_1 < LP_ITER_4; ri_1 = ri_1 + 1)
                begin
                    if (wr_mask_c[ri_1] &&
                        (rsp_cnt_r[ri_1] <= cmp_thresh_c))
                    begin
                        cmp_ready_c = 1'b0;
                    end
                end
            end
        end

        if (op_r == OP_CMP)
        begin
            for (ci = 0; ci < LP_ITER_4; ci = ci + 1)
            begin
                if (wr_mask_c[ci])
                begin
                    if (buf_a[{wr_grp_r[1:0], 2'b00} + ci] !=
                        buf_b[{wr_grp_r[1:0], 2'b00} + ci])
                    begin
                        cmp_mismatch_c = 1'b1;
                    end
                end
            end
        end
    end

    // Request scheduler: one four-lane group transaction at a time.
    generate
        for (gv_rsp = 0; gv_rsp < VEC_LANES; gv_rsp = gv_rsp + 1) begin : g_rsp_split
            assign vec_rsp_lane[gv_rsp] = m_vec_rsp_rdata[gv_rsp*32 + 31 : gv_rsp*32];
        end
    endgenerate
    always @(*)
    begin
        sel_kind_c      = KIND_NONE;
        sel_active_c    = 4'b0000;
        sel_mask_base_c = 4'b0000;

        if (busy_r)
        begin
            if (hold_r)
            begin
                sel_kind_c      = hold_kind_r;
                sel_mask_base_c = hold_mask_r;
                if (hold_kind_r == KIND_WR)
                begin
                    sel_active_c = wr_mask_c;
                end
                else
                begin
                    sel_active_c = rd_mask_c;
                end
            end
            else if (op_r == OP_CMP)
            begin
                if (rd_kind_r == KIND_RDB)
                begin
                    if (rd_grp_r < groups_r)
                    begin
                        sel_kind_c = KIND_RDB;
                    end
                end
                else if ((rd_grp_r < groups_r) &&
                         ((rd_grp_r - wr_grp_r) < 11'd4))
                begin
                    sel_kind_c = KIND_RDA;
                end
                if (sel_kind_c != KIND_NONE)
                begin
                    sel_active_c = rd_mask_c;
                end
            end
            else if (op_r == OP_COPY)
            begin
                if (wr_data_ready_c)
                begin
                    sel_kind_c = KIND_WR;
                end
                else if ((rd_grp_r < groups_r) &&
                         ((rd_grp_r - wr_grp_r) < 11'd4))
                begin
                    sel_kind_c = KIND_RDA;
                end
                if (sel_kind_c == KIND_WR)
                begin
                    sel_active_c = wr_mask_c;
                end
                else if (sel_kind_c == KIND_RDA)
                begin
                    sel_active_c = rd_mask_c;
                end
            end
            else
            begin
                if (wr_data_ready_c)
                begin
                    sel_kind_c = KIND_WR;
                end
                if (sel_kind_c == KIND_WR)
                begin
                    sel_active_c = wr_mask_c;
                end
            end
        end

        sel_req_valid_c = 4'b0000;
        sel_we_c        = 4'b0000;
        for (si = 0; si < VEC_LANES; si = si + 1)
        begin
            sel_addr_arr[si]  = {ACC_AW{1'b0}};
            sel_be_arr[si]    = 4'h0;
            sel_wdata_arr[si] = 32'h0;
        end
        sel_rsp_ready_c = 4'b0000;

        if (busy_r && ((op_r == OP_COPY) || (op_r == OP_CMP)))
        begin
            sel_rsp_ready_c = 4'b1111;
        end

        if (sel_kind_c != KIND_NONE)
        begin
            for (si_1 = 0; si_1 < VEC_LANES; si_1 = si_1 + 1)
            begin
                if (sel_active_c[si_1] && (!sel_mask_base_c[si_1]))
                begin
                    sel_req_valid_c[si_1] = 1'b1;
                    if (sel_kind_c == KIND_WR)
                    begin
                        sel_we_c[si_1] = 1'b1;
                        sel_addr_arr[si_1] =
                            base_wr_c + si_1[ACC_AW-1:0];
                        if (op_r == OP_COPY)
                        begin
                            sel_wdata_arr[si_1] =
                                buf_a[{wr_grp_r[1:0], 2'b00} + si_1];
                        end
                        else
                        begin
                            sel_wdata_arr[si_1] = 32'h0;
                        end
                    end
                    else if (sel_kind_c == KIND_RDA)
                    begin
                        sel_addr_arr[si_1] =
                            base_rd_c + si_1[ACC_AW-1:0];
                    end
                    else
                    begin
                        sel_addr_arr[si_1] =
                            opb_r + {29'b0, rd_grp_r, 2'b00} + si_1[ACC_AW-1:0];
                    end
                    sel_be_arr[si_1] = 4'hF;
                end
            end
        end

    end

    assign base_rd_c = opa_r + {29'b0, rd_grp_r, 2'b00};
    assign base_wr_c = opb_r + {29'b0, wr_grp_r, 2'b00};
    assign req_hs_c = sel_req_valid_c & m_vec_req_ready;
    assign req_mask_next_c = sel_mask_base_c | req_hs_c;
    assign req_done_c = (sel_kind_c != KIND_NONE) &&
                        ((req_mask_next_c & sel_active_c) == sel_active_c);

    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            busy_r <= 1'b0;
            done_r <= 1'b0;
            len_err_r <= 1'b0;
            neq_r <= 1'b0;
            op_r <= 4'd0;
            opa_r <= {ACC_AW{1'b0}};
            opb_r <= {ACC_AW{1'b0}};
            n_r <= 12'd0;
            groups_r <= 11'd0;
        end
        else
        begin
            done_r <= 1'b0;
            if (!busy_r)
            begin
                if (s_cmd_valid)
                begin
                    op_r <= s_cmd_op;
                    opa_r <= s_cmd_opa;
                    opb_r <= s_cmd_opb;
                    n_r <= s_cmd_len;
                    neq_r <= 1'b0;
                    len_err_r <= 1'b0;
                    if (s_cmd_len == 12'd0)
                    begin
                        len_err_r <= 1'b1;
                        done_r <= 1'b1;
                        groups_r <= 11'd0;
                    end
                    else
                    begin
                        groups_r <= ({1'b0, s_cmd_len} + 13'd3) >> 2;
                        busy_r <= 1'b1;
                    end
                end
            end
            else
            begin
                if (op_r == OP_CMP)
                begin
                    if (cmp_ready_c)
                    begin
                        neq_r <= neq_r | cmp_mismatch_c;
                        if ((wr_grp_r + 11'd1) >= groups_r)
                        begin
                            busy_r <= 1'b0;
                            done_r <= 1'b1;
                        end
                    end
                end
                if (sel_kind_c != KIND_NONE)
                begin
                    if (req_done_c)
                    begin
                        if (sel_kind_c == KIND_WR)
                        begin
                            if ((wr_grp_r + 11'd1) >= groups_r)
                            begin
                                busy_r <= 1'b0;
                                done_r <= 1'b1;
                            end
                        end
                    end
                end
            end
        end
    end
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            rd_grp_r <= 11'd0;
            wr_grp_r <= 11'd0;
            rd_kind_r <= KIND_RDA;
        end
        else
        begin
            if (!busy_r)
            begin
                if (s_cmd_valid)
                begin
                    rd_grp_r <= 11'd0;
                    wr_grp_r <= 11'd0;
                    rd_kind_r <= KIND_RDA;
                end
            end
            else
            begin
                if (op_r == OP_CMP)
                begin
                    if (cmp_ready_c)
                    begin
                        if ((wr_grp_r + 11'd1) >= groups_r)
                        begin
                        end
                        else
                        begin
                            wr_grp_r <= wr_grp_r + 11'd1;
                        end
                    end
                end
                if (sel_kind_c != KIND_NONE)
                begin
                    if (req_done_c)
                    begin
                        if (sel_kind_c == KIND_WR)
                        begin
                            if ((wr_grp_r + 11'd1) >= groups_r)
                            begin
                            end
                            else
                            begin
                                wr_grp_r <= wr_grp_r + 11'd1;
                            end
                        end
                        else if (sel_kind_c == KIND_RDA)
                        begin
                            if (op_r == OP_CMP)
                            begin
                                rd_kind_r <= KIND_RDB;
                            end
                            else
                            begin
                                rd_grp_r <= rd_grp_r + 11'd1;
                            end
                        end
                        else
                        begin
                            rd_kind_r <= KIND_RDA;
                            rd_grp_r <= rd_grp_r + 11'd1;
                        end
                    end
                end
            end
        end
    end
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            hold_r <= 1'b0;
            hold_kind_r <= KIND_NONE;
            hold_mask_r <= 4'b0000;
            for (li = 0; li < LP_ITER_4; li = li + 1)
            begin
                rsp_cnt_r[li] <= 12'd0;
            end
            for (li_1 = 0; li_1 < LP_ITER_16; li_1 = li_1 + 1)
            begin
                buf_a[li_1] <= 32'h0;
                buf_b[li_1] <= 32'h0;
            end
        end
        else
        begin
            if (!busy_r)
            begin
                if (s_cmd_valid)
                begin
                    hold_r <= 1'b0;
                    hold_kind_r <= KIND_NONE;
                    hold_mask_r <= 4'b0000;
                    for (li_2 = 0; li_2 < LP_ITER_4; li_2 = li_2 + 1)
                    begin
                        rsp_cnt_r[li_2] <= 12'd0;
                    end
                end
            end
            else
            begin
                for (li_3 = 0; li_3 < LP_ITER_4; li_3 = li_3 + 1)
                begin
                    if (m_vec_rsp_valid[li_3] && sel_rsp_ready_c[li_3])
                    begin
                        if (op_r == OP_CMP)
                        begin
                            if (rsp_cnt_r[li_3][0] == 1'b0)
                            begin
                                buf_a[{rsp_cnt_r[li_3][2:1], 2'b00} + li_3] <= vec_rsp_lane[li_3];
                            end
                            else
                            begin
                                buf_b[{rsp_cnt_r[li_3][2:1], 2'b00} + li_3] <= vec_rsp_lane[li_3];
                            end
                        end
                        else
                        begin
                            buf_a[{rsp_cnt_r[li_3][1:0], 2'b00} + li_3] <= vec_rsp_lane[li_3];
                        end
                        rsp_cnt_r[li_3] <= rsp_cnt_r[li_3] + 12'd1;
                    end
                end
                if (sel_kind_c != KIND_NONE)
                begin
                    if (req_done_c)
                    begin
                        hold_r <= 1'b0;
                        hold_kind_r <= KIND_NONE;
                        hold_mask_r <= 4'b0000;
                    end
                    else
                    begin
                        hold_r <= 1'b1;
                        hold_kind_r <= sel_kind_c;
                        hold_mask_r <= req_mask_next_c;
                    end
                end
            end
        end
    end

    assign m_vec_req_valid = sel_req_valid_c;
    assign m_vec_we        = sel_we_c;
    assign m_vec_rsp_ready = sel_rsp_ready_c;
    generate
        for (gv_sel = 0; gv_sel < VEC_LANES; gv_sel = gv_sel + 1) begin : g_sel_pack
            assign m_vec_addr[gv_sel*ACC_AW + ACC_AW - 1 : gv_sel*ACC_AW] = sel_addr_arr[gv_sel];
            assign m_vec_be[gv_sel*4 + 3 : gv_sel*4] = sel_be_arr[gv_sel];
            assign m_vec_wdata[gv_sel*32 + 31 : gv_sel*32] = sel_wdata_arr[gv_sel];
        end
    endgenerate

endmodule
