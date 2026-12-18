//==============================================================================
// Copyright K.K.
//
// Module      : pka_hash_if
// Description : External HASH streaming interface (HIF) controller with
//               scratch DMA, 64-bit absorb packing and squeeze unpacking.
//               Command ops: 0 INIT, 1 ABSORB, 2 FINAL, 3 SQUEEZE.
//               s_cmd_len[15] selects squeeze stream-to-coeff mode (1) vs
//               scratch DMA mode (0); len[14:0] is the byte count.
//
//==============================================================================

module pka_hash_if #(
    parameter MEM_AW = 13
) (
    input  wire                    clk,
    input  wire                    rst_n,

    input  wire                    s_cmd_valid,
    output wire                    s_cmd_ready,
    input  wire [1:0]              s_cmd_op,
    input  wire [2:0]              s_cmd_alg,
    input  wire [MEM_AW-1:0]       s_cmd_addr,
    input  wire [15:0]             s_cmd_len,
    output wire                    m_rsp_done,
    output wire [1:0]              m_rsp_error,

    output wire                    m_mem_req,
    input  wire                    m_mem_gnt,
    output wire                    m_mem_we,
    output wire [MEM_AW-1:0]       m_mem_addr,
    output wire [3:0]              m_mem_be,
    output wire [31:0]             m_mem_wdata,
    input  wire [31:0]             m_mem_rdata,

    output wire                    m_stream_valid,
    input  wire                    m_stream_ready,
    output wire [63:0]             m_stream_data,
    output wire [7:0]              m_stream_keep,
    output wire                    m_stream_last,

    output wire                    o_hif_cmd_valid,
    input  wire                    i_hif_cmd_ready,
    output wire [1:0]              o_hif_cmd_op,
    output wire [2:0]              o_hif_cmd_alg,
    output wire [15:0]             o_hif_cmd_len,
    output wire                    o_hif_data_valid,
    input  wire                    i_hif_data_ready,
    output wire [63:0]             o_hif_data,
    output wire [7:0]              o_hif_data_keep,
    output wire                    o_hif_data_last,
    input  wire                    i_hif_rsp_valid,
    output wire                    o_hif_rsp_ready,
    input  wire [63:0]             i_hif_rsp_data,
    input  wire                    i_hif_rsp_last,
    input  wire [1:0]              i_hif_rsp_error
);

    localparam [3:0] ST_IDLE      = 4'd0;
    localparam [3:0] ST_CMD       = 4'd1;
    localparam [3:0] ST_ABS_W0    = 4'd2;
    localparam [3:0] ST_ABS_W1    = 4'd3;
    localparam [3:0] ST_ABS_SEND  = 4'd4;
    localparam [3:0] ST_SQZ_WAIT  = 4'd5;
    localparam [3:0] ST_SQZ_WR0   = 4'd6;
    localparam [3:0] ST_SQZ_WR1   = 4'd7;
    localparam [3:0] ST_SQZ_STRM  = 4'd8;
    localparam [3:0] ST_DONE      = 4'd9;

    wire rst_i;
    wire [15:0] rem_bytes;

    reg [2:0] rst_sync_r;
    reg [3:0]  state;
    reg [1:0]  cmd_op_r;
    reg [2:0]  alg_r;
    reg [MEM_AW-1:0] base_addr_r;
    reg [15:0] len_r;
    reg [15:0] sent_r;
    reg        stream_mode_r;
    reg [31:0] low_word_r;
    reg [63:0] data_r;
    reg [7:0]  keep_r;
    reg        last_r;
    reg [63:0] strm_data_r;
    reg [7:0]  strm_keep_r;
    reg        strm_last_r;
    reg [63:0] sqz_data_r;
    reg [MEM_AW-1:0] sqz_mem_addr_r;
    reg [15:0] sqz_left_r;
    reg        sqz_hif_last_r;
    reg        done_r;
    reg [1:0]  error_r;
    reg [7:0] keep_calc;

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



    // Remaining bytes for absorb current beat (before low-word consumed)
    assign rem_bytes = len_r - sent_r;

    always @(*)
    begin
        if (rem_bytes >= 16'd8)
        begin
            keep_calc = 8'hFF;
        end
        else
        begin
            case (rem_bytes[2:0])
            3'd1:
            begin
                keep_calc = 8'h01;
            end
            3'd2:
            begin
                keep_calc = 8'h03;
            end
            3'd3:
            begin
                keep_calc = 8'h07;
            end
            3'd4:
            begin
                keep_calc = 8'h0F;
            end
            3'd5:
            begin
                keep_calc = 8'h1F;
            end
            3'd6:
            begin
                keep_calc = 8'h3F;
            end
            3'd7:
            begin
                keep_calc = 8'h7F;
            end
            default:
            begin
                keep_calc = 8'hFF;
            end
            endcase
        end
    end

    assign s_cmd_ready = (state == ST_IDLE);
    assign m_rsp_done  = done_r;
    assign m_rsp_error = error_r;

    assign m_mem_req   = (state == ST_ABS_W0) || (state == ST_ABS_W1) ||
                         (state == ST_SQZ_WR0) || (state == ST_SQZ_WR1);
    assign m_mem_we    = (state == ST_SQZ_WR0) || (state == ST_SQZ_WR1);
    assign m_mem_addr  = (state == ST_ABS_W0) ? (base_addr_r + (sent_r >> 2)) :
                         (state == ST_ABS_W1) ? (base_addr_r + (sent_r >> 2) + 1'b1) :
                         sqz_mem_addr_r;
    assign m_mem_be    = 4'hF;
    assign m_mem_wdata = (state == ST_SQZ_WR0) ? sqz_data_r[31:0] :
                         (state == ST_SQZ_WR1) ? sqz_data_r[63:32] :
                         sqz_data_r[31:0];

    assign m_stream_valid = (state == ST_SQZ_STRM);
    assign m_stream_data  = strm_data_r;
    assign m_stream_keep  = strm_keep_r;
    assign m_stream_last  = strm_last_r;

    assign o_hif_cmd_valid = (state == ST_CMD);
    assign o_hif_cmd_op    = cmd_op_r;
    assign o_hif_cmd_alg   = alg_r;
    assign o_hif_cmd_len   = {1'b0, len_r[14:0]};

    assign o_hif_data_valid = (state == ST_ABS_SEND);
    assign o_hif_data       = data_r;
    assign o_hif_data_keep  = keep_r;
    assign o_hif_data_last  = last_r;

    assign o_hif_rsp_ready  = (state == ST_SQZ_WAIT);

    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            state            <= ST_IDLE;
            cmd_op_r         <= 2'b00;
            alg_r            <= 3'b000;
            base_addr_r      <= {MEM_AW{1'b0}};
            len_r            <= 16'h0;
            sent_r           <= 16'h0;
            stream_mode_r    <= 1'b0;
            low_word_r       <= 32'h0;
            data_r           <= 64'h0;
            keep_r           <= 8'h0;
            last_r           <= 1'b0;
            strm_data_r      <= 64'h0;
            strm_keep_r      <= 8'h0;
            strm_last_r      <= 1'b0;
            sqz_data_r       <= 64'h0;
            sqz_mem_addr_r   <= {MEM_AW{1'b0}};
            sqz_left_r       <= 16'h0;
            sqz_hif_last_r   <= 1'b0;
            done_r           <= 1'b0;
            error_r          <= 2'b00;
        end
        else
        begin
            done_r <= 1'b0;

            case (state)
            ST_IDLE:
            begin
                if (s_cmd_valid && s_cmd_ready)
                begin
                    cmd_op_r      <= s_cmd_op;
                    alg_r         <= s_cmd_alg;
                    base_addr_r   <= s_cmd_addr;
                    len_r         <= {1'b0, s_cmd_len[14:0]};
                    sent_r        <= 16'h0;
                    stream_mode_r <= s_cmd_len[15];
                    error_r       <= 2'b00;
                    if ((s_cmd_op == 2'd0) || (s_cmd_op == 2'd1) ||
                        (s_cmd_op == 2'd2) || (s_cmd_op == 2'd3))
                    begin
                        if ((s_cmd_op == 2'd1) && (s_cmd_len[14:0] == 15'd0))
                        begin
                            state <= ST_DONE;
                        end
                        else
                        begin
                            state <= ST_CMD;
                        end
                    end
                    else
                    begin
                        error_r <= 2'b01;
                        state   <= ST_DONE;
                    end
                end
            end

            ST_CMD:
            begin
                if (i_hif_cmd_ready)
                begin
                    if (cmd_op_r == 2'd1)
                    begin
                        sent_r <= 16'd0;
                        state  <= ST_ABS_W0;
                    end
                    else if (cmd_op_r == 2'd3)
                    begin
                        sqz_left_r     <= len_r;
                        sqz_mem_addr_r <= base_addr_r;
                        state          <= ST_SQZ_WAIT;
                    end
                    else
                    begin
                        state <= ST_DONE;
                    end
                end
            end

            ST_ABS_W0:
            begin
                if (m_mem_gnt)
                begin
                    low_word_r <= m_mem_rdata;
                    if (rem_bytes <= 16'd4)
                    begin
                        data_r <= {32'h0, m_mem_rdata};
                        keep_r <= keep_calc;
                        last_r <= 1'b1;
                        sent_r <= len_r;
                        state  <= ST_ABS_SEND;
                    end
                    else
                    begin
                        state <= ST_ABS_W1;
                    end
                end
            end

            ST_ABS_W1:
            begin
                if (m_mem_gnt)
                begin
                    data_r <= {m_mem_rdata, low_word_r};
                    keep_r <= keep_calc;
                    if (rem_bytes <= 16'd8)
                    begin
                        last_r <= 1'b1;
                        sent_r <= len_r;
                    end
                    else
                    begin
                        last_r <= 1'b0;
                        sent_r <= sent_r + 16'd8;
                    end
                    state <= ST_ABS_SEND;
                end
            end

            ST_ABS_SEND:
            begin
                if (i_hif_data_ready)
                begin
                    if (last_r)
                    begin
                        state <= ST_DONE;
                    end
                    else
                    begin
                        state <= ST_ABS_W0;
                    end
                end
            end

            ST_SQZ_WAIT:
            begin
                if (i_hif_rsp_valid)
                begin
                    if (i_hif_rsp_error != 2'b00)
                    begin
                        error_r <= 2'b10;
                        state   <= ST_DONE;
                    end
                    else if (stream_mode_r)
                    begin
                        strm_data_r <= i_hif_rsp_data;
                        if (sqz_left_r >= 16'd8)
                        begin
                            strm_keep_r <= 8'hFF;
                        end
                        else
                        begin
                            case (sqz_left_r[2:0])
                            3'd1:
                            begin
                                strm_keep_r <= 8'h01;
                            end
                            3'd2:
                            begin
                                strm_keep_r <= 8'h03;
                            end
                            3'd3:
                            begin
                                strm_keep_r <= 8'h07;
                            end
                            3'd4:
                            begin
                                strm_keep_r <= 8'h0F;
                            end
                            3'd5:
                            begin
                                strm_keep_r <= 8'h1F;
                            end
                            3'd6:
                            begin
                                strm_keep_r <= 8'h3F;
                            end
                            3'd7:
                            begin
                                strm_keep_r <= 8'h7F;
                            end
                            default:
                            begin
                                strm_keep_r <= 8'hFF;
                            end
                            endcase
                        end
                        strm_last_r <= i_hif_rsp_last || (sqz_left_r <= 16'd8);
                        state <= ST_SQZ_STRM;
                    end
                    else
                    begin
                        sqz_data_r     <= i_hif_rsp_data;
                        sqz_hif_last_r <= i_hif_rsp_last;
                        state          <= ST_SQZ_WR0;
                    end
                end
            end

            ST_SQZ_WR0:
            begin
                if (m_mem_gnt)
                begin
                    if (sqz_left_r <= 16'd4)
                    begin
                        sqz_left_r <= 16'd0;
                        state      <= ST_DONE;
                    end
                    else
                    begin
                        sqz_mem_addr_r  <= sqz_mem_addr_r + 1'b1;
                        sqz_left_r      <= sqz_left_r - 16'd4;
                        state           <= ST_SQZ_WR1;
                    end
                end
            end

            ST_SQZ_WR1:
            begin
                if (m_mem_gnt)
                begin
                    sqz_mem_addr_r <= sqz_mem_addr_r + 1'b1;
                    if (sqz_left_r <= 16'd4)
                    begin
                        sqz_left_r <= 16'd0;
                        state      <= ST_DONE;
                    end
                    else
                    begin
                        sqz_left_r <= sqz_left_r - 16'd4;
                        if (sqz_hif_last_r)
                        begin
                            state <= ST_DONE;
                        end
                        else
                        begin
                            state <= ST_SQZ_WAIT;
                        end
                    end
                end
            end

            ST_SQZ_STRM:
            begin
                if (m_stream_ready)
                begin
                    if (strm_last_r)
                    begin
                        state <= ST_DONE;
                    end
                    else
                    begin
                        if (sqz_left_r > 16'd8)
                        begin
                            sqz_left_r <= sqz_left_r - 16'd8;
                        end
                        else
                        begin
                            sqz_left_r <= 16'd0;
                        end
                        state <= ST_SQZ_WAIT;
                    end
                end
            end

            ST_DONE:
            begin
                done_r <= 1'b1;
                state  <= ST_IDLE;
            end

            default:
            begin
                state <= ST_IDLE;
            end
            endcase
        end
    end

endmodule
