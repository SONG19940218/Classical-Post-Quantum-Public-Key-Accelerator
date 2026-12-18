//==============================================================================
// Copyright K.K.
//
// Module      : pka_monitor
// Description : Self-test, fault aggregation and side-channel protection
//               control (mask/constant-time/noise configuration).
//
//==============================================================================

module pka_monitor #(

) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        s_cmd_valid,
    output wire        s_cmd_ready,
    input  wire [2:0]  s_cmd_op,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [31:0] s_cmd_param,
    /* verilator lint_on UNUSEDSIGNAL */
    output wire        m_rsp_done,
    output wire [1:0]  m_rsp_error,
    output wire [3:0]  m_rsp_fault,

    input  wire [3:0]  s_scalar_fault,
    input  wire [3:0]  s_ntt_fault,
    input  wire [3:0]  s_coeff_fault,
    input  wire [3:0]  s_fft_fault,
    input  wire [3:0]  s_mem_fault,
    input  wire [3:0]  s_key_fault,

    output wire [7:0]  m_protect,
    output wire        m_key_zeroize,
    output wire [31:0] o_fault_count,
    output wire [31:0] o_status,

    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [31:0] i_noise_src,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire        i_noise_src_valid,
    input  wire        i_dpa_disable
);

    localparam [1:0] ST_IDLE = 2'd0;
    localparam [1:0] ST_KAT  = 2'd1;
    localparam [1:0] ST_RSP  = 2'd2;

    wire rst_i;
    wire [3:0] fault_now;
    wire [31:0] kat_prod;
    wire [31:0] kat_next;
    wire [31:0] kat_p0;
    wire [31:0] kat_p1;
    wire [31:0] kat_p2;
    wire [31:0] kat_p3;
    wire [31:0] kat_p4;
    wire [31:0] kat_q0;
    wire [31:0] kat_q1;
    wire [31:0] kat_q2;

    reg [2:0] rst_sync_r;
    reg [1:0]  state;
    reg [7:0]  protect_r;
    reg [3:0]  fault_sticky_r;
    reg [3:0]  kat_cnt_r;
    reg        kat_pass_r;
    reg [31:0] kat_acc_r;
    reg [31:0] fault_count_r;
    reg        done_r;
    reg [1:0]  error_r;
    reg        zeroize_r;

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



    assign fault_now = s_scalar_fault | s_ntt_fault | s_coeff_fault |
                       s_fft_fault | s_mem_fault | s_key_fault;

    assign s_cmd_ready   = (state == ST_IDLE);
    assign m_rsp_done    = done_r;
    assign m_rsp_error   = error_r;
    assign m_rsp_fault   = fault_sticky_r;
    assign m_protect     = protect_r;
    assign m_key_zeroize = zeroize_r;
    assign o_fault_count = fault_count_r;
    assign o_status      = {22'b0, zeroize_r, kat_pass_r, protect_r};
    // Balanced add tree over the ten constant-multiply terms (saves nine
    // adder levels compared with the serial shift/add chain).
    assign kat_p0 = (kat_acc_r << 20) + (kat_acc_r << 19);
    assign kat_p1 = (kat_acc_r << 16) + (kat_acc_r << 14);
    assign kat_p2 = (kat_acc_r << 13) + (kat_acc_r << 10);
    assign kat_p3 = (kat_acc_r << 9) + (kat_acc_r << 3);
    assign kat_p4 = (kat_acc_r << 2) + kat_acc_r;
    assign kat_q0 = kat_p0 + kat_p1;
    assign kat_q1 = kat_p2 + kat_p3;
    assign kat_q2 = kat_q0 + kat_q1;
    assign kat_prod = kat_q2 + kat_p4;
    assign kat_next = kat_prod + 32'd1013904223;

    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            state <= ST_IDLE;
            protect_r <= 8'h07;
            fault_sticky_r <= 4'h0;
        end
        else
        begin
            if (fault_now != 4'h0)
            begin
                fault_sticky_r <= fault_sticky_r | fault_now;
            end
            case (state)
            ST_IDLE:
            begin
                if (s_cmd_valid)
                begin
                    case (s_cmd_op)
                    3'd0:
                    begin
                        state <= ST_KAT;
                    end
                    3'd1:
                    begin
                        state <= ST_IDLE;
                    end
                    3'd2:
                    begin
                        protect_r <= s_cmd_param[7:0];
                        state <= ST_IDLE;
                    end
                    3'd3:
                    begin
                        fault_sticky_r <= 4'h0;
                        state <= ST_IDLE;
                    end
                    3'd4:
                    begin
                        state <= ST_IDLE;
                    end
                    default:
                    begin
                        state <= ST_IDLE;
                    end
                    endcase
                end
            end
            ST_KAT:
            begin
                if (kat_cnt_r == 4'd15)
                begin
                    state <= ST_IDLE;
                end
            end
            ST_RSP:
            begin
                state <= ST_IDLE;
            end
            default:
            begin
                state <= ST_IDLE;
            end
            endcase
            if (i_noise_src_valid && (!i_dpa_disable))
            begin
                protect_r[2] <= 1'b1;
            end
        end
    end
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            kat_cnt_r <= 4'h0;
            kat_pass_r <= 1'b0;
            kat_acc_r <= 32'h0;
        end
        else
        begin
            case (state)
            ST_IDLE:
            begin
                if (s_cmd_valid)
                begin
                    case (s_cmd_op)
                    3'd0:
                    begin
                        kat_cnt_r <= 4'h0;
                        kat_pass_r <= 1'b1;
                        kat_acc_r <= 32'h9E37_79B9;
                    end
                    3'd1:
                    begin
                    end
                    3'd2:
                    begin
                    end
                    3'd3:
                    begin
                    end
                    3'd4:
                    begin
                    end
                    default:
                    begin
                    end
                    endcase
                end
            end
            ST_KAT:
            begin
                kat_acc_r <= kat_next;
                if (fault_now != 4'h0)
                begin
                    kat_pass_r <= 1'b0;
                end
                if (kat_cnt_r == 4'd15)
                begin
                    if (kat_pass_r && (fault_now == 4'h0) && (kat_next == 32'h8A05_8049))
                    begin
                    end
                    else
                    begin
                        kat_pass_r <= 1'b0;
                    end
                end
                else
                begin
                    kat_cnt_r <= kat_cnt_r + 1'b1;
                end
            end
            ST_RSP:
            begin
            end
            default:
            begin
            end
            endcase
        end
    end
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            fault_count_r <= 32'h0;
            done_r <= 1'b0;
        end
        else
        begin
            done_r <= 1'b0;
            if (fault_now != 4'h0)
            begin
                fault_count_r <= fault_count_r + 32'd1;
            end
            case (state)
            ST_IDLE:
            begin
                if (s_cmd_valid)
                begin
                    case (s_cmd_op)
                    3'd0:
                    begin
                    end
                    3'd1:
                    begin
                        done_r <= 1'b1;
                    end
                    3'd2:
                    begin
                        done_r <= 1'b1;
                    end
                    3'd3:
                    begin
                        fault_count_r <= 32'h0;
                        done_r <= 1'b1;
                    end
                    3'd4:
                    begin
                        done_r <= 1'b1;
                    end
                    default:
                    begin
                        done_r <= 1'b1;
                    end
                    endcase
                end
            end
            ST_KAT:
            begin
                if (kat_cnt_r == 4'd15)
                begin
                    if (kat_pass_r && (fault_now == 4'h0) && (kat_next == 32'h8A05_8049))
                    begin
                        done_r <= 1'b1;
                    end
                    else
                    begin
                        done_r <= 1'b1;
                    end
                end
            end
            ST_RSP:
            begin
                done_r <= 1'b1;
            end
            default:
            begin
            end
            endcase
        end
    end
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            error_r <= 2'b00;
            zeroize_r <= 1'b0;
        end
        else
        begin
            zeroize_r <= 1'b0;
            if ((protect_r[3] == 1'b1) && (fault_now != 4'h0))
            begin
                zeroize_r <= 1'b1;
            end
            case (state)
            ST_IDLE:
            begin
                if (s_cmd_valid)
                begin
                    error_r <= 2'b00;
                    case (s_cmd_op)
                    3'd0:
                    begin
                    end
                    3'd1:
                    begin
                    end
                    3'd2:
                    begin
                    end
                    3'd3:
                    begin
                    end
                    3'd4:
                    begin
                        zeroize_r <= 1'b1;
                    end
                    default:
                    begin
                        error_r <= 2'b01;
                    end
                    endcase
                end
            end
            ST_KAT:
            begin
                if (kat_cnt_r == 4'd15)
                begin
                    if (kat_pass_r && (fault_now == 4'h0) && (kat_next == 32'h8A05_8049))
                    begin
                        error_r <= 2'b00;
                    end
                    else
                    begin
                        error_r <= 2'b10;
                    end
                end
            end
            ST_RSP:
            begin
            end
            default:
            begin
            end
            endcase
        end
    end

endmodule
