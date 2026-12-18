//==============================================================================
// Copyright K.K.
//
// Module      : pka_scalar_unit
// Description : Scalar arithmetic unit wrapper around the scalar arithmetic accelerator cluster
//               (MMUL/MODINV/HENSEL/MULLO/POLY/MEM).
//
//==============================================================================

module pka_scalar_unit #(
    parameter MEM_AW    = 13,
    parameter ACC_LANES = 2,
    parameter SCALAR_LANES = 4
) (
    input  wire                    clk,
    input  wire                    rst_n,

    input  wire                    s_cmd_valid,
    output wire                    s_cmd_ready,
    input  wire [5:0]              s_cmd_op,
    input  wire [MEM_AW-1:0]       s_cmd_opa,
    input  wire [MEM_AW-1:0]       s_cmd_opb,
    input  wire [MEM_AW-1:0]       s_cmd_opr,
    input  wire [MEM_AW-1:0]       s_cmd_opext,
    input  wire [7:0]              s_cmd_param,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [13:0]             s_cmd_len,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire [13:0]             s_cmd_bits,
    output wire                    m_rsp_done,
    output wire [1:0]              m_rsp_error,

    output wire                    m_mem_req,
    input  wire                    m_mem_gnt,
    output wire                    m_mem_we,
    output wire [MEM_AW-1:0]       m_mem_addr,
    output wire [3:0]              m_mem_be,
    output wire [31:0]             m_mem_wdata,
    input  wire [31:0]             m_mem_rdata,

    output wire [SCALAR_LANES-1:0] m_vec_req_valid,
    input  wire [SCALAR_LANES-1:0] m_vec_req_ready,
    output wire [SCALAR_LANES-1:0] m_vec_we,
    output wire [SCALAR_LANES*MEM_AW-1:0] m_vec_addr,
    output wire [SCALAR_LANES*4-1:0] m_vec_be,
    output wire [SCALAR_LANES*32-1:0] m_vec_wdata,
    input  wire [SCALAR_LANES-1:0] m_vec_rsp_valid,
    output wire [SCALAR_LANES-1:0] m_vec_rsp_ready,
    input  wire [SCALAR_LANES*32-1:0] m_vec_rsp_rdata,

    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [7:0]              s_protect,
    /* verilator lint_on UNUSEDSIGNAL */
    output wire [3:0]              m_fault,

    output wire                    arith_req_valid,
    input  wire                    arith_req_ready,
    output wire [3:0]              arith_op,
    output wire [1:0]              arith_mod_sel,
    output wire [3:0]              arith_aux_d,
    output wire [4*48-1:0]         arith_a,
    output wire [4*48-1:0]         arith_b,
    input  wire [4*96-1:0]         arith_rsp_data
);

    localparam [0:0] ST_IDLE = 1'b0;
    localparam [0:0] ST_BUSY = 1'b1;

    genvar gi;
    genvar gj;

    wire rst_i;
    wire accel_done;
    wire [1:0] accel_error;
    wire accel_req;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [15:0] accel_addr;
    /* verilator lint_on UNUSEDSIGNAL */
    wire [31:0] accel_wdata;
    wire [3:0]  accel_be;
    wire        accel_wen;
    wire [1:0]  accel_error_unused;
    wire [SCALAR_LANES-1:0] cl_vec_req_valid;
    wire [SCALAR_LANES-1:0] cl_vec_req_ready;
    wire [SCALAR_LANES-1:0] cl_vec_we;
    wire [SCALAR_LANES*16-1:0] cl_vec_addr;
    wire [SCALAR_LANES*4-1:0] cl_vec_be;
    wire [SCALAR_LANES*32-1:0] cl_vec_wdata;
    wire [SCALAR_LANES-1:0] cl_vec_rsp_valid;
    wire [SCALAR_LANES-1:0] cl_vec_rsp_ready;
    wire [SCALAR_LANES*32-1:0] cl_vec_rsp_rdata;
    wire [15:0] cl_addr_lane [0:SCALAR_LANES-1];

    reg [2:0] rst_sync_r;
    reg        state;
    reg        accel_valid_r;
    reg        done_r;
    reg [1:0]  error_r;
    reg [3:0]  fault_r;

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




    assign s_cmd_ready = (state == ST_IDLE) && (!accel_valid_r);

    pka_scalar_cluster #(
        .ACC_AW              (16),
        .ACC_LANES           (ACC_LANES),
        .ACC_MAX_WORDS       (257),
        .MODINV_WORDS        (257),
        .HENSEL_WORDS        (257),
        .ECC_MAX_WORDS       (257),
        .VEC_LANES           (SCALAR_LANES),
        .SHIFT_LSB_W         (MEM_AW)
    ) u_scalar_cluster (
        .clk           (clk),
        .rst_n         (rst_n),
        .s_cmd_valid   (accel_valid_r),
        .s_cmd_op      (s_cmd_op),
        .s_cmd_opa     ({{(16-MEM_AW){1'b0}}, s_cmd_opa}),
        .s_cmd_opb     ({{(16-MEM_AW){1'b0}}, s_cmd_opb}),
        .s_cmd_opr     ({{(16-MEM_AW){1'b0}}, s_cmd_opr}),
        .s_cmd_opext   ({{(16-MEM_AW){1'b0}}, s_cmd_opext}),
        .s_cmd_param   (s_cmd_param),
        .s_cmd_wlen    (s_cmd_len[8:0]),
        .s_cmd_len     (s_cmd_len[11:0]),
        .s_cmd_bits    (s_cmd_bits),
        .m_done        (accel_done),
        .m_error       (accel_error),
        .m_mem_req     (accel_req),
        .m_mem_addr    (accel_addr),
        .m_mem_wdata   (accel_wdata),
        .m_mem_be      (accel_be),
        .m_mem_wen     (accel_wen),
        .m_mem_gnt     (m_mem_gnt),
        .m_mem_rdata   (m_mem_rdata),
        .m_vec_req_valid (cl_vec_req_valid),
        .m_vec_req_ready (cl_vec_req_ready),
        .m_vec_we        (cl_vec_we),
        .m_vec_addr      (cl_vec_addr),
        .m_vec_be        (cl_vec_be),
        .m_vec_wdata     (cl_vec_wdata),
        .m_vec_rsp_valid (cl_vec_rsp_valid),
        .m_vec_rsp_ready (cl_vec_rsp_ready),
        .m_vec_rsp_rdata (cl_vec_rsp_rdata),
        .arith_req_valid (arith_req_valid),
        .arith_req_ready (arith_req_ready),
        .arith_op        (arith_op),
        .arith_mod_sel   (arith_mod_sel),
        .arith_aux_d     (arith_aux_d),
        .arith_a         (arith_a),
        .arith_b         (arith_b),
        .arith_rsp_data  (arith_rsp_data)
    );

    assign m_mem_req   = accel_req;
    assign m_mem_addr  = accel_addr[MEM_AW-1:0];
    assign m_mem_be    = accel_be;
    assign m_mem_wdata = accel_wdata;
    assign m_mem_we    = accel_wen;

    assign m_vec_req_valid = cl_vec_req_valid;
    assign m_vec_we        = cl_vec_we;
    assign m_vec_be        = cl_vec_be;
    assign m_vec_wdata     = cl_vec_wdata;
    assign m_vec_rsp_ready = cl_vec_rsp_ready;
    assign cl_vec_req_ready = m_vec_req_ready;
    assign cl_vec_rsp_valid = m_vec_rsp_valid;
    assign cl_vec_rsp_rdata = m_vec_rsp_rdata;

    generate
        for (gi = 0; gi < SCALAR_LANES; gi = gi + 1) begin : g_vec_split
            assign cl_addr_lane[gi] = cl_vec_addr[gi*16 + 15 : gi*16];
        end
    endgenerate
    generate
        for (gj = 0; gj < SCALAR_LANES; gj = gj + 1) begin : g_vec_addr
            assign m_vec_addr[gj*MEM_AW + MEM_AW - 1 : gj*MEM_AW] =
                cl_addr_lane[gj][MEM_AW-1:0];
        end
    endgenerate

    assign m_rsp_done  = done_r;
    assign m_rsp_error = error_r;
    assign m_fault     = fault_r;

    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            state         <= ST_IDLE;
            accel_valid_r <= 1'b0;
            done_r        <= 1'b0;
            error_r       <= 2'b00;
            fault_r       <= 4'h0;
        end
        else
        begin
            accel_valid_r <= 1'b0;
            done_r        <= 1'b0;

            case (state)
            ST_IDLE:
            begin
                if (s_cmd_valid && s_cmd_ready)
                begin
                    accel_valid_r <= 1'b1;
                    state         <= ST_BUSY;
                end
            end

            ST_BUSY:
            begin
                if (accel_done)
                begin
                    done_r  <= 1'b1;
                    error_r <= accel_error;
                    if (accel_error != 2'b00)
                    begin
                        fault_r <= fault_r | 4'b0001;
                    end
                    state   <= ST_IDLE;
                end
            end

            default:
            begin
                state <= ST_IDLE;
            end
            endcase

            if (s_protect[3] && s_cmd_valid)
            begin
                fault_r <= fault_r | 4'b0010;
            end
        end
    end

endmodule
