//==============================================================================
// Copyright K.K.
//
// Module      : pka_mem_subsys
// Description : 32 KB multi-bank operand memory (8 x 4KB external SRAM banks)
//               with pipelined per-bank access, decoupled NTT vector request/
//               response interface, legacy req/gnt masters, key protection and
//               parallel zeroize.
//
//==============================================================================

module pka_mem_subsys #(
    parameter MEM_AW      = 13,
    parameter MEM_BANK_AW = 10,
    parameter NTT_LANES   = 4,
    parameter COEFF_LANES = 4,
    parameter FFT_LANES   = 2,
    parameter SCALAR_LANES = 4
) (
    input  wire                       clk,
    input  wire                       rst_n,

    input  wire                       s_host_valid,
    output wire                       s_host_ready,
    input  wire                       s_host_we,
    input  wire [MEM_AW-1:0]          s_host_addr,
    input  wire [3:0]                 s_host_be,
    input  wire [31:0]                s_host_wdata,
    output wire [31:0]                s_host_rdata,

    input  wire                       s_scalar_req,
    output wire                       s_scalar_gnt,
    input  wire                       s_scalar_we,
    input  wire [MEM_AW-1:0]          s_scalar_addr,
    input  wire [3:0]                 s_scalar_be,
    input  wire [31:0]                s_scalar_wdata,
    output wire [31:0]                s_scalar_rdata,

    input  wire [NTT_LANES-1:0]       s_ntt_req_valid,
    output wire [NTT_LANES-1:0]       s_ntt_req_ready,
    input  wire [NTT_LANES-1:0]       s_ntt_we,
    input  wire [NTT_LANES*MEM_AW-1:0] s_ntt_addr,
    input  wire [NTT_LANES*4-1:0]     s_ntt_be,
    input  wire [NTT_LANES*32-1:0]    s_ntt_wdata,
    output wire [NTT_LANES-1:0]       s_ntt_rsp_valid,
    input  wire [NTT_LANES-1:0]       s_ntt_rsp_ready,
    output wire [NTT_LANES*32-1:0]    s_ntt_rsp_rdata,

    input  wire                       s_coeff_req,
    output wire                       s_coeff_gnt,
    input  wire                       s_coeff_we,
    input  wire [MEM_AW-1:0]          s_coeff_addr,
    input  wire [3:0]                 s_coeff_be,
    input  wire [31:0]                s_coeff_wdata,
    output wire [31:0]                s_coeff_rdata,

    input  wire [COEFF_LANES-1:0]     s_coeffv_req_valid,
    output wire [COEFF_LANES-1:0]     s_coeffv_req_ready,
    input  wire [COEFF_LANES-1:0]     s_coeffv_we,
    input  wire [COEFF_LANES*MEM_AW-1:0] s_coeffv_addr,
    input  wire [COEFF_LANES*4-1:0]   s_coeffv_be,
    input  wire [COEFF_LANES*32-1:0]  s_coeffv_wdata,
    output wire [COEFF_LANES-1:0]     s_coeffv_rsp_valid,
    input  wire [COEFF_LANES-1:0]     s_coeffv_rsp_ready,
    output wire [COEFF_LANES*32-1:0]  s_coeffv_rsp_rdata,

    input  wire [SCALAR_LANES-1:0]    s_scalarv_req_valid,
    output wire [SCALAR_LANES-1:0]    s_scalarv_req_ready,
    input  wire [SCALAR_LANES-1:0]    s_scalarv_we,
    input  wire [SCALAR_LANES*MEM_AW-1:0] s_scalarv_addr,
    input  wire [SCALAR_LANES*4-1:0]  s_scalarv_be,
    input  wire [SCALAR_LANES*32-1:0] s_scalarv_wdata,
    output wire [SCALAR_LANES-1:0]    s_scalarv_rsp_valid,
    input  wire [SCALAR_LANES-1:0]    s_scalarv_rsp_ready,
    output wire [SCALAR_LANES*32-1:0] s_scalarv_rsp_rdata,

    input  wire [FFT_LANES-1:0]       s_fft_req_valid,
    output wire [FFT_LANES-1:0]       s_fft_req_ready,
    input  wire [FFT_LANES-1:0]       s_fft_we,
    input  wire [FFT_LANES*MEM_AW-1:0] s_fft_addr,
    input  wire [FFT_LANES*4-1:0]     s_fft_be,
    input  wire [FFT_LANES*32-1:0]    s_fft_wdata,
    output wire [FFT_LANES-1:0]       s_fft_rsp_valid,
    input  wire [FFT_LANES-1:0]       s_fft_rsp_ready,
    output wire [FFT_LANES*32-1:0]    s_fft_rsp_rdata,

    input  wire                       s_hash_req,
    output wire                       s_hash_gnt,
    input  wire                       s_hash_we,
    input  wire [MEM_AW-1:0]          s_hash_addr,
    input  wire [3:0]                 s_hash_be,
    input  wire [31:0]                s_hash_wdata,
    output wire [31:0]                s_hash_rdata,

    input  wire                       s_key_req,
    output wire                       s_key_gnt,
    input  wire                       s_key_we,
    input  wire [MEM_AW-1:0]          s_key_addr,
    input  wire [3:0]                 s_key_be,
    input  wire [31:0]                s_key_wdata,
    output wire [31:0]                s_key_rdata,

    output wire                       o_mem0_en,
    output wire                       o_mem0_we,
    output wire [MEM_BANK_AW-1:0]     o_mem0_addr,
    output wire [3:0]                 o_mem0_be,
    output wire [31:0]                o_mem0_wdata,
    input  wire [31:0]                i_mem0_rdata,

    output wire                       o_mem1_en,
    output wire                       o_mem1_we,
    output wire [MEM_BANK_AW-1:0]     o_mem1_addr,
    output wire [3:0]                 o_mem1_be,
    output wire [31:0]                o_mem1_wdata,
    input  wire [31:0]                i_mem1_rdata,

    output wire                       o_mem2_en,
    output wire                       o_mem2_we,
    output wire [MEM_BANK_AW-1:0]     o_mem2_addr,
    output wire [3:0]                 o_mem2_be,
    output wire [31:0]                o_mem2_wdata,
    input  wire [31:0]                i_mem2_rdata,

    output wire                       o_mem3_en,
    output wire                       o_mem3_we,
    output wire [MEM_BANK_AW-1:0]     o_mem3_addr,
    output wire [3:0]                 o_mem3_be,
    output wire [31:0]                o_mem3_wdata,
    input  wire [31:0]                i_mem3_rdata,

    output wire                       o_mem4_en,
    output wire                       o_mem4_we,
    output wire [MEM_BANK_AW-1:0]     o_mem4_addr,
    output wire [3:0]                 o_mem4_be,
    output wire [31:0]                o_mem4_wdata,
    input  wire [31:0]                i_mem4_rdata,

    output wire                       o_mem5_en,
    output wire                       o_mem5_we,
    output wire [MEM_BANK_AW-1:0]     o_mem5_addr,
    output wire [3:0]                 o_mem5_be,
    output wire [31:0]                o_mem5_wdata,
    input  wire [31:0]                i_mem5_rdata,

    output wire                       o_mem6_en,
    output wire                       o_mem6_we,
    output wire [MEM_BANK_AW-1:0]     o_mem6_addr,
    output wire [3:0]                 o_mem6_be,
    output wire [31:0]                o_mem6_wdata,
    input  wire [31:0]                i_mem6_rdata,

    output wire                       o_mem7_en,
    output wire                       o_mem7_we,
    output wire [MEM_BANK_AW-1:0]     o_mem7_addr,
    output wire [3:0]                 o_mem7_be,
    output wire [31:0]                o_mem7_wdata,
    input  wire [31:0]                i_mem7_rdata,

    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [7:0]                 s_protect,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire                       s_zeroize,
    input  wire [3:0]                 s_map_cfg,
    input  wire [5:0]                 s_qos_cfg,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [31:0]                s_qos_owner_cfg,
    /* verilator lint_on UNUSEDSIGNAL */
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [31:0]                s_qos_timeout_cfg,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire                       s_perf_clr,
    output wire [31:0]                o_perf_cycles,
    output wire [31:0]                o_perf_requests,
    output wire [31:0]                o_perf_reads,
    output wire [31:0]                o_perf_writes,
    output wire [31:0]                o_perf_conflicts,
    output wire [3:0]                 m_fault
);

    localparam [3:0] OWN_HOST    = 4'd0;
    localparam [3:0] OWN_SCALAR  = 4'd1;
    localparam [3:0] OWN_NTT     = 4'd2;
    localparam [3:0] OWN_COEFF   = 4'd3;
    localparam [3:0] OWN_FFT     = 4'd4;
    localparam [3:0] OWN_HASH    = 4'd5;
    localparam [3:0] OWN_KEY     = 4'd6;
    localparam [3:0] OWN_COEFFV  = 4'd7;
    localparam [3:0] OWN_SCALARV = 4'd8;
    localparam integer REQ_N            = 5 + NTT_LANES + COEFF_LANES + FFT_LANES + SCALAR_LANES;
    localparam integer REQ_HOST         = 0;
    localparam integer REQ_SCALAR       = 1;
    localparam integer REQ_NTT_BASE     = 2;
    localparam integer REQ_COEFF        = 2 + NTT_LANES;
    localparam integer REQ_COEFFV_BASE  = 3 + NTT_LANES;
    localparam integer REQ_FFT_BASE     = 3 + NTT_LANES + COEFF_LANES;
    localparam integer REQ_SCALARV_BASE = 3 + NTT_LANES + COEFF_LANES + FFT_LANES;
    localparam integer REQ_HASH         = 3 + NTT_LANES + COEFF_LANES + FFT_LANES + SCALAR_LANES;
    localparam integer REQ_KEY          = 4 + NTT_LANES + COEFF_LANES + FFT_LANES + SCALAR_LANES;
    localparam [MEM_AW-1:0] KEY_BASE = (1 << MEM_AW) - 2048;

    localparam integer LP_ITER_4 = 4;
    localparam integer LP_ITER_8 = 8;
    integer ci;
    integer ntt_rsp_i;
    integer coeffv_rsp_i;
    integer fft_rsp_i;
    integer scalarv_rsp_i;
    integer ci_1;
    integer ci_2;
    integer ci_3;
    integer ci_4;
    integer mb_i;
    integer qp_i;
    integer qa_i;
    integer sb;
    integer sb_1;
    integer sk;
    integer sk_1;
    integer sidx;
    integer pc_i;
    integer pc_b;
    integer pc_b_1;
    integer pc_s;
    integer pc_s_1;
    integer pc_hits;
    integer rb;
    integer b;
    integer b_1;
    integer l;
    integer l_1;
    integer l_2;
    integer l_3;
    integer l_4;
    integer l_5;
    integer l_6;
    integer l_7;
    integer l_8;
    integer l_9;
    integer l_10;
    integer l_11;
    integer l_12;
    integer l_13;
    integer l_sp2;
    integer l_11_sp2;
    integer l_4_sp2;
    integer l_10_sp2;

    genvar gv_ntt_req;
    genvar gv_coeffv_req;
    genvar gv_fft_req;
    genvar gv_scalarv_req;
    genvar kg;
    genvar ng;
    genvar cg;
    genvar sg;

    wire rst_i;
    wire host_fault;
    wire host_fault_req;
    wire zero_block;
    wire any_p1;
    wire any_p2;
    wire host_wr_acc;
    wire scalar_wr_acc;
    wire coeff_wr_acc;
    wire hash_wr_acc;
    wire key_wr_acc;
    wire [MEM_AW-1:0] ntt_addr_l [0:NTT_LANES-1];
    wire [3:0] ntt_be_l [0:NTT_LANES-1];
    wire [31:0] ntt_wdata_l [0:NTT_LANES-1];
    wire [MEM_AW-1:0] coeffv_addr_l [0:COEFF_LANES-1];
    wire [3:0] coeffv_be_l [0:COEFF_LANES-1];
    wire [31:0] coeffv_wdata_l [0:COEFF_LANES-1];
    wire [MEM_AW-1:0] fft_addr_l [0:FFT_LANES-1];
    wire [3:0] fft_be_l [0:FFT_LANES-1];
    wire [31:0] fft_wdata_l [0:FFT_LANES-1];
    wire [MEM_AW-1:0] scalarv_addr_l [0:SCALAR_LANES-1];
    wire [3:0] scalarv_be_l [0:SCALAR_LANES-1];
    wire [31:0] scalarv_wdata_l [0:SCALAR_LANES-1];
    reg [31:0] fft_rsp_lane [0:FFT_LANES-1];
    reg [31:0] ntt_rsp_lane [0:NTT_LANES-1];
    reg [31:0] coeffv_rsp_lane [0:COEFF_LANES-1];
    reg [31:0] scalarv_rsp_lane [0:SCALAR_LANES-1];
    wire        zb;
    wire [MEM_BANK_AW-1:0] zaddr;
    wire [31:0] zwdata;
    wire [3:0]  zbe;

    reg [2:0] rst_sync_r;
    reg        p1_valid [0:7];
    reg        p1_we    [0:7];
    reg [3:0]  p1_owner [0:7];
    reg [1:0]  p1_lane  [0:7];
    reg [MEM_AW-1:0] p1_addr [0:7];
    reg [3:0]  p1_be    [0:7];
    reg [31:0] p1_wdata [0:7];
    reg        p2_valid [0:7];
    reg        p2_we    [0:7];
    reg [3:0]  p2_owner [0:7];
    reg [1:0]  p2_lane  [0:7];
    reg [31:0] bank_rdata [0:7];
    reg        host_rd_gnt_r;
    reg [31:0] host_rdata_r;
    reg        scalar_rd_gnt_r;
    reg [31:0] scalar_rdata_r;
    reg        coeff_rd_gnt_r;
    reg [31:0] coeff_rdata_r;
    reg        hash_rd_gnt_r;
    reg [31:0] hash_rdata_r;
    reg        key_rd_gnt_r;
    reg [31:0] key_rdata_r;
    reg host_rd_pending_r;
    reg scalar_rd_pending_r;
    reg coeff_rd_pending_r;
    reg hash_rd_pending_r;
    reg key_rd_pending_r;
    reg [31:0] ntt_rsp_fifo [0:NTT_LANES*4-1];
    reg [1:0]  ntt_wptr_r [0:NTT_LANES-1];
    reg [1:0]  ntt_rptr_r [0:NTT_LANES-1];
    reg [2:0]  ntt_fifo_cnt_r [0:NTT_LANES-1];
    reg [2:0]  ntt_rd_out_r [0:NTT_LANES-1];
    reg [31:0] coeffv_rsp_fifo [0:COEFF_LANES*4-1];
    reg [1:0]  coeffv_wptr_r [0:COEFF_LANES-1];
    reg [1:0]  coeffv_rptr_r [0:COEFF_LANES-1];
    reg [2:0]  coeffv_fifo_cnt_r [0:COEFF_LANES-1];
    reg [2:0]  coeffv_rd_out_r [0:COEFF_LANES-1];
    reg [31:0] fft_rsp_fifo [0:FFT_LANES*4-1];
    reg [1:0]  fft_wptr_r [0:FFT_LANES-1];
    reg [1:0]  fft_rptr_r [0:FFT_LANES-1];
    reg [2:0]  fft_fifo_cnt_r [0:FFT_LANES-1];
    reg [2:0]  fft_rd_out_r [0:FFT_LANES-1];
    reg [31:0] scalarv_rsp_fifo [0:SCALAR_LANES*4-1];
    reg [1:0]  scalarv_wptr_r [0:SCALAR_LANES-1];
    reg [1:0]  scalarv_rptr_r [0:SCALAR_LANES-1];
    reg [2:0]  scalarv_fifo_cnt_r [0:SCALAR_LANES-1];
    reg [2:0]  scalarv_rd_out_r [0:SCALAR_LANES-1];
    reg [3:0]  fault_r;
    reg [MEM_BANK_AW-1:0] zero_cnt_r;
    reg        zero_busy_r;
    reg        zero_pending_r;
    reg [4:0]  rr_ptr_r;
    reg [REQ_N-1:0] c_valid;
    reg [REQ_N-1:0] c_we;
    reg [MEM_AW-1:0] c_addr [0:REQ_N-1];
    reg [3:0]  c_be [0:REQ_N-1];
    reg [31:0] c_wdata [0:REQ_N-1];
    reg [3:0]  c_owner [0:REQ_N-1];
    reg [1:0]  c_lane [0:REQ_N-1];
    reg [2:0] c_mbank [0:REQ_N-1];
    reg [1:0] c_prio [0:REQ_N-1];
    reg [7:0] qos_wait_r [0:REQ_N-1];
    reg [1:0] c_prio_eff [0:REQ_N-1];
    reg [7:0] qos_thr_c;
    reg [2:0] own_tout_code;
    reg [7:0] own_thr_c;
    reg        sel_valid [0:7];
    reg        sel_we    [0:7];
    reg [3:0]  sel_owner [0:7];
    reg [1:0]  sel_lane  [0:7];
    reg [MEM_AW-1:0] sel_addr [0:7];
    reg [3:0]  sel_be    [0:7];
    reg [31:0] sel_wdata [0:7];
    reg [REQ_N-1:0] acc;
    reg     best_found;
    reg [1:0] best_prio;
    reg [31:0] perf_cycles_r;
    reg [31:0] perf_requests_r;
    reg [31:0] perf_reads_r;
    reg [31:0] perf_writes_r;
    reg [31:0] perf_conflicts_r;
    reg [31:0] acc_req_cnt_c;
    reg [31:0] acc_rd_cnt_c;
    reg [31:0] acc_wr_cnt_c;
    reg        conflict_c;
    reg [NTT_LANES-1:0] ntt_resp_v;
    reg [COEFF_LANES-1:0] coeffv_resp_v;
    reg [SCALAR_LANES-1:0] scalarv_resp_v;
    reg host_rsp_v;
    reg [31:0] host_rsp_data;
    reg scalar_rsp_v;
    reg [31:0] scalar_rsp_data;
    reg coeff_rsp_v;
    reg [31:0] coeff_rsp_data;
    reg [FFT_LANES-1:0] fft_rsp_v;
    reg hash_rsp_v;
    reg [31:0] hash_rsp_data;
    reg key_rsp_v;
    reg [31:0] key_rsp_data;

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

    // Per-bank pipeline stage 1 (registered arbitration) and stage 2 (response tag)


    always @(*)
    begin
        bank_rdata[0] = i_mem0_rdata;
        bank_rdata[1] = i_mem1_rdata;
        bank_rdata[2] = i_mem2_rdata;
        bank_rdata[3] = i_mem3_rdata;
        bank_rdata[4] = i_mem4_rdata;
        bank_rdata[5] = i_mem5_rdata;
        bank_rdata[6] = i_mem6_rdata;
        bank_rdata[7] = i_mem7_rdata;
    end

    // Registered legacy-master response pulses and data

    // One-outstanding read flags for legacy req/gnt masters

    // NTT decoupled response FIFOs (depth 4 per lane) and outstanding counters

    // Coeff vector decoupled response FIFOs (depth 4 per lane) and outstanding counters

    // FFT decoupled response FIFOs (depth 4 per lane) and outstanding counters

    // Scalar vector decoupled response FIFOs (depth 4 per lane)

    // Zeroize and fault state

    assign host_fault = (s_host_addr >= KEY_BASE) && (!s_protect[4]);
    assign host_fault_req = s_host_valid && host_fault;

    assign zero_block = zero_pending_r || zero_busy_r || s_zeroize;

    assign any_p1 = p1_valid[0] || p1_valid[1] || p1_valid[2] || p1_valid[3] ||
                    p1_valid[4] || p1_valid[5] || p1_valid[6] || p1_valid[7];
    assign any_p2 = p2_valid[0] || p2_valid[1] || p2_valid[2] || p2_valid[3] ||
                    p2_valid[4] || p2_valid[5] || p2_valid[6] || p2_valid[7];

    // Candidate request vectors

    always @(*)
    begin
        c_valid = {REQ_N{1'b0}};
        c_we    = {REQ_N{1'b0}};
        for (ci = 0; ci < REQ_N; ci = ci + 1)
        begin
            c_addr[ci]  = {MEM_AW{1'b0}};
            c_be[ci]    = 4'h0;
            c_wdata[ci] = 32'h0;
            c_owner[ci] = OWN_HOST;
            c_lane[ci]  = 2'd0;
        end

        if (!zero_block)
        begin
            // Host
            c_valid[REQ_HOST] = s_host_valid && !host_fault && !host_rd_pending_r;
            c_we[REQ_HOST]    = s_host_we;
            c_addr[REQ_HOST]  = s_host_addr;
            c_be[REQ_HOST]    = s_host_be;
            c_wdata[REQ_HOST] = s_host_wdata;
            c_owner[REQ_HOST] = OWN_HOST;
            c_lane[REQ_HOST]  = 2'd0;

            // Scalar
            c_valid[REQ_SCALAR] = s_scalar_req && !scalar_rd_pending_r;
            c_we[REQ_SCALAR]    = s_scalar_we;
            c_addr[REQ_SCALAR]  = s_scalar_addr;
            c_be[REQ_SCALAR]    = s_scalar_be;
            c_wdata[REQ_SCALAR] = s_scalar_wdata;
            c_owner[REQ_SCALAR] = OWN_SCALAR;
            c_lane[REQ_SCALAR]  = 2'd0;

            // NTT lanes (decoupled request/response)
            for (ci_1 = 0; ci_1 < NTT_LANES; ci_1 = ci_1 + 1)
            begin
                c_valid[REQ_NTT_BASE + ci_1] = s_ntt_req_valid[ci_1] &&
                    (s_ntt_we[ci_1] || (ntt_rd_out_r[ci_1] < 3'd4));
                c_we[REQ_NTT_BASE + ci_1]    = s_ntt_we[ci_1];
                c_addr[REQ_NTT_BASE + ci_1]  = ntt_addr_l[ci_1];
                c_be[REQ_NTT_BASE + ci_1]    = ntt_be_l[ci_1];
                c_wdata[REQ_NTT_BASE + ci_1] = ntt_wdata_l[ci_1];
                c_owner[REQ_NTT_BASE + ci_1] = OWN_NTT;
                c_lane[REQ_NTT_BASE + ci_1]  = ci_1[1:0];
            end

            // Coeff
            c_valid[REQ_COEFF] = s_coeff_req && !coeff_rd_pending_r;
            c_we[REQ_COEFF]    = s_coeff_we;
            c_addr[REQ_COEFF]  = s_coeff_addr;
            c_be[REQ_COEFF]    = s_coeff_be;
            c_wdata[REQ_COEFF] = s_coeff_wdata;
            c_owner[REQ_COEFF] = OWN_COEFF;
            c_lane[REQ_COEFF]  = 2'd0;

            // Coeff vector lanes (decoupled request/response)
            for (ci_2 = 0; ci_2 < COEFF_LANES; ci_2 = ci_2 + 1)
            begin
                c_valid[REQ_COEFFV_BASE + ci_2] = s_coeffv_req_valid[ci_2] &&
                    (s_coeffv_we[ci_2] || (coeffv_rd_out_r[ci_2] < 3'd4));
                c_we[REQ_COEFFV_BASE + ci_2]    = s_coeffv_we[ci_2];
                c_addr[REQ_COEFFV_BASE + ci_2]  = coeffv_addr_l[ci_2];
                c_be[REQ_COEFFV_BASE + ci_2]    = coeffv_be_l[ci_2];
                c_wdata[REQ_COEFFV_BASE + ci_2] = coeffv_wdata_l[ci_2];
                c_owner[REQ_COEFFV_BASE + ci_2] = OWN_COEFFV;
                c_lane[REQ_COEFFV_BASE + ci_2]  = ci_2[1:0];
            end

            // FFT lanes (decoupled request/response)
            for (ci_3 = 0; ci_3 < FFT_LANES; ci_3 = ci_3 + 1)
            begin
                c_valid[REQ_FFT_BASE + ci_3] = s_fft_req_valid[ci_3] &&
                    (s_fft_we[ci_3] || (fft_rd_out_r[ci_3] < 3'd4));
                c_we[REQ_FFT_BASE + ci_3]    = s_fft_we[ci_3];
                c_addr[REQ_FFT_BASE + ci_3]  = fft_addr_l[ci_3];
                c_be[REQ_FFT_BASE + ci_3]    = fft_be_l[ci_3];
                c_wdata[REQ_FFT_BASE + ci_3] = fft_wdata_l[ci_3];
                c_owner[REQ_FFT_BASE + ci_3] = OWN_FFT;
                c_lane[REQ_FFT_BASE + ci_3]  = ci_3[1:0];
            end

            // Scalar vector lanes (decoupled request/response)
            for (ci_4 = 0; ci_4 < SCALAR_LANES; ci_4 = ci_4 + 1)
            begin
                c_valid[REQ_SCALARV_BASE + ci_4] = s_scalarv_req_valid[ci_4] &&
                    (s_scalarv_we[ci_4] || (scalarv_rd_out_r[ci_4] < 3'd4));
                c_we[REQ_SCALARV_BASE + ci_4]    = s_scalarv_we[ci_4];
                c_addr[REQ_SCALARV_BASE + ci_4]  = scalarv_addr_l[ci_4];
                c_be[REQ_SCALARV_BASE + ci_4]    = scalarv_be_l[ci_4];
                c_wdata[REQ_SCALARV_BASE + ci_4] = scalarv_wdata_l[ci_4];
                c_owner[REQ_SCALARV_BASE + ci_4] = OWN_SCALARV;
                c_lane[REQ_SCALARV_BASE + ci_4]  = ci_4[1:0];
            end

            // Hash
            c_valid[REQ_HASH] = s_hash_req && !hash_rd_pending_r;
            c_we[REQ_HASH]    = s_hash_we;
            c_addr[REQ_HASH]  = s_hash_addr;
            c_be[REQ_HASH]    = s_hash_be;
            c_wdata[REQ_HASH] = s_hash_wdata;
            c_owner[REQ_HASH] = OWN_HASH;
            c_lane[REQ_HASH]  = 2'd0;

            // Key
            c_valid[REQ_KEY] = s_key_req && !key_rd_pending_r;
            c_we[REQ_KEY]    = s_key_we;
            c_addr[REQ_KEY]  = s_key_addr;
            c_be[REQ_KEY]    = s_key_be;
            c_wdata[REQ_KEY] = s_key_wdata;
            c_owner[REQ_KEY] = OWN_KEY;
            c_lane[REQ_KEY]  = 2'd0;
        end
    end

    // Programmable bank mapping:
    //   [0] row XOR swizzle, [1] half-region ping-pong swap,
    //   [2] bank-pair organization (4 pairs x 2 halves),
    //   [3] bank-pair row XOR swizzle
    always @(*)
    begin
        for (mb_i = 0; mb_i < REQ_N; mb_i = mb_i + 1)
        begin
            if (s_map_cfg[2])
            begin
                c_mbank[mb_i] = {(c_addr[mb_i][2:1] ^
                                  (s_map_cfg[3] ? c_addr[mb_i][5:4] : 2'b00)),
                                 (c_addr[mb_i][0] ^ c_addr[mb_i][3])};
            end
            else
            begin
                c_mbank[mb_i] = c_addr[mb_i][2:0] ^
                                (s_map_cfg[0] ? c_addr[mb_i][5:3] : 3'b000) ^
                                (s_map_cfg[1] ? {c_addr[mb_i][MEM_AW-1], 2'b00} : 3'b000);
            end
        end
    end

    // Per-owner QoS priority classes:
    //   qos_cfg[0] enable; qos_cfg[2:1] mode:
    //   0 control/host high, 1 vector engines high, 2 writes high, 3 reads high.
    //   qos_cfg[5:3] aging threshold code (0 off, 1=4 ... 7=255 wait cycles).
    always @(*)
    begin
        for (qp_i = 0; qp_i < REQ_N; qp_i = qp_i + 1)
        begin
            c_prio[qp_i] = 2'd0;
            if (s_qos_cfg[0])
            begin
                if (s_qos_owner_cfg[31])
                begin
                    case (c_owner[qp_i])
                    OWN_HOST:
                    begin
                        c_prio[qp_i] = s_qos_owner_cfg[1:0];
                    end
                    OWN_SCALAR:
                    begin
                        c_prio[qp_i] = s_qos_owner_cfg[3:2];
                    end
                    OWN_NTT:
                    begin
                        c_prio[qp_i] = s_qos_owner_cfg[5:4];
                    end
                    OWN_COEFF:
                    begin
                        c_prio[qp_i] = s_qos_owner_cfg[7:6];
                    end
                    OWN_FFT:
                    begin
                        c_prio[qp_i] = s_qos_owner_cfg[9:8];
                    end
                    OWN_HASH:
                    begin
                        c_prio[qp_i] = s_qos_owner_cfg[11:10];
                    end
                    OWN_KEY:
                    begin
                        c_prio[qp_i] = s_qos_owner_cfg[13:12];
                    end
                    OWN_COEFFV:
                    begin
                        c_prio[qp_i] = s_qos_owner_cfg[15:14];
                    end
                    OWN_SCALARV:
                    begin
                        c_prio[qp_i] = s_qos_owner_cfg[17:16];
                    end
                    default:
                    begin
                        c_prio[qp_i] = 2'd0;
                    end
                    endcase
                end
                else
                begin
                    case (s_qos_cfg[2:1])
                2'd0:
                begin
                    if ((c_owner[qp_i] == OWN_HOST) ||
                        (c_owner[qp_i] == OWN_KEY) ||
                        (c_owner[qp_i] == OWN_HASH))
                    begin
                        c_prio[qp_i] = 2'd3;
                    end
                    else if ((c_owner[qp_i] == OWN_NTT) ||
                             (c_owner[qp_i] == OWN_COEFFV) ||
                             (c_owner[qp_i] == OWN_SCALARV) ||
                             (c_owner[qp_i] == OWN_FFT))
                    begin
                        c_prio[qp_i] = 2'd2;
                    end
                    else
                    begin
                        c_prio[qp_i] = 2'd1;
                    end
                end
                2'd1:
                begin
                    if ((c_owner[qp_i] == OWN_NTT) ||
                        (c_owner[qp_i] == OWN_COEFFV) ||
                        (c_owner[qp_i] == OWN_SCALARV) ||
                        (c_owner[qp_i] == OWN_FFT))
                    begin
                        c_prio[qp_i] = 2'd3;
                    end
                    else if ((c_owner[qp_i] == OWN_SCALAR) ||
                             (c_owner[qp_i] == OWN_COEFF))
                    begin
                        c_prio[qp_i] = 2'd2;
                    end
                    else
                    begin
                        c_prio[qp_i] = 2'd1;
                    end
                end
                2'd2:
                begin
                    c_prio[qp_i] = c_we[qp_i] ? 2'd3 : 2'd1;
                end
                default:
                begin
                    c_prio[qp_i] = c_we[qp_i] ? 2'd1 : 2'd3;
                end
                endcase
                end
            end
        end
    end

    // Per-request-slot QoS aging counters: low-priority requests are boosted to
    // highest priority after waiting longer than the configured threshold.
    always @(*)
    begin
        case (s_qos_cfg[5:3])
        3'd0:
        begin
            qos_thr_c = 8'd0;
        end
        3'd1:
        begin
            qos_thr_c = 8'd4;
        end
        3'd2:
        begin
            qos_thr_c = 8'd8;
        end
        3'd3:
        begin
            qos_thr_c = 8'd16;
        end
        3'd4:
        begin
            qos_thr_c = 8'd32;
        end
        3'd5:
        begin
            qos_thr_c = 8'd64;
        end
        3'd6:
        begin
            qos_thr_c = 8'd128;
        end
        default:
        begin
            qos_thr_c = 8'd255;
        end
        endcase
        own_tout_code = 3'd0;
        own_thr_c = 8'd0;
        for (qa_i = 0; qa_i < REQ_N; qa_i = qa_i + 1)
        begin
            case (c_owner[qa_i])
            OWN_HOST:
            begin
                own_tout_code = s_qos_timeout_cfg[2:0];
            end
            OWN_SCALAR:
            begin
                own_tout_code = s_qos_timeout_cfg[5:3];
            end
            OWN_NTT:
            begin
                own_tout_code = s_qos_timeout_cfg[8:6];
            end
            OWN_COEFF:
            begin
                own_tout_code = s_qos_timeout_cfg[11:9];
            end
            OWN_FFT:
            begin
                own_tout_code = s_qos_timeout_cfg[14:12];
            end
            OWN_HASH:
            begin
                own_tout_code = s_qos_timeout_cfg[17:15];
            end
            OWN_KEY:
            begin
                own_tout_code = s_qos_timeout_cfg[20:18];
            end
            OWN_COEFFV:
            begin
                own_tout_code = s_qos_timeout_cfg[23:21];
            end
            OWN_SCALARV:
            begin
                own_tout_code = s_qos_timeout_cfg[26:24];
            end
            default:
            begin
                own_tout_code = 3'd0;
            end
            endcase
            if (own_tout_code != 3'd0)
            begin
                case (own_tout_code)
                3'd1:
                begin
                    own_thr_c = 8'd4;
                end
                3'd2:
                begin
                    own_thr_c = 8'd8;
                end
                3'd3:
                begin
                    own_thr_c = 8'd16;
                end
                3'd4:
                begin
                    own_thr_c = 8'd32;
                end
                3'd5:
                begin
                    own_thr_c = 8'd64;
                end
                3'd6:
                begin
                    own_thr_c = 8'd128;
                end
                default:
                begin
                    own_thr_c = 8'd255;
                end
                endcase
            end
            else
            begin
                own_thr_c = qos_thr_c;
            end
            if (s_qos_cfg[0] && (own_thr_c != 8'd0) &&
                (qos_wait_r[qa_i] >= own_thr_c))
            begin
                c_prio_eff[qa_i] = 2'd3;
            end
            else
            begin
                c_prio_eff[qa_i] = c_prio[qa_i];
            end
        end
    end

    // Per-bank round-robin arbitration

    always @(*)
    begin
        sidx = 0;
        best_found = 1'b0;
        best_prio = 2'd0;
        acc = {REQ_N{1'b0}};
        for (sb = 0; sb < LP_ITER_8; sb = sb + 1)
        begin
            sel_valid[sb] = 1'b0;
            sel_we[sb]    = 1'b0;
            sel_owner[sb] = OWN_HOST;
            sel_lane[sb]  = 2'd0;
            sel_addr[sb]  = {MEM_AW{1'b0}};
            sel_be[sb]    = 4'h0;
            sel_wdata[sb] = 32'h0;
        end

        if (!zero_block)
        begin
            for (sb_1 = 0; sb_1 < LP_ITER_8; sb_1 = sb_1 + 1)
            begin
                best_found = 1'b0;
                best_prio  = 2'd0;
                for (sk = 0; sk < REQ_N; sk = sk + 1)
                begin
                    sidx = rr_ptr_r + sk;
                    if (sidx >= REQ_N)
                    begin
                        sidx = sidx - REQ_N;
                    end
                    if (c_valid[sidx] && (c_mbank[sidx] == sb_1[2:0]))
                    begin
                        if ((!best_found) || (c_prio_eff[sidx] > best_prio))
                        begin
                            best_found    = 1'b1;
                            best_prio     = c_prio_eff[sidx];
                            sel_valid[sb_1] = 1'b1;
                            sel_we[sb_1]    = c_we[sidx];
                            sel_owner[sb_1] = c_owner[sidx];
                            sel_lane[sb_1]  = c_lane[sidx];
                            sel_addr[sb_1]  = c_addr[sidx];
                            sel_be[sb_1]    = c_be[sidx];
                            sel_wdata[sb_1] = c_wdata[sidx];
                        end
                    end
                end
                if (sel_valid[sb_1])
                begin
                    // mark the accepted request (re-scan to find owner at chosen priority)
                    // chosen request is unique among equal-priority due to RR scan order
                    for (sk_1 = 0; sk_1 < REQ_N; sk_1 = sk_1 + 1)
                    begin
                        sidx = rr_ptr_r + sk_1;
                        if (sidx >= REQ_N)
                        begin
                            sidx = sidx - REQ_N;
                        end
                        if (c_valid[sidx] && (c_mbank[sidx] == sb_1[2:0]) &&
                            (c_owner[sidx] == sel_owner[sb_1]) &&
                            (c_lane[sidx] == sel_lane[sb_1]) &&
                            (c_addr[sidx] == sel_addr[sb_1]) &&
                            (c_prio_eff[sidx] == best_prio) && (!acc[sidx]))
                        begin
                            acc[sidx] = 1'b1;
                            sk_1 = REQ_N;
                        end
                    end
                end
            end
        end
    end

    // Performance event counters (saturating-free modulo-2^32 counters)
    always @(*)
    begin
        pc_hits = 0;
        acc_req_cnt_c = 32'd0;
        acc_rd_cnt_c  = 32'd0;
        acc_wr_cnt_c  = 32'd0;
        for (pc_i = 0; pc_i < REQ_N; pc_i = pc_i + 1)
        begin
            if (acc[pc_i])
            begin
                acc_req_cnt_c = acc_req_cnt_c + 32'd1;
                if (c_we[pc_i])
                begin
                    acc_wr_cnt_c = acc_wr_cnt_c + 32'd1;
                end
                else
                begin
                    acc_rd_cnt_c = acc_rd_cnt_c + 32'd1;
                end
            end
        end
        conflict_c = 1'b0;
        if (!zero_block)
        begin
            for (pc_b = 0; pc_b < LP_ITER_8; pc_b = pc_b + 1)
            begin
                pc_hits = 0;
                for (pc_s = 0; pc_s < REQ_N; pc_s = pc_s + 1)
                begin
                    if (c_valid[pc_s] && (c_mbank[pc_s] == pc_b[2:0]))
                    begin
                        pc_hits = pc_hits + 1;
                    end
                end
                if (pc_hits > 1)
                begin
                    conflict_c = 1'b1;
                end
            end
            if (s_map_cfg[2])
            begin
                for (pc_b_1 = 0; pc_b_1 < LP_ITER_4; pc_b_1 = pc_b_1 + 1)
                begin
                    pc_hits = 0;
                    for (pc_s_1 = 0; pc_s_1 < REQ_N; pc_s_1 = pc_s_1 + 1)
                    begin
                        if (c_valid[pc_s_1] &&
                            (c_mbank[pc_s_1][2:1] == pc_b_1[1:0]))
                        begin
                            pc_hits = pc_hits + 1;
                        end
                    end
                    if (pc_hits > 2)
                    begin
                        conflict_c = 1'b1;
                    end
                end
            end
        end
    end

    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            perf_cycles_r    <= 32'd0;
            perf_requests_r  <= 32'd0;
            perf_reads_r     <= 32'd0;
            perf_writes_r    <= 32'd0;
            perf_conflicts_r <= 32'd0;
        end
        else if (s_perf_clr)
        begin
            perf_cycles_r    <= 32'd0;
            perf_requests_r  <= 32'd0;
            perf_reads_r     <= 32'd0;
            perf_writes_r    <= 32'd0;
            perf_conflicts_r <= 32'd0;
        end
        else
        begin
            perf_cycles_r    <= perf_cycles_r + 32'd1;
            perf_requests_r  <= perf_requests_r + acc_req_cnt_c;
            perf_reads_r     <= perf_reads_r + acc_rd_cnt_c;
            perf_writes_r    <= perf_writes_r + acc_wr_cnt_c;
            if (conflict_c)
            begin
                perf_conflicts_r <= perf_conflicts_r + 32'd1;
            end
        end
    end

    assign o_perf_cycles    = perf_cycles_r;
    assign o_perf_requests  = perf_requests_r;
    assign o_perf_reads     = perf_reads_r;
    assign o_perf_writes    = perf_writes_r;
    assign o_perf_conflicts = perf_conflicts_r;

    // Decode accepted requests for legacy masters
    assign host_wr_acc   = acc[REQ_HOST] && s_host_we;
    assign scalar_wr_acc = acc[REQ_SCALAR] && s_scalar_we;
    assign coeff_wr_acc  = acc[REQ_COEFF] && s_coeff_we;
    assign hash_wr_acc   = acc[REQ_HASH] && s_hash_we;
    assign key_wr_acc    = acc[REQ_KEY] && s_key_we;

    // Legacy response busses
    assign s_host_ready   = host_fault_req ||
                            host_wr_acc || host_rd_gnt_r;
    assign s_host_rdata   = host_fault ? 32'h0 : host_rdata_r;
    assign s_scalar_gnt   = scalar_wr_acc || scalar_rd_gnt_r;
    assign s_scalar_rdata = scalar_rd_gnt_r ? scalar_rdata_r : 32'h0;
    assign s_coeff_gnt    = coeff_wr_acc || coeff_rd_gnt_r;
    assign s_coeff_rdata  = coeff_rd_gnt_r ? coeff_rdata_r : 32'h0;
    assign s_hash_gnt     = hash_wr_acc || hash_rd_gnt_r;
    assign s_hash_rdata   = hash_rd_gnt_r ? hash_rdata_r : 32'h0;
    assign s_key_gnt      = key_wr_acc || key_rd_gnt_r;
    assign s_key_rdata    = key_rd_gnt_r ? key_rdata_r : 32'h0;

    generate
        for (gv_ntt_req = 0; gv_ntt_req < NTT_LANES; gv_ntt_req = gv_ntt_req + 1) begin : g_ntt_req_split
            assign ntt_addr_l[gv_ntt_req] = s_ntt_addr[gv_ntt_req*MEM_AW + MEM_AW - 1 : gv_ntt_req*MEM_AW];
            assign ntt_be_l[gv_ntt_req] = s_ntt_be[gv_ntt_req*4 + 3 : gv_ntt_req*4];
            assign ntt_wdata_l[gv_ntt_req] = s_ntt_wdata[gv_ntt_req*32 + 31 : gv_ntt_req*32];
        end
        for (gv_coeffv_req = 0; gv_coeffv_req < COEFF_LANES; gv_coeffv_req = gv_coeffv_req + 1) begin : g_coeffv_req_split
            assign coeffv_addr_l[gv_coeffv_req] = s_coeffv_addr[gv_coeffv_req*MEM_AW + MEM_AW - 1 : gv_coeffv_req*MEM_AW];
            assign coeffv_be_l[gv_coeffv_req] = s_coeffv_be[gv_coeffv_req*4 + 3 : gv_coeffv_req*4];
            assign coeffv_wdata_l[gv_coeffv_req] = s_coeffv_wdata[gv_coeffv_req*32 + 31 : gv_coeffv_req*32];
        end
        for (gv_fft_req = 0; gv_fft_req < FFT_LANES; gv_fft_req = gv_fft_req + 1) begin : g_fft_req_split
            assign fft_addr_l[gv_fft_req] = s_fft_addr[gv_fft_req*MEM_AW + MEM_AW - 1 : gv_fft_req*MEM_AW];
            assign fft_be_l[gv_fft_req] = s_fft_be[gv_fft_req*4 + 3 : gv_fft_req*4];
            assign fft_wdata_l[gv_fft_req] = s_fft_wdata[gv_fft_req*32 + 31 : gv_fft_req*32];
        end
        for (gv_scalarv_req = 0; gv_scalarv_req < SCALAR_LANES; gv_scalarv_req = gv_scalarv_req + 1) begin : g_scalarv_req_split
            assign scalarv_addr_l[gv_scalarv_req] = s_scalarv_addr[gv_scalarv_req*MEM_AW + MEM_AW - 1 : gv_scalarv_req*MEM_AW];
            assign scalarv_be_l[gv_scalarv_req] = s_scalarv_be[gv_scalarv_req*4 + 3 : gv_scalarv_req*4];
            assign scalarv_wdata_l[gv_scalarv_req] = s_scalarv_wdata[gv_scalarv_req*32 + 31 : gv_scalarv_req*32];
        end
    endgenerate

    generate
        for (kg = 0; kg < FFT_LANES; kg = kg + 1) begin : g_fft_if
            assign s_fft_req_ready[kg] = acc[REQ_FFT_BASE + kg];
            assign s_fft_rsp_valid[kg] = (fft_fifo_cnt_r[kg] != 3'd0);
            assign s_fft_rsp_rdata[kg*32 + 31 : kg*32] =
                (fft_fifo_cnt_r[kg] != 3'd0) ?
                fft_rsp_fifo[kg*4 + fft_rptr_r[kg]] : 32'h0;
        end
    endgenerate

    // NTT decoupled request/response outputs
    generate
        for (ng = 0; ng < NTT_LANES; ng = ng + 1) begin : g_ntt_if
            assign s_ntt_req_ready[ng] = acc[REQ_NTT_BASE + ng];
            assign s_ntt_rsp_valid[ng] = (ntt_fifo_cnt_r[ng] != 3'd0);
            assign s_ntt_rsp_rdata[ng*32 + 31 : ng*32] =
                (ntt_fifo_cnt_r[ng] != 3'd0) ?
                ntt_rsp_fifo[ng*4 + ntt_rptr_r[ng]] : 32'h0;
        end
    endgenerate

    // Coeff vector decoupled request/response outputs
    generate
        for (cg = 0; cg < COEFF_LANES; cg = cg + 1) begin : g_coeffv_if
            assign s_coeffv_req_ready[cg] = acc[REQ_COEFFV_BASE + cg];
            assign s_coeffv_rsp_valid[cg] = (coeffv_fifo_cnt_r[cg] != 3'd0);
            assign s_coeffv_rsp_rdata[cg*32 + 31 : cg*32] =
                (coeffv_fifo_cnt_r[cg] != 3'd0) ?
                coeffv_rsp_fifo[cg*4 + coeffv_rptr_r[cg]] : 32'h0;
        end
    endgenerate

    // Scalar vector decoupled request/response outputs
    generate
        for (sg = 0; sg < SCALAR_LANES; sg = sg + 1) begin : g_scalarv_if
            assign s_scalarv_req_ready[sg] = acc[REQ_SCALARV_BASE + sg];
            assign s_scalarv_rsp_valid[sg] = (scalarv_fifo_cnt_r[sg] != 3'd0);
            assign s_scalarv_rsp_rdata[sg*32 + 31 : sg*32] =
                (scalarv_fifo_cnt_r[sg] != 3'd0) ?
                scalarv_rsp_fifo[sg*4 + scalarv_rptr_r[sg]] : 32'h0;
        end
    endgenerate

    // Response routing from pipeline stage 2
    always @(*)
    begin
        ntt_resp_v     = {NTT_LANES{1'b0}};
        for (ntt_rsp_i = 0; ntt_rsp_i < NTT_LANES; ntt_rsp_i = ntt_rsp_i + 1)
            ntt_rsp_lane[ntt_rsp_i] = 32'h0;
        coeffv_resp_v  = {COEFF_LANES{1'b0}};
        for (coeffv_rsp_i = 0; coeffv_rsp_i < COEFF_LANES; coeffv_rsp_i = coeffv_rsp_i + 1)
            coeffv_rsp_lane[coeffv_rsp_i] = 32'h0;
        scalarv_resp_v = {SCALAR_LANES{1'b0}};
        for (scalarv_rsp_i = 0; scalarv_rsp_i < SCALAR_LANES; scalarv_rsp_i = scalarv_rsp_i + 1)
            scalarv_rsp_lane[scalarv_rsp_i] = 32'h0;
        host_rsp_v     = 1'b0;
        host_rsp_data  = 32'h0;
        scalar_rsp_v   = 1'b0;
        scalar_rsp_data = 32'h0;
        coeff_rsp_v    = 1'b0;
        coeff_rsp_data = 32'h0;
        fft_rsp_v      = {FFT_LANES{1'b0}};
        for (fft_rsp_i = 0; fft_rsp_i < FFT_LANES; fft_rsp_i = fft_rsp_i + 1)
            fft_rsp_lane[fft_rsp_i] = 32'h0;
        hash_rsp_v     = 1'b0;
        hash_rsp_data  = 32'h0;
        key_rsp_v      = 1'b0;
        key_rsp_data   = 32'h0;

        for (rb = 0; rb < LP_ITER_8; rb = rb + 1)
        begin
            if (p2_valid[rb] && (!p2_we[rb]))
            begin
                case (p2_owner[rb])
                OWN_HOST:
                begin
                    host_rsp_v    = 1'b1;
                    host_rsp_data = bank_rdata[rb];
                end
                OWN_SCALAR:
                begin
                    scalar_rsp_v    = 1'b1;
                    scalar_rsp_data = bank_rdata[rb];
                end
                OWN_NTT:
                begin
                    ntt_resp_v[p2_lane[rb]] = 1'b1;
                    ntt_rsp_lane[p2_lane[rb]] = bank_rdata[rb];
                end
                OWN_COEFF:
                begin
                    coeff_rsp_v    = 1'b1;
                    coeff_rsp_data = bank_rdata[rb];
                end
                OWN_COEFFV:
                begin
                    coeffv_resp_v[p2_lane[rb]] = 1'b1;
                    coeffv_rsp_lane[p2_lane[rb]] = bank_rdata[rb];
                end
                OWN_FFT:
                begin
                    fft_rsp_v[p2_lane[rb]] = 1'b1;
                    fft_rsp_lane[p2_lane[rb]] = bank_rdata[rb];
                end
                OWN_SCALARV:
                begin
                    scalarv_resp_v[p2_lane[rb]] = 1'b1;
                    scalarv_rsp_lane[p2_lane[rb]] = bank_rdata[rb];
                end
                OWN_HASH:
                begin
                    hash_rsp_v    = 1'b1;
                    hash_rsp_data = bank_rdata[rb];
                end
                OWN_KEY:
                begin
                    key_rsp_v    = 1'b1;
                    key_rsp_data = bank_rdata[rb];
                end
                default:
                begin
                    host_rsp_v = 1'b0;
                end
                endcase
            end
        end
    end


    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            for (b = 0; b < LP_ITER_8; b = b + 1)
            begin
                p1_valid[b] <= 1'b0;
                p1_we[b] <= 1'b0;
                p1_owner[b] <= OWN_HOST;
                p1_lane[b] <= 2'd0;
                p1_addr[b] <= {MEM_AW{1'b0}};
                p1_be[b] <= 4'h0;
                p1_wdata[b] <= 32'h0;
                p2_valid[b] <= 1'b0;
                p2_we[b] <= 1'b0;
                p2_owner[b] <= OWN_HOST;
                p2_lane[b] <= 2'd0;
            end
            host_rd_gnt_r <= 1'b0;
            host_rdata_r <= 32'h0;
            scalar_rd_gnt_r <= 1'b0;
            scalar_rdata_r <= 32'h0;
            coeff_rd_gnt_r <= 1'b0;
            coeff_rdata_r <= 32'h0;
            hash_rd_gnt_r <= 1'b0;
            hash_rdata_r <= 32'h0;
        end
        else
        begin
            host_rd_gnt_r <= 1'b0;
            scalar_rd_gnt_r <= 1'b0;
            coeff_rd_gnt_r <= 1'b0;
            hash_rd_gnt_r <= 1'b0;
            for (b_1 = 0; b_1 < LP_ITER_8; b_1 = b_1 + 1)
            begin
                p1_valid[b_1] <= sel_valid[b_1];
                p1_we[b_1] <= sel_we[b_1];
                p1_owner[b_1] <= sel_owner[b_1];
                p1_lane[b_1] <= sel_lane[b_1];
                p1_addr[b_1] <= sel_addr[b_1];
                p1_be[b_1] <= sel_be[b_1];
                p1_wdata[b_1] <= sel_wdata[b_1];
                p2_valid[b_1] <= p1_valid[b_1];
                p2_we[b_1] <= p1_we[b_1];
                p2_owner[b_1] <= p1_owner[b_1];
                p2_lane[b_1] <= p1_lane[b_1];
            end
            if (host_rsp_v)
            begin
                host_rd_gnt_r <= 1'b1;
                host_rdata_r <= host_rsp_data;
            end
            if (scalar_rsp_v)
            begin
                scalar_rd_gnt_r <= 1'b1;
                scalar_rdata_r <= scalar_rsp_data;
            end
            if (coeff_rsp_v)
            begin
                coeff_rd_gnt_r <= 1'b1;
                coeff_rdata_r <= coeff_rsp_data;
            end
            if (hash_rsp_v)
            begin
                hash_rd_gnt_r <= 1'b1;
                hash_rdata_r <= hash_rsp_data;
            end
        end
    end
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            key_rd_gnt_r <= 1'b0;
            key_rdata_r <= 32'h0;
            host_rd_pending_r <= 1'b0;
            scalar_rd_pending_r <= 1'b0;
            coeff_rd_pending_r <= 1'b0;
            hash_rd_pending_r <= 1'b0;
            key_rd_pending_r <= 1'b0;
            for (l = 0; l < NTT_LANES; l = l + 1)
            begin
                ntt_wptr_r[l] <= 2'd0;
            end
        end
        else
        begin
            key_rd_gnt_r <= 1'b0;
            if (key_rsp_v)
            begin
                key_rd_gnt_r <= 1'b1;
                key_rdata_r <= key_rsp_data;
            end
            if (acc[REQ_HOST] && (!s_host_we))
            begin
                host_rd_pending_r <= 1'b1;
            end
            else if (host_rd_gnt_r)
            begin
                host_rd_pending_r <= 1'b0;
            end
            if (acc[REQ_SCALAR] && (!s_scalar_we))
            begin
                scalar_rd_pending_r <= 1'b1;
            end
            else if (scalar_rd_gnt_r)
            begin
                scalar_rd_pending_r <= 1'b0;
            end
            if (acc[REQ_COEFF] && (!s_coeff_we))
            begin
                coeff_rd_pending_r <= 1'b1;
            end
            else if (coeff_rd_gnt_r)
            begin
                coeff_rd_pending_r <= 1'b0;
            end
            if (acc[REQ_HASH] && (!s_hash_we))
            begin
                hash_rd_pending_r <= 1'b1;
            end
            else if (hash_rd_gnt_r)
            begin
                hash_rd_pending_r <= 1'b0;
            end
            if (acc[REQ_KEY] && (!s_key_we))
            begin
                key_rd_pending_r <= 1'b1;
            end
            else if (key_rd_gnt_r)
            begin
                key_rd_pending_r <= 1'b0;
            end
            for (l_11 = 0; l_11 < NTT_LANES; l_11 = l_11 + 1)
            begin
                if (ntt_resp_v[l_11])
                begin
                    ntt_wptr_r[l_11] <= ntt_wptr_r[l_11] + 2'd1;
                end
            end
        end
    end
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            for (l_sp2 = 0; l_sp2 < NTT_LANES; l_sp2 = l_sp2 + 1)
            begin
                ntt_rptr_r[l_sp2] <= 2'd0;
                ntt_fifo_cnt_r[l_sp2] <= 3'd0;
                ntt_rd_out_r[l_sp2] <= 3'd0;
            end
            for (l_1 = 0; l_1 < NTT_LANES*4; l_1 = l_1 + 1)
            begin
                ntt_rsp_fifo[l_1] <= 32'h0;
            end
            for (l_2 = 0; l_2 < COEFF_LANES; l_2 = l_2 + 1)
            begin
                coeffv_wptr_r[l_2] <= 2'd0;
                coeffv_rptr_r[l_2] <= 2'd0;
                coeffv_fifo_cnt_r[l_2] <= 3'd0;
                coeffv_rd_out_r[l_2] <= 3'd0;
            end
            for (l_3 = 0; l_3 < COEFF_LANES*4; l_3 = l_3 + 1)
            begin
                coeffv_rsp_fifo[l_3] <= 32'h0;
            end
            for (l_4 = 0; l_4 < FFT_LANES; l_4 = l_4 + 1)
            begin
                fft_wptr_r[l_4] <= 2'd0;
                fft_rptr_r[l_4] <= 2'd0;
            end
        end
        else
        begin
            for (l_10 = 0; l_10 < FFT_LANES; l_10 = l_10 + 1)
            begin
                if (fft_rsp_v[l_10])
                begin
                    fft_wptr_r[l_10] <= fft_wptr_r[l_10] + 2'd1;
                end
                if ((fft_fifo_cnt_r[l_10] != 3'd0) && s_fft_rsp_ready[l_10])
                begin
                    fft_rptr_r[l_10] <= fft_rptr_r[l_10] + 2'd1;
                end
            end
            for (l_11_sp2 = 0; l_11_sp2 < NTT_LANES; l_11_sp2 = l_11_sp2 + 1)
            begin
                if (ntt_resp_v[l_11_sp2])
                begin
                    ntt_rsp_fifo[l_11_sp2*4 + ntt_wptr_r[l_11_sp2]] <= ntt_rsp_lane[l_11_sp2];
                end
                if ((ntt_fifo_cnt_r[l_11_sp2] != 3'd0) && s_ntt_rsp_ready[l_11_sp2])
                begin
                    ntt_rptr_r[l_11_sp2] <= ntt_rptr_r[l_11_sp2] + 2'd1;
                end
                ntt_fifo_cnt_r[l_11_sp2] <= ntt_fifo_cnt_r[l_11_sp2] + (ntt_resp_v[l_11_sp2] ? 3'd1 : 3'd0) - (((ntt_fifo_cnt_r[l_11_sp2] != 3'd0) && s_ntt_rsp_ready[l_11_sp2]) ? 3'd1 : 3'd0);
                ntt_rd_out_r[l_11_sp2] <= ntt_rd_out_r[l_11_sp2] + ((acc[REQ_NTT_BASE + l_11_sp2] && (!s_ntt_we[l_11_sp2])) ? 3'd1 : 3'd0) - (((ntt_fifo_cnt_r[l_11_sp2] != 3'd0) && s_ntt_rsp_ready[l_11_sp2]) ? 3'd1 : 3'd0);
            end
            for (l_12 = 0; l_12 < COEFF_LANES; l_12 = l_12 + 1)
            begin
                if (coeffv_resp_v[l_12])
                begin
                    coeffv_rsp_fifo[l_12*4 + coeffv_wptr_r[l_12]] <= coeffv_rsp_lane[l_12];
                    coeffv_wptr_r[l_12] <= coeffv_wptr_r[l_12] + 2'd1;
                end
                if ((coeffv_fifo_cnt_r[l_12] != 3'd0) && s_coeffv_rsp_ready[l_12])
                begin
                    coeffv_rptr_r[l_12] <= coeffv_rptr_r[l_12] + 2'd1;
                end
                coeffv_fifo_cnt_r[l_12] <= coeffv_fifo_cnt_r[l_12] + (coeffv_resp_v[l_12] ? 3'd1 : 3'd0) - (((coeffv_fifo_cnt_r[l_12] != 3'd0) && s_coeffv_rsp_ready[l_12]) ? 3'd1 : 3'd0);
                coeffv_rd_out_r[l_12] <= coeffv_rd_out_r[l_12] + ((acc[REQ_COEFFV_BASE + l_12] && (!s_coeffv_we[l_12])) ? 3'd1 : 3'd0) - (((coeffv_fifo_cnt_r[l_12] != 3'd0) && s_coeffv_rsp_ready[l_12]) ? 3'd1 : 3'd0);
            end
        end
    end
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            for (l_4_sp2 = 0; l_4_sp2 < FFT_LANES; l_4_sp2 = l_4_sp2 + 1)
            begin
                fft_fifo_cnt_r[l_4_sp2] <= 3'd0;
                fft_rd_out_r[l_4_sp2] <= 3'd0;
            end
            for (l_5 = 0; l_5 < FFT_LANES*4; l_5 = l_5 + 1)
            begin
                fft_rsp_fifo[l_5] <= 32'h0;
            end
            for (l_6 = 0; l_6 < SCALAR_LANES; l_6 = l_6 + 1)
            begin
                scalarv_wptr_r[l_6] <= 2'd0;
                scalarv_rptr_r[l_6] <= 2'd0;
                scalarv_fifo_cnt_r[l_6] <= 3'd0;
                scalarv_rd_out_r[l_6] <= 3'd0;
            end
            for (l_7 = 0; l_7 < SCALAR_LANES*4; l_7 = l_7 + 1)
            begin
                scalarv_rsp_fifo[l_7] <= 32'h0;
            end
            for (l_8 = 0; l_8 < REQ_N; l_8 = l_8 + 1)
            begin
                qos_wait_r[l_8] <= 8'd0;
            end
        end
        else
        begin
            for (l_9 = 0; l_9 < REQ_N; l_9 = l_9 + 1)
            begin
                if (c_valid[l_9] && (!acc[l_9]))
                begin
                    if (qos_wait_r[l_9] != 8'hFF)
                    begin
                        qos_wait_r[l_9] <= qos_wait_r[l_9] + 8'd1;
                    end
                end
                else
                begin
                    qos_wait_r[l_9] <= 8'd0;
                end
            end
            for (l_10_sp2 = 0; l_10_sp2 < FFT_LANES; l_10_sp2 = l_10_sp2 + 1)
            begin
                if (fft_rsp_v[l_10_sp2])
                begin
                    fft_rsp_fifo[l_10_sp2*4 + fft_wptr_r[l_10_sp2]] <= fft_rsp_lane[l_10_sp2];
                end
                fft_fifo_cnt_r[l_10_sp2] <= fft_fifo_cnt_r[l_10_sp2] + (fft_rsp_v[l_10_sp2] ? 3'd1 : 3'd0) - (((fft_fifo_cnt_r[l_10_sp2] != 3'd0) && s_fft_rsp_ready[l_10_sp2]) ? 3'd1 : 3'd0);
                fft_rd_out_r[l_10_sp2] <= fft_rd_out_r[l_10_sp2] + ((acc[REQ_FFT_BASE + l_10_sp2] && (!s_fft_we[l_10_sp2])) ? 3'd1 : 3'd0) - (((fft_fifo_cnt_r[l_10_sp2] != 3'd0) && s_fft_rsp_ready[l_10_sp2]) ? 3'd1 : 3'd0);
            end
            for (l_13 = 0; l_13 < SCALAR_LANES; l_13 = l_13 + 1)
            begin
                if (scalarv_resp_v[l_13])
                begin
                    scalarv_rsp_fifo[l_13*4 + scalarv_wptr_r[l_13]] <= scalarv_rsp_lane[l_13];
                    scalarv_wptr_r[l_13] <= scalarv_wptr_r[l_13] + 2'd1;
                end
                if ((scalarv_fifo_cnt_r[l_13] != 3'd0) && s_scalarv_rsp_ready[l_13])
                begin
                    scalarv_rptr_r[l_13] <= scalarv_rptr_r[l_13] + 2'd1;
                end
                scalarv_fifo_cnt_r[l_13] <= scalarv_fifo_cnt_r[l_13] + (scalarv_resp_v[l_13] ? 3'd1 : 3'd0) - (((scalarv_fifo_cnt_r[l_13] != 3'd0) && s_scalarv_rsp_ready[l_13]) ? 3'd1 : 3'd0);
                scalarv_rd_out_r[l_13] <= scalarv_rd_out_r[l_13] + ((acc[REQ_SCALARV_BASE + l_13] && (!s_scalarv_we[l_13])) ? 3'd1 : 3'd0) - (((scalarv_fifo_cnt_r[l_13] != 3'd0) && s_scalarv_rsp_ready[l_13]) ? 3'd1 : 3'd0);
            end
        end
    end
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            fault_r <= 4'h0;
            zero_cnt_r <= {MEM_BANK_AW{1'b0}};
            zero_busy_r <= 1'b0;
            zero_pending_r <= 1'b0;
            rr_ptr_r <= 5'd0;
        end
        else
        begin
            if (rr_ptr_r >= (REQ_N - 1))
            begin
                rr_ptr_r <= 5'd0;
            end
            else
            begin
                rr_ptr_r <= rr_ptr_r + 4'd1;
            end
            if (host_fault_req)
            begin
                fault_r[0] <= 1'b1;
            end
            if (s_zeroize)
            begin
                zero_pending_r <= 1'b1;
            end
            if (!zero_busy_r && zero_pending_r && (!any_p1) && (!any_p2))
            begin
                zero_busy_r <= 1'b1;
                zero_cnt_r <= {MEM_BANK_AW{1'b0}};
                zero_pending_r <= 1'b0;
            end
            else if (zero_busy_r)
            begin
                if (zero_cnt_r == {MEM_BANK_AW{1'b1}})
                begin
                    zero_busy_r <= 1'b0;
                    zero_cnt_r <= {MEM_BANK_AW{1'b0}};
                end
                else
                begin
                    zero_cnt_r <= zero_cnt_r + 1'b1;
                end
            end
        end
    end

    // External SRAM bank control outputs
    assign zb = zero_busy_r;
    assign zaddr = zero_cnt_r;
    assign zwdata = 32'h0;
    assign zbe = 4'hF;

    assign o_mem0_en    = zb ? 1'b1 : p1_valid[0];
    assign o_mem0_we    = zb ? 1'b1 : p1_we[0];
    assign o_mem0_addr  = zb ? zaddr : p1_addr[0][MEM_AW-1:3];
    assign o_mem0_be    = zb ? zbe : p1_be[0];
    assign o_mem0_wdata = zb ? zwdata : p1_wdata[0];

    assign o_mem1_en    = zb ? 1'b1 : p1_valid[1];
    assign o_mem1_we    = zb ? 1'b1 : p1_we[1];
    assign o_mem1_addr  = zb ? zaddr : p1_addr[1][MEM_AW-1:3];
    assign o_mem1_be    = zb ? zbe : p1_be[1];
    assign o_mem1_wdata = zb ? zwdata : p1_wdata[1];

    assign o_mem2_en    = zb ? 1'b1 : p1_valid[2];
    assign o_mem2_we    = zb ? 1'b1 : p1_we[2];
    assign o_mem2_addr  = zb ? zaddr : p1_addr[2][MEM_AW-1:3];
    assign o_mem2_be    = zb ? zbe : p1_be[2];
    assign o_mem2_wdata = zb ? zwdata : p1_wdata[2];

    assign o_mem3_en    = zb ? 1'b1 : p1_valid[3];
    assign o_mem3_we    = zb ? 1'b1 : p1_we[3];
    assign o_mem3_addr  = zb ? zaddr : p1_addr[3][MEM_AW-1:3];
    assign o_mem3_be    = zb ? zbe : p1_be[3];
    assign o_mem3_wdata = zb ? zwdata : p1_wdata[3];

    assign o_mem4_en    = zb ? 1'b1 : p1_valid[4];
    assign o_mem4_we    = zb ? 1'b1 : p1_we[4];
    assign o_mem4_addr  = zb ? zaddr : p1_addr[4][MEM_AW-1:3];
    assign o_mem4_be    = zb ? zbe : p1_be[4];
    assign o_mem4_wdata = zb ? zwdata : p1_wdata[4];

    assign o_mem5_en    = zb ? 1'b1 : p1_valid[5];
    assign o_mem5_we    = zb ? 1'b1 : p1_we[5];
    assign o_mem5_addr  = zb ? zaddr : p1_addr[5][MEM_AW-1:3];
    assign o_mem5_be    = zb ? zbe : p1_be[5];
    assign o_mem5_wdata = zb ? zwdata : p1_wdata[5];

    assign o_mem6_en    = zb ? 1'b1 : p1_valid[6];
    assign o_mem6_we    = zb ? 1'b1 : p1_we[6];
    assign o_mem6_addr  = zb ? zaddr : p1_addr[6][MEM_AW-1:3];
    assign o_mem6_be    = zb ? zbe : p1_be[6];
    assign o_mem6_wdata = zb ? zwdata : p1_wdata[6];

    assign o_mem7_en    = zb ? 1'b1 : p1_valid[7];
    assign o_mem7_we    = zb ? 1'b1 : p1_we[7];
    assign o_mem7_addr  = zb ? zaddr : p1_addr[7][MEM_AW-1:3];
    assign o_mem7_be    = zb ? zbe : p1_be[7];
    assign o_mem7_wdata = zb ? zwdata : p1_wdata[7];

    assign m_fault = fault_r;

endmodule
