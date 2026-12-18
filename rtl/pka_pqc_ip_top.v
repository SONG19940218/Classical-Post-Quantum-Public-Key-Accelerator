//==============================================================================
// Copyright K.K.
//
// Module      : pka_pqc_ip_top
// Description : PQC public-key accelerator top level with AXI host interface,
//               multi-bank external SRAM ports, programmable sequencer,
//               scalar, NTT, coefficient and FFT units, HASH and key interfaces.
//
//==============================================================================

module pka_pqc_ip_top #(
    parameter AXI_ID_W     = 4,
    parameter AXI_ADDR_W   = 15,
    parameter DATA_W       = 32,
    parameter MEM_AW       = 13,
    parameter MEM_BANK_AW  = 10,
    parameter FW_AW        = 12,
    parameter ACC_LANES    = 2,
    parameter NTT_LANES    = 4,
    parameter FFT_LANES    = 2,
    parameter SCALAR_LANES = 4,
    parameter KEY_SLOTS    = 8
) (
    input  wire                    clk,
    input  wire                    rst_n,

    // AXI slave interface
    input  wire [AXI_ID_W-1:0]     s_axi_awid,
    input  wire [AXI_ADDR_W-1:0]   s_axi_awaddr,
    input  wire [7:0]              s_axi_awlen,
    input  wire                    s_axi_awvalid,
    output wire                    s_axi_awready,
    input  wire [AXI_ID_W-1:0]     s_axi_wid,
    input  wire [DATA_W-1:0]       s_axi_wdata,
    input  wire [(DATA_W >> 3)-1:0]     s_axi_wstrb,
    input  wire                    s_axi_wlast,
    input  wire                    s_axi_wvalid,
    output wire                    s_axi_wready,
    output wire [AXI_ID_W-1:0]     s_axi_bid,
    output wire [1:0]              s_axi_bresp,
    output wire                    s_axi_bvalid,
    input  wire                    s_axi_bready,
    input  wire [AXI_ID_W-1:0]     s_axi_arid,
    input  wire [AXI_ADDR_W-1:0]   s_axi_araddr,
    input  wire [7:0]              s_axi_arlen,
    input  wire                    s_axi_arvalid,
    output wire                    s_axi_arready,
    output wire [AXI_ID_W-1:0]     s_axi_rid,
    output wire [DATA_W-1:0]       s_axi_rdata,
    output wire [1:0]              s_axi_rresp,
    output wire                    s_axi_rlast,
    output wire                    s_axi_rvalid,
    input  wire                    s_axi_rready,

    // External scratch SRAM banks (8 x 4KB)
    output wire                    o_mem0_en,
    output wire                    o_mem0_we,
    output wire [MEM_BANK_AW-1:0]  o_mem0_addr,
    output wire [(DATA_W >> 3)-1:0]     o_mem0_be,
    output wire [DATA_W-1:0]       o_mem0_wdata,
    input  wire [DATA_W-1:0]       i_mem0_rdata,
    output wire                    o_mem1_en,
    output wire                    o_mem1_we,
    output wire [MEM_BANK_AW-1:0]  o_mem1_addr,
    output wire [(DATA_W >> 3)-1:0]     o_mem1_be,
    output wire [DATA_W-1:0]       o_mem1_wdata,
    input  wire [DATA_W-1:0]       i_mem1_rdata,
    output wire                    o_mem2_en,
    output wire                    o_mem2_we,
    output wire [MEM_BANK_AW-1:0]  o_mem2_addr,
    output wire [(DATA_W >> 3)-1:0]     o_mem2_be,
    output wire [DATA_W-1:0]       o_mem2_wdata,
    input  wire [DATA_W-1:0]       i_mem2_rdata,
    output wire                    o_mem3_en,
    output wire                    o_mem3_we,
    output wire [MEM_BANK_AW-1:0]  o_mem3_addr,
    output wire [(DATA_W >> 3)-1:0]     o_mem3_be,
    output wire [DATA_W-1:0]       o_mem3_wdata,
    input  wire [DATA_W-1:0]       i_mem3_rdata,
    output wire                    o_mem4_en,
    output wire                    o_mem4_we,
    output wire [MEM_BANK_AW-1:0]  o_mem4_addr,
    output wire [(DATA_W >> 3)-1:0]     o_mem4_be,
    output wire [DATA_W-1:0]       o_mem4_wdata,
    input  wire [DATA_W-1:0]       i_mem4_rdata,
    output wire                    o_mem5_en,
    output wire                    o_mem5_we,
    output wire [MEM_BANK_AW-1:0]  o_mem5_addr,
    output wire [(DATA_W >> 3)-1:0]     o_mem5_be,
    output wire [DATA_W-1:0]       o_mem5_wdata,
    input  wire [DATA_W-1:0]       i_mem5_rdata,
    output wire                    o_mem6_en,
    output wire                    o_mem6_we,
    output wire [MEM_BANK_AW-1:0]  o_mem6_addr,
    output wire [(DATA_W >> 3)-1:0]     o_mem6_be,
    output wire [DATA_W-1:0]       o_mem6_wdata,
    input  wire [DATA_W-1:0]       i_mem6_rdata,
    output wire                    o_mem7_en,
    output wire                    o_mem7_we,
    output wire [MEM_BANK_AW-1:0]  o_mem7_addr,
    output wire [(DATA_W >> 3)-1:0]     o_mem7_be,
    output wire [DATA_W-1:0]       o_mem7_wdata,
    input  wire [DATA_W-1:0]       i_mem7_rdata,

    // External firmware RAM/ROM
    output wire                    o_fw_ram_en,
    output wire                    o_fw_ram_we,
    output wire [FW_AW-1:0]        o_fw_ram_addr,
    output wire [DATA_W-1:0]       o_fw_ram_wdata,
    input  wire [DATA_W-1:0]       i_fw_ram_rdata,
    output wire                    o_fw_rom_en,
    output wire [FW_AW-1:0]        o_fw_rom_addr,
    input  wire [DATA_W-1:0]       i_fw_rom_rdata,

    // External HASH streaming interface (HIF)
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
    input  wire [1:0]              i_hif_rsp_error,

    // Secure key interface
    input  wire                    i_key_valid,
    output wire                    o_key_ready,
    input  wire [3:0]              i_key_op,
    input  wire [2:0]              i_key_slot,
    input  wire [63:0]             i_key_data,
    input  wire                    i_key_last,
    output wire                    o_key_rsp_valid,
    input  wire                    i_key_rsp_ready,
    output wire [1:0]              o_key_rsp_status,
    output wire [63:0]             o_key_rdata,
    output wire                    o_key_rsp_last,

    // Side-channel / monitor
    input  wire [31:0]             i_noise_src,
    input  wire                    i_noise_src_valid,
    input  wire                    i_dpa_disable,
    output wire                    o_irq
);

    wire                           host2seq_cmd_valid;
    wire                           host2seq_cmd_ready;
    wire [31:0]                    host2seq_cmd_op;
    wire [63:0]                    host2seq_cmd_arg;
    wire                           seq2host_rsp_valid;
    wire                           seq2host_rsp_ready;
    wire [7:0]                     seq2host_rsp_status;
    wire                           host2seq_fw_valid;
    wire                           host2seq_fw_ready;
    wire                           host2seq_fw_we;
    wire [FW_AW-1:0]               host2seq_fw_addr;
    wire [DATA_W-1:0]              host2seq_fw_wdata;
    wire [DATA_W-1:0]              host2seq_fw_rdata;
    wire                           host2mem_valid;
    wire                           host2mem_ready;
    wire                           host2mem_we;
    wire [MEM_AW-1:0]              host2mem_addr;
    wire [(DATA_W >> 3)-1:0]            host2mem_be;
    wire [DATA_W-1:0]              host2mem_wdata;
    wire [DATA_W-1:0]              host2mem_rdata;
    wire                           seq2scalar_cmd_valid;
    wire                           seq2scalar_cmd_ready;
    wire [5:0]                     seq2scalar_cmd_op;
    wire [MEM_AW-1:0]              seq2scalar_cmd_opa;
    wire [MEM_AW-1:0]              seq2scalar_cmd_opb;
    wire [MEM_AW-1:0]              seq2scalar_cmd_opr;
    wire [MEM_AW-1:0]              seq2scalar_cmd_opext;
    wire [7:0]                     seq2scalar_cmd_param;
    wire [13:0]                    seq2scalar_cmd_len;
    wire [13:0]                    seq2scalar_cmd_bits;
    wire                           scalar2seq_rsp_done;
    wire [1:0]                     scalar2seq_rsp_error;
    wire                           seq2ntt_cmd_valid;
    wire                           seq2ntt_cmd_ready;
    wire [2:0]                     seq2ntt_cmd_op;
    wire [MEM_AW-1:0]              seq2ntt_cmd_opa;
    wire [MEM_AW-1:0]              seq2ntt_cmd_opb;
    wire [MEM_AW-1:0]              seq2ntt_cmd_opr;
    wire [9:0]                     seq2ntt_cmd_len;
    wire [7:0]                     seq2ntt_cmd_param;
    wire                           ntt2seq_rsp_done;
    wire [1:0]                     ntt2seq_rsp_error;
    wire                           seq2coeff_cmd_valid;
    wire                           seq2coeff_cmd_ready;
    wire [3:0]                     seq2coeff_cmd_op;
    wire [MEM_AW-1:0]              seq2coeff_cmd_opa;
    wire [MEM_AW-1:0]              seq2coeff_cmd_opb;
    wire [MEM_AW-1:0]              seq2coeff_cmd_opr;
    wire [9:0]                     seq2coeff_cmd_len;
    wire [7:0]                     seq2coeff_cmd_param;
    wire                           coeff2seq_rsp_done;
    wire [1:0]                     coeff2seq_rsp_error;
    wire                           seq2fft_cmd_valid;
    wire                           seq2fft_cmd_ready;
    wire [2:0]                     seq2fft_cmd_op;
    wire [MEM_AW-1:0]              seq2fft_cmd_opa;
    wire [MEM_AW-1:0]              seq2fft_cmd_opb;
    wire [MEM_AW-1:0]              seq2fft_cmd_opr;
    wire [9:0]                     seq2fft_cmd_len;
    wire [7:0]                     seq2fft_cmd_param;
    wire                           fft2seq_rsp_done;
    wire [1:0]                     fft2seq_rsp_error;
    wire                           seq2hash_cmd_valid;
    wire                           seq2hash_cmd_ready;
    wire [1:0]                     seq2hash_cmd_op;
    wire [2:0]                     seq2hash_cmd_alg;
    wire [MEM_AW-1:0]              seq2hash_cmd_addr;
    wire [15:0]                    seq2hash_cmd_len;
    wire                           hash2seq_rsp_done;
    wire [1:0]                     hash2seq_rsp_error;
    wire                           seq2key_cmd_valid;
    wire                           seq2key_cmd_ready;
    wire [2:0]                     seq2key_cmd_op;
    wire [2:0]                     seq2key_cmd_slot;
    wire [MEM_AW-1:0]              seq2key_cmd_addr;
    wire [10:0]                    seq2key_cmd_len;
    wire                           key2seq_rsp_done;
    wire [1:0]                     key2seq_rsp_error;
    wire                           seq2mon_cmd_valid;
    wire                           seq2mon_cmd_ready;
    wire [2:0]                     seq2mon_cmd_op;
    wire [31:0]                    seq2mon_cmd_param;
    wire                           mon2seq_rsp_done;
    wire [1:0]                     mon2seq_rsp_error;
    wire [3:0]                     mon2seq_rsp_fault;
    wire                           scalar2mem_req;
    wire                           scalar2mem_gnt;
    wire                           scalar2mem_we;
    wire [MEM_AW-1:0]              scalar2mem_addr;
    wire [(DATA_W >> 3)-1:0]            scalar2mem_be;
    wire [DATA_W-1:0]              scalar2mem_wdata;
    wire [DATA_W-1:0]              scalar2mem_rdata;
    wire [NTT_LANES-1:0]           ntt2mem_req_valid;
    wire [NTT_LANES-1:0]           ntt2mem_req_ready;
    wire [NTT_LANES-1:0]           ntt2mem_we;
    wire [NTT_LANES*MEM_AW-1:0]    ntt2mem_addr;
    wire [NTT_LANES*(DATA_W >> 3)-1:0]  ntt2mem_be;
    wire [NTT_LANES*DATA_W-1:0]    ntt2mem_wdata;
    wire [NTT_LANES-1:0]           ntt2mem_rsp_valid;
    wire [NTT_LANES-1:0]           ntt2mem_rsp_ready;
    wire [NTT_LANES*DATA_W-1:0]    ntt2mem_rsp_rdata;
    wire                           coeff2mem_req;
    wire                           coeff2mem_gnt;
    wire                           coeff2mem_we;
    wire [MEM_AW-1:0]              coeff2mem_addr;
    wire [(DATA_W >> 3)-1:0]            coeff2mem_be;
    wire [DATA_W-1:0]              coeff2mem_wdata;
    wire [DATA_W-1:0]              coeff2mem_rdata;
    wire [3:0]                     coeffv2mem_req_valid;
    wire [3:0]                     coeffv2mem_req_ready;
    wire [3:0]                     coeffv2mem_we;
    wire [4*MEM_AW-1:0]            coeffv2mem_addr;
    wire [4*(DATA_W >> 3)-1:0]          coeffv2mem_be;
    wire [4*DATA_W-1:0]            coeffv2mem_wdata;
    wire [3:0]                     coeffv2mem_rsp_valid;
    wire [3:0]                     coeffv2mem_rsp_ready;
    wire [4*DATA_W-1:0]            coeffv2mem_rsp_rdata;
    wire [FFT_LANES-1:0]           fft2mem_req_valid;
    wire [FFT_LANES-1:0]           fft2mem_req_ready;
    wire [FFT_LANES-1:0]           fft2mem_we;
    wire [FFT_LANES*MEM_AW-1:0]    fft2mem_addr;
    wire [FFT_LANES*(DATA_W >> 3)-1:0]  fft2mem_be;
    wire [FFT_LANES*DATA_W-1:0]    fft2mem_wdata;
    wire [FFT_LANES-1:0]           fft2mem_rsp_valid;
    wire [FFT_LANES-1:0]           fft2mem_rsp_ready;
    wire [FFT_LANES*DATA_W-1:0]    fft2mem_rsp_rdata;
    wire [SCALAR_LANES-1:0]        scalarv2mem_req_valid;
    wire [SCALAR_LANES-1:0]        scalarv2mem_req_ready;
    wire [SCALAR_LANES-1:0]        scalarv2mem_we;
    wire [SCALAR_LANES*MEM_AW-1:0] scalarv2mem_addr;
    wire [SCALAR_LANES*(DATA_W >> 3)-1:0] scalarv2mem_be;
    wire [SCALAR_LANES*DATA_W-1:0] scalarv2mem_wdata;
    wire [SCALAR_LANES-1:0]        scalarv2mem_rsp_valid;
    wire [SCALAR_LANES-1:0]        scalarv2mem_rsp_ready;
    wire [SCALAR_LANES*DATA_W-1:0] scalarv2mem_rsp_rdata;
    wire                           hash2mem_req;
    wire                           hash2mem_gnt;
    wire                           hash2mem_we;
    wire [MEM_AW-1:0]              hash2mem_addr;
    wire [(DATA_W >> 3)-1:0]            hash2mem_be;
    wire [DATA_W-1:0]              hash2mem_wdata;
    wire [DATA_W-1:0]              hash2mem_rdata;
    wire                           key2mem_req;
    wire                           key2mem_gnt;
    wire                           key2mem_we;
    wire [MEM_AW-1:0]              key2mem_addr;
    wire [(DATA_W >> 3)-1:0]            key2mem_be;
    wire [DATA_W-1:0]              key2mem_wdata;
    wire [DATA_W-1:0]              key2mem_rdata;
    wire                           hash2coeff_stream_valid;
    wire                           hash2coeff_stream_ready;
    wire [63:0]                    hash2coeff_stream_data;
    wire [7:0]                     hash2coeff_stream_keep;
    wire                           hash2coeff_stream_last;
    wire [7:0]                     mon2eng_protect;
    wire                           mon2key_zeroize;
    wire [3:0]                     scalar2mon_fault;
    wire [3:0]                     ntt2mon_fault;
    wire [3:0]                     coeff2mon_fault;
    wire [3:0]                     fft2mon_fault;
    wire [3:0]                     mem2mon_fault;
    wire [3:0]                     key2mon_fault;
    wire [3:0]                     host2mem_map_cfg;
    wire [5:0]                     host2mem_qos_cfg;
    wire [31:0]                    host2mem_qos_owner_cfg;
    wire [31:0]                    host2mem_qos_timeout_cfg;
    wire                           host2mem_perf_clr;
    wire [31:0]                    mem2host_perf_cycles;
    wire [31:0]                    mem2host_perf_requests;
    wire [31:0]                    mem2host_perf_reads;
    wire [31:0]                    mem2host_perf_writes;
    wire [31:0]                    mem2host_perf_conflicts;
    wire [31:0]                    mon_fault_count;
    wire [31:0]                    mon_status;
    wire        scalar_arith_valid;
    wire        scalar_arith_ready;
    wire [3:0]  scalar_arith_op;
    wire [1:0]  scalar_arith_mod;
    wire [3:0]  scalar_arith_aux;
    wire [191:0] scalar_arith_a;
    wire [191:0] scalar_arith_b;
    wire [383:0] scalar_arith_rsp;
    wire        ntt_arith_valid;
    wire        ntt_arith_ready;
    wire [3:0]  ntt_arith_op;
    wire [1:0]  ntt_arith_mod;
    wire [3:0]  ntt_arith_aux;
    wire [191:0] ntt_arith_a;
    wire [191:0] ntt_arith_b;
    wire [383:0] ntt_arith_rsp;
    wire        coeff_arith_valid;
    wire        coeff_arith_ready;
    wire [3:0]  coeff_arith_op;
    wire [1:0]  coeff_arith_mod;
    wire [3:0]  coeff_arith_aux;
    wire [191:0] coeff_arith_a;
    wire [191:0] coeff_arith_b;
    wire [383:0] coeff_arith_rsp;
    wire        fft_arith_valid;
    wire        fft_arith_ready;
    wire [3:0]  fft_arith_op;
    wire [1:0]  fft_arith_mod;
    wire [3:0]  fft_arith_aux;
    wire [191:0] fft_arith_a;
    wire [191:0] fft_arith_b;
    wire [383:0] fft_arith_rsp;
    wire [3:0]          arith_c_req_valid;
    wire [3:0]          arith_c_req_ready;
    wire [4*4-1:0]      arith_c_op;
    wire [4*2-1:0]      arith_c_mod;
    wire [4*4-1:0]      arith_c_aux;
    wire [4*192-1:0]    arith_c_a;
    wire [4*192-1:0]    arith_c_b;
    wire [4*384-1:0]    arith_c_rsp;

    //==========================================================================
    // Host / sequencer interfaces
    //==========================================================================

    //==========================================================================
    // Sequencer to primitive engines
    //==========================================================================

    //==========================================================================
    // Memory master buses
    //==========================================================================

    //==========================================================================
    // Hash stream, protection, and fault buses
    //==========================================================================

    //==========================================================================
    // Host controller
    //==========================================================================

    pka_host_ctrl #(
        .AXI_ID_W    (AXI_ID_W),
        .AXI_ADDR_W  (AXI_ADDR_W),
        .DATA_W      (DATA_W),
        .MEM_AW      (MEM_AW),
        .FW_AW       (FW_AW)
    ) u_host_ctrl (
        .clk           (clk),
        .rst_n         (rst_n),
        .s_axi_awid    (s_axi_awid),
        .s_axi_awaddr  (s_axi_awaddr),
        .s_axi_awlen   (s_axi_awlen),
        .s_axi_awvalid (s_axi_awvalid),
        .s_axi_awready (s_axi_awready),
        .s_axi_wid     (s_axi_wid),
        .s_axi_wdata   (s_axi_wdata),
        .s_axi_wstrb   (s_axi_wstrb),
        .s_axi_wlast   (s_axi_wlast),
        .s_axi_wvalid  (s_axi_wvalid),
        .s_axi_wready  (s_axi_wready),
        .s_axi_bid     (s_axi_bid),
        .s_axi_bresp   (s_axi_bresp),
        .s_axi_bvalid  (s_axi_bvalid),
        .s_axi_bready  (s_axi_bready),
        .s_axi_arid    (s_axi_arid),
        .s_axi_araddr  (s_axi_araddr),
        .s_axi_arlen   (s_axi_arlen),
        .s_axi_arvalid (s_axi_arvalid),
        .s_axi_arready (s_axi_arready),
        .s_axi_rid     (s_axi_rid),
        .s_axi_rdata   (s_axi_rdata),
        .s_axi_rresp   (s_axi_rresp),
        .s_axi_rlast   (s_axi_rlast),
        .s_axi_rvalid  (s_axi_rvalid),
        .s_axi_rready  (s_axi_rready),
        .m_cmd_valid   (host2seq_cmd_valid),
        .m_cmd_ready   (host2seq_cmd_ready),
        .m_cmd_op      (host2seq_cmd_op),
        .m_cmd_arg     (host2seq_cmd_arg),
        .s_rsp_valid   (seq2host_rsp_valid),
        .s_rsp_ready   (seq2host_rsp_ready),
        .s_rsp_status  (seq2host_rsp_status),
        .m_fw_valid    (host2seq_fw_valid),
        .m_fw_ready    (host2seq_fw_ready),
        .m_fw_we       (host2seq_fw_we),
        .m_fw_addr     (host2seq_fw_addr),
        .m_fw_wdata    (host2seq_fw_wdata),
        .m_fw_rdata    (host2seq_fw_rdata),
        .m_mem_valid   (host2mem_valid),
        .m_mem_ready   (host2mem_ready),
        .m_mem_we      (host2mem_we),
        .m_mem_addr    (host2mem_addr),
        .m_mem_be      (host2mem_be),
        .m_mem_wdata   (host2mem_wdata),
        .m_mem_rdata   (host2mem_rdata),
        .s_perf_cycles    (mem2host_perf_cycles),
        .s_perf_requests  (mem2host_perf_requests),
        .s_perf_reads     (mem2host_perf_reads),
        .s_perf_writes    (mem2host_perf_writes),
        .s_perf_conflicts (mem2host_perf_conflicts),
        .s_mon_fault_count (mon_fault_count),
        .s_mon_status      (mon_status),
        .o_map_cfg        (host2mem_map_cfg),
        .o_qos_cfg        (host2mem_qos_cfg),
        .o_qos_owner_cfg  (host2mem_qos_owner_cfg),
        .o_qos_timeout_cfg(host2mem_qos_timeout_cfg),
        .o_perf_clr       (host2mem_perf_clr),
        .o_irq         (o_irq)
    );

    //==========================================================================
    // Sequencer and firmware control
    //==========================================================================
    pka_seq_ctrl #(
        .MEM_AW (MEM_AW),
        .FW_AW  (FW_AW)
    ) u_seq_ctrl (
        .clk             (clk),
        .rst_n           (rst_n),
        .s_cmd_valid     (host2seq_cmd_valid),
        .s_cmd_ready     (host2seq_cmd_ready),
        .s_cmd_op        (host2seq_cmd_op),
        .s_cmd_arg       (host2seq_cmd_arg),
        .m_rsp_valid     (seq2host_rsp_valid),
        .m_rsp_ready     (seq2host_rsp_ready),
        .m_rsp_status    (seq2host_rsp_status),
        .s_fw_valid      (host2seq_fw_valid),
        .s_fw_ready      (host2seq_fw_ready),
        .s_fw_we         (host2seq_fw_we),
        .s_fw_addr       (host2seq_fw_addr),
        .s_fw_wdata      (host2seq_fw_wdata),
        .s_fw_rdata      (host2seq_fw_rdata),
        .o_fw_ram_en     (o_fw_ram_en),
        .o_fw_ram_we     (o_fw_ram_we),
        .o_fw_ram_addr   (o_fw_ram_addr),
        .o_fw_ram_wdata  (o_fw_ram_wdata),
        .i_fw_ram_rdata  (i_fw_ram_rdata),
        .o_fw_rom_en     (o_fw_rom_en),
        .o_fw_rom_addr   (o_fw_rom_addr),
        .i_fw_rom_rdata  (i_fw_rom_rdata),
        .m_scalar_valid  (seq2scalar_cmd_valid),
        .m_scalar_ready  (seq2scalar_cmd_ready),
        .m_scalar_op     (seq2scalar_cmd_op),
        .m_scalar_opa    (seq2scalar_cmd_opa),
        .m_scalar_opb    (seq2scalar_cmd_opb),
        .m_scalar_opr    (seq2scalar_cmd_opr),
        .m_scalar_opext  (seq2scalar_cmd_opext),
        .m_scalar_param  (seq2scalar_cmd_param),
        .m_scalar_len    (seq2scalar_cmd_len),
        .m_scalar_bits   (seq2scalar_cmd_bits),
        .s_scalar_done   (scalar2seq_rsp_done),
        .s_scalar_error  (scalar2seq_rsp_error),
        .m_ntt_valid     (seq2ntt_cmd_valid),
        .m_ntt_ready     (seq2ntt_cmd_ready),
        .m_ntt_op        (seq2ntt_cmd_op),
        .m_ntt_opa       (seq2ntt_cmd_opa),
        .m_ntt_opb       (seq2ntt_cmd_opb),
        .m_ntt_opr       (seq2ntt_cmd_opr),
        .m_ntt_len       (seq2ntt_cmd_len),
        .m_ntt_param     (seq2ntt_cmd_param),
        .s_ntt_done      (ntt2seq_rsp_done),
        .s_ntt_error     (ntt2seq_rsp_error),
        .m_coeff_valid   (seq2coeff_cmd_valid),
        .m_coeff_ready   (seq2coeff_cmd_ready),
        .m_coeff_op      (seq2coeff_cmd_op),
        .m_coeff_opa     (seq2coeff_cmd_opa),
        .m_coeff_opb     (seq2coeff_cmd_opb),
        .m_coeff_opr     (seq2coeff_cmd_opr),
        .m_coeff_len     (seq2coeff_cmd_len),
        .m_coeff_param   (seq2coeff_cmd_param),
        .s_coeff_done    (coeff2seq_rsp_done),
        .s_coeff_error   (coeff2seq_rsp_error),
        .m_fft_valid     (seq2fft_cmd_valid),
        .m_fft_ready     (seq2fft_cmd_ready),
        .m_fft_op        (seq2fft_cmd_op),
        .m_fft_opa       (seq2fft_cmd_opa),
        .m_fft_opb       (seq2fft_cmd_opb),
        .m_fft_opr       (seq2fft_cmd_opr),
        .m_fft_len       (seq2fft_cmd_len),
        .m_fft_param     (seq2fft_cmd_param),
        .s_fft_done      (fft2seq_rsp_done),
        .s_fft_error     (fft2seq_rsp_error),
        .m_hash_valid    (seq2hash_cmd_valid),
        .m_hash_ready    (seq2hash_cmd_ready),
        .m_hash_op       (seq2hash_cmd_op),
        .m_hash_alg      (seq2hash_cmd_alg),
        .m_hash_addr     (seq2hash_cmd_addr),
        .m_hash_len      (seq2hash_cmd_len),
        .s_hash_done     (hash2seq_rsp_done),
        .s_hash_error    (hash2seq_rsp_error),
        .m_key_valid     (seq2key_cmd_valid),
        .m_key_ready     (seq2key_cmd_ready),
        .m_key_op        (seq2key_cmd_op),
        .m_key_slot      (seq2key_cmd_slot),
        .m_key_addr      (seq2key_cmd_addr),
        .m_key_len       (seq2key_cmd_len),
        .s_key_done      (key2seq_rsp_done),
        .s_key_error     (key2seq_rsp_error),
        .m_mon_valid     (seq2mon_cmd_valid),
        .m_mon_ready     (seq2mon_cmd_ready),
        .m_mon_op        (seq2mon_cmd_op),
        .m_mon_param     (seq2mon_cmd_param),
        .s_mon_done      (mon2seq_rsp_done),
        .s_mon_error     (mon2seq_rsp_error),
        .s_mon_fault     (mon2seq_rsp_fault)
    );

    //==========================================================================
    // Operand memory subsystem
    //==========================================================================
    pka_mem_subsys #(
        .MEM_AW      (MEM_AW),
        .MEM_BANK_AW (MEM_BANK_AW),
        .NTT_LANES   (NTT_LANES),
        .FFT_LANES   (FFT_LANES)
    ) u_mem_subsys (
        .clk            (clk),
        .rst_n          (rst_n),
        .s_host_valid   (host2mem_valid),
        .s_host_ready   (host2mem_ready),
        .s_host_we      (host2mem_we),
        .s_host_addr    (host2mem_addr),
        .s_host_be      (host2mem_be),
        .s_host_wdata   (host2mem_wdata),
        .s_host_rdata   (host2mem_rdata),
        .s_scalar_req   (scalar2mem_req),
        .s_scalar_gnt   (scalar2mem_gnt),
        .s_scalar_we    (scalar2mem_we),
        .s_scalar_addr  (scalar2mem_addr),
        .s_scalar_be    (scalar2mem_be),
        .s_scalar_wdata (scalar2mem_wdata),
        .s_scalar_rdata (scalar2mem_rdata),
        .s_ntt_req_valid (ntt2mem_req_valid),
        .s_ntt_req_ready (ntt2mem_req_ready),
        .s_ntt_we       (ntt2mem_we),
        .s_ntt_addr     (ntt2mem_addr),
        .s_ntt_be       (ntt2mem_be),
        .s_ntt_wdata    (ntt2mem_wdata),
        .s_ntt_rsp_valid (ntt2mem_rsp_valid),
        .s_ntt_rsp_ready (ntt2mem_rsp_ready),
        .s_ntt_rsp_rdata (ntt2mem_rsp_rdata),
        .s_coeff_req    (coeff2mem_req),
        .s_coeff_gnt    (coeff2mem_gnt),
        .s_coeff_we     (coeff2mem_we),
        .s_coeff_addr   (coeff2mem_addr),
        .s_coeff_be     (coeff2mem_be),
        .s_coeff_wdata  (coeff2mem_wdata),
        .s_coeff_rdata  (coeff2mem_rdata),
        .s_coeffv_req_valid (coeffv2mem_req_valid),
        .s_coeffv_req_ready (coeffv2mem_req_ready),
        .s_coeffv_we        (coeffv2mem_we),
        .s_coeffv_addr      (coeffv2mem_addr),
        .s_coeffv_be        (coeffv2mem_be),
        .s_coeffv_wdata     (coeffv2mem_wdata),
        .s_coeffv_rsp_valid (coeffv2mem_rsp_valid),
        .s_coeffv_rsp_ready (coeffv2mem_rsp_ready),
        .s_coeffv_rsp_rdata (coeffv2mem_rsp_rdata),
        .s_fft_req_valid (fft2mem_req_valid),
        .s_fft_req_ready (fft2mem_req_ready),
        .s_fft_we        (fft2mem_we),
        .s_fft_addr      (fft2mem_addr),
        .s_fft_be        (fft2mem_be),
        .s_fft_wdata     (fft2mem_wdata),
        .s_fft_rsp_valid (fft2mem_rsp_valid),
        .s_fft_rsp_ready (fft2mem_rsp_ready),
        .s_fft_rsp_rdata (fft2mem_rsp_rdata),
        .s_scalarv_req_valid (scalarv2mem_req_valid),
        .s_scalarv_req_ready (scalarv2mem_req_ready),
        .s_scalarv_we        (scalarv2mem_we),
        .s_scalarv_addr      (scalarv2mem_addr),
        .s_scalarv_be        (scalarv2mem_be),
        .s_scalarv_wdata     (scalarv2mem_wdata),
        .s_scalarv_rsp_valid (scalarv2mem_rsp_valid),
        .s_scalarv_rsp_ready (scalarv2mem_rsp_ready),
        .s_scalarv_rsp_rdata (scalarv2mem_rsp_rdata),
        .s_hash_req     (hash2mem_req),
        .s_hash_gnt     (hash2mem_gnt),
        .s_hash_we      (hash2mem_we),
        .s_hash_addr    (hash2mem_addr),
        .s_hash_be      (hash2mem_be),
        .s_hash_wdata   (hash2mem_wdata),
        .s_hash_rdata   (hash2mem_rdata),
        .s_key_req      (key2mem_req),
        .s_key_gnt      (key2mem_gnt),
        .s_key_we       (key2mem_we),
        .s_key_addr     (key2mem_addr),
        .s_key_be       (key2mem_be),
        .s_key_wdata    (key2mem_wdata),
        .s_key_rdata    (key2mem_rdata),
        .o_mem0_en      (o_mem0_en),
        .o_mem0_we      (o_mem0_we),
        .o_mem0_addr    (o_mem0_addr),
        .o_mem0_be      (o_mem0_be),
        .o_mem0_wdata   (o_mem0_wdata),
        .i_mem0_rdata   (i_mem0_rdata),
        .o_mem1_en      (o_mem1_en),
        .o_mem1_we      (o_mem1_we),
        .o_mem1_addr    (o_mem1_addr),
        .o_mem1_be      (o_mem1_be),
        .o_mem1_wdata   (o_mem1_wdata),
        .i_mem1_rdata   (i_mem1_rdata),
        .o_mem2_en      (o_mem2_en),
        .o_mem2_we      (o_mem2_we),
        .o_mem2_addr    (o_mem2_addr),
        .o_mem2_be      (o_mem2_be),
        .o_mem2_wdata   (o_mem2_wdata),
        .i_mem2_rdata   (i_mem2_rdata),
        .o_mem3_en      (o_mem3_en),
        .o_mem3_we      (o_mem3_we),
        .o_mem3_addr    (o_mem3_addr),
        .o_mem3_be      (o_mem3_be),
        .o_mem3_wdata   (o_mem3_wdata),
        .i_mem3_rdata   (i_mem3_rdata),
        .o_mem4_en      (o_mem4_en),
        .o_mem4_we      (o_mem4_we),
        .o_mem4_addr    (o_mem4_addr),
        .o_mem4_be      (o_mem4_be),
        .o_mem4_wdata   (o_mem4_wdata),
        .i_mem4_rdata   (i_mem4_rdata),
        .o_mem5_en      (o_mem5_en),
        .o_mem5_we      (o_mem5_we),
        .o_mem5_addr    (o_mem5_addr),
        .o_mem5_be      (o_mem5_be),
        .o_mem5_wdata   (o_mem5_wdata),
        .i_mem5_rdata   (i_mem5_rdata),
        .o_mem6_en      (o_mem6_en),
        .o_mem6_we      (o_mem6_we),
        .o_mem6_addr    (o_mem6_addr),
        .o_mem6_be      (o_mem6_be),
        .o_mem6_wdata   (o_mem6_wdata),
        .i_mem6_rdata   (i_mem6_rdata),
        .o_mem7_en      (o_mem7_en),
        .o_mem7_we      (o_mem7_we),
        .o_mem7_addr    (o_mem7_addr),
        .o_mem7_be      (o_mem7_be),
        .o_mem7_wdata   (o_mem7_wdata),
        .i_mem7_rdata   (i_mem7_rdata),
        .s_protect      (mon2eng_protect),
        .s_zeroize      (mon2key_zeroize),
        .s_map_cfg      (host2mem_map_cfg),
        .s_qos_cfg      (host2mem_qos_cfg),
        .s_qos_owner_cfg(host2mem_qos_owner_cfg),
        .s_qos_timeout_cfg(host2mem_qos_timeout_cfg),
        .s_perf_clr     (host2mem_perf_clr),
        .o_perf_cycles    (mem2host_perf_cycles),
        .o_perf_requests  (mem2host_perf_requests),
        .o_perf_reads     (mem2host_perf_reads),
        .o_perf_writes    (mem2host_perf_writes),
        .o_perf_conflicts (mem2host_perf_conflicts),
        .m_fault        (mem2mon_fault)
    );

    //==========================================================================
    // Shared PKA arithmetic fabric interconnect (clients: scalar, NTT, coeff, FFT)
    //==========================================================================





    assign arith_c_req_valid = {fft_arith_valid, coeff_arith_valid,
                                ntt_arith_valid, scalar_arith_valid};
    assign arith_c_op  = {fft_arith_op, coeff_arith_op,
                          ntt_arith_op, scalar_arith_op};
    assign arith_c_mod = {fft_arith_mod, coeff_arith_mod,
                          ntt_arith_mod, scalar_arith_mod};
    assign arith_c_aux = {fft_arith_aux, coeff_arith_aux,
                          ntt_arith_aux, scalar_arith_aux};
    assign arith_c_a   = {fft_arith_a, coeff_arith_a,
                          ntt_arith_a, scalar_arith_a};
    assign arith_c_b   = {fft_arith_b, coeff_arith_b,
                          ntt_arith_b, scalar_arith_b};
    assign scalar_arith_ready = arith_c_req_ready[0];
    assign ntt_arith_ready    = arith_c_req_ready[1];
    assign coeff_arith_ready  = arith_c_req_ready[2];
    assign fft_arith_ready    = arith_c_req_ready[3];
    assign scalar_arith_rsp = arith_c_rsp[383:0];
    assign ntt_arith_rsp    = arith_c_rsp[767:384];
    assign coeff_arith_rsp  = arith_c_rsp[1151:768];
    assign fft_arith_rsp    = arith_c_rsp[1535:1152];

    pka_arith_unit u_arith_unit (
        .clk         (clk),
        .rst_n       (rst_n),
        .c_req_valid (arith_c_req_valid),
        .c_req_ready (arith_c_req_ready),
        .c_op        (arith_c_op),
        .c_mod_sel   (arith_c_mod),
        .c_aux_d     (arith_c_aux),
        .c_a         (arith_c_a),
        .c_b         (arith_c_b),
        .c_rsp_data  (arith_c_rsp)
    );

    //==========================================================================
    // Scalar arithmetic unit
    //==========================================================================
    pka_scalar_unit #(
        .MEM_AW    (MEM_AW),
        .ACC_LANES (ACC_LANES),
        .SCALAR_LANES (SCALAR_LANES)
    ) u_scalar_unit (
        .clk          (clk),
        .rst_n        (rst_n),
        .s_cmd_valid  (seq2scalar_cmd_valid),
        .s_cmd_ready  (seq2scalar_cmd_ready),
        .s_cmd_op     (seq2scalar_cmd_op),
        .s_cmd_opa    (seq2scalar_cmd_opa),
        .s_cmd_opb    (seq2scalar_cmd_opb),
        .s_cmd_opr    (seq2scalar_cmd_opr),
        .s_cmd_opext  (seq2scalar_cmd_opext),
        .s_cmd_param  (seq2scalar_cmd_param),
        .s_cmd_len    (seq2scalar_cmd_len),
        .s_cmd_bits   (seq2scalar_cmd_bits),
        .m_rsp_done   (scalar2seq_rsp_done),
        .m_rsp_error  (scalar2seq_rsp_error),
        .m_mem_req    (scalar2mem_req),
        .m_mem_gnt    (scalar2mem_gnt),
        .m_mem_we     (scalar2mem_we),
        .m_mem_addr   (scalar2mem_addr),
        .m_mem_be     (scalar2mem_be),
        .m_mem_wdata  (scalar2mem_wdata),
        .m_mem_rdata  (scalar2mem_rdata),
        .m_vec_req_valid (scalarv2mem_req_valid),
        .m_vec_req_ready (scalarv2mem_req_ready),
        .m_vec_we        (scalarv2mem_we),
        .m_vec_addr      (scalarv2mem_addr),
        .m_vec_be        (scalarv2mem_be),
        .m_vec_wdata     (scalarv2mem_wdata),
        .m_vec_rsp_valid (scalarv2mem_rsp_valid),
        .m_vec_rsp_ready (scalarv2mem_rsp_ready),
        .m_vec_rsp_rdata (scalarv2mem_rsp_rdata),
        .s_protect    (mon2eng_protect),
        .m_fault      (scalar2mon_fault),
        .arith_req_valid (scalar_arith_valid),
        .arith_req_ready (scalar_arith_ready),
        .arith_op        (scalar_arith_op),
        .arith_mod_sel   (scalar_arith_mod),
        .arith_aux_d     (scalar_arith_aux),
        .arith_a         (scalar_arith_a),
        .arith_b         (scalar_arith_b),
        .arith_rsp_data  (scalar_arith_rsp)
    );

    //==========================================================================
    // NTT / INTT / PWM vector unit
    //==========================================================================
    pka_ntt_unit #(
        .DATA_W    (DATA_W),
        .MEM_AW    (MEM_AW),
        .NTT_LANES (NTT_LANES)
    ) u_ntt_unit (
        .clk          (clk),
        .rst_n        (rst_n),
        .s_cmd_valid  (seq2ntt_cmd_valid),
        .s_cmd_ready  (seq2ntt_cmd_ready),
        .s_cmd_op     (seq2ntt_cmd_op),
        .s_cmd_opa    (seq2ntt_cmd_opa),
        .s_cmd_opb    (seq2ntt_cmd_opb),
        .s_cmd_opr    (seq2ntt_cmd_opr),
        .s_cmd_len    (seq2ntt_cmd_len),
        .s_cmd_param  (seq2ntt_cmd_param),
        .m_rsp_done   (ntt2seq_rsp_done),
        .m_rsp_error  (ntt2seq_rsp_error),
        .m_mem_req_valid (ntt2mem_req_valid),
        .m_mem_req_ready (ntt2mem_req_ready),
        .m_mem_we        (ntt2mem_we),
        .m_mem_addr      (ntt2mem_addr),
        .m_mem_be        (ntt2mem_be),
        .m_mem_wdata     (ntt2mem_wdata),
        .m_mem_rsp_valid (ntt2mem_rsp_valid),
        .m_mem_rsp_ready (ntt2mem_rsp_ready),
        .m_mem_rsp_rdata (ntt2mem_rsp_rdata),
        .m_fault      (ntt2mon_fault),
        .arith_req_valid (ntt_arith_valid),
        .arith_req_ready (ntt_arith_ready),
        .arith_op        (ntt_arith_op),
        .arith_mod_sel   (ntt_arith_mod),
        .arith_aux_d     (ntt_arith_aux),
        .arith_a         (ntt_arith_a),
        .arith_b         (ntt_arith_b),
        .arith_rsp_data  (ntt_arith_rsp)
    );

    //==========================================================================
    // Coefficient ALU / sampler / packer unit
    //==========================================================================
    pka_coeff_unit #(
        .MEM_AW (MEM_AW)
    ) u_coeff_unit (
        .clk            (clk),
        .rst_n          (rst_n),
        .s_cmd_valid    (seq2coeff_cmd_valid),
        .s_cmd_ready    (seq2coeff_cmd_ready),
        .s_cmd_op       (seq2coeff_cmd_op),
        .s_cmd_opa      (seq2coeff_cmd_opa),
        .s_cmd_opb      (seq2coeff_cmd_opb),
        .s_cmd_opr      (seq2coeff_cmd_opr),
        .s_cmd_len      (seq2coeff_cmd_len),
        .s_cmd_param    (seq2coeff_cmd_param),
        .m_rsp_done     (coeff2seq_rsp_done),
        .m_rsp_error    (coeff2seq_rsp_error),
        .m_mem_req      (coeff2mem_req),
        .m_mem_gnt      (coeff2mem_gnt),
        .m_mem_we       (coeff2mem_we),
        .m_mem_addr     (coeff2mem_addr),
        .m_mem_be       (coeff2mem_be),
        .m_mem_wdata    (coeff2mem_wdata),
        .m_mem_rdata    (coeff2mem_rdata),
        .m_vec_req_valid (coeffv2mem_req_valid),
        .m_vec_req_ready (coeffv2mem_req_ready),
        .m_vec_we        (coeffv2mem_we),
        .m_vec_addr      (coeffv2mem_addr),
        .m_vec_be        (coeffv2mem_be),
        .m_vec_wdata     (coeffv2mem_wdata),
        .m_vec_rsp_valid (coeffv2mem_rsp_valid),
        .m_vec_rsp_ready (coeffv2mem_rsp_ready),
        .m_vec_rsp_rdata (coeffv2mem_rsp_rdata),
        .s_stream_valid (hash2coeff_stream_valid),
        .s_stream_ready (hash2coeff_stream_ready),
        .s_stream_data  (hash2coeff_stream_data),
        .s_stream_keep  (hash2coeff_stream_keep),
        .s_stream_last  (hash2coeff_stream_last),
        .m_fault        (coeff2mon_fault),
        .arith_req_valid (coeff_arith_valid),
        .arith_req_ready (coeff_arith_ready),
        .arith_op        (coeff_arith_op),
        .arith_mod_sel   (coeff_arith_mod),
        .arith_aux_d     (coeff_arith_aux),
        .arith_a         (coeff_arith_a),
        .arith_b         (coeff_arith_b),
        .arith_rsp_data  (coeff_arith_rsp)
    );

    //==========================================================================
    // FN-DSA fixed-point FFT and Gaussian sampler unit
    //==========================================================================
    pka_fft_unit #(
        .DATA_W    (DATA_W),
        .MEM_AW    (MEM_AW),
        .FFT_LANES (FFT_LANES)
    ) u_fft_unit (
        .clk          (clk),
        .rst_n        (rst_n),
        .s_cmd_valid  (seq2fft_cmd_valid),
        .s_cmd_ready  (seq2fft_cmd_ready),
        .s_cmd_op     (seq2fft_cmd_op),
        .s_cmd_opa    (seq2fft_cmd_opa),
        .s_cmd_opb    (seq2fft_cmd_opb),
        .s_cmd_opr    (seq2fft_cmd_opr),
        .s_cmd_len    (seq2fft_cmd_len),
        .s_cmd_param  (seq2fft_cmd_param),
        .m_rsp_done   (fft2seq_rsp_done),
        .m_rsp_error  (fft2seq_rsp_error),
        .m_mem_req_valid (fft2mem_req_valid),
        .m_mem_req_ready (fft2mem_req_ready),
        .m_mem_we        (fft2mem_we),
        .m_mem_addr      (fft2mem_addr),
        .m_mem_be        (fft2mem_be),
        .m_mem_wdata     (fft2mem_wdata),
        .m_mem_rsp_valid (fft2mem_rsp_valid),
        .m_mem_rsp_ready (fft2mem_rsp_ready),
        .m_mem_rsp_rdata (fft2mem_rsp_rdata),
        .m_fault      (fft2mon_fault),
        .arith_req_valid (fft_arith_valid),
        .arith_req_ready (fft_arith_ready),
        .arith_op        (fft_arith_op),
        .arith_mod_sel   (fft_arith_mod),
        .arith_aux_d     (fft_arith_aux),
        .arith_a         (fft_arith_a),
        .arith_b         (fft_arith_b),
        .arith_rsp_data  (fft_arith_rsp)
    );

    //==========================================================================
    // External HASH streaming interface controller
    //==========================================================================
    pka_hash_if #(
        .MEM_AW (MEM_AW)
    ) u_hash_if (
        .clk              (clk),
        .rst_n            (rst_n),
        .s_cmd_valid      (seq2hash_cmd_valid),
        .s_cmd_ready      (seq2hash_cmd_ready),
        .s_cmd_op         (seq2hash_cmd_op),
        .s_cmd_alg        (seq2hash_cmd_alg),
        .s_cmd_addr       (seq2hash_cmd_addr),
        .s_cmd_len        (seq2hash_cmd_len),
        .m_rsp_done       (hash2seq_rsp_done),
        .m_rsp_error      (hash2seq_rsp_error),
        .m_mem_req        (hash2mem_req),
        .m_mem_gnt        (hash2mem_gnt),
        .m_mem_we         (hash2mem_we),
        .m_mem_addr       (hash2mem_addr),
        .m_mem_be         (hash2mem_be),
        .m_mem_wdata      (hash2mem_wdata),
        .m_mem_rdata      (hash2mem_rdata),
        .m_stream_valid   (hash2coeff_stream_valid),
        .m_stream_ready   (hash2coeff_stream_ready),
        .m_stream_data    (hash2coeff_stream_data),
        .m_stream_keep    (hash2coeff_stream_keep),
        .m_stream_last    (hash2coeff_stream_last),
        .o_hif_cmd_valid  (o_hif_cmd_valid),
        .i_hif_cmd_ready  (i_hif_cmd_ready),
        .o_hif_cmd_op     (o_hif_cmd_op),
        .o_hif_cmd_alg    (o_hif_cmd_alg),
        .o_hif_cmd_len    (o_hif_cmd_len),
        .o_hif_data_valid (o_hif_data_valid),
        .i_hif_data_ready (i_hif_data_ready),
        .o_hif_data       (o_hif_data),
        .o_hif_data_keep  (o_hif_data_keep),
        .o_hif_data_last  (o_hif_data_last),
        .i_hif_rsp_valid  (i_hif_rsp_valid),
        .o_hif_rsp_ready  (o_hif_rsp_ready),
        .i_hif_rsp_data   (i_hif_rsp_data),
        .i_hif_rsp_last   (i_hif_rsp_last),
        .i_hif_rsp_error  (i_hif_rsp_error)
    );

    //==========================================================================
    // Secure key management
    //==========================================================================
    pka_key_mgmt #(
        .MEM_AW    (MEM_AW),
        .KEY_SLOTS (KEY_SLOTS)
    ) u_key_mgmt (
        .clk              (clk),
        .rst_n            (rst_n),
        .s_cmd_valid      (seq2key_cmd_valid),
        .s_cmd_ready      (seq2key_cmd_ready),
        .s_cmd_op         (seq2key_cmd_op),
        .s_cmd_slot       (seq2key_cmd_slot),
        .s_cmd_addr       (seq2key_cmd_addr),
        .s_cmd_len        (seq2key_cmd_len),
        .m_rsp_done       (key2seq_rsp_done),
        .m_rsp_error      (key2seq_rsp_error),
        .m_mem_req        (key2mem_req),
        .m_mem_gnt        (key2mem_gnt),
        .m_mem_we         (key2mem_we),
        .m_mem_addr       (key2mem_addr),
        .m_mem_be         (key2mem_be),
        .m_mem_wdata      (key2mem_wdata),
        .m_mem_rdata      (key2mem_rdata),
        .s_zeroize        (mon2key_zeroize),
        .i_key_valid      (i_key_valid),
        .o_key_ready      (o_key_ready),
        .i_key_op         (i_key_op),
        .i_key_slot       (i_key_slot),
        .i_key_data       (i_key_data),
        .i_key_last       (i_key_last),
        .o_key_rsp_valid  (o_key_rsp_valid),
        .i_key_rsp_ready  (i_key_rsp_ready),
        .o_key_rsp_status (o_key_rsp_status),
        .o_key_rdata      (o_key_rdata),
        .o_key_rsp_last   (o_key_rsp_last),
        .m_fault          (key2mon_fault)
    );

    //==========================================================================
    // Security monitor / self-test / protection control
    //==========================================================================
    pka_monitor #(

    ) u_monitor (
        .clk               (clk),
        .rst_n             (rst_n),
        .s_cmd_valid       (seq2mon_cmd_valid),
        .s_cmd_ready       (seq2mon_cmd_ready),
        .s_cmd_op          (seq2mon_cmd_op),
        .s_cmd_param       (seq2mon_cmd_param),
        .m_rsp_done        (mon2seq_rsp_done),
        .m_rsp_error       (mon2seq_rsp_error),
        .m_rsp_fault       (mon2seq_rsp_fault),
        .s_scalar_fault    (scalar2mon_fault),
        .s_ntt_fault       (ntt2mon_fault),
        .s_coeff_fault     (coeff2mon_fault),
        .s_fft_fault       (fft2mon_fault),
        .s_mem_fault       (mem2mon_fault),
        .s_key_fault       (key2mon_fault),
        .m_protect         (mon2eng_protect),
        .m_key_zeroize     (mon2key_zeroize),
        .o_fault_count     (mon_fault_count),
        .o_status          (mon_status),
        .i_noise_src       (i_noise_src),
        .i_noise_src_valid (i_noise_src_valid),
        .i_dpa_disable     (i_dpa_disable)
    );

endmodule
