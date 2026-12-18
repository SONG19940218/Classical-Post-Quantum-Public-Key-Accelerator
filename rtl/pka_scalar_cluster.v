//==============================================================================
// Copyright K.K.
//
// Module      : pka_scalar_cluster
// Description : Scalar arithmetic accelerator cluster sharing one four-lane
//               vector memory channel across Montgomery multiply, modular
//               inverse, Hensel lift, truncated multiply, polynomial ALU,
//               ECC point controller and buffer engines.
//
//               Passes full 6-bit ECC opcode to pka_ecc_ctrl.
//               Shares wide ALU and word add/sub basic unit ports.
//==============================================================================

module pka_scalar_cluster #(
    parameter ACC_AW              = 16,
    parameter ACC_LANES           = 2,
    parameter ACC_MAX_WORDS       = 257,
    parameter MODINV_WORDS        = 257,
    parameter HENSEL_WORDS        = 257,
    parameter ECC_MAX_WORDS       = 257,
    parameter VEC_LANES           = 4,
    parameter SHIFT_LSB_W         = 13
) (
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire                   s_cmd_valid,
    input  wire [5:0]             s_cmd_op,
    input  wire [ACC_AW-1:0]      s_cmd_opa,
    input  wire [ACC_AW-1:0]      s_cmd_opb,
    input  wire [ACC_AW-1:0]      s_cmd_opr,
    input  wire [ACC_AW-1:0]      s_cmd_opext,
    input  wire [7:0]             s_cmd_param,
    input  wire [8:0]             s_cmd_wlen,
    input  wire [11:0]            s_cmd_len,
    input  wire [13:0]            s_cmd_bits,

    output wire                   m_done,
    output wire [1:0]             m_error,

    output wire                   m_mem_req,
    output wire [ACC_AW-1:0]      m_mem_addr,
    output wire [31:0]            m_mem_wdata,
    output wire [3:0]             m_mem_be,
    output wire                   m_mem_wen,
    input  wire                   m_mem_gnt,
    input  wire [31:0]            m_mem_rdata,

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
    input  wire [4*96-1:0]        arith_rsp_data
);

    wire [2:0]    vec_owner;
    wire          vec_busy;
    wire          mmul_valid;
    wire [3:0]    mmul_op;
    wire [ACC_AW-1:0] mmul_opa, mmul_opb, mmul_opm, mmul_opr;
    wire [11:0]   mmul_len;
    wire [13:0]   mmul_bits;
    wire          mmul_done;
    wire [1:0]    mmul_error;
    wire          mmul_req;
    wire [ACC_AW-1:0] mmul_addr;
    wire [31:0]   mmul_wdata;
    wire [3:0]    mmul_be;
    wire          mmul_wen;
    wire          poly_valid;
    wire [3:0]    poly_op;
    wire [ACC_AW-1:0] poly_opa, poly_opb, poly_opr;
    wire [11:0]   poly_len;
    wire          poly_done;
    wire [1:0]    poly_error;
    wire          poly_req;
    wire [ACC_AW-1:0] poly_addr;
    wire [31:0]   poly_wdata;
    wire [3:0]    poly_be;
    wire          poly_wen;
    wire          mem_valid;
    wire [3:0]    mem_op;
    wire [ACC_AW-1:0] mem_opa, mem_opb;
    wire [11:0]   mem_len;
    wire          mem_done;
    wire [1:0]    mem_error;
    wire          mem_req;
    wire [ACC_AW-1:0] mem_addr;
    wire [31:0]   mem_wdata;
    wire [3:0]    mem_be;
    wire          mem_wen;
    wire          mulo_done;
    wire [1:0]    mulo_error;
    wire          mulo_req;
    wire [ACC_AW-1:0] mulo_addr;
    wire [31:0]   mulo_wdata;
    wire [3:0]    mulo_be;
    wire          mulo_wen;
    wire          minv_valid;
    wire          hen_valid;
    wire          hen_done;
    wire [1:0]    hen_error;
    wire          hen_req;
    wire [ACC_AW-1:0] hen_addr;
    wire [31:0]   hen_wdata;
    wire [3:0]    hen_be;
    wire          hen_wen;
    wire [ACC_AW-1:0] minv_opa, minv_opb, minv_opr;
    wire [8:0]    minv_wlen;
    wire          minv_done;
    wire [1:0]    minv_error;
    wire          minv_req;
    wire [ACC_AW-1:0] minv_addr;
    wire [31:0]   minv_wdata;
    wire [3:0]    minv_be;
    wire          minv_wen;
    wire          minv_done_m;
    wire [1:0]    minv_error_m;
    wire          minv_req_m;
    wire [ACC_AW-1:0] minv_addr_m;
    wire [31:0]   minv_wdata_m;
    wire [3:0]    minv_be_m;
    wire          minv_wen_m;
    wire [VEC_LANES-1:0]          mmul_vreq_valid, mmul_vreq_ready, mmul_vwe;
    wire [VEC_LANES*ACC_AW-1:0]   mmul_vaddr;
    wire [VEC_LANES*4-1:0]        mmul_vbe;
    wire [VEC_LANES*32-1:0]       mmul_vwdata;
    wire [VEC_LANES-1:0]          mmul_vrsp_valid, mmul_vrsp_ready;
    wire [VEC_LANES*32-1:0]       mmul_vrsp_rdata;
    wire [VEC_LANES-1:0]          minv_vreq_valid, minv_vreq_ready, minv_vwe;
    wire [VEC_LANES*ACC_AW-1:0]   minv_vaddr;
    wire [VEC_LANES*4-1:0]        minv_vbe;
    wire [VEC_LANES*32-1:0]       minv_vwdata;
    wire [VEC_LANES-1:0]          minv_vrsp_valid, minv_vrsp_ready;
    wire [VEC_LANES*32-1:0]       minv_vrsp_rdata;
    wire [VEC_LANES-1:0]          hen_vreq_valid, hen_vreq_ready, hen_vwe;
    wire [VEC_LANES*ACC_AW-1:0]   hen_vaddr;
    wire [VEC_LANES*4-1:0]        hen_vbe;
    wire [VEC_LANES*32-1:0]       hen_vwdata;
    wire [VEC_LANES-1:0]          hen_vrsp_valid, hen_vrsp_ready;
    wire [VEC_LANES*32-1:0]       hen_vrsp_rdata;
    wire [VEC_LANES-1:0]          poly_vreq_valid, poly_vreq_ready, poly_vwe;
    wire [VEC_LANES*ACC_AW-1:0]   poly_vaddr;
    wire [VEC_LANES*4-1:0]        poly_vbe;
    wire [VEC_LANES*32-1:0]       poly_vwdata;
    wire [VEC_LANES-1:0]          poly_vrsp_valid, poly_vrsp_ready;
    wire [VEC_LANES*32-1:0]       poly_vrsp_rdata;
    wire [VEC_LANES-1:0]          buf_vreq_valid, buf_vreq_ready, buf_vwe;
    wire [VEC_LANES*ACC_AW-1:0]   buf_vaddr;
    wire [VEC_LANES*4-1:0]        buf_vbe;
    wire [VEC_LANES*32-1:0]       buf_vwdata;
    wire [VEC_LANES-1:0]          buf_vrsp_valid, buf_vrsp_ready;
    wire [VEC_LANES*32-1:0]       buf_vrsp_rdata;
    wire                  mmul_avalid, hen_avalid, poly_avalid;
    wire                  mmul_aready, hen_aready, poly_aready;
    wire [3:0]            mmul_aop, hen_aop, poly_aop;
    wire [1:0]            mmul_amod, hen_amod, poly_amod;
    wire [3:0]            mmul_aaux, hen_aaux, poly_aaux;
    wire [191:0]          mmul_aa, hen_aa, poly_aa;
    wire [191:0]          mmul_ab, hen_ab, poly_ab;
    wire ext_valid;
    wire [5:0] ext_op;
    wire [ACC_AW-1:0] ext_opa, ext_opb, ext_opr, ext_opext;
    wire [11:0] ext_len;
    wire [13:0] ext_bits;
    wire ext_done;
    wire [1:0] ext_error;
    wire [VEC_LANES-1:0]          ext_vreq_valid, ext_vreq_ready, ext_vwe;
    wire [VEC_LANES*ACC_AW-1:0]   ext_vaddr;
    wire [VEC_LANES*4-1:0]        ext_vbe;
    wire [VEC_LANES*32-1:0]       ext_vwdata;
    wire [VEC_LANES-1:0]          ext_vrsp_valid, ext_vrsp_ready;
    wire [VEC_LANES*32-1:0]       ext_vrsp_rdata;
    wire big_valid;
    wire [5:0] big_op;
    wire [ACC_AW-1:0] big_opa, big_opb, big_opr, big_opext;
    wire [11:0] big_len;
    wire big_done;
    wire [1:0] big_error;
    wire [VEC_LANES-1:0]          big_vreq_valid, big_vreq_ready, big_vwe;
    wire [VEC_LANES*ACC_AW-1:0]   big_vaddr;
    wire [VEC_LANES*4-1:0]        big_vbe;
    wire [VEC_LANES*32-1:0]       big_vwdata;
    wire [VEC_LANES-1:0]          big_vrsp_valid, big_vrsp_ready;
    wire [VEC_LANES*32-1:0]       big_vrsp_rdata;
    wire [1:0]                    big_wcmp_state_in;
    wire [1:0]                    big_wcmp_state_out;
    wire [31:0]                   big_wcmp_a;
    wire [31:0]                   big_wcmp_b;
    wire [63:0]                   big_wsh_in;
    wire [4:0]                    big_wsh_amt;
    wire                          big_wsh_dir;
    wire [31:0]                   big_wsh_out;
    wire [1:0]                    minv_wcmp_state_in;
    wire [1:0]                    minv_wcmp_state_out;
    wire [31:0]                   minv_wcmp_a;
    wire [31:0]                   minv_wcmp_b;
    wire [63:0]                   minv_wsh_in;
    wire [4:0]                    minv_wsh_amt;
    wire                          minv_wsh_dir;
    wire [31:0]                   minv_wsh_out;
    wire                          minv_wadd_mode;
    wire [31:0]                   minv_wadd_a;
    wire [31:0]                   minv_wadd_b;
    wire                          minv_wadd_cin;
    wire [31:0]                   minv_wadd_res;
    wire                          minv_wadd_cout;
    wire [1:0]                    basic_wcmp_state_in;
    wire [1:0]                    basic_wcmp_state_out;
    wire [31:0]                   basic_wcmp_a;
    wire [31:0]                   basic_wcmp_b;
    wire [63:0]                   basic_wsh_in;
    wire [4:0]                    basic_wsh_amt;
    wire                          basic_wsh_dir;
    wire [31:0]                   basic_wsh_out;
    wire                          basic_wadd_mode;
    wire [31:0]                   basic_wadd_a;
    wire [31:0]                   basic_wadd_b;
    wire                          basic_wadd_cin;
    wire [31:0]                   basic_wadd_res;
    wire                          basic_wadd_cout;
    wire [7:0]                    big_param;
    wire                          big_wadd_mode;
    wire [31:0]                   big_wadd_a;
    wire [31:0]                   big_wadd_b;
    wire                          big_wadd_cin;
    wire [31:0]                   big_wadd_res;
    wire                          big_wadd_cout;
    wire                          mmul_wadd_mode;
    wire [31:0]                   mmul_wadd_a;
    wire [31:0]                   mmul_wadd_b;
    wire                          mmul_wadd_cin;
    wire [31:0]                   mmul_wadd_res;
    wire                          mmul_wadd_cout;
    wire [95:0]                   mmul_wmac_a, mmul_wmac_b, mmul_wmac_c;
    wire [95:0]                   mmul_wmac_d, mmul_wmac_e, mmul_wmac_sum;
    wire [95:0]                   hen_wmac_a, hen_wmac_b, hen_wmac_c;
    wire [95:0]                   hen_wmac_d, hen_wmac_e, hen_wmac_sum;
    wire [95:0]                   poly_wmac_a, poly_wmac_b, poly_wmac_c;
    wire [95:0]                   poly_wmac_d, poly_wmac_e, poly_wmac_sum;
    wire [95:0]                   basic_wmac_a, basic_wmac_b, basic_wmac_c;
    wire [95:0]                   basic_wmac_d, basic_wmac_e, basic_wmac_sum;
    wire                          wadd_sel_big;
    wire sel_buf;
    wire sel_poly;
    wire sel_mmul;
    wire sel_minv;
    wire sel_hen;
    wire sel_ecc;
    wire sel_ext;
    wire sel_big;
    wire sel_mmul_eff;
    wire sel_minv_eff;
    wire sel_ecc_self;

    wire ecc_valid;
    wire [5:0] ecc_op;
    wire [ACC_AW-1:0] ecc_opa;
    wire [8:0] ecc_wlen;
    wire ecc_done;
    wire [1:0] ecc_error;
    wire ecc_mmul_valid;
    wire [3:0] ecc_mmul_op;
    wire [ACC_AW-1:0] ecc_mmul_opa, ecc_mmul_opb, ecc_mmul_opm, ecc_mmul_opr;
    wire [11:0] ecc_mmul_len;
    wire [13:0] ecc_mmul_bits;
    wire ecc_inv_valid;
    wire [ACC_AW-1:0] ecc_inv_opa, ecc_inv_opb, ecc_inv_opr;
    wire [8:0] ecc_inv_wlen;
    wire ecc_use_mmul, ecc_use_inv;
    wire mmul_valid_eff;
    wire [3:0] mmul_op_eff;
    wire [ACC_AW-1:0] mmul_opa_eff, mmul_opb_eff, mmul_opm_eff, mmul_opr_eff;
    wire [11:0] mmul_len_eff;
    wire [13:0] mmul_bits_eff;
    wire inv_valid_eff;
    wire [ACC_AW-1:0] inv_opa_eff, inv_opb_eff, inv_opr_eff;
    wire [8:0] inv_wlen_eff;
    wire [VEC_LANES-1:0]          ecc_vreq_valid, ecc_vreq_ready, ecc_vwe;
    wire [VEC_LANES*ACC_AW-1:0]   ecc_vaddr;
    wire [VEC_LANES*4-1:0]        ecc_vbe;
    wire [VEC_LANES*32-1:0]       ecc_vwdata;
    wire [VEC_LANES-1:0]          ecc_vrsp_valid, ecc_vrsp_ready;
    wire [VEC_LANES*32-1:0]       ecc_vrsp_rdata;

    // Legacy memory buses are retained for interface compatibility and tied off;
    // all scalar engines now share the vector channel below.

assign mem_req    = 1'b0;
assign mem_addr   = {ACC_AW{1'b0}};
assign mem_wdata  = 32'h0;
assign mem_be     = 4'h0;
assign mem_wen    = 1'b0;
assign poly_req   = 1'b0;
assign poly_addr  = {ACC_AW{1'b0}};
assign poly_wdata = 32'h0;
assign poly_be    = 4'h0;
assign poly_wen   = 1'b0;
assign mmul_req   = 1'b0;
assign mmul_addr  = {ACC_AW{1'b0}};
assign mmul_wdata = 32'h0;
assign mmul_be    = 4'h0;
assign mmul_wen   = 1'b0;
assign minv_req   = 1'b0;
assign minv_addr  = {ACC_AW{1'b0}};
assign minv_wdata = 32'h0;
assign minv_be    = 4'h0;
assign minv_wen   = 1'b0;
assign hen_req    = 1'b0;
assign hen_addr   = {ACC_AW{1'b0}};
assign hen_wdata  = 32'h0;
assign hen_be     = 4'h0;
assign hen_wen    = 1'b0;
assign mulo_done  = mmul_done;
assign mulo_error = mmul_error;
assign mulo_req   = 1'b0;
assign mulo_addr  = {ACC_AW{1'b0}};
assign mulo_wdata = 32'h0;
assign mulo_be    = 4'h0;
assign mulo_wen   = 1'b0;

pka_scalar_arb #(
    .ACC_AW (ACC_AW)
) u_arb (
    .clk           (clk),
    .rst_n         (rst_n),
    .s_cmd_valid   (s_cmd_valid),
    .s_cmd_op      (s_cmd_op),
    .s_cmd_opa     (s_cmd_opa),
    .s_cmd_opb     (s_cmd_opb),
    .s_cmd_opr     (s_cmd_opr),
    .s_cmd_opext   (s_cmd_opext),
    .s_cmd_param   (s_cmd_param),
    .s_cmd_wlen    (s_cmd_wlen),
    .s_cmd_len     (s_cmd_len),
    .s_cmd_bits    (s_cmd_bits),
    .m_done        (m_done),
    .m_error       (m_error),

    .ecc_valid     (ecc_valid),
    .ecc_op        (ecc_op),
    .ecc_opa       (ecc_opa),
    .ecc_wlen      (ecc_wlen),
    .ecc_done      (ecc_done),
    .ecc_error     (ecc_error),

    .ext_valid     (ext_valid),
    .ext_op        (ext_op),
    .ext_opa       (ext_opa),
    .ext_opb       (ext_opb),
    .ext_opr       (ext_opr),
    .ext_opext     (ext_opext),
    .ext_len       (ext_len),
    .ext_bits      (ext_bits),
    .ext_done      (ext_done),
    .ext_error     (ext_error),

    .big_valid     (big_valid),
    .big_op        (big_op),
    .big_opa       (big_opa),
    .big_opb       (big_opb),
    .big_opr       (big_opr),
    .big_opext     (big_opext),
    .big_param     (big_param),
    .big_len       (big_len),
    .big_done      (big_done),
    .big_error     (big_error),

    .mmul_valid    (mmul_valid),
    .mmul_op       (mmul_op),
    .mmul_opa      (mmul_opa),
    .mmul_opb      (mmul_opb),
    .mmul_opm      (mmul_opm),
    .mmul_opr      (mmul_opr),
    .mmul_len      (mmul_len),
    .mmul_bits     (mmul_bits),
    .mmul_done     (mmul_done),
    .mmul_error    (mmul_error),
    .mmul_mem_req  (mmul_req),
    .mmul_mem_addr (mmul_addr),
    .mmul_mem_wdata(mmul_wdata),
    .mmul_mem_be   (mmul_be),
    .mmul_mem_wen  (mmul_wen),

    .hen_valid     (hen_valid),
    .minv_valid    (minv_valid),
    .minv_opa      (minv_opa),
    .minv_opb      (minv_opb),
    .minv_opr      (minv_opr),
    .minv_wlen     (minv_wlen),
    .minv_done     (minv_done_m),
    .minv_error    (minv_error_m),
    .minv_mem_req  (minv_req_m),
    .minv_mem_addr (minv_addr_m),
    .minv_mem_wdata(minv_wdata_m),
    .minv_mem_be   (minv_be_m),
    .minv_mem_wen  (minv_wen_m),

    .mulo_done     (mulo_done),
    .mulo_error    (mulo_error),
    .mulo_mem_req  (mulo_req),
    .mulo_mem_addr (mulo_addr),
    .mulo_mem_wdata(mulo_wdata),
    .mulo_mem_be   (mulo_be),
    .mulo_mem_wen  (mulo_wen),

    .poly_valid    (poly_valid),
    .poly_op       (poly_op),
    .poly_opa      (poly_opa),
    .poly_opb      (poly_opb),
    .poly_opr      (poly_opr),
    .poly_len      (poly_len),
    .poly_done     (poly_done),
    .poly_error    (poly_error),
    .poly_mem_req  (poly_req),
    .poly_mem_addr (poly_addr),
    .poly_mem_wdata(poly_wdata),
    .poly_mem_be   (poly_be),
    .poly_mem_wen  (poly_wen),
    .vec_owner     (vec_owner),
    .vec_busy      (vec_busy),

    .mem_valid     (mem_valid),
    .mem_op        (mem_op),
    .mem_opa       (mem_opa),
    .mem_opb       (mem_opb),
    .mem_len       (mem_len),
    .mem_done      (mem_done),
    .mem_error     (mem_error),
    .mem_mem_req   (mem_req),
    .mem_mem_addr  (mem_addr),
    .mem_mem_wdata (mem_wdata),
    .mem_mem_be    (mem_be),
    .mem_mem_wen   (mem_wen),

    .m_mem_req     (m_mem_req),
    .m_mem_addr    (m_mem_addr),
    .m_mem_wdata   (m_mem_wdata),
    .m_mem_be      (m_mem_be),
    .m_mem_wen     (m_mem_wen),
    .m_mem_gnt     (m_mem_gnt),
    .m_mem_rdata   (m_mem_rdata)
);

assign minv_done_m  = (sel_minv ? minv_done : 1'b0) |
                      (sel_hen  ? hen_done  : 1'b0);
assign minv_error_m = sel_minv ? minv_error : hen_error;
assign minv_req_m   = minv_req | hen_req;
assign minv_addr_m  = minv_req ? minv_addr : hen_addr;
assign minv_wdata_m = minv_req ? minv_wdata : hen_wdata;
assign minv_be_m    = minv_req ? minv_be : hen_be;
assign minv_wen_m   = minv_req ? minv_wen : hen_wen;

// Per-engine vector channel wires







pka_mont_mul #(
    .ACC_MAX_WORDS       (ACC_MAX_WORDS),
    .ACC_AW              (ACC_AW),
    .VEC_LANES           (VEC_LANES)
) u_mont (
    .clk         (clk),
    .rst_n       (rst_n),
    .s_cmd_valid (mmul_valid_eff),
    .s_cmd_op    (mmul_op_eff),
    .s_cmd_opa   (mmul_opa_eff),
    .s_cmd_opb   (mmul_opb_eff),
    .s_cmd_opm   (mmul_opm_eff),
    .s_cmd_opr   (mmul_opr_eff),
    .s_cmd_len   (mmul_len_eff),
    .s_cmd_bits  (mmul_bits_eff),
    .m_done      (mmul_done),
    .m_error     (mmul_error),
    .m_vec_req_valid (mmul_vreq_valid),
    .m_vec_req_ready (mmul_vreq_ready),
    .m_vec_we        (mmul_vwe),
    .m_vec_addr      (mmul_vaddr),
    .m_vec_be        (mmul_vbe),
    .m_vec_wdata     (mmul_vwdata),
    .m_vec_rsp_valid (mmul_vrsp_valid),
    .m_vec_rsp_ready (mmul_vrsp_ready),
    .m_vec_rsp_rdata (mmul_vrsp_rdata),
    .arith_req_valid (mmul_avalid),
    .arith_req_ready (mmul_aready),
    .arith_op        (mmul_aop),
    .arith_mod_sel   (mmul_amod),
    .arith_aux_d     (mmul_aaux),
    .arith_a         (mmul_aa),
    .arith_b         (mmul_ab),
    .arith_rsp_data  (arith_rsp_data),
    .wadd_mode       (mmul_wadd_mode),
    .wadd_a          (mmul_wadd_a),
    .wadd_b          (mmul_wadd_b),
    .wadd_cin        (mmul_wadd_cin),
    .wadd_res        (mmul_wadd_res),
    .wadd_cout       (mmul_wadd_cout),
    .wmac_a          (mmul_wmac_a),
    .wmac_b          (mmul_wmac_b),
    .wmac_c          (mmul_wmac_c),
    .wmac_d          (mmul_wmac_d),
    .wmac_e          (mmul_wmac_e),
    .wmac_sum        (mmul_wmac_sum)
);

pka_mod_inv #(
    .ACC_AW              (ACC_AW),
    .MODINV_WORDS        (MODINV_WORDS),
    .VEC_LANES           (VEC_LANES)
) u_inv (
    .clk         (clk),
    .rst_n       (rst_n),
    .s_cmd_valid (inv_valid_eff),
    .s_cmd_opa   (inv_opa_eff),
    .s_cmd_opb   (inv_opb_eff),
    .s_cmd_opr   (inv_opr_eff),
    .s_cmd_wlen  (inv_wlen_eff),
    .m_done      (minv_done),
    .m_error     (minv_error),
    .m_vec_req_valid (minv_vreq_valid),
    .m_vec_req_ready (minv_vreq_ready),
    .m_vec_we        (minv_vwe),
    .m_vec_addr      (minv_vaddr),
    .m_vec_be        (minv_vbe),
    .m_vec_wdata     (minv_vwdata),
    .m_vec_rsp_valid (minv_vrsp_valid),
    .m_vec_rsp_ready (minv_vrsp_ready),
    .m_vec_rsp_rdata (minv_vrsp_rdata),
    .wadd_mode       (minv_wadd_mode),
    .wadd_a          (minv_wadd_a),
    .wadd_b          (minv_wadd_b),
    .wadd_cin        (minv_wadd_cin),
    .wadd_res        (minv_wadd_res),
    .wadd_cout       (minv_wadd_cout),
    .wcmp_state_in   (minv_wcmp_state_in),
    .wcmp_a          (minv_wcmp_a),
    .wcmp_b          (minv_wcmp_b),
    .wcmp_state_out  (minv_wcmp_state_out),
    .wsh_in          (minv_wsh_in),
    .wsh_amt         (minv_wsh_amt),
    .wsh_dir         (minv_wsh_dir),
    .wsh_out         (minv_wsh_out)
);

pka_hensel_lift #(
    .ACC_AW              (ACC_AW),
    .HENSEL_WORDS        (HENSEL_WORDS),
    .VEC_LANES           (VEC_LANES)
) u_hensel (
    .clk         (clk),
    .rst_n       (rst_n),
    .s_cmd_valid (hen_valid),
    .s_cmd_opa   (minv_opa),
    .s_cmd_opr   (minv_opr),
    .s_cmd_wlen  (minv_wlen),
    .m_done      (hen_done),
    .m_error     (hen_error),
    .m_vec_req_valid (hen_vreq_valid),
    .m_vec_req_ready (hen_vreq_ready),
    .m_vec_we        (hen_vwe),
    .m_vec_addr      (hen_vaddr),
    .m_vec_be        (hen_vbe),
    .m_vec_wdata     (hen_vwdata),
    .m_vec_rsp_valid (hen_vrsp_valid),
    .m_vec_rsp_ready (hen_vrsp_ready),
    .m_vec_rsp_rdata (hen_vrsp_rdata),
    .arith_req_valid (hen_avalid),
    .arith_req_ready (hen_aready),
    .arith_op        (hen_aop),
    .arith_mod_sel   (hen_amod),
    .arith_aux_d     (hen_aaux),
    .arith_a         (hen_aa),
    .arith_b         (hen_ab),
    .arith_rsp_data  (arith_rsp_data),
    .wmac_a          (hen_wmac_a),
    .wmac_b          (hen_wmac_b),
    .wmac_c          (hen_wmac_c),
    .wmac_d          (hen_wmac_d),
    .wmac_e          (hen_wmac_e),
    .wmac_sum        (hen_wmac_sum)
);

pka_poly_alu #(
    .ACC_AW              (ACC_AW),
    .VEC_LANES           (VEC_LANES)
) u_poly (
    .clk         (clk),
    .rst_n       (rst_n),
    .s_cmd_valid (poly_valid),
    .s_cmd_op    (poly_op),
    .s_cmd_opa   (poly_opa),
    .s_cmd_opb   (poly_opb),
    .s_cmd_opr   (poly_opr),
    .s_cmd_len   (poly_len),
    .m_done      (poly_done),
    .m_error     (poly_error),
    .m_vec_req_valid (poly_vreq_valid),
    .m_vec_req_ready (poly_vreq_ready),
    .m_vec_we        (poly_vwe),
    .m_vec_addr      (poly_vaddr),
    .m_vec_be        (poly_vbe),
    .m_vec_wdata     (poly_vwdata),
    .m_vec_rsp_valid (poly_vrsp_valid),
    .m_vec_rsp_ready (poly_vrsp_ready),
    .m_vec_rsp_rdata (poly_vrsp_rdata),
    .arith_req_valid (poly_avalid),
    .arith_req_ready (poly_aready),
    .arith_op        (poly_aop),
    .arith_mod_sel   (poly_amod),
    .arith_aux_d     (poly_aaux),
    .arith_a         (poly_aa),
    .arith_b         (poly_ab),
    .arith_rsp_data  (arith_rsp_data),
    .wmac_a          (poly_wmac_a),
    .wmac_b          (poly_wmac_b),
    .wmac_c          (poly_wmac_c),
    .wmac_d          (poly_wmac_d),
    .wmac_e          (poly_wmac_e),
    .wmac_sum        (poly_wmac_sum)
);

pka_scalar_buf #(
    .ACC_AW              (ACC_AW),
    .VEC_LANES           (VEC_LANES)
) u_buf (
    .clk           (clk),
    .rst_n         (rst_n),
    .s_cmd_valid   (mem_valid),
    .s_cmd_op      (mem_op),
    .s_cmd_opa     (mem_opa),
    .s_cmd_opb     (mem_opb),
    .s_cmd_len     (mem_len),
    .m_done        (mem_done),
    .m_error       (mem_error),
    .m_vec_req_valid (buf_vreq_valid),
    .m_vec_req_ready (buf_vreq_ready),
    .m_vec_we        (buf_vwe),
    .m_vec_addr      (buf_vaddr),
    .m_vec_be        (buf_vbe),
    .m_vec_wdata     (buf_vwdata),
    .m_vec_rsp_valid (buf_vrsp_valid),
    .m_vec_rsp_ready (buf_vrsp_ready),
    .m_vec_rsp_rdata (buf_vrsp_rdata)
);


pka_ecc_ctrl #(
    .ACC_AW              (ACC_AW),
    .ECC_MAX_WORDS       (ECC_MAX_WORDS),
    .VEC_LANES           (VEC_LANES)
) u_ecc (
    .clk           (clk),
    .rst_n         (rst_n),
    .s_cmd_valid   (ecc_valid),
    .s_cmd_op      (ecc_op),
    .s_cmd_opa     (ecc_opa),
    .s_cmd_wlen    (ecc_wlen),
    .m_done        (ecc_done),
    .m_error       (ecc_error),
    .mmul_valid    (ecc_mmul_valid),
    .mmul_op       (ecc_mmul_op),
    .mmul_opa      (ecc_mmul_opa),
    .mmul_opb      (ecc_mmul_opb),
    .mmul_opm      (ecc_mmul_opm),
    .mmul_opr      (ecc_mmul_opr),
    .mmul_len      (ecc_mmul_len),
    .mmul_bits     (ecc_mmul_bits),
    .mmul_done     (mmul_done),
    .mmul_error    (mmul_error),
    .inv_valid     (ecc_inv_valid),
    .inv_opa       (ecc_inv_opa),
    .inv_opb       (ecc_inv_opb),
    .inv_opr       (ecc_inv_opr),
    .inv_wlen      (ecc_inv_wlen),
    .inv_done      (minv_done),
    .inv_error     (minv_error),
    .m_vec_req_valid (ecc_vreq_valid),
    .m_vec_req_ready (ecc_vreq_ready),
    .m_vec_we        (ecc_vwe),
    .m_vec_addr      (ecc_vaddr),
    .m_vec_be        (ecc_vbe),
    .m_vec_wdata     (ecc_vwdata),
    .m_vec_rsp_valid (ecc_vrsp_valid),
    .m_vec_rsp_ready (ecc_vrsp_ready),
    .m_vec_rsp_rdata (ecc_vrsp_rdata),
    .use_mmul      (ecc_use_mmul),
    .use_inv       (ecc_use_inv)
);

assign mmul_valid_eff = sel_ecc ? ecc_mmul_valid : mmul_valid;
assign mmul_op_eff    = sel_ecc ? ecc_mmul_op    : mmul_op;
assign mmul_opa_eff   = sel_ecc ? ecc_mmul_opa   : mmul_opa;
assign mmul_opb_eff   = sel_ecc ? ecc_mmul_opb   : mmul_opb;
assign mmul_opm_eff   = sel_ecc ? ecc_mmul_opm   : mmul_opm;
assign mmul_opr_eff   = sel_ecc ? ecc_mmul_opr   : mmul_opr;
assign mmul_len_eff   = sel_ecc ? ecc_mmul_len   : mmul_len;
assign mmul_bits_eff  = sel_ecc ? ecc_mmul_bits  : mmul_bits;

assign inv_valid_eff  = sel_ecc ? ecc_inv_valid  : minv_valid;
assign inv_opa_eff    = sel_ecc ? ecc_inv_opa    : minv_opa;
assign inv_opb_eff    = sel_ecc ? ecc_inv_opb    : minv_opb;
assign inv_opr_eff    = sel_ecc ? ecc_inv_opr    : minv_opr;
assign inv_wlen_eff   = sel_ecc ? ecc_inv_wlen   : minv_wlen;

assign sel_buf  = (!vec_busy) || (vec_owner == 3'd0);
assign sel_poly = vec_busy && (vec_owner == 3'd1);
assign sel_mmul = vec_busy && (vec_owner == 3'd2);
assign sel_minv = vec_busy && (vec_owner == 3'd3);
assign sel_hen  = vec_busy && (vec_owner == 3'd4);
assign sel_ecc  = vec_busy && (vec_owner == 3'd5);
assign sel_ext  = vec_busy && (vec_owner == 3'd6);
assign sel_big  = vec_busy && (vec_owner == 3'd7);
assign sel_mmul_eff = sel_mmul || (sel_ecc && ecc_use_mmul);
assign sel_minv_eff = sel_minv || (sel_ecc && ecc_use_inv);
assign sel_ecc_self = sel_ecc && (!ecc_use_mmul) && (!ecc_use_inv);

assign mmul_vreq_ready = sel_mmul_eff ? m_vec_req_ready : {VEC_LANES{1'b0}};
assign mmul_vrsp_valid = sel_mmul_eff ? m_vec_rsp_valid : {VEC_LANES{1'b0}};
assign mmul_vrsp_rdata = m_vec_rsp_rdata;
assign minv_vreq_ready = sel_minv_eff ? m_vec_req_ready : {VEC_LANES{1'b0}};
assign minv_vrsp_valid = sel_minv_eff ? m_vec_rsp_valid : {VEC_LANES{1'b0}};
assign minv_vrsp_rdata = m_vec_rsp_rdata;
assign ecc_vreq_ready  = sel_ecc_self ? m_vec_req_ready : {VEC_LANES{1'b0}};
assign ecc_vrsp_valid  = sel_ecc_self ? m_vec_rsp_valid : {VEC_LANES{1'b0}};
assign ecc_vrsp_rdata  = m_vec_rsp_rdata;
assign hen_vreq_ready  = sel_hen ? m_vec_req_ready : {VEC_LANES{1'b0}};
assign hen_vrsp_valid  = sel_hen ? m_vec_rsp_valid : {VEC_LANES{1'b0}};
assign hen_vrsp_rdata  = m_vec_rsp_rdata;
assign poly_vreq_ready = sel_poly ? m_vec_req_ready : {VEC_LANES{1'b0}};
assign poly_vrsp_valid = sel_poly ? m_vec_rsp_valid : {VEC_LANES{1'b0}};
assign poly_vrsp_rdata = m_vec_rsp_rdata;
assign buf_vreq_ready  = sel_buf ? m_vec_req_ready : {VEC_LANES{1'b0}};
assign buf_vrsp_valid  = sel_buf ? m_vec_rsp_valid : {VEC_LANES{1'b0}};
assign buf_vrsp_rdata  = m_vec_rsp_rdata;
assign ext_vreq_ready  = sel_ext ? m_vec_req_ready : {VEC_LANES{1'b0}};
assign ext_vrsp_valid  = sel_ext ? m_vec_rsp_valid : {VEC_LANES{1'b0}};
assign ext_vrsp_rdata  = m_vec_rsp_rdata;
assign big_vreq_ready  = sel_big ? m_vec_req_ready : {VEC_LANES{1'b0}};
assign big_vrsp_valid  = sel_big ? m_vec_rsp_valid : {VEC_LANES{1'b0}};
assign big_vrsp_rdata  = m_vec_rsp_rdata;

assign m_vec_req_valid = sel_mmul_eff ? mmul_vreq_valid :
                         sel_minv_eff ? minv_vreq_valid :
                         sel_hen  ? hen_vreq_valid  :
                         sel_poly ? poly_vreq_valid :
                         sel_ecc_self ? ecc_vreq_valid :
                         sel_ext  ? ext_vreq_valid :
                         sel_big  ? big_vreq_valid :
                         sel_buf  ? buf_vreq_valid : {VEC_LANES{1'b0}};
assign m_vec_we = sel_mmul_eff ? mmul_vwe :
                  sel_minv_eff ? minv_vwe :
                  sel_hen  ? hen_vwe  :
                  sel_poly ? poly_vwe :
                  sel_ecc_self ? ecc_vwe :
                  sel_ext  ? ext_vwe :
                  sel_big  ? big_vwe :
                  sel_buf  ? buf_vwe : {VEC_LANES{1'b0}};
assign m_vec_addr = sel_mmul_eff ? mmul_vaddr :
                    sel_minv_eff ? minv_vaddr :
                    sel_hen  ? hen_vaddr  :
                    sel_poly ? poly_vaddr :
                    sel_ecc_self ? ecc_vaddr :
                    sel_ext  ? ext_vaddr :
                    sel_big  ? big_vaddr :
                    sel_buf  ? buf_vaddr : {(VEC_LANES*ACC_AW){1'b0}};
assign m_vec_be = sel_mmul_eff ? mmul_vbe :
                  sel_minv_eff ? minv_vbe :
                  sel_hen  ? hen_vbe  :
                  sel_poly ? poly_vbe :
                  sel_ecc_self ? ecc_vbe :
                  sel_ext  ? ext_vbe :
                  sel_big  ? big_vbe :
                  sel_buf  ? buf_vbe : {(VEC_LANES*4){1'b0}};
assign m_vec_wdata = sel_mmul_eff ? mmul_vwdata :
                     sel_minv_eff ? minv_vwdata :
                     sel_hen  ? hen_vwdata  :
                     sel_poly ? poly_vwdata :
                     sel_ecc_self ? ecc_vwdata :
                     sel_ext  ? ext_vwdata :
                     sel_big  ? big_vwdata :
                     sel_buf  ? buf_vwdata : {(VEC_LANES*32){1'b0}};
assign m_vec_rsp_ready = sel_mmul_eff ? mmul_vrsp_ready :
                         sel_minv_eff ? minv_vrsp_ready :
                         sel_hen  ? hen_vrsp_ready  :
                         sel_poly ? poly_vrsp_ready :
                         sel_ecc_self ? ecc_vrsp_ready :
                         sel_ext  ? ext_vrsp_ready :
                         sel_big  ? big_vrsp_ready :
                         sel_buf  ? buf_vrsp_ready : {VEC_LANES{1'b0}};

assign mmul_aready = sel_mmul_eff ? arith_req_ready : 1'b0;
assign hen_aready  = sel_hen  ? arith_req_ready : 1'b0;
assign poly_aready = sel_poly ? arith_req_ready : 1'b0;

assign arith_req_valid = (sel_mmul_eff && mmul_avalid) ||
                         (sel_hen  && hen_avalid)  ||
                         (sel_poly && poly_avalid);
assign arith_op      = sel_mmul_eff ? mmul_aop  :
                       sel_hen  ? hen_aop   :
                       sel_poly ? poly_aop  : 4'd0;
assign arith_mod_sel = sel_mmul_eff ? mmul_amod :
                       sel_hen  ? hen_amod  :
                       sel_poly ? poly_amod : 2'd0;
assign arith_aux_d   = sel_mmul_eff ? mmul_aaux :
                       sel_hen  ? hen_aaux  :
                       sel_poly ? poly_aaux : 4'd0;
assign arith_a       = sel_mmul_eff ? mmul_aa :
                       sel_hen  ? hen_aa  :
                       sel_poly ? poly_aa : 192'd0;
assign arith_b       = sel_mmul_eff ? mmul_ab :
                       sel_hen  ? hen_ab  :
                       sel_poly ? poly_ab : 192'd0;


pka_pqc_ext_ctrl #(
    .ACC_AW      (ACC_AW),
    .VEC_LANES   (VEC_LANES)
) u_pqc_ext (
    .clk             (clk),
    .rst_n           (rst_n),
    .s_cmd_valid     (ext_valid),
    .s_cmd_op        (ext_op),
    .s_cmd_opa       (ext_opa),
    .s_cmd_opb       (ext_opb),
    .s_cmd_opr       (ext_opr),
    .s_cmd_opext     (ext_opext),
    .s_cmd_len       (ext_len),
    .s_cmd_bits      (ext_bits),
    .m_done          (ext_done),
    .m_error         (ext_error),
    .m_vec_req_valid (ext_vreq_valid),
    .m_vec_req_ready (ext_vreq_ready),
    .m_vec_we        (ext_vwe),
    .m_vec_addr      (ext_vaddr),
    .m_vec_be        (ext_vbe),
    .m_vec_wdata     (ext_vwdata),
    .m_vec_rsp_valid (ext_vrsp_valid),
    .m_vec_rsp_ready (ext_vrsp_ready),
    .m_vec_rsp_rdata (ext_vrsp_rdata)
);



assign wadd_sel_big    = sel_big;
assign basic_wadd_mode = wadd_sel_big ? big_wadd_mode :
                         sel_minv_eff ? minv_wadd_mode : mmul_wadd_mode;
assign basic_wadd_a    = wadd_sel_big ? big_wadd_a :
                         sel_minv_eff ? minv_wadd_a : mmul_wadd_a;
assign basic_wadd_b    = wadd_sel_big ? big_wadd_b :
                         sel_minv_eff ? minv_wadd_b : mmul_wadd_b;
assign basic_wadd_cin  = wadd_sel_big ? big_wadd_cin :
                         sel_minv_eff ? minv_wadd_cin : mmul_wadd_cin;
assign big_wadd_res    = basic_wadd_res;
assign big_wadd_cout   = basic_wadd_cout;
assign mmul_wadd_res   = basic_wadd_res;
assign mmul_wadd_cout  = basic_wadd_cout;
assign minv_wadd_res   = basic_wadd_res;
assign minv_wadd_cout  = basic_wadd_cout;

assign basic_wcmp_state_in = sel_minv_eff ? minv_wcmp_state_in : big_wcmp_state_in;
assign basic_wcmp_a        = sel_minv_eff ? minv_wcmp_a        : big_wcmp_a;
assign basic_wcmp_b        = sel_minv_eff ? minv_wcmp_b        : big_wcmp_b;
assign big_wcmp_state_out  = basic_wcmp_state_out;
assign minv_wcmp_state_out = basic_wcmp_state_out;

assign basic_wsh_in  = sel_minv_eff ? minv_wsh_in  : big_wsh_in;
assign basic_wsh_amt = sel_minv_eff ? minv_wsh_amt : big_wsh_amt;
assign basic_wsh_dir = sel_minv_eff ? minv_wsh_dir : big_wsh_dir;
assign big_wsh_out   = basic_wsh_out;
assign minv_wsh_out  = basic_wsh_out;

assign basic_wmac_a = sel_mmul_eff ? mmul_wmac_a :
                      sel_hen      ? hen_wmac_a  :
                      sel_poly     ? poly_wmac_a : 96'd0;
assign basic_wmac_b = sel_mmul_eff ? mmul_wmac_b :
                      sel_hen      ? hen_wmac_b  :
                      sel_poly     ? poly_wmac_b : 96'd0;
assign basic_wmac_c = sel_mmul_eff ? mmul_wmac_c :
                      sel_hen      ? hen_wmac_c  :
                      sel_poly     ? poly_wmac_c : 96'd0;
assign basic_wmac_d = sel_mmul_eff ? mmul_wmac_d :
                      sel_hen      ? hen_wmac_d  :
                      sel_poly     ? poly_wmac_d : 96'd0;
assign basic_wmac_e = sel_mmul_eff ? mmul_wmac_e :
                      sel_hen      ? hen_wmac_e  :
                      sel_poly     ? poly_wmac_e : 96'd0;
assign mmul_wmac_sum = basic_wmac_sum;
assign hen_wmac_sum  = basic_wmac_sum;
assign poly_wmac_sum = basic_wmac_sum;

pka_bignum_basic_unit u_bignum_basic (
    .wcmp_state_in  (basic_wcmp_state_in),
    .wcmp_a         (basic_wcmp_a),
    .wcmp_b         (basic_wcmp_b),
    .wcmp_state_out (basic_wcmp_state_out),
    .wsh_in         (basic_wsh_in),
    .wsh_amt        (basic_wsh_amt),
    .wsh_dir        (basic_wsh_dir),
    .wsh_out        (basic_wsh_out),
    .wadd_mode      (basic_wadd_mode),
    .wadd_a         (basic_wadd_a),
    .wadd_b         (basic_wadd_b),
    .wadd_cin       (basic_wadd_cin),
    .wadd_res       (basic_wadd_res),
    .wadd_cout      (basic_wadd_cout),
    .wmac_a         (basic_wmac_a),
    .wmac_b         (basic_wmac_b),
    .wmac_c         (basic_wmac_c),
    .wmac_d         (basic_wmac_d),
    .wmac_e         (basic_wmac_e),
    .wmac_sum       (basic_wmac_sum)
);

pka_bigop_ctrl #(
    .ACC_AW      (ACC_AW),
    .VEC_LANES   (VEC_LANES),
    .BIGOP_WORDS (ACC_MAX_WORDS),
    .SHIFT_LSB_W (SHIFT_LSB_W)
) u_bigop (
    .clk             (clk),
    .rst_n           (rst_n),
    .s_cmd_valid     (big_valid),
    .s_cmd_op        (big_op),
    .s_cmd_opa       (big_opa),
    .s_cmd_opb       (big_opb),
    .s_cmd_opr       (big_opr),
    .s_cmd_opext     (big_opext),
    .s_cmd_param     (big_param),
    .s_cmd_len       (big_len),
    .m_done          (big_done),
    .m_error         (big_error),
    .m_vec_req_valid (big_vreq_valid),
    .m_vec_req_ready (big_vreq_ready),
    .m_vec_we        (big_vwe),
    .m_vec_addr      (big_vaddr),
    .m_vec_be        (big_vbe),
    .m_vec_wdata     (big_vwdata),
    .m_vec_rsp_valid (big_vrsp_valid),
    .m_vec_rsp_ready (big_vrsp_ready),
    .m_vec_rsp_rdata (big_vrsp_rdata),
    .wcmp_state_in   (big_wcmp_state_in),
    .wcmp_a          (big_wcmp_a),
    .wcmp_b          (big_wcmp_b),
    .wcmp_state_out  (big_wcmp_state_out),
    .wsh_in          (big_wsh_in),
    .wsh_amt         (big_wsh_amt),
    .wsh_dir         (big_wsh_dir),
    .wsh_out         (big_wsh_out),
    .wadd_mode       (big_wadd_mode),
    .wadd_a          (big_wadd_a),
    .wadd_b          (big_wadd_b),
    .wadd_cin        (big_wadd_cin),
    .wadd_res        (big_wadd_res),
    .wadd_cout       (big_wadd_cout)
);

endmodule
