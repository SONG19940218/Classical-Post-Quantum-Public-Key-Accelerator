//==============================================================================
// Copyright K.K.
//
// Module      : pka_scalar_arb
// Description : Command router for the scalar arithmetic accelerator cluster.
//
//               Routes scalar opcodes 40..52 to ECC with full 6-bit opcode.
//==============================================================================

module pka_scalar_arb #(
    parameter ACC_AW = 16
) (
    input  wire                   clk,
    input  wire                   rst_n,

    // host side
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

    // to MMUL
    output wire                   mmul_valid,
    output wire [3:0]             mmul_op,
    output wire [ACC_AW-1:0]      mmul_opa,
    output wire [ACC_AW-1:0]      mmul_opb,
    output wire [ACC_AW-1:0]      mmul_opm,
    output wire [ACC_AW-1:0]      mmul_opr,
    output wire [11:0]            mmul_len,
    output wire [13:0]            mmul_bits,
    input  wire                   mmul_done,
    input  wire [1:0]             mmul_error,
    input  wire                   mmul_mem_req,
    input  wire [ACC_AW-1:0]      mmul_mem_addr,
    input  wire [31:0]            mmul_mem_wdata,
    input  wire [3:0]             mmul_mem_be,
    input  wire                   mmul_mem_wen,

    // to MODINV
    output wire                   hen_valid,
    output wire                   minv_valid,
    output wire [ACC_AW-1:0]      minv_opa,
    output wire [ACC_AW-1:0]      minv_opb,
    output wire [ACC_AW-1:0]      minv_opr,
    output wire [8:0]             minv_wlen,
    input  wire                   minv_done,
    input  wire [1:0]             minv_error,
    input  wire                   minv_mem_req,
    input  wire [ACC_AW-1:0]      minv_mem_addr,
    input  wire [31:0]            minv_mem_wdata,
    input  wire [3:0]             minv_mem_be,
    input  wire                   minv_mem_wen,

    // to MULLO
    input  wire                   mulo_done,
    input  wire [1:0]             mulo_error,
    input  wire                   mulo_mem_req,
    input  wire [ACC_AW-1:0]      mulo_mem_addr,
    input  wire [31:0]            mulo_mem_wdata,
    input  wire [3:0]             mulo_mem_be,
    input  wire                   mulo_mem_wen,

    // to POLY
    output wire                   poly_valid,
    output wire [3:0]             poly_op,
    output wire [ACC_AW-1:0]      poly_opa,
    output wire [ACC_AW-1:0]      poly_opb,
    output wire [ACC_AW-1:0]      poly_opr,
    output wire [11:0]            poly_len,
    input  wire                   poly_done,
    input  wire [1:0]             poly_error,
    input  wire                   poly_mem_req,
    input  wire [ACC_AW-1:0]      poly_mem_addr,
    input  wire [31:0]            poly_mem_wdata,
    input  wire [3:0]             poly_mem_be,
    input  wire                   poly_mem_wen,

    // to MEM
    output wire                   mem_valid,
    output wire [3:0]             mem_op,
    output wire [ACC_AW-1:0]      mem_opa,
    output wire [ACC_AW-1:0]      mem_opb,
    output wire [11:0]            mem_len,
    input  wire                   mem_done,
    input  wire [1:0]             mem_error,
    input  wire                   mem_mem_req,
    input  wire [ACC_AW-1:0]      mem_mem_addr,
    input  wire [31:0]            mem_mem_wdata,
    input  wire [3:0]             mem_mem_be,
    input  wire                   mem_mem_wen,

    // to ECC
    output wire                   ecc_valid,
    output wire [5:0]             ecc_op,
    output wire [ACC_AW-1:0]      ecc_opa,
    output wire [8:0]             ecc_wlen,
    input  wire                   ecc_done,
    input  wire [1:0]             ecc_error,

    // to PQC extension controller
    output wire                   ext_valid,
    output wire [5:0]             ext_op,
    output wire [ACC_AW-1:0]      ext_opa,
    output wire [ACC_AW-1:0]      ext_opb,
    output wire [ACC_AW-1:0]      ext_opr,
    output wire [ACC_AW-1:0]      ext_opext,
    output wire [11:0]            ext_len,
    output wire [13:0]            ext_bits,
    input  wire                   ext_done,
    input  wire [1:0]             ext_error,

    // to big-number basic operation controller
    output wire                   big_valid,
    output wire [5:0]             big_op,
    output wire [ACC_AW-1:0]      big_opa,
    output wire [ACC_AW-1:0]      big_opb,
    output wire [ACC_AW-1:0]      big_opr,
    output wire [ACC_AW-1:0]      big_opext,
    output wire [7:0]             big_param,
    output wire [11:0]            big_len,
    input  wire                   big_done,
    input  wire [1:0]             big_error,

    // active engine selection for the shared vector memory channel
    output wire [2:0]             vec_owner,
    output wire                   vec_busy,

    // unified memory port
    output wire                   m_mem_req,
    output wire [ACC_AW-1:0]      m_mem_addr,
    output wire [31:0]            m_mem_wdata,
    output wire [3:0]             m_mem_be,
    output wire                   m_mem_wen,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire                   m_mem_gnt,
    /* verilator lint_on UNUSEDSIGNAL */
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [31:0]            m_mem_rdata
    /* verilator lint_on UNUSEDSIGNAL */
);

    wire sel_mmul;
    wire sel_minv;
    wire sel_poly;
    wire sel_mem;
    wire sel_mulo;
    wire sel_ecc;
    wire sel_ext;
    wire sel_big;
    wire       any_done;
    wire [1:0] err_vec;
    wire      rst_n_s;

    reg  [2:0]  sel_r;
    reg  [2:0]  owner_r;
    reg         busy_r;
    reg         pend_r;
    reg  [1:0]  err_r;
    reg [2:0] rst_sync_r;

assign sel_mmul = (sel_r == 3'd0);
assign sel_minv = (sel_r == 3'd1);
assign sel_poly = (sel_r == 3'd2);
assign sel_mem  = (sel_r == 3'd3);
assign sel_mulo = (sel_r == 3'd4);
assign sel_ecc  = (sel_r == 3'd5);
assign sel_ext  = (sel_r == 3'd6);
assign sel_big  = (sel_r == 3'd7);
assign any_done  = (sel_mmul && mmul_done) || (sel_minv && minv_done) ||
                   (sel_poly && poly_done) || (sel_mem  && mem_done) ||
                   (sel_mulo && mulo_done) || (sel_ecc  && ecc_done) ||
                   (sel_ext && ext_done) || (sel_big && big_done);
assign err_vec   = sel_mmul ? mmul_error : sel_minv ? minv_error :
                   sel_poly ? poly_error : sel_mulo ? mulo_error :
                   sel_ecc ? ecc_error : sel_ext ? ext_error :
                   sel_big ? big_error : mem_error;

assign mmul_valid  = s_cmd_valid && !busy_r && ((s_cmd_op < 6'd8) || (s_cmd_op == 6'd10));
assign minv_valid  = s_cmd_valid && !busy_r && (s_cmd_op == 6'd8);
assign hen_valid   = s_cmd_valid && !busy_r && (s_cmd_op == 6'd9);
assign poly_valid  = s_cmd_valid && !busy_r && (s_cmd_op >= 6'd16) && (s_cmd_op < 6'd32);
assign mem_valid   = s_cmd_valid && !busy_r && (s_cmd_op >= 6'd32) && (s_cmd_op <= 6'd34);

assign mmul_op     = s_cmd_op[3:0];
assign mmul_opa    = s_cmd_opa;
assign mmul_opb    = s_cmd_opb;
assign mmul_opm    = s_cmd_opext;
assign mmul_opr    = s_cmd_opr;
assign mmul_len    = s_cmd_len;
assign mmul_bits   = s_cmd_bits;

assign minv_opa    = s_cmd_opa;
assign minv_opb    = s_cmd_opb;
assign minv_opr    = s_cmd_opr;
assign minv_wlen   = s_cmd_wlen;


assign poly_op     = s_cmd_op[3:0];
assign poly_opa    = s_cmd_opa;
assign poly_opb    = s_cmd_opb;
assign poly_opr    = s_cmd_opr;
assign poly_len    = s_cmd_len;

assign ecc_valid   = s_cmd_valid && !busy_r &&
                     (s_cmd_op >= 6'd40) && (s_cmd_op <= 6'd57);
assign ecc_op      = s_cmd_op;
assign ecc_opa     = s_cmd_opa;
assign ecc_wlen    = s_cmd_wlen;
assign ext_valid   = s_cmd_valid && !busy_r &&
                     (s_cmd_op >= 6'd58);
assign ext_op      = s_cmd_op;
assign ext_opa     = s_cmd_opa;
assign ext_opb     = s_cmd_opb;
assign ext_opr     = s_cmd_opr;
assign ext_opext   = s_cmd_opext;
assign ext_len     = s_cmd_len;
assign ext_bits    = s_cmd_bits;
assign big_valid   = s_cmd_valid && !busy_r &&
                     (s_cmd_op >= 6'd11) && (s_cmd_op <= 6'd15);
assign big_op      = s_cmd_op;
assign big_opa     = s_cmd_opa;
assign big_opb     = s_cmd_opb;
assign big_opr     = s_cmd_opr;
assign big_opext   = s_cmd_opext;
assign big_param   = s_cmd_param;
assign big_len     = s_cmd_len;
assign vec_owner  = owner_r;
assign vec_busy   = busy_r;

assign mem_op      = s_cmd_op[3:0];
assign mem_opa     = s_cmd_opa;
assign mem_opb     = s_cmd_opb;
assign mem_len     = s_cmd_len;

assign m_mem_req   = sel_mmul ? mmul_mem_req : sel_minv ? minv_mem_req :
                     sel_poly ? poly_mem_req : sel_mem  ? mem_mem_req  :
                     sel_mulo ? mulo_mem_req  : 1'b0;
assign m_mem_addr  = sel_mmul ? mmul_mem_addr : sel_minv ? minv_mem_addr :
                     sel_poly ? poly_mem_addr : sel_mem  ? mem_mem_addr  :
                     sel_mulo ? mulo_mem_addr : {ACC_AW{1'b0}};
assign m_mem_wdata = sel_mmul ? mmul_mem_wdata : sel_minv ? minv_mem_wdata :
                     sel_poly ? poly_mem_wdata : sel_mem  ? mem_mem_wdata  :
                     sel_mulo ? mulo_mem_wdata : 32'd0;
assign m_mem_be    = sel_mmul ? mmul_mem_be : sel_minv ? minv_mem_be :
                     sel_poly ? poly_mem_be : sel_mem  ? mem_mem_be  :
                     sel_mulo ? mulo_mem_be  : 4'h0;
assign m_mem_wen   = sel_mmul ? mmul_mem_wen : sel_minv ? minv_mem_wen :
                     sel_poly ? poly_mem_wen : sel_mem  ? mem_mem_wen  :
                     sel_mulo ? mulo_mem_wen  : 1'b0;

assign m_done  = pend_r;
assign m_error = err_r;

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
        sel_r  <= 3'd0;
        owner_r <= 3'd0;
        busy_r <= 1'b0;
        pend_r <= 1'b0;
        err_r  <= 2'd0;
    end else begin
        pend_r <= 1'b0;
        if (!busy_r) begin
            if (s_cmd_valid) begin
                busy_r <= 1'b1;
                sel_r  <= (s_cmd_op < 6'd8)  ? 3'd0 :
                          (s_cmd_op < 6'd10) ? 3'd1 :
                          (s_cmd_op == 6'd10)? 3'd4 :
                          ((s_cmd_op >= 6'd11) && (s_cmd_op <= 6'd15)) ? 3'd7 :
                          ((s_cmd_op >= 6'd40) && (s_cmd_op <= 6'd57)) ? 3'd5 :
                          ((s_cmd_op >= 6'd58)) ? 3'd6 :
                          (s_cmd_op < 6'd32) ? 3'd2 : 3'd3;
                owner_r <= (s_cmd_op < 6'd8)  ? 3'd2 :
                           (s_cmd_op == 6'd8) ? 3'd3 :
                           (s_cmd_op == 6'd9) ? 3'd4 :
                           (s_cmd_op == 6'd10)? 3'd2 :
                           ((s_cmd_op >= 6'd11) && (s_cmd_op <= 6'd15)) ? 3'd7 :
                           ((s_cmd_op >= 6'd40) && (s_cmd_op <= 6'd57)) ? 3'd5 :
                           ((s_cmd_op >= 6'd58)) ? 3'd6 :
                           (s_cmd_op < 6'd32) ? 3'd1 : 3'd0;
            end
        end else if (any_done) begin
            busy_r <= 1'b0;
            pend_r <= 1'b1;
            err_r  <= err_vec;
        end
    end
end

endmodule
