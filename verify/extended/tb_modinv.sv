//==============================================================================
// Copyright K.K.
// Module : tb_modinv
// Description : Standalone verification of pka_mod_inv (odd/even moduli,
//               1..257 words, invalid-input handling).
//==============================================================================
`timescale 1ns/1ps
module tb_modinv;
  localparam MODINV_WORDS = 257;
  localparam ACC_AW = 16;
  localparam VEC_LANES = 4;
  reg clk = 1'b0;
  always #5 clk = ~clk;
  reg rst_n = 1'b0;
  reg s_cmd_valid = 1'b0;
  reg [ACC_AW-1:0] s_cmd_opa = 0, s_cmd_opb = 0, s_cmd_opr = 0;
  reg [8:0] s_cmd_wlen = 0;
  wire m_done; wire [1:0] m_error;
  wire [VEC_LANES-1:0] vec_req_valid, vec_req_ready, vec_we;
  wire [VEC_LANES*ACC_AW-1:0] vec_addr;
  wire [VEC_LANES*4-1:0] vec_be;
  wire [VEC_LANES*32-1:0] vec_wdata;
  wire [VEC_LANES-1:0] vec_rsp_valid, vec_rsp_ready;
  wire [VEC_LANES*32-1:0] vec_rsp_rdata;
  wire wadd_mode; wire [31:0] wadd_a, wadd_b; wire wadd_cin, wadd_cout;
  wire [31:0] wadd_res;
  wire [1:0] wcmp_state_in, wcmp_state_out;
  wire [31:0] wcmp_a, wcmp_b;
  wire [63:0] wsh_in; wire [4:0] wsh_amt; wire wsh_dir; wire [31:0] wsh_out;
  pka_bignum_basic_unit u_basic (
    .wcmp_state_in(wcmp_state_in), .wcmp_a(wcmp_a), .wcmp_b(wcmp_b),
    .wcmp_state_out(wcmp_state_out), .wsh_in(wsh_in), .wsh_amt(wsh_amt),
    .wsh_dir(wsh_dir), .wsh_out(wsh_out), .wadd_mode(wadd_mode),
    .wadd_a(wadd_a), .wadd_b(wadd_b), .wadd_cin(wadd_cin),
    .wadd_res(wadd_res), .wadd_cout(wadd_cout));
  pka_mod_inv #(.ACC_AW(ACC_AW), .MODINV_WORDS(MODINV_WORDS), .VEC_LANES(VEC_LANES)) dut (
    .clk(clk), .rst_n(rst_n),
    .s_cmd_valid(s_cmd_valid), .s_cmd_opa(s_cmd_opa), .s_cmd_opb(s_cmd_opb),
    .s_cmd_opr(s_cmd_opr), .s_cmd_wlen(s_cmd_wlen),
    .m_done(m_done), .m_error(m_error),
    .m_vec_req_valid(vec_req_valid), .m_vec_req_ready(vec_req_ready),
    .m_vec_we(vec_we), .m_vec_addr(vec_addr), .m_vec_be(vec_be),
    .m_vec_wdata(vec_wdata), .m_vec_rsp_valid(vec_rsp_valid),
    .m_vec_rsp_ready(vec_rsp_ready), .m_vec_rsp_rdata(vec_rsp_rdata),
    .wadd_mode(wadd_mode), .wadd_a(wadd_a), .wadd_b(wadd_b),
    .wadd_cin(wadd_cin), .wadd_res(wadd_res), .wadd_cout(wadd_cout),
    .wcmp_state_in(wcmp_state_in), .wcmp_a(wcmp_a), .wcmp_b(wcmp_b),
    .wcmp_state_out(wcmp_state_out), .wsh_in(wsh_in), .wsh_amt(wsh_amt),
    .wsh_dir(wsh_dir), .wsh_out(wsh_out));
  reg [31:0] mem [0:4095];
  reg rsp_v_r;
  reg [31:0] rsp_d_r;
  assign vec_req_ready = ~rsp_v_r;
  assign vec_rsp_valid = {3'b000, rsp_v_r};
  assign vec_rsp_rdata = {96'h0, rsp_d_r};
  always @(posedge clk) begin
    if (rst_n) begin
      rsp_v_r <= 1'b0;
      if (vec_req_valid[0] && vec_req_ready[0]) begin
        if (vec_we[0]) begin
          mem[vec_addr[11:0]] <= vec_wdata[31:0];
        end else begin
          rsp_v_r <= 1'b1;
          rsp_d_r <= mem[vec_addr[11:0]];
        end
      end
    end
  end
  reg [31:0] vmem [0:615];
  integer i, j, k;
  integer errors = 0;
  task run_case;
    input integer wlen;
    input integer off;
    input integer a_base;
    input integer m_base;
    input integer r_base;
    input integer exp_err;
    reg [31:0] w;
    integer t;
    begin
      for (i = 0; i < wlen; i = i + 1) begin
        mem[a_base + i] = vmem[off + i];
        mem[m_base + i] = vmem[off + wlen + i];
      end
      for (i = 0; i < 300; i = i + 1) mem[r_base + i] = 32'hdeadbeef;
      @(negedge clk);
      s_cmd_valid = 1'b1;
      s_cmd_opa = a_base;
      s_cmd_opb = m_base;
      s_cmd_opr = r_base;
      s_cmd_wlen = wlen;
      @(negedge clk);
      s_cmd_valid = 1'b0;
      t = 0;
      while (!m_done && t < 400000) begin
        @(posedge clk); #1; t = t + 1;
      end
      if (m_error !== exp_err[1:0]) begin
        $display("FAIL case wlen=%0d error=%0d exp=%0d cycles=%0d", wlen, m_error, exp_err, t);
        errors = errors + 1;
      end else if (exp_err == 0) begin
        for (i = 0; i < wlen; i = i + 1) begin
          // expected word is supplied by caller via exp array
        end
      end else begin
        $display("PASS error case wlen=%0d err=%0d cycles=%0d", wlen, m_error, t);
      end
      for (i = 0; i < 20; i = i + 1) @(posedge clk);
    end
  endtask
  reg [31:0] expv [0:MODINV_WORDS-1];
  task check_words;
    input integer wlen;
    input integer r_base;
    input integer exp_off;
    integer cc;
    begin
      for (cc = 0; cc < wlen; cc = cc + 1) begin
        if (mem[r_base + cc] !== expv[cc]) begin
          $display("WORD FAIL idx=%0d got=%08x exp=%08x", cc, mem[r_base+cc], expv[cc]);
          errors = errors + 1;
          cc = wlen;
        end
      end
      if (errors == 0) $display("PASS words wlen=%0d", wlen);
    end
  endtask
  initial begin
    rsp_v_r = 0; rsp_d_r = 0;
    $readmemh("verify/extended/modinv_vectors.hex", vmem);
    repeat (5) @(posedge clk);
    rst_n = 1'b1;
    repeat (5) @(posedge clk);
    // case 0: wlen=8 err=0
    for (i = 0; i < 8; i = i + 1) begin
      mem[0+i] = vmem[0+i];
      mem[1024+i] = vmem[8+i];
    end
    expv[0] = 32'h22b7aeee;
    expv[1] = 32'hd9e7aa0e;
    expv[2] = 32'h1b103f51;
    expv[3] = 32'hf95b3346;
    expv[4] = 32'hb149b7d0;
    expv[5] = 32'haa1d9e5d;
    expv[6] = 32'h8ac675eb;
    expv[7] = 32'h38426992;
    @(negedge clk); s_cmd_valid = 1'b1; s_cmd_opa = 0; s_cmd_opb = 1024; s_cmd_opr = 2048; s_cmd_wlen = 8;
    @(negedge clk); s_cmd_valid = 1'b0;
    t_wait = 0;
    while (!m_done && t_wait < 600000) begin @(posedge clk); #1; t_wait = t_wait + 1; end
    if (m_error !== 2'd0) begin $display("FAIL case 0 err=%0d exp=0 wlen=8 st=%0d a0=%h m0=%h iter=%0d fixc=%0d sign=%b ld=%0d", m_error, dut.st, dut.a_w0_r, dut.m_w0_r, dut.iter_cnt_r, dut.fix_cnt_r, dut.fix_neg_r, dut.ld_r); errors = errors + 1; end
    else if (0 == 0) begin
      check_words(8, 2048, 0);
      $display("DONE case 0 wlen=8 cycles=%0d", t_wait);
    end else $display("PASS error case 0 err=%0d cycles=%0d", m_error, t_wait);
    repeat (20) @(posedge clk);
    // case 1: wlen=8 err=0
    for (i = 0; i < 8; i = i + 1) begin
      mem[0+i] = vmem[16+i];
      mem[1024+i] = vmem[24+i];
    end
    expv[0] = 32'hd5f1f0c9;
    expv[1] = 32'h304fa9ac;
    expv[2] = 32'h68b52f46;
    expv[3] = 32'h53fcf55c;
    expv[4] = 32'h0d9d8fc3;
    expv[5] = 32'h67eb9225;
    expv[6] = 32'h4092af56;
    expv[7] = 32'h000001cc;
    @(negedge clk); s_cmd_valid = 1'b1; s_cmd_opa = 0; s_cmd_opb = 1024; s_cmd_opr = 2048; s_cmd_wlen = 8;
    @(negedge clk); s_cmd_valid = 1'b0;
    t_wait = 0;
    while (!m_done && t_wait < 600000) begin @(posedge clk); #1; t_wait = t_wait + 1; end
    if (m_error !== 2'd0) begin $display("FAIL case 1 err=%0d exp=0 wlen=8 st=%0d a0=%h m0=%h iter=%0d fixc=%0d ld=%0d", m_error, dut.st, dut.a_w0_r, dut.m_w0_r, dut.iter_cnt_r, dut.fix_cnt_r, dut.ld_r); errors = errors + 1; end
    else if (0 == 0) begin
      check_words(8, 2048, 0);
      $display("DONE case 1 wlen=8 cycles=%0d", t_wait);
    end else $display("PASS error case 1 err=%0d cycles=%0d", m_error, t_wait);
    repeat (20) @(posedge clk);
    // case 2: wlen=17 err=0
    for (i = 0; i < 17; i = i + 1) begin
      mem[0+i] = vmem[32+i];
      mem[1024+i] = vmem[49+i];
    end
    expv[0] = 32'h5fcf6f59;
    expv[1] = 32'h51d6cef4;
    expv[2] = 32'h7c75c1d2;
    expv[3] = 32'ha1d86c80;
    expv[4] = 32'hef6dd0be;
    expv[5] = 32'h277e7ad9;
    expv[6] = 32'h3e83e92a;
    expv[7] = 32'h33d71c3a;
    expv[8] = 32'h1cc9771f;
    expv[9] = 32'h4ea72997;
    expv[10] = 32'h3d8963c3;
    expv[11] = 32'h1f237450;
    expv[12] = 32'h4efb7c5d;
    expv[13] = 32'h6b9c9f37;
    expv[14] = 32'h60366905;
    expv[15] = 32'h0e4eb71a;
    expv[16] = 32'h0000004b;
    @(negedge clk); s_cmd_valid = 1'b1; s_cmd_opa = 0; s_cmd_opb = 1024; s_cmd_opr = 2048; s_cmd_wlen = 17;
    @(negedge clk); s_cmd_valid = 1'b0;
    t_wait = 0;
    while (!m_done && t_wait < 600000) begin @(posedge clk); #1; t_wait = t_wait + 1; end
    if (m_error !== 2'd0) begin $display("FAIL case 2 err=%0d exp=0 wlen=17", m_error); errors = errors + 1; end
    else if (0 == 0) begin
      check_words(17, 2048, 0);
      $display("DONE case 2 wlen=17 cycles=%0d", t_wait);
    end else $display("PASS error case 2 err=%0d cycles=%0d", m_error, t_wait);
    repeat (20) @(posedge clk);
    // case 3: wlen=257 err=0
    for (i = 0; i < 257; i = i + 1) begin
      mem[0+i] = vmem[66+i];
      mem[1024+i] = vmem[323+i];
    end
    expv[0] = 32'h82e938fd;
    expv[1] = 32'h8f597514;
    expv[2] = 32'h8b2673e1;
    expv[3] = 32'h09f67b37;
    expv[4] = 32'hd8f56d5c;
    expv[5] = 32'hca417e8d;
    expv[6] = 32'hfd5339e4;
    expv[7] = 32'hb161c895;
    expv[8] = 32'h86a75d78;
    expv[9] = 32'hd8e37090;
    expv[10] = 32'hd39bcee5;
    expv[11] = 32'h8d14e54c;
    expv[12] = 32'h784b9d15;
    expv[13] = 32'he000c24c;
    expv[14] = 32'h115e3325;
    expv[15] = 32'h35eb1d75;
    expv[16] = 32'h390f6212;
    expv[17] = 32'h9c5319c0;
    expv[18] = 32'h48d12e2f;
    expv[19] = 32'h0b3c0f9f;
    expv[20] = 32'hd6ddc149;
    expv[21] = 32'h0019f7af;
    expv[22] = 32'he589ca97;
    expv[23] = 32'h01bdc668;
    expv[24] = 32'h0cbdd582;
    expv[25] = 32'h7b350012;
    expv[26] = 32'hdf9c945f;
    expv[27] = 32'hdea31572;
    expv[28] = 32'h8feb017d;
    expv[29] = 32'h395a62ca;
    expv[30] = 32'hceadc769;
    expv[31] = 32'h81bb5f22;
    expv[32] = 32'h1fccd877;
    expv[33] = 32'he129a8ed;
    expv[34] = 32'h3c66bec5;
    expv[35] = 32'haea650b9;
    expv[36] = 32'h4b3f8741;
    expv[37] = 32'hf235bd80;
    expv[38] = 32'h0ab95543;
    expv[39] = 32'h3f84e9e4;
    expv[40] = 32'h6d904a9e;
    expv[41] = 32'h67b3c675;
    expv[42] = 32'h5e2b2cb7;
    expv[43] = 32'h58e697fe;
    expv[44] = 32'hf63989fe;
    expv[45] = 32'hd8245ce7;
    expv[46] = 32'h033f6d12;
    expv[47] = 32'hcef103f9;
    expv[48] = 32'hb6602a6c;
    expv[49] = 32'hca5c6e7c;
    expv[50] = 32'hb6d741f5;
    expv[51] = 32'haa0ac9c2;
    expv[52] = 32'he587eab4;
    expv[53] = 32'h8a647107;
    expv[54] = 32'ha451a210;
    expv[55] = 32'hddcf437b;
    expv[56] = 32'hf8968a21;
    expv[57] = 32'hdf122daf;
    expv[58] = 32'h624a757e;
    expv[59] = 32'h5a4af677;
    expv[60] = 32'hfbd489ef;
    expv[61] = 32'h93c8ce14;
    expv[62] = 32'hc0e81e08;
    expv[63] = 32'h50659944;
    expv[64] = 32'h3c16c04e;
    expv[65] = 32'h7e69d384;
    expv[66] = 32'h924db210;
    expv[67] = 32'hf96a65b0;
    expv[68] = 32'he1039285;
    expv[69] = 32'h88f615c3;
    expv[70] = 32'h92fe28ce;
    expv[71] = 32'hebfb98d3;
    expv[72] = 32'hc443fa16;
    expv[73] = 32'hcf2a0590;
    expv[74] = 32'hdd5bc253;
    expv[75] = 32'h165131d0;
    expv[76] = 32'ha815aad2;
    expv[77] = 32'h344dd964;
    expv[78] = 32'h1753d443;
    expv[79] = 32'hc5cfb88e;
    expv[80] = 32'haa2218db;
    expv[81] = 32'h470b31e2;
    expv[82] = 32'hb7e4e7ee;
    expv[83] = 32'hf4f2b651;
    expv[84] = 32'hd2ba3542;
    expv[85] = 32'h01530a1f;
    expv[86] = 32'hc2c39568;
    expv[87] = 32'h9c26c421;
    expv[88] = 32'h95b92c8b;
    expv[89] = 32'h76a39489;
    expv[90] = 32'he4584941;
    expv[91] = 32'head76664;
    expv[92] = 32'h435a7ffe;
    expv[93] = 32'h1ccfc8d3;
    expv[94] = 32'hf07020d7;
    expv[95] = 32'h973506ac;
    expv[96] = 32'h51f6a8be;
    expv[97] = 32'h29c88d98;
    expv[98] = 32'h25ae783c;
    expv[99] = 32'haf495ec4;
    expv[100] = 32'h8f6af041;
    expv[101] = 32'h0ab62f73;
    expv[102] = 32'hf9a1e0a4;
    expv[103] = 32'h2a2917cf;
    expv[104] = 32'h6a629f5e;
    expv[105] = 32'h09c4137d;
    expv[106] = 32'h9c9d0b54;
    expv[107] = 32'h16b2f841;
    expv[108] = 32'h7cc2137e;
    expv[109] = 32'hd39f3b1a;
    expv[110] = 32'h3a176bd7;
    expv[111] = 32'ha6d1d4fb;
    expv[112] = 32'h383f34d9;
    expv[113] = 32'h9a222849;
    expv[114] = 32'h7e6b872c;
    expv[115] = 32'hd12148b6;
    expv[116] = 32'hce39c7f5;
    expv[117] = 32'hcfb4fd43;
    expv[118] = 32'h9b6c4bbf;
    expv[119] = 32'h82daab80;
    expv[120] = 32'h05e2421a;
    expv[121] = 32'hcda33c6c;
    expv[122] = 32'hbd6fe43b;
    expv[123] = 32'h344f536e;
    expv[124] = 32'h56190680;
    expv[125] = 32'h5ab68a81;
    expv[126] = 32'hb9288160;
    expv[127] = 32'hb202132c;
    expv[128] = 32'h5a527752;
    expv[129] = 32'h16955a86;
    expv[130] = 32'h1c3dbcd2;
    expv[131] = 32'h0d77cd40;
    expv[132] = 32'ha4cc1352;
    expv[133] = 32'h0d63530e;
    expv[134] = 32'h621a521d;
    expv[135] = 32'hb6ebfa77;
    expv[136] = 32'h48c61dd0;
    expv[137] = 32'h37d28bf6;
    expv[138] = 32'h9a67af6e;
    expv[139] = 32'h956bbf3a;
    expv[140] = 32'h66fbb50a;
    expv[141] = 32'h1390a711;
    expv[142] = 32'h37083b4d;
    expv[143] = 32'h6f5ebf66;
    expv[144] = 32'h8582f4dc;
    expv[145] = 32'h358d11f7;
    expv[146] = 32'h898dc7f1;
    expv[147] = 32'h164cdd47;
    expv[148] = 32'h7e101f7e;
    expv[149] = 32'h5bc18a73;
    expv[150] = 32'h7abd652a;
    expv[151] = 32'hc6fb2ae5;
    expv[152] = 32'h683adc67;
    expv[153] = 32'h410c7e7c;
    expv[154] = 32'he339574a;
    expv[155] = 32'hba4a9463;
    expv[156] = 32'h213c0da9;
    expv[157] = 32'h237289b1;
    expv[158] = 32'hf10d520e;
    expv[159] = 32'h6f3bf9f1;
    expv[160] = 32'h3313c8b7;
    expv[161] = 32'h62efb907;
    expv[162] = 32'h3a41347c;
    expv[163] = 32'h59382c7f;
    expv[164] = 32'hb2aa0b1c;
    expv[165] = 32'h64b2fbe9;
    expv[166] = 32'hedaa67aa;
    expv[167] = 32'h205b6566;
    expv[168] = 32'ha642794f;
    expv[169] = 32'h467ce3d3;
    expv[170] = 32'h52a8136b;
    expv[171] = 32'h2c5c21c8;
    expv[172] = 32'h7a0ffc0f;
    expv[173] = 32'haa5836dc;
    expv[174] = 32'h1a7a9439;
    expv[175] = 32'h80d40355;
    expv[176] = 32'h1e7a17b8;
    expv[177] = 32'h9e8e1cdb;
    expv[178] = 32'h3ee3ad1f;
    expv[179] = 32'h8bb8a4c0;
    expv[180] = 32'h5deba2b6;
    expv[181] = 32'h3b21d065;
    expv[182] = 32'he42d916b;
    expv[183] = 32'hed7031c8;
    expv[184] = 32'h29345cb6;
    expv[185] = 32'h868fefe9;
    expv[186] = 32'hb2457322;
    expv[187] = 32'h426332dd;
    expv[188] = 32'hbcee50e4;
    expv[189] = 32'h1c4051ee;
    expv[190] = 32'h051b573f;
    expv[191] = 32'hb004592b;
    expv[192] = 32'h011b4818;
    expv[193] = 32'h5fb53b53;
    expv[194] = 32'he72baf7f;
    expv[195] = 32'h6d6d76b7;
    expv[196] = 32'h3de04918;
    expv[197] = 32'h0f5544bf;
    expv[198] = 32'h6155f885;
    expv[199] = 32'hfdfdb933;
    expv[200] = 32'hca2f204e;
    expv[201] = 32'he1d99418;
    expv[202] = 32'h869e1356;
    expv[203] = 32'ha18bde02;
    expv[204] = 32'hd1c68658;
    expv[205] = 32'h5b192440;
    expv[206] = 32'h42be9039;
    expv[207] = 32'h7a2a77f5;
    expv[208] = 32'h721c74e7;
    expv[209] = 32'h95a1c15e;
    expv[210] = 32'h3e0ef60a;
    expv[211] = 32'h68882fe1;
    expv[212] = 32'h6b4e25fb;
    expv[213] = 32'hfeb90a2d;
    expv[214] = 32'h7fde20e4;
    expv[215] = 32'h13daf36c;
    expv[216] = 32'hb7cf85f7;
    expv[217] = 32'heb47cd26;
    expv[218] = 32'h0ea892b3;
    expv[219] = 32'hd2338dc1;
    expv[220] = 32'h80abd67f;
    expv[221] = 32'h31bfa0eb;
    expv[222] = 32'h0fd419a7;
    expv[223] = 32'h3e926a66;
    expv[224] = 32'h687b74b7;
    expv[225] = 32'h4966d91a;
    expv[226] = 32'hd719f418;
    expv[227] = 32'h020d9604;
    expv[228] = 32'hee8d73cc;
    expv[229] = 32'h95ede5f3;
    expv[230] = 32'hc97c3e89;
    expv[231] = 32'hfe335878;
    expv[232] = 32'he8cdef0e;
    expv[233] = 32'h24ab1a3c;
    expv[234] = 32'h0815a344;
    expv[235] = 32'h079d2d89;
    expv[236] = 32'hcf559b29;
    expv[237] = 32'he5de8707;
    expv[238] = 32'h813cc06c;
    expv[239] = 32'h27d49550;
    expv[240] = 32'ha4a226ff;
    expv[241] = 32'h68ff025f;
    expv[242] = 32'h13b26018;
    expv[243] = 32'hb208a0e5;
    expv[244] = 32'h8c947d87;
    expv[245] = 32'h00adc385;
    expv[246] = 32'h0df58e63;
    expv[247] = 32'h425f1bfe;
    expv[248] = 32'h60e654f6;
    expv[249] = 32'h832d4a13;
    expv[250] = 32'h30cb3168;
    expv[251] = 32'h7e8274c4;
    expv[252] = 32'he2fb635e;
    expv[253] = 32'he4d25da5;
    expv[254] = 32'h4caa4ecb;
    expv[255] = 32'h16d15c76;
    expv[256] = 32'h00000093;
    @(negedge clk); s_cmd_valid = 1'b1; s_cmd_opa = 0; s_cmd_opb = 1024; s_cmd_opr = 2048; s_cmd_wlen = 257;
    @(negedge clk); s_cmd_valid = 1'b0;
    t_wait = 0;
    while (!m_done && t_wait < 30000000) begin @(posedge clk); #1; t_wait = t_wait + 1; end
    if (m_error !== 2'd0) begin $display("FAIL case 3 err=%0d exp=0 wlen=257", m_error); errors = errors + 1; end
    else if (0 == 0) begin
      check_words(257, 2048, 0);
      $display("DONE case 3 wlen=257 cycles=%0d", t_wait);
    end else $display("PASS error case 3 err=%0d cycles=%0d", m_error, t_wait);
    repeat (20) @(posedge clk);
    // case 4: wlen=8 err=2
    for (i = 0; i < 8; i = i + 1) begin
      mem[0+i] = vmem[580+i];
      mem[1024+i] = vmem[588+i];
    end
    @(negedge clk); s_cmd_valid = 1'b1; s_cmd_opa = 0; s_cmd_opb = 1024; s_cmd_opr = 2048; s_cmd_wlen = 8;
    @(negedge clk); s_cmd_valid = 1'b0;
    t_wait = 0;
    while (!m_done && t_wait < 600000) begin @(posedge clk); #1; t_wait = t_wait + 1; end
    if (m_error !== 2'd2) begin $display("FAIL case 4 err=%0d exp=2 wlen=8", m_error); errors = errors + 1; end
    else if (2 == 0) begin
      check_words(8, 2048, 0);
      $display("DONE case 4 wlen=8 cycles=%0d", t_wait);
    end else $display("PASS error case 4 err=%0d cycles=%0d", m_error, t_wait);
    repeat (20) @(posedge clk);
    // case 5: wlen=8 err=2
    for (i = 0; i < 8; i = i + 1) begin
      mem[0+i] = vmem[596+i];
      mem[1024+i] = vmem[604+i];
    end
    @(negedge clk); s_cmd_valid = 1'b1; s_cmd_opa = 0; s_cmd_opb = 1024; s_cmd_opr = 2048; s_cmd_wlen = 8;
    @(negedge clk); s_cmd_valid = 1'b0;
    t_wait = 0;
    while (!m_done && t_wait < 600000) begin @(posedge clk); #1; t_wait = t_wait + 1; end
    if (m_error !== 2'd2) begin $display("FAIL case 5 err=%0d exp=2 wlen=8", m_error); errors = errors + 1; end
    else if (2 == 0) begin
      check_words(8, 2048, 0);
      $display("DONE case 5 wlen=8 cycles=%0d", t_wait);
    end else $display("PASS error case 5 err=%0d cycles=%0d", m_error, t_wait);
    repeat (20) @(posedge clk);
    // case 6: wlen=1 err=0
    for (i = 0; i < 1; i = i + 1) begin
      mem[0+i] = vmem[612+i];
      mem[1024+i] = vmem[613+i];
    end
    expv[0] = 32'h00000003;
    @(negedge clk); s_cmd_valid = 1'b1; s_cmd_opa = 0; s_cmd_opb = 1024; s_cmd_opr = 2048; s_cmd_wlen = 1;
    @(negedge clk); s_cmd_valid = 1'b0;
    t_wait = 0;
    while (!m_done && t_wait < 600000) begin @(posedge clk); #1; t_wait = t_wait + 1; end
    if (t_wait >= 600000) begin $display("TIMEOUT6 st=%0d iter=%0d u0=%h v0=%h x1=%h y1=%h x2=%h y2=%h k=%0d op=%0d/%0d", dut.st, dut.iter_cnt_r, dut.u_w0_r, dut.v_w0_r, dut.x1_w0_r, dut.y1_w0_r, dut.x2_w0_r, dut.y2_w0_r, dut.k_r, dut.op_tgt_r, dut.op_idx_r); $display("DBG wlen=%0d xw=%0d uw=%0d opw=%0d src=%0d sh=%0d mode=%0d ar=%0d", dut.wlen_r, dut.xw_r, dut.uw_r, dut.op_words_r, dut.op_src_r, dut.op_shift_r, dut.op_mode_r, dut.op_arith_r); errors = errors + 1; end else if (m_error !== 2'd0) begin $display("FAIL case 6 err=%0d exp=0 wlen=1 st=%0d a0=%h m0=%h iter=%0d fixc=%0d ld=%0d", m_error, dut.st, dut.a_w0_r, dut.m_w0_r, dut.iter_cnt_r, dut.fix_cnt_r, dut.ld_r); errors = errors + 1; end
    else if (0 == 0) begin
      check_words(1, 2048, 0);
      $display("DONE case 6 wlen=1 cycles=%0d", t_wait);
    end else $display("PASS error case 6 err=%0d cycles=%0d", m_error, t_wait);
    repeat (20) @(posedge clk);
    // case 7: wlen=1 err=0
    for (i = 0; i < 1; i = i + 1) begin
      mem[0+i] = vmem[614+i];
      mem[1024+i] = vmem[615+i];
    end
    expv[0] = 32'h00000001;
    @(negedge clk); s_cmd_valid = 1'b1; s_cmd_opa = 0; s_cmd_opb = 1024; s_cmd_opr = 2048; s_cmd_wlen = 1;
    @(negedge clk); s_cmd_valid = 1'b0;
    t_wait = 0;
    while (!m_done && t_wait < 600000) begin @(posedge clk); #1; t_wait = t_wait + 1; end
    if (m_error !== 2'd0) begin $display("FAIL case 7 err=%0d exp=0 wlen=1 st=%0d a0=%h m0=%h iter=%0d fixc=%0d ld=%0d", m_error, dut.st, dut.a_w0_r, dut.m_w0_r, dut.iter_cnt_r, dut.fix_cnt_r, dut.ld_r); errors = errors + 1; end
    else if (0 == 0) begin
      check_words(1, 2048, 0);
      $display("DONE case 7 wlen=1 cycles=%0d", t_wait);
    end else $display("PASS error case 7 err=%0d cycles=%0d", m_error, t_wait);
    repeat (20) @(posedge clk);
    if (errors == 0) $display("ALL_MODINV_TESTS_PASS");
    else $display("MODINV_TEST_FAILURES=%0d", errors);
    $finish;
  end
  integer t_wait;
endmodule
