`timescale 1ns/1ps
module tb_max_words;
    localparam MEM_AW = 15;
    reg clk, rst_n;
    initial clk = 0;
    always #5 clk = ~clk;
    integer errors = 0;
    integer total_tests = 0;
    reg cmd_valid;
    wire cmd_ready;
    reg [5:0] cmd_op;
    reg [MEM_AW-1:0] cmd_opa, cmd_opb, cmd_opr, cmd_opext;
    reg [13:0] cmd_len, cmd_bits;
    wire rsp_done;
    wire [1:0] rsp_error;
    wire mem_req, mem_gnt, mem_we;
    wire [MEM_AW-1:0] mem_addr;
    wire [3:0] mem_be;
    wire [31:0] mem_wdata;
    reg [31:0] mem_rdata;
    reg [7:0] protect;
    wire [3:0] fault;
    reg [31:0] mem [0:32767];
    assign mem_gnt = mem_req;
    always @(*) mem_rdata = mem[mem_addr];
    always @(posedge clk) if (mem_req && mem_gnt && mem_we) begin
        if (mem_be[0]) mem[mem_addr][7:0] <= mem_wdata[7:0];
        if (mem_be[1]) mem[mem_addr][15:8] <= mem_wdata[15:8];
        if (mem_be[2]) mem[mem_addr][23:16] <= mem_wdata[23:16];
        if (mem_be[3]) mem[mem_addr][31:24] <= mem_wdata[31:24];
    end
    wire [3:0] vec_req_valid, vec_req_ready, vec_we;
    wire [4*MEM_AW-1:0] vec_addr;
    wire [15:0] vec_be;
    wire [127:0] vec_wdata;
    wire [3:0] vec_rsp_valid, vec_rsp_ready;
    wire [127:0] vec_rsp_rdata;
    wire [3:0] vec_req_hs;
    wire [3:0] vec_rsp_hs;
    reg [31:0] vq_data [0:3][0:3];
    integer vq_wr [0:3];
    integer vq_rd [0:3];
    integer vq_cnt [0:3];
    integer qi;
    reg [3:0] vec_ready_r;
    always @(*) begin
        for (qi = 0; qi < 4; qi = qi + 1) vec_ready_r[qi] = (vq_cnt[qi] < 4);
    end
    assign vec_req_ready = vec_ready_r;
    assign vec_req_hs = vec_req_valid & vec_req_ready;
    assign vec_rsp_valid[0] = (vq_cnt[0] != 0);
    assign vec_rsp_valid[1] = (vq_cnt[1] != 0);
    assign vec_rsp_valid[2] = (vq_cnt[2] != 0);
    assign vec_rsp_valid[3] = (vq_cnt[3] != 0);
    assign vec_rsp_rdata[31:0] = vq_data[0][vq_rd[0]];
    assign vec_rsp_rdata[63:32] = vq_data[1][vq_rd[1]];
    assign vec_rsp_rdata[95:64] = vq_data[2][vq_rd[2]];
    assign vec_rsp_rdata[127:96] = vq_data[3][vq_rd[3]];
    assign vec_rsp_hs = vec_rsp_valid & vec_rsp_ready;
    always @(posedge clk) begin
        if (!rst_n) begin
            for (qi = 0; qi < 4; qi = qi + 1) begin
                vq_wr[qi] <= 0; vq_rd[qi] <= 0; vq_cnt[qi] <= 0;
            end
        end else begin
            for (qi = 0; qi < 4; qi = qi + 1) begin
                if (vec_req_hs[qi]) begin
                    if (vec_we[qi]) begin
                        if (vec_be[qi*4+0]) mem[vec_addr[qi*MEM_AW+0 +: MEM_AW]][7:0] <= vec_wdata[qi*32+0 +: 8];
                        if (vec_be[qi*4+1]) mem[vec_addr[qi*MEM_AW+0 +: MEM_AW]][15:8] <= vec_wdata[qi*32+8 +: 8];
                        if (vec_be[qi*4+2]) mem[vec_addr[qi*MEM_AW+0 +: MEM_AW]][23:16] <= vec_wdata[qi*32+16 +: 8];
                        if (vec_be[qi*4+3]) mem[vec_addr[qi*MEM_AW+0 +: MEM_AW]][31:24] <= vec_wdata[qi*32+24 +: 8];
                    end else begin
                        vq_data[qi][vq_wr[qi]] <= mem[vec_addr[qi*MEM_AW+0 +: MEM_AW]];
                        vq_wr[qi] <= (vq_wr[qi] + 1) % 4;
                    end
                end
                if (vec_rsp_hs[qi]) vq_rd[qi] <= (vq_rd[qi] + 1) % 4;
                vq_cnt[qi] <= vq_cnt[qi] + (vec_req_hs[qi] && !vec_we[qi] ? 1 : 0) - (vec_rsp_hs[qi] ? 1 : 0);
            end
        end
    end
    wire arith_req_valid;
    wire [3:0] arith_op;
    wire [1:0] arith_mod_sel;
    wire [3:0] arith_aux_d;
    wire [191:0] arith_a;
    wire [191:0] arith_b;
    wire [3:0] arith_req_ready_all;
    wire [4*4*96-1:0] arith_rsp_bus;
    wire [383:0] arith_rsp_all;
    pka_arith_unit u_arith (
        .clk(clk), .rst_n(rst_n),
        .c_req_valid({3'b000, arith_req_valid}),
        .c_req_ready(arith_req_ready_all),
        .c_op({12'd0, arith_op}),
        .c_mod_sel({6'd0, arith_mod_sel}),
        .c_aux_d({12'd0, arith_aux_d}),
        .c_a({576'd0, arith_a}),
        .c_b({576'd0, arith_b}),
        .c_rsp_data(arith_rsp_bus)
    );
    assign arith_rsp_all = arith_rsp_bus[383:0];
    pka_scalar_unit #(.MEM_AW(MEM_AW), .ACC_LANES(2), .SCALAR_LANES(4)) u_dut (
        .clk(clk), .rst_n(rst_n), .s_cmd_valid(cmd_valid), .s_cmd_ready(cmd_ready),
        .s_cmd_op(cmd_op), .s_cmd_opa(cmd_opa), .s_cmd_opb(cmd_opb), .s_cmd_opr(cmd_opr), .s_cmd_opext(cmd_opext), .s_cmd_param(8'd0),
        .s_cmd_len(cmd_len), .s_cmd_bits(cmd_bits),
        .m_rsp_done(rsp_done), .m_rsp_error(rsp_error),
        .m_mem_req(mem_req), .m_mem_gnt(mem_gnt), .m_mem_we(mem_we), .m_mem_addr(mem_addr),
        .m_mem_be(mem_be), .m_mem_wdata(mem_wdata), .m_mem_rdata(mem_rdata),
        .m_vec_req_valid(vec_req_valid), .m_vec_req_ready(vec_req_ready),
        .m_vec_we(vec_we), .m_vec_addr(vec_addr), .m_vec_be(vec_be), .m_vec_wdata(vec_wdata),
        .m_vec_rsp_valid(vec_rsp_valid), .m_vec_rsp_ready(vec_rsp_ready), .m_vec_rsp_rdata(vec_rsp_rdata),
        .m_fault(fault),
        .arith_req_valid(arith_req_valid), .arith_req_ready(arith_req_ready_all[0]),
        .arith_op(arith_op), .arith_mod_sel(arith_mod_sel), .arith_aux_d(arith_aux_d),
        .arith_a(arith_a), .arith_b(arith_b), .arith_rsp_data(arith_rsp_all)
    );
    reg [31:0] vmem [0:16383];
    integer i, guard;
    task load_vec(input [14:0] addr, input integer off, input integer n);
      integer j;
      begin
        for (j = 0; j < n; j = j + 1) mem[addr + j] = vmem[off + j];
      end
    endtask
    task check_buf(input [14:0] addr, input integer off, input integer n, input integer tag);
      integer j;
      begin
        for (j = 0; j < n; j = j + 1) begin
          if (mem[addr + j] !== vmem[off + j]) begin
            $display("FAIL check tag=%0d addr=%04x word=%0d got=%08x exp=%08x", tag, addr, j, mem[addr+j], vmem[off+j]);
            errors = errors + 1;
            j = n;
          end
        end
      end
    endtask
    task run_op(input [5:0] op, input [14:0] desc, input [13:0] lenw,
                input [1:0] exp_err, input integer tag);
      begin
        @(negedge clk); while (!cmd_ready) @(negedge clk);
        cmd_op = op; cmd_opa = desc; cmd_opb = 0; cmd_opr = 0; cmd_opext = 0;
        cmd_len = lenw; cmd_bits = lenw * 32; cmd_valid = 1;
        @(posedge clk); @(negedge clk); cmd_valid = 0;
        guard = 0;
        while (!rsp_done && guard < 100000000) begin @(negedge clk); guard = guard + 1; end
        total_tests = total_tests + 1;
        if (!rsp_done) begin
          $display("FAIL op=%0d tag=%0d TIMEOUT guard=%0d", op, tag, guard);
          errors = errors + 1;
        end else if (rsp_error !== exp_err) begin
          $display("FAIL op=%0d tag=%0d err=%0d exp=%0d cycles=%0d", op, tag, rsp_error, exp_err, guard);
          errors = errors + 1;
        end else begin
          $display("PASS op=%0d tag=%0d err=%0d cycles=%0d", op, tag, rsp_error, guard);
        end
        while (rsp_done) @(negedge clk);
        repeat (4) @(posedge clk);
      end
    endtask
    task run_scalar(input [5:0] op, input [14:0] a, input [14:0] b, input [14:0] r,
                    input [14:0] ext, input [13:0] lenw, input [1:0] exp_err, input integer tag);
      begin
        @(negedge clk); while (!cmd_ready) @(negedge clk);
        cmd_op = op; cmd_opa = a; cmd_opb = b; cmd_opr = r; cmd_opext = ext;
        cmd_len = lenw; cmd_bits = lenw * 32; cmd_valid = 1;
        @(posedge clk); @(negedge clk); cmd_valid = 0;
        guard = 0;
        while (!rsp_done && guard < 20000000) begin @(negedge clk); guard = guard + 1; end
        total_tests = total_tests + 1;
        if (!rsp_done) begin
          $display("FAIL op=%0d tag=%0d TIMEOUT guard=%0d", op, tag, guard);
          errors = errors + 1;
        end else if (rsp_error !== exp_err) begin
          $display("FAIL op=%0d tag=%0d err=%0d exp=%0d cycles=%0d", op, tag, rsp_error, exp_err, guard);
          errors = errors + 1;
        end else begin
          $display("PASS op=%0d tag=%0d err=%0d cycles=%0d", op, tag, rsp_error, guard);
        end
        while (rsp_done) @(negedge clk);
        repeat (4) @(posedge clk);
      end
    endtask
    initial begin
        cmd_valid = 0; cmd_op = 0; cmd_opa = 0; cmd_opb = 0; cmd_opr = 0; cmd_opext = 0; cmd_len = 0; cmd_bits = 0;
        protect = 0; rst_n = 0;
        for (i = 0; i < 32768; i = i + 1) mem[i] = 32'h0;
        for (i = 0; i < 16384; i = i + 1) vmem[i] = 32'h0;
        $readmemh("verify/extended/max_words_vectors.hex", vmem);
        repeat (4) @(posedge clk); @(negedge clk); rst_n = 1; repeat (8) @(posedge clk);
`include "max_words_cases.svh"
        if (errors == 0) begin
          $display("ALL_MAX_WORDS_TESTS_PASS tests=%0d", total_tests);
        end else begin
          $display("FAIL max_words errors=%0d tests=%0d", errors, total_tests);
        end
        $finish;
    end
endmodule
