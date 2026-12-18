`timescale 1ns/1ps
module tb_bigop;
    reg clk, rst_n;
    initial clk = 0;
    always #5 clk = ~clk;
    integer errors;
    reg cmd_valid;
    wire cmd_ready;
    reg [5:0] cmd_op; reg [12:0] cmd_opa, cmd_opb, cmd_opr, cmd_opext; reg [7:0] cmd_param; reg [13:0] cmd_len, cmd_bits;
    wire rsp_done; wire [1:0] rsp_error;
    wire mem_req, mem_gnt, mem_we; wire [12:0] mem_addr; wire [3:0] mem_be; wire [31:0] mem_wdata; reg [31:0] mem_rdata;
    reg [7:0] protect; wire [3:0] fault;
    reg [31:0] mem [0:8191];
    assign mem_gnt = mem_req;
    always @(*) mem_rdata = mem[mem_addr];
    always @(posedge clk) if (mem_req && mem_gnt && mem_we) begin
        if (mem_be[0]) mem[mem_addr][7:0] <= mem_wdata[7:0];
        if (mem_be[1]) mem[mem_addr][15:8] <= mem_wdata[15:8];
        if (mem_be[2]) mem[mem_addr][23:16] <= mem_wdata[23:16];
        if (mem_be[3]) mem[mem_addr][31:24] <= mem_wdata[31:24];
    end

    wire [3:0] vec_req_valid, vec_req_ready, vec_we;
    wire [51:0] vec_addr;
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
        for (qi = 0; qi < 4; qi = qi + 1)
            vec_ready_r[qi] = (vq_cnt[qi] < 4);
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
                        if (vec_be[qi*4 + 0]) mem[vec_addr[qi*13 +: 13]][7:0] <= vec_wdata[qi*32 +: 8];
                        if (vec_be[qi*4 + 1]) mem[vec_addr[qi*13 +: 13]][15:8] <= vec_wdata[qi*32+8 +: 8];
                        if (vec_be[qi*4 + 2]) mem[vec_addr[qi*13 +: 13]][23:16] <= vec_wdata[qi*32+16 +: 8];
                        if (vec_be[qi*4 + 3]) mem[vec_addr[qi*13 +: 13]][31:24] <= vec_wdata[qi*32+24 +: 8];
                    end else begin
                        vq_data[qi][vq_wr[qi]] <= mem[vec_addr[qi*13 +: 13]];
                        vq_wr[qi] <= (vq_wr[qi] + 1) % 4;
                    end
                end
                if (vec_rsp_hs[qi])
                    vq_rd[qi] <= (vq_rd[qi] + 1) % 4;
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

    pka_scalar_unit #(.MEM_AW(13), .ACC_LANES(2), .SCALAR_LANES(4)) u_dut (
        .clk(clk), .rst_n(rst_n), .s_cmd_valid(cmd_valid), .s_cmd_ready(cmd_ready),
        .s_cmd_op(cmd_op), .s_cmd_opa(cmd_opa), .s_cmd_opb(cmd_opb), .s_cmd_opr(cmd_opr), .s_cmd_opext(cmd_opext), .s_cmd_param(cmd_param),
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

    integer i, j, guard;
    reg [31:0] expw;
    reg [15:0] t32;
    task automatic scmd(input [5:0] op, input [12:0] a, input [12:0] b, input [12:0] r,
                        input [20:0] opex, input [13:0] len, input [1:0] exp_err);
    begin
        @(negedge clk); while (!cmd_ready) @(negedge clk);
        cmd_op = op; cmd_opa = a; cmd_opb = b; cmd_opr = r;
        cmd_opext = opex[12:0]; cmd_param = opex[20:13];
        cmd_len = len; cmd_bits = len * 32; cmd_valid = 1;
        @(posedge clk); @(negedge clk); cmd_valid = 0;
        guard = 0; while (!rsp_done && guard < 200000) begin @(negedge clk); guard = guard + 1; end
        if (!rsp_done) begin $display("FAIL bigop timeout op=%0d", op); errors = errors + 1; end
        else if (rsp_error !== exp_err) begin $display("FAIL bigop op=%0d err=%0d exp=%0d", op, rsp_error, exp_err); errors = errors + 1; end
        while (rsp_done) @(negedge clk);
    end
    endtask

    task automatic check_cmp(input [12:0] abase, input [12:0] bbase, input [12:0] rbase,
                             input integer len, input [1:0] exp_code);
    begin
        scmd(6'd11, abase, bbase, rbase, 16'd0, len[13:0], 2'b00);
        if (mem[rbase] !== {30'b0, exp_code}) begin
            $display("FAIL big_cmp len=%0d got=%0d exp=%0d", len, mem[rbase], exp_code);
            errors = errors + 1;
        end
    end
    endtask

    task automatic check_shift(input integer left, input [12:0] sbase, input [12:0] dbase,
                               input integer len, input integer sh);
    integer wo, bo, src, idx;
    reg [31:0] mainw, neiw;
    begin
        mem[dbase + len] = 32'hDEADBEEF;
        if (left) scmd(6'd12, sbase, 13'd0, dbase, sh[20:0], len[13:0], 2'b00);
        else      scmd(6'd13, sbase, 13'd0, dbase, sh[20:0], len[13:0], 2'b00);
        wo = sh / 32;
        bo = sh % 32;
        for (idx = 0; idx < len; idx = idx + 1) begin
            expw = 32'h0;
            if (left) begin
                if (idx >= wo) begin
                    src = idx - wo;
                    mainw = mem[sbase + src];
                    if (bo == 0) begin
                        expw = mainw;
                    end else begin
                        neiw = (src > 0) ? mem[sbase + src - 1] : 32'h0;
                        expw = (mainw << bo) | (neiw >> (32 - bo));
                    end
                end
            end else begin
                src = idx + wo;
                if (src < len) begin
                    mainw = mem[sbase + src];
                    if (bo == 0) begin
                        expw = mainw;
                    end else begin
                        neiw = (src + 1 < len) ? mem[sbase + src + 1] : 32'h0;
                        expw = (mainw >> bo) | (neiw << (32 - bo));
                    end
                end
            end
            if (mem[dbase + idx] !== expw) begin
                $display("FAIL shift %s len=%0d sh=%0d idx=%0d got=%08x exp=%08x",
                         left ? "SHL" : "SHR", len, sh, idx, mem[dbase + idx], expw);
                errors = errors + 1;
                idx = len;
            end
        end
        if (mem[dbase + len] !== 32'hDEADBEEF) begin
            $display("FAIL shift sentinel len=%0d sh=%0d", len, sh);
            errors = errors + 1;
        end
    end
    endtask

    task automatic check_addsub(input integer is_sub,
                                input [12:0] abase, input [12:0] bbase,
                                input [12:0] dbase, input integer len,
                                input integer cin);
    integer idx;
    integer carry;
    reg [32:0] tadd;
    begin
        if (is_sub) scmd(6'd15, abase, bbase, dbase, cin[20:0], len[13:0], 2'b00);
        else        scmd(6'd14, abase, bbase, dbase, cin[20:0], len[13:0], 2'b00);
        carry = cin;
        for (idx = 0; idx < len; idx = idx + 1) begin
            if (is_sub)
                tadd = {1'b0, mem[abase + idx]} - {1'b0, mem[bbase + idx]} - carry;
            else
                tadd = {1'b0, mem[abase + idx]} + {1'b0, mem[bbase + idx]} + carry;
            carry = tadd[32];
            if (mem[dbase + idx] !== tadd[31:0]) begin
                $display("FAIL %s len=%0d cin=%0d idx=%0d got=%08x exp=%08x",
                         is_sub ? "BIG_SUB" : "BIG_ADD", len, cin, idx,
                         mem[dbase + idx], tadd[31:0]);
                errors = errors + 1;
                idx = len;
            end
        end
        if (mem[dbase + len] !== {31'b0, carry[0]}) begin
            $display("FAIL %s flag len=%0d cin=%0d got=%08x exp=%0d",
                     is_sub ? "BIG_SUB" : "BIG_ADD", len, cin,
                     mem[dbase + len], carry);
            errors = errors + 1;
        end
    end
    endtask

    initial begin
        errors = 0; rst_n = 0;
        cmd_valid = 0; cmd_op = 0; cmd_opa = 0; cmd_opb = 0; cmd_opr = 0; cmd_opext = 0; cmd_param = 0; cmd_len = 0; cmd_bits = 0;
        protect = 0;
        for (i = 0; i < 8192; i = i + 1) mem[i] = 32'h0;
        repeat (4) @(posedge clk); @(negedge clk); rst_n = 1; repeat (8) @(posedge clk);

        // Compare tests, 1-word, 3-word and 257-word.
        mem[13'h100] = 32'd5;  mem[13'h110] = 32'd7;
        check_cmp(13'h100, 13'h110, 13'h120, 1, 2'd1);
        mem[13'h110] = 32'd5;
        check_cmp(13'h100, 13'h110, 13'h120, 1, 2'd0);
        mem[13'h110] = 32'd3;
        check_cmp(13'h100, 13'h110, 13'h120, 1, 2'd2);

        mem[13'h130] = 32'd5;        mem[13'h131] = 32'd0;          mem[13'h132] = 32'd1;
        mem[13'h140] = 32'hFFFFFFFF; mem[13'h141] = 32'hFFFFFFFF;   mem[13'h142] = 32'd1;
        check_cmp(13'h130, 13'h140, 13'h150, 3, 2'd1);
        mem[13'h132] = 32'd2;
        check_cmp(13'h130, 13'h140, 13'h150, 3, 2'd2);

        for (i = 0; i < 257; i = i + 1) begin
            mem[13'h400 + i] = 32'hA5A50000 ^ (i * 32'h01010101);
            mem[13'h600 + i] = mem[13'h400 + i];
        end
        check_cmp(13'h400, 13'h600, 13'h700, 257, 2'd0);
        mem[13'h500] = 32'd2; mem[13'h700] = 32'd1;
        check_cmp(13'h400, 13'h600, 13'h710, 257, 2'd2);
        mem[13'h500] = 32'd1; mem[13'h700] = 32'd2;
        check_cmp(13'h400, 13'h600, 13'h720, 257, 2'd1);
        if (errors == 0) $display("PASS bigop_cmp");

        // Shift test source patterns.
        for (i = 0; i < 257; i = i + 1) begin
            mem[13'h1000 + i] = (32'h9E3779B9 * i) ^ 32'h5A5AA5A5 ^ (i << 16);
        end
        check_shift(1, 13'h1000, 13'h1400, 1, 0);
        check_shift(1, 13'h1000, 13'h1400, 1, 1);
        check_shift(1, 13'h1000, 13'h1400, 1, 31);
        check_shift(1, 13'h1000, 13'h1400, 1, 32);
        check_shift(0, 13'h1000, 13'h1400, 1, 0);
        check_shift(0, 13'h1000, 13'h1400, 1, 1);
        check_shift(0, 13'h1000, 13'h1400, 1, 31);
        check_shift(0, 13'h1000, 13'h1400, 1, 32);

        check_shift(1, 13'h1000, 13'h1400, 4, 0);
        check_shift(1, 13'h1000, 13'h1400, 4, 1);
        check_shift(1, 13'h1000, 13'h1400, 4, 5);
        check_shift(1, 13'h1000, 13'h1400, 4, 31);
        check_shift(1, 13'h1000, 13'h1400, 4, 32);
        check_shift(1, 13'h1000, 13'h1400, 4, 33);
        check_shift(1, 13'h1000, 13'h1400, 4, 37);
        check_shift(1, 13'h1000, 13'h1400, 4, 64);
        check_shift(1, 13'h1000, 13'h1400, 4, 65);
        check_shift(1, 13'h1000, 13'h1400, 4, 100);
        check_shift(1, 13'h1000, 13'h1400, 4, 128);
        check_shift(1, 13'h1000, 13'h1400, 4, 200);
        check_shift(0, 13'h1000, 13'h1400, 4, 0);
        check_shift(0, 13'h1000, 13'h1400, 4, 1);
        check_shift(0, 13'h1000, 13'h1400, 4, 5);
        check_shift(0, 13'h1000, 13'h1400, 4, 31);
        check_shift(0, 13'h1000, 13'h1400, 4, 32);
        check_shift(0, 13'h1000, 13'h1400, 4, 33);
        check_shift(0, 13'h1000, 13'h1400, 4, 37);
        check_shift(0, 13'h1000, 13'h1400, 4, 64);
        check_shift(0, 13'h1000, 13'h1400, 4, 65);
        check_shift(0, 13'h1000, 13'h1400, 4, 100);
        check_shift(0, 13'h1000, 13'h1400, 4, 128);
        check_shift(0, 13'h1000, 13'h1400, 4, 200);

        check_shift(1, 13'h1000, 13'h1400, 257, 7);
        check_shift(1, 13'h1000, 13'h1400, 257, 33);
        check_shift(0, 13'h1000, 13'h1400, 257, 7);
        check_shift(0, 13'h1000, 13'h1400, 257, 33);
        check_shift(0, 13'h1000, 13'h1400, 257, 8191);
        // Shift amounts encoded via {param, opext}: 8192..8223 previously unreachable.
        check_shift(1, 13'h1000, 13'h1400, 257, 8192);
        check_shift(1, 13'h1000, 13'h1400, 257, 8193);
        check_shift(1, 13'h1000, 13'h1400, 257, 8223);
        check_shift(1, 13'h1000, 13'h1400, 257, 8224);
        check_shift(0, 13'h1000, 13'h1400, 257, 8192);
        check_shift(0, 13'h1000, 13'h1400, 257, 8193);
        check_shift(0, 13'h1000, 13'h1400, 257, 8223);
        check_shift(0, 13'h1000, 13'h1400, 257, 8224);
        if (errors == 0) $display("PASS bigop_shift");

        // Big-number add/sub tests: 1-word, 3-word and 257-word with
        // carry/borrow propagation and initial carry/borrow-in.
        mem[13'h1800] = 32'hFFFFFFFF; mem[13'h1810] = 32'd1;
        check_addsub(0, 13'h1800, 13'h1810, 13'h1820, 1, 0);
        check_addsub(0, 13'h1800, 13'h1810, 13'h1820, 1, 1);
        check_addsub(1, 13'h1800, 13'h1800, 13'h1830, 1, 0);
        check_addsub(1, 13'h1800, 13'h1800, 13'h1830, 1, 1);
        mem[13'h1840] = 32'h00000000; mem[13'h1841] = 32'h00000001; mem[13'h1842] = 32'd5;
        mem[13'h1850] = 32'd1;        mem[13'h1851] = 32'd0;        mem[13'h1852] = 32'd5;
        check_addsub(1, 13'h1840, 13'h1850, 13'h1860, 3, 0);
        check_addsub(1, 13'h1840, 13'h1850, 13'h1860, 3, 1);
        mem[13'h1870] = 32'hFFFFFFFF; mem[13'h1871] = 32'hFFFFFFFF; mem[13'h1872] = 32'hFFFFFFFF;
        mem[13'h1880] = 32'd1;        mem[13'h1881] = 32'd0;        mem[13'h1882] = 32'd0;
        check_addsub(0, 13'h1870, 13'h1880, 13'h1890, 3, 0);
        check_addsub(0, 13'h1870, 13'h1880, 13'h1890, 3, 1);
        for (i = 0; i < 257; i = i + 1) begin
            mem[13'h1C00 + i] = 32'hFFFFFFFF - i;
            mem[13'h1E00 + i] = (i == 128) ? 32'h5 : 32'h0;
            mem[13'h2000 + i] = 32'h00000001;
            mem[13'h2200 + i] = (i == 200) ? 32'h1 : 32'h0;
        end
        check_addsub(0, 13'h1C00, 13'h1E00, 13'h2400, 257, 0);
        check_addsub(0, 13'h1C00, 13'h1E00, 13'h2400, 257, 1);
        check_addsub(1, 13'h2000, 13'h2200, 13'h2600, 257, 0);
        check_addsub(1, 13'h2000, 13'h2200, 13'h2600, 257, 1);
        if (errors == 0) $display("PASS bigop_addsub");

        // Length/opcode error paths.
        scmd(6'd11, 13'h100, 13'h110, 13'h120, 21'd0, 14'd0, 2'b10);
        scmd(6'd12, 13'h100, 13'd0, 13'h1400, 21'd1, 14'd258, 2'b10);
        scmd(6'd13, 13'h100, 13'd0, 13'h1400, 21'd1, 14'd0, 2'b10);
        scmd(6'd14, 13'h1800, 13'h1810, 13'h1820, 21'd0, 14'd258, 2'b10);
        scmd(6'd15, 13'h1800, 13'h1810, 13'h1830, 21'd0, 14'd0, 2'b10);

        if (errors == 0) $display("ALL_BIGOP_TESTS_PASS");
        else $display("BIGOP_TESTS_FAIL errors=%0d", errors);
        $finish;
    end
    initial begin #20000000; $display("TIMEOUT"); $finish; end
endmodule
