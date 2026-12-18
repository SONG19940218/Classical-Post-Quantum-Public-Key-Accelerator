`timescale 1ns/1ps
module tb_scalar;
    reg clk, rst_n;
    initial clk = 0;
    always #5 clk = ~clk;
    integer errors;
    reg cmd_valid;
    wire cmd_ready;
    reg [5:0] cmd_op; reg [12:0] cmd_opa, cmd_opb, cmd_opr, cmd_opext; reg [13:0] cmd_len, cmd_bits;
    reg [12:0] g_opext;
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
    integer i, guard;
    time t_hen;
    task automatic scmd(input [5:0] op, input [12:0] a, input [12:0] b, input [12:0] r, input [13:0] len, input [1:0] exp_err);
    begin
        @(negedge clk); while (!cmd_ready) @(negedge clk);
        cmd_op = op; cmd_opa = a; cmd_opb = b; cmd_opr = r; cmd_opext = g_opext; cmd_len = len; cmd_bits = len * 32; cmd_valid = 1;
        @(posedge clk); @(negedge clk); cmd_valid = 0;
        guard = 0; while (!rsp_done && guard < 10000) begin @(negedge clk); guard = guard + 1; end
        if (!rsp_done) begin $display("FAIL scalar timeout op=%0d", op); errors = errors + 1; end
        else if (rsp_error !== exp_err) begin $display("FAIL scalar op=%0d err=%0d exp=%0d", op, rsp_error, exp_err); errors = errors + 1; end
        else $display("PASS scalar op=%0d err=%0d", op, rsp_error);
        while (rsp_done) @(negedge clk);
    end
    endtask
    initial begin
        errors = 0; rst_n = 0;
        cmd_valid = 0; cmd_op = 0; cmd_opa = 0; cmd_opb = 0; cmd_opr = 0; cmd_opext = 0; cmd_len = 0; cmd_bits = 0; g_opext = 0;
        protect = 0;
        for (i = 0; i < 8192; i = i + 1) mem[i] = 32'hFFFF0000 + i;
        repeat (4) @(posedge clk); @(negedge clk); rst_n = 1; repeat (8) @(posedge clk);
        // MEM_ZERO via scalar wrapper: op=33 addr=opa=0x10 len=4
        scmd(6'd33, 13'h0, 13'h10, 13'h0, 14'd4, 2'b00);
        if (mem[13'h10]!==0 || mem[13'h11]!==0 || mem[13'h12]!==0 || mem[13'h13]!==0 || mem[13'h14]===0) begin
            $display("FAIL scalar zero %08x %08x %08x %08x %08x", mem[13'h10], mem[13'h11], mem[13'h12], mem[13'h13], mem[13'h14]); errors = errors + 1;
        end else $display("PASS scalar_zero");
        // MEM_CMP same region => ok; compare 0x10 vs 0x20 mismatch => error 1
        scmd(6'd32, 13'h10, 13'h10, 13'h0, 14'd4, 2'b00);
        scmd(6'd32, 13'h10, 13'h20, 13'h0, 14'd4, 2'b01);
        // len=0 error path
        scmd(6'd33, 13'h10, 13'h0, 13'h0, 14'd0, 2'b01);

        // Vector COPY with non-multiple-of-4 length 13
        for (i = 0; i < 13; i = i + 1)
            mem[13'h30 + i] = 32'hA500_0000 + i;
        mem[13'h50 + 13] = 32'hDEAD_BEEF;
        scmd(6'd34, 13'h30, 13'h50, 13'h0, 14'd13, 2'b00);
        for (i = 0; i < 13; i = i + 1) begin
            if (mem[13'h50 + i] !== (32'hA500_0000 + i)) errors = errors + 1;
        end
        if (mem[13'h50 + 13] !== 32'hDEAD_BEEF) errors = errors + 1;
        if (errors == 0) $display("PASS scalar_copy13");

        // Vector CMP matching and mismatch detection (len 13)
        scmd(6'd32, 13'h30, 13'h50, 13'h0, 14'd13, 2'b00);
        mem[13'h57] = 32'h1234_5678;
        scmd(6'd32, 13'h30, 13'h50, 13'h0, 14'd13, 2'b01);
        mem[13'h57] = 32'hA500_0007;

        // Vector ZERO length 513 (partial final group + next word guard)
        mem[13'h200 + 513] = 32'hCAFE_F00D;
        scmd(6'd33, 13'h0, 13'h200, 13'h0, 14'd513, 2'b00);
        for (i = 0; i < 513; i = i + 1) begin
            if (mem[13'h200 + i] !== 32'h0) errors = errors + 1;
        end
        if (mem[13'h200 + 513] !== 32'hCAFE_F00D) errors = errors + 1;
        if (errors == 0) $display("PASS scalar_zero513");


        // POLY engine vector path checks
        scmd(6'd24, 13'd257, 13'd0, 13'd0, 14'd0, 2'b00); // SET_Q 257
        scmd(6'd25, 13'd100, 13'd0, 13'd0, 14'd0, 2'b00); // SET_BND 100
        for (i = 0; i < 8; i = i + 1) begin
            mem[13'h400 + i] = (i==0) ? 32'd300 : (i==1) ? 32'd5 : (i==2) ? 32'h80000000 :
                               (i==3) ? 32'd1234 : (i==4) ? 32'd255 : (i==5) ? 32'd256 :
                               (i==6) ? 32'd257 : 32'd1000;
            mem[13'h410 + i] = (i==0) ? 32'd50 : (i==1) ? 32'd7 : (i==2) ? 32'd1 :
                               (i==3) ? 32'd200 : (i==4) ? 32'd10 : (i==5) ? 32'd1 :
                               (i==6) ? 32'd2 : 32'd3;
        end
        scmd(6'd16, 13'h400, 13'h410, 13'h420, 14'd8, 2'b00); // POLY ADD
        for (i = 0; i < 8; i = i + 1)
            if (mem[13'h420 + i] !== mem[13'h400 + i] + mem[13'h410 + i]) errors = errors + 1;
        scmd(6'd17, 13'h400, 13'h410, 13'h430, 14'd8, 2'b00); // POLY SUB
        for (i = 0; i < 8; i = i + 1)
            if (mem[13'h430 + i] !== mem[13'h400 + i] - mem[13'h410 + i]) errors = errors + 1;
        scmd(6'd18, 13'h400, 13'h0, 13'h440, 14'd8, 2'b00); // POLY NEG
        for (i = 0; i < 8; i = i + 1)
            if (mem[13'h440 + i] !== (32'd0 - mem[13'h400 + i])) errors = errors + 1;
        mem[13'h450 + 0] = 32'd0; mem[13'h450 + 1] = 32'd256; mem[13'h450 + 2] = 32'd257;
        mem[13'h450 + 3] = 32'd258; mem[13'h450 + 4] = 32'hFFFFFFFF; mem[13'h450 + 5] = 32'hFFFFFF00;
        mem[13'h450 + 6] = 32'd1000; mem[13'h450 + 7] = 32'd300;
        scmd(6'd19, 13'h450, 13'h0, 13'h460, 14'd8, 2'b00); // POLY REDUCE
        for (i = 0; i < 8; i = i + 1) begin
            if (mem[13'h450 + i][31]) begin
                if (mem[13'h460 + i] !== mem[13'h450 + i] + 32'd257) errors = errors + 1;
            end else if (mem[13'h450 + i] >= 32'd257) begin
                if (mem[13'h460 + i] !== mem[13'h450 + i] - 32'd257) errors = errors + 1;
            end else if (mem[13'h460 + i] !== mem[13'h450 + i]) errors = errors + 1;
        end
        scmd(6'd20, 13'h450, 13'h0, 13'h470, 14'd8, 2'b00); // POLY CSUBQ
        for (i = 0; i < 8; i = i + 1) begin
            if (mem[13'h470 + i] !== ((mem[13'h450 + i] >= 32'd257) ? (mem[13'h450 + i] - 32'd257) : mem[13'h450 + i]))
                errors = errors + 1;
        end
        mem[13'h480 + 0] = 32'h12345678; mem[13'h480 + 1] = 32'hABCDEF01;
        mem[13'h482] = 32'hDEADBEEF;
        mem[13'h492] = 32'hDEADBEEF;
        scmd(6'd26, 13'h480, 13'h0, 13'h490, 14'd40, 2'b00); // POLY MASK 40 bits
        if (mem[13'h490] !== 32'h12345678 || mem[13'h491] !== 32'h00000001 || mem[13'h492] !== 32'hDEADBEEF)
            errors = errors + 1;
        for (i = 0; i < 8; i = i + 1) begin
            mem[13'h4A0 + i] = (i < 4) ? 32'hFFFFFFFF : 32'd0;
            mem[13'h4B0 + i] = (i == 0) ? 32'd1 : 32'd0;
        end
        scmd(6'd28, 13'h4A0, 13'h4B0, 13'h4C0, 14'd8, 2'b00); // POLY BADD cross-group carry
        if (mem[13'h4C0] !== 32'd0 || mem[13'h4C1] !== 32'd0 || mem[13'h4C2] !== 32'd0 ||
            mem[13'h4C3] !== 32'd0 || mem[13'h4C4] !== 32'd1 || mem[13'h4C5] !== 32'd0 ||
            mem[13'h4C6] !== 32'd0 || mem[13'h4C7] !== 32'd0) errors = errors + 1;
        for (i = 0; i < 8; i = i + 1) begin
            mem[13'h4D0 + i] = 32'd0;
            mem[13'h4E0 + i] = (i == 0) ? 32'd1 : 32'd0;
        end
        scmd(6'd27, 13'h4D0, 13'h4E0, 13'h4F0, 14'd8, 2'b00); // POLY BSUB borrow chain
        for (i = 0; i < 8; i = i + 1)
            if (mem[13'h4F0 + i] !== 32'hFFFFFFFF) errors = errors + 1;
        mem[13'h500 + 0] = 32'd1; mem[13'h500 + 1] = 32'd2; mem[13'h500 + 2] = 32'd3; mem[13'h500 + 3] = 32'd4;
        mem[13'h510] = 32'hFFFFFFFF;
        scmd(6'd23, 13'h500, 13'h0, 13'h510, 14'd4, 2'b00); // POLY SQRSUM
        if (mem[13'h510] !== 32'd30) errors = errors + 1;
        mem[13'h520 + 0] = 32'd99; mem[13'h520 + 1] = 32'hFFFFFF9D; // -99
        scmd(6'd22, 13'h520, 13'h0, 13'h0, 14'd2, 2'b00); // CHKNORM pass
        mem[13'h520 + 1] = 32'hFFFFFF9C; // -100
        scmd(6'd22, 13'h520, 13'h0, 13'h0, 14'd2, 2'b01); // CHKNORM fail
        if (errors == 0) $display("PASS scalar_poly_vec");

        // Large-number engines on the shared vector channel
        // MMUL: 2-word Montgomery multiply, modular add/sub with modulus 2^61-1
        mem[13'h600] = 32'h89ABCDEF; mem[13'h601] = 32'h01234567;
        mem[13'h602] = 32'h87654321; mem[13'h603] = 32'h0FEDCBA9;
        mem[13'h604] = 32'hFFFFFFFF; mem[13'h605] = 32'h1FFFFFFF;
        g_opext = 13'h604;
        scmd(6'd0, 13'h600, 13'h602, 13'h610, 14'd2, 2'b00); // MMUL MUL
        if (mem[13'h610] !== 32'h2AA2408E || mem[13'h611] !== 32'h00568D51) begin
            $display("FAIL mmul_mul %08x %08x", mem[13'h610], mem[13'h611]); errors = errors + 1; end
        scmd(6'd1, 13'h600, 13'h602, 13'h612, 14'd2, 2'b00); // MMUL FADD
        if (mem[13'h612] !== 32'h11111110 || mem[13'h613] !== 32'h11111111) begin
            $display("FAIL mmul_fadd %08x %08x", mem[13'h612], mem[13'h613]); errors = errors + 1; end
        scmd(6'd2, 13'h600, 13'h602, 13'h614, 14'd2, 2'b00); // MMUL FSUB
        if (mem[13'h614] !== 32'h02468ACD || mem[13'h615] !== 32'h113579BE) begin
            $display("FAIL mmul_fsub %08x %08x", mem[13'h614], mem[13'h615]); errors = errors + 1; end
        // MODINV 2-word
        scmd(6'd8, 13'h600, 13'h604, 13'h616, 14'd2, 2'b00);
        if (mem[13'h616] !== 32'h9107B0E3 || mem[13'h617] !== 32'h1220F61C) begin
            $display("FAIL modinv2 %08x %08x", mem[13'h616], mem[13'h617]); errors = errors + 1; end
        // HENSEL 2-word inverse mod 2^64
        mem[13'h650] = 32'h89ABCDEF; mem[13'h651] = 32'h01234567;
        scmd(6'd9, 13'h650, 13'h0, 13'h652, 14'd2, 2'b00);
        if (mem[13'h652] !== 32'h0FEF010F || mem[13'h653] !== 32'h010FEF01) begin
            $display("FAIL hensel2 %08x %08x", mem[13'h652], mem[13'h653]); errors = errors + 1; end
        mem[13'h700] = 32'h89ABCDEF;
        mem[13'h701] = 32'h9ABCDF00;
        mem[13'h702] = 32'hABCDF011;
        mem[13'h703] = 32'hBCDF0122;
        mem[13'h704] = 32'hCDF01233;
        mem[13'h705] = 32'hDF012344;
        mem[13'h706] = 32'hF0123455;
        mem[13'h707] = 32'h01234566;
        mem[13'h708] = 32'h12345677;
        mem[13'h709] = 32'h23456788;
        mem[13'h70A] = 32'h34567899;
        mem[13'h70B] = 32'h456789AA;
        mem[13'h70C] = 32'h56789ABB;
        mem[13'h70D] = 32'h6789ABCC;
        mem[13'h70E] = 32'h789ABCDD;
        mem[13'h70F] = 32'h89ABCDEE;
        mem[13'h710] = 32'h9ABCDEFF;
        t_hen = $time;
        scmd(6'd9, 13'h700, 13'h0, 13'h740, 14'd17, 2'b00);
        $display("PASS hensel17 cycles=%0d", ($time - t_hen) / 10);
        begin : hensel17_check
            integer he;
            he = 0;
            if (mem[13'h740] !== 32'h0FEF010F) he = he + 1;
            if (mem[13'h741] !== 32'hD8450188) he = he + 1;
            if (mem[13'h742] !== 32'hC5190A3B) he = he + 1;
            if (mem[13'h743] !== 32'h30731CEE) he = he + 1;
            if (mem[13'h744] !== 32'h1FEEA5B0) he = he + 1;
            if (mem[13'h745] !== 32'h5756E836) he = he + 1;
            if (mem[13'h746] !== 32'h68461787) he = he + 1;
            if (mem[13'h747] !== 32'h0BDF1828) he = he + 1;
            if (mem[13'h748] !== 32'hFBA82A91) he = he + 1;
            if (mem[13'h749] !== 32'h5FBAEF4C) he = he + 1;
            if (mem[13'h74A] !== 32'h435AB5BD) he = he + 1;
            if (mem[13'h74B] !== 32'h741C073F) he = he + 1;
            if (mem[13'h74C] !== 32'hA4A8BE8A) he = he + 1;
            if (mem[13'h74D] !== 32'h0F502F97) he = he + 1;
            if (mem[13'h74E] !== 32'h7BF4F348) he = he + 1;
            if (mem[13'h74F] !== 32'hE0049DBE) he = he + 1;
            if (mem[13'h750] !== 32'hC0E03FA1) he = he + 1;
            if (he != 0) begin $display("FAIL hensel17 mismatches=%0d", he); errors = errors + 1; end
            else $display("PASS hensel17_words");
        end
        // MODINV 1-word
        mem[13'h620] = 32'h12345679; mem[13'h621] = 32'h01234567;
        scmd(6'd8, 13'h621, 13'h620, 13'h622, 14'd1, 2'b00);
        if (mem[13'h622] !== 32'h0E28B507) begin
            $display("FAIL modinv1 %08x", mem[13'h622]); errors = errors + 1; end
        // MCONST 1-word
        mem[13'h624] = 32'h12345679; mem[13'h626] = 32'h0; mem[13'h627] = 32'h0;
        g_opext = 13'h624;
        scmd(6'd3, 13'h626, 13'h627, 13'h625, 14'd1, 2'b00);
        if (mem[13'h625] !== 32'h0E61CC37) begin
            $display("FAIL mmul_mconst %08x", mem[13'h625]); errors = errors + 1; end
        g_opext = 13'h0;
        // MULLO 4-word and 1-word
        mem[13'h630] = 32'h76543210; mem[13'h631] = 32'hFEDCBA98;
        mem[13'h632] = 32'h89ABCDEF; mem[13'h633] = 32'h01234567;
        mem[13'h634] = 32'h9ABCDEF0; mem[13'h635] = 32'h12345678;
        mem[13'h636] = 32'h87654321; mem[13'h637] = 32'h0FEDCBA9;
        scmd(6'd10, 13'h630, 13'h634, 13'h638, 14'd4, 2'b00);
        if (mem[13'h638] !== 32'h5618CF00 || mem[13'h639] !== 32'h236D88FE ||
            mem[13'h63A] !== 32'h60EC6A42 || mem[13'h63B] !== 32'hAA6C8761) begin
            $display("FAIL mullo4 %08x %08x %08x %08x", mem[13'h638], mem[13'h639], mem[13'h63A], mem[13'h63B]);
            errors = errors + 1;
        end
        mem[13'h640] = 32'hFFFFFFFF; mem[13'h641] = 32'hFFFFFFFF;
        scmd(6'd10, 13'h640, 13'h641, 13'h642, 14'd1, 2'b00);
        if (mem[13'h642] !== 32'h00000001) begin
            $display("FAIL mullo1 %08x", mem[13'h642]); errors = errors + 1; end
        if (errors == 0) $display("PASS scalar_big_vec");

        if (errors == 0) $display("SCALAR TESTS PASSED"); else $display("SCALAR TESTS FAILED: %0d errors", errors);
        $finish;
    end
    initial begin #2000000; $display("TIMEOUT"); $finish; end
endmodule
