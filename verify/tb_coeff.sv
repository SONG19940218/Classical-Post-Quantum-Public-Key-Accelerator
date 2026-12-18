`timescale 1ns/1ps
module tb_coeff;
    reg clk, rst_n;
    initial clk = 0;
    always #5 clk = ~clk;
    integer errors;

    reg         cmd_valid;
    wire        cmd_ready;
    reg  [3:0]  cmd_op;
    reg  [12:0] cmd_opa, cmd_opb, cmd_opr;
    reg  [9:0]  cmd_len;
    reg  [7:0]  cmd_param;
    wire        rsp_done;
    wire [1:0]  rsp_error;
    wire        mem_req, mem_gnt;
    wire        mem_we;
    wire [12:0] mem_addr;
    wire [3:0]  mem_be;
    wire [31:0] mem_wdata;
    reg  [31:0] mem_rdata;
    reg         stream_valid;
    wire        stream_ready;
    reg  [63:0] stream_data;
    reg  [7:0]  stream_keep;
    reg         stream_last;
    reg  [7:0]  protect;
    wire [3:0]  fault;

    wire [3:0]   vec_req_valid;
    reg  [3:0]   vec_req_ready;
    wire [3:0]   vec_we;
    wire [51:0]  vec_addr;
    wire [15:0]  vec_be;
    wire [127:0] vec_wdata;
    reg  [3:0]   vec_rsp_valid;
    wire [3:0]   vec_rsp_ready;
    reg  [127:0] vec_rsp_rdata;
    reg  [31:0]  vq_data [0:15];
    reg  [1:0]   vq_wptr [0:3];
    reg  [1:0]   vq_rptr [0:3];
    reg  [2:0]   vq_cnt [0:3];
    integer ql;
    integer cyc;
    reg [63:0] stream_beats [0:31];
    reg [1279:0] uni_bits;
    integer sb_i, tb_b, tb_j, tb_p0, tb_p1, tb_exp, tb_tmp;
    reg [3:0] tb_nv;
    integer pj, pk, pb, pc, pci, pbo, perr;
    reg [31:0] pw;
    initial cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    reg [31:0] mem [0:8191];
    assign mem_gnt = mem_req;
    always @(*) mem_rdata = mem[mem_addr];
    always @(posedge clk) begin
        if (mem_req && mem_gnt && mem_we) begin
            if (mem_be[0]) mem[mem_addr][7:0]   <= mem_wdata[7:0];
            if (mem_be[1]) mem[mem_addr][15:8]  <= mem_wdata[15:8];
            if (mem_be[2]) mem[mem_addr][23:16] <= mem_wdata[23:16];
            if (mem_be[3]) mem[mem_addr][31:24] <= mem_wdata[31:24];
        end
    end

    always @(*)
    begin
        vec_req_ready = 4'hF;
        vec_rsp_valid = 4'h0;
        vec_rsp_rdata = 128'h0;
        for (ql = 0; ql < 4; ql = ql + 1)
        begin
            if (vq_cnt[ql] != 3'd0)
            begin
                vec_rsp_valid[ql] = 1'b1;
                vec_rsp_rdata[ql*32 +: 32] = vq_data[ql*4 + vq_rptr[ql]];
            end
        end
    end

    always @(posedge clk)
    begin
        for (ql = 0; ql < 4; ql = ql + 1)
        begin
            if (vec_req_valid[ql] && vec_req_ready[ql])
            begin
                if (vec_we[ql]) begin
                    if (vec_be[ql*4+0]) mem[vec_addr[ql*13 +: 13]][7:0]   <= vec_wdata[ql*32 +: 8];
                    if (vec_be[ql*4+1]) mem[vec_addr[ql*13 +: 13]][15:8]  <= vec_wdata[ql*32+8 +: 8];
                    if (vec_be[ql*4+2]) mem[vec_addr[ql*13 +: 13]][23:16] <= vec_wdata[ql*32+16 +: 8];
                    if (vec_be[ql*4+3]) mem[vec_addr[ql*13 +: 13]][31:24] <= vec_wdata[ql*32+24 +: 8];
                end
                else begin
                    vq_data[ql*4 + vq_wptr[ql]] <= mem[vec_addr[ql*13 +: 13]];
                    vq_wptr[ql] <= vq_wptr[ql] + 2'd1;
                end
            end
            if (vec_rsp_valid[ql] && vec_rsp_ready[ql])
                vq_rptr[ql] <= vq_rptr[ql] + 2'd1;
            vq_cnt[ql] <= vq_cnt[ql]
                + ((vec_req_valid[ql] && vec_req_ready[ql] && !vec_we[ql]) ? 3'd1 : 3'd0)
                - ((vec_rsp_valid[ql] && vec_rsp_ready[ql]) ? 3'd1 : 3'd0);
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

    pka_coeff_unit #(.MEM_AW(13)) u_dut (
        .clk(clk), .rst_n(rst_n),
        .s_cmd_valid(cmd_valid), .s_cmd_ready(cmd_ready), .s_cmd_op(cmd_op),
        .s_cmd_opa(cmd_opa), .s_cmd_opb(cmd_opb), .s_cmd_opr(cmd_opr),
        .s_cmd_len(cmd_len), .s_cmd_param(cmd_param),
        .m_rsp_done(rsp_done), .m_rsp_error(rsp_error),
        .m_mem_req(mem_req), .m_mem_gnt(mem_gnt), .m_mem_we(mem_we),
        .m_mem_addr(mem_addr), .m_mem_be(mem_be), .m_mem_wdata(mem_wdata), .m_mem_rdata(mem_rdata),
        .m_vec_req_valid(vec_req_valid), .m_vec_req_ready(vec_req_ready),
        .m_vec_we(vec_we), .m_vec_addr(vec_addr), .m_vec_be(vec_be),
        .m_vec_wdata(vec_wdata), .m_vec_rsp_valid(vec_rsp_valid),
        .m_vec_rsp_ready(vec_rsp_ready), .m_vec_rsp_rdata(vec_rsp_rdata),
        .s_stream_valid(stream_valid), .s_stream_ready(stream_ready), .s_stream_data(stream_data),
        .s_stream_keep(stream_keep), .s_stream_last(stream_last),
        .m_fault(fault),
        .arith_req_valid(arith_req_valid), .arith_req_ready(arith_req_ready_all[0]),
        .arith_op(arith_op), .arith_mod_sel(arith_mod_sel), .arith_aux_d(arith_aux_d),
        .arith_a(arith_a), .arith_b(arith_b), .arith_rsp_data(arith_rsp_all)
    );

    task automatic coeff_cmd(input [3:0] op, input [12:0] a, input [12:0] b, input [12:0] r, input [9:0] len, input [7:0] param, input [1:0] exp_err);
    integer guard;
    integer t0;
    begin
        @(negedge clk);
        while (!cmd_ready) @(negedge clk);
        cmd_op = op; cmd_opa = a; cmd_opb = b; cmd_opr = r; cmd_len = len; cmd_param = param; cmd_valid = 1;
        @(posedge clk);
        @(negedge clk); cmd_valid = 0;
        t0 = cyc;
        guard = 0;
        while (!rsp_done && guard < 5000) begin @(negedge clk); guard = guard + 1; end
        if (!rsp_done) begin
            $display("FAIL coeff_cmd timeout op=%0d state=%0d fb=%0d lb=%0d rc=%0d,%0d,%0d,%0d sm=%b reqv=%b reqr=%b rspv=%b rspr=%b qc=%0d,%0d,%0d,%0d",
                op, u_dut.state, u_dut.fast_batches_r, u_dut.fast_load_batch_r,
                u_dut.fast_load_recv_cnt[0], u_dut.fast_load_recv_cnt[1],
                u_dut.fast_load_recv_cnt[2], u_dut.fast_load_recv_cnt[3],
                u_dut.fast_sent_mask_r, vec_req_valid, vec_req_ready,
                vec_rsp_valid, vec_rsp_ready, vq_cnt[0], vq_cnt[1], vq_cnt[2], vq_cnt[3]);
            errors = errors + 1;
        end
        else if (rsp_error !== exp_err) begin
            $display("FAIL coeff_cmd op=%0d err=%0d exp=%0d", op, rsp_error, exp_err); errors = errors + 1;
        end else $display("PASS coeff_cmd op=%0d err=%0d cycles=%0d", op, rsp_error, cyc - t0);
        while (rsp_done) @(negedge clk);
    end
    endtask

    integer i;
    integer mism;

    task automatic coeff_fast_case(input [3:0] op, input [12:0] a, input [12:0] b,
                                   input [12:0] r, input [9:0] len, input [7:0] param);
    integer j;
    integer bad;
    reg [63:0] q, d, qm, qr, aw, bw, ex, t;
    reg [31:0] expw;
    begin
        for (j = 0; j < len; j = j + 1) begin
            mem[a + j] = (j * 37 + 5 + op) % 90001;
            mem[b + j] = (j * 53 + 11) % 90001;
            mem[r + j] = 32'h0;
        end
        coeff_cmd(op, a, b, r, len, param, 2'b00);
        if (param[1:0] == 2'd0) q = 64'd3329;
        else if (param[1:0] == 2'd1) q = 64'd8380417;
        else if (param[1:0] == 2'd2) q = 64'd12289;
        else q = 64'd65537;
        d = {60'd0, param[5:2]};
        if (d == 64'd0) d = 64'd1;
        qm = (64'd1 << d) - 64'd1;
        qr = (d == 64'd0) ? 64'd0 : (64'd1 << (d - 64'd1));
        bad = 0;
        for (j = 0; j < len; j = j + 1) begin
            aw = {32'd0, mem[a + j]};
            bw = {32'd0, mem[b + j]};
            ex = aw;
            case (op)
            4'd0: begin
                t = (aw % q) + (bw % q);
                ex = (t >= q) ? (t - q) : t;
            end
            4'd1: begin
                t = (aw % q) + q - (bw % q);
                ex = (t >= q) ? (t - q) : t;
            end
            4'd2: begin
                t = aw % q;
                ex = (t == 64'd0) ? 64'd0 : (q - t);
            end
            4'd3: ex = aw % q;
            4'd4: ex = ((aw % q) * (bw % q)) % q;
            4'd5: ex = ((((aw % q) << d) + (q >> 1)) / q) & qm;
            4'd6: ex = (((aw & qm) * q) + qr) >> d;
            4'd7: ex = (aw + qr) >> d;
            4'd8: begin
                t = (aw + qr) >> d;
                ex = aw - (t << d);
            end
            4'd9: ex = (aw > bw) ? 64'd1 : 64'd0;
            4'd10: ex = (aw != 64'd0) ? bw : 64'd0;
            4'd15: ex = aw;
            default: ex = aw;
            endcase
            expw = ex[31:0];
            if (mem[r + j] !== expw) begin
                if (bad < 3)
                    $display("FAST_MISMATCH op=%0d idx=%0d got=%08x exp=%08x a=%08x b=%08x",
                             op, j, mem[r + j], expw, mem[a+j], mem[b+j]);
                bad = bad + 1;
            end
        end
        if (bad != 0) begin
            $display("FAIL coeff_fast_case op=%0d len=%0d mism=%0d", op, len, bad);
            errors = errors + 1;
        end else
            $display("PASS coeff_fast_case op=%0d len=%0d", op, len);
    end
    endtask
    initial begin
        errors = 0;
        rst_n = 0;
        cmd_valid = 0; cmd_op = 0; cmd_opa = 0; cmd_opb = 0; cmd_opr = 0; cmd_len = 0; cmd_param = 0;
        stream_valid = 0; stream_data = 0; stream_keep = 0; stream_last = 0;
        protect = 8'h0F;
        for (i = 0; i < 8192; i = i + 1) mem[i] = 32'h0;
        for (i = 0; i < 16; i = i + 1) vq_data[i] = 32'h0;
        for (i = 0; i < 4; i = i + 1) begin vq_wptr[i] = 0; vq_rptr[i] = 0; vq_cnt[i] = 0; end
        repeat (4) @(posedge clk);
        @(negedge clk); rst_n = 1;
        repeat (8) @(posedge clk);

        // ADD mod 3329
        mem[13'h100]=32'd3328; mem[13'h101]=32'd100; mem[13'h102]=32'd3329; mem[13'h103]=32'd0;
        mem[13'h110]=32'd1;    mem[13'h111]=32'd200; mem[13'h112]=32'd5;    mem[13'h113]=32'd0;
        coeff_cmd(4'd0, 13'h100, 13'h110, 13'h120, 10'd4, 8'h00, 2'b00);
        if (mem[13'h120]!==32'd0 || mem[13'h121]!==32'd300 || mem[13'h122]!==32'd5 || mem[13'h123]!==32'd0) begin
            $display("FAIL coeff_add %0d %0d %0d %0d", mem[13'h120], mem[13'h121], mem[13'h122], mem[13'h123]); errors = errors + 1;
        end else $display("PASS coeff_add");

        // SUB mod 3329
        mem[13'h100]=32'd100; mem[13'h101]=32'd200;
        mem[13'h110]=32'd200; mem[13'h111]=32'd100;
        coeff_cmd(4'd1, 13'h100, 13'h110, 13'h120, 10'd2, 8'h00, 2'b00);
        if (mem[13'h120]!==32'd3229 || mem[13'h121]!==32'd100) begin
            $display("FAIL coeff_sub %0d %0d", mem[13'h120], mem[13'h121]); errors = errors + 1;
        end else $display("PASS coeff_sub");

        // NEG
        mem[13'h100]=32'd5; mem[13'h101]=32'd0; mem[13'h102]=32'd3329;
        coeff_cmd(4'd2, 13'h100, 13'h0, 13'h120, 10'd3, 8'h00, 2'b00);
        if (mem[13'h120]!==32'd3324 || mem[13'h121]!==32'd0 || mem[13'h122]!==32'd0) begin
            $display("FAIL coeff_neg %0d %0d %0d", mem[13'h120], mem[13'h121], mem[13'h122]); errors = errors + 1;
        end else $display("PASS coeff_neg");

        // REDUCE
        mem[13'h100]=32'd6659;
        coeff_cmd(4'd3, 13'h100, 13'h0, 13'h120, 10'd1, 8'h00, 2'b00);
        if (mem[13'h120]!==32'd1) begin $display("FAIL coeff_reduce %0d", mem[13'h120]); errors = errors + 1; end
        else $display("PASS coeff_reduce");

        // MUL
        mem[13'h100]=32'd100; mem[13'h110]=32'd200;
        coeff_cmd(4'd4, 13'h100, 13'h110, 13'h120, 10'd1, 8'h00, 2'b00);
        if (mem[13'h120]!==32'd26) begin $display("FAIL coeff_mul %0d", mem[13'h120]); errors = errors + 1; end
        else $display("PASS coeff_mul");

        // COPY
        mem[13'h100]=32'hABCD1234; mem[13'h101]=32'h55667788;
        coeff_cmd(4'd15, 13'h100, 13'h0, 13'h140, 10'd2, 8'h00, 2'b00);
        if (mem[13'h140]!==32'hABCD1234 || mem[13'h141]!==32'h55667788) begin
            $display("FAIL coeff_copy %08x %08x", mem[13'h140], mem[13'h141]); errors = errors + 1;
        end else $display("PASS coeff_copy");

        // MAKEHINT: a > b -> 1 else 0
        mem[13'h100]=5; mem[13'h101]=5; mem[13'h102]=6;
        mem[13'h110]=4; mem[13'h111]=5; mem[13'h112]=2;
        coeff_cmd(4'd9, 13'h100, 13'h110, 13'h120, 10'd3, 8'h00, 2'b00);
        if (mem[13'h120]!==1 || mem[13'h121]!==0 || mem[13'h122]!==1) begin
            $display("FAIL coeff_makehint %0d %0d %0d", mem[13'h120], mem[13'h121], mem[13'h122]); errors = errors + 1;
        end else $display("PASS coeff_makehint");

        // USEHINT
        mem[13'h100]=0; mem[13'h101]=1;
        mem[13'h110]=123; mem[13'h111]=456;
        coeff_cmd(4'd10, 13'h100, 13'h110, 13'h120, 10'd2, 8'h00, 2'b00);
        if (mem[13'h120]!==0 || mem[13'h121]!==456) begin
            $display("FAIL coeff_usehint %0d %0d", mem[13'h120], mem[13'h121]); errors = errors + 1;
        end else $display("PASS coeff_usehint");

        // PACK width4, 8 coeffs -> 1 word 0x87654321
        for (i = 0; i < 8; i = i + 1) mem[13'h200+i] = i + 1;
        coeff_cmd(4'd13, 13'h200, 13'h0, 13'h240, 10'd8, 8'h10, 2'b00); // param[5:2]=4 -> 0x10
        if (mem[13'h240]!==32'h87654321) begin $display("FAIL coeff_pack %08x", mem[13'h240]); errors = errors + 1; end
        else $display("PASS coeff_pack");
        for (i = 0; i < 8; i = i + 1) mem[13'h260+i] = 32'h0;
        coeff_cmd(4'd14, 13'h240, 13'h0, 13'h260, 10'd8, 8'h10, 2'b00);
        if (mem[13'h260]!==1 || mem[13'h261]!==2 || mem[13'h262]!==3 || mem[13'h263]!==4 ||
            mem[13'h264]!==5 || mem[13'h265]!==6 || mem[13'h266]!==7 || mem[13'h267]!==8) begin
            $display("FAIL coeff_unpack %0d %0d %0d %0d %0d %0d %0d %0d",
                mem[13'h260], mem[13'h261], mem[13'h262], mem[13'h263], mem[13'h264], mem[13'h265], mem[13'h266], mem[13'h267]);
            errors = errors + 1;
        end else $display("PASS coeff_unpack");

        // Multi-chunk PACK/UNPACK width=15 len=600
        for (pj = 0; pj < 600; pj = pj + 1)
            mem[13'h000 + pj] = ((pj * 97 + 13) & 32'h7FFF);
        coeff_cmd(4'd13, 13'h000, 13'h0, 13'h400, 10'd600, 8'h3C, 2'b00);
        perr = 0;
        for (pk = 0; pk < 282; pk = pk + 1) begin
            pw = 32'h0;
            for (pb = 0; pb < 32; pb = pb + 1) begin
                pc = pk * 32 + pb;
                if (pc < 600 * 15) begin
                    pci = pc / 15;
                    pbo = pc % 15;
                    pw[pb] = (mem[13'h000 + pci] >> pbo) & 1'b1;
                end
            end
            if (mem[13'h400 + pk] !== pw) perr = perr + 1;
        end
        if (perr != 0) begin $display("FAIL coeff_pack600 mism=%0d", perr); errors = errors + 1; end
        else $display("PASS coeff_pack600");
        for (pj = 0; pj < 600; pj = pj + 1) mem[13'h800 + pj] = 32'h0;
        coeff_cmd(4'd14, 13'h400, 13'h0, 13'h800, 10'd600, 8'h3C, 2'b00);
        perr = 0;
        for (pj = 0; pj < 600; pj = pj + 1)
            if (mem[13'h800 + pj] !== (mem[13'h000 + pj] & 32'h7FFF)) perr = perr + 1;
        if (perr != 0) begin $display("FAIL coeff_unpack600 mism=%0d", perr); errors = errors + 1; end
        else $display("PASS coeff_unpack600");

        // CBD eta=2 len4: stream nibbles 6,3,1,F -> [0,2,1,0]
        stream_valid = 1; stream_data = 64'h000000000000F136; stream_keep = 8'hFF; stream_last = 1;
        coeff_cmd(4'd11, 13'h0, 13'h0, 13'h280, 10'd4, 8'h08, 2'b00); // param[5:2]=2 => 0x08
        stream_valid = 0;
        if (mem[13'h280]!==0 || mem[13'h281]!==2 || mem[13'h282]!==1 || mem[13'h283]!==0) begin
            $display("FAIL coeff_cbd %0d %0d %0d %0d", mem[13'h280], mem[13'h281], mem[13'h282], mem[13'h283]); errors = errors + 1;
        end else $display("PASS coeff_cbd");

        // Multi-chunk CBD eta=2 len=301 (partial tail + 19 stream beats)
        for (sb_i = 0; sb_i < 19; sb_i = sb_i + 1)
            stream_beats[sb_i] = 64'hF0E1_D2C3_B4A5_9687 ^ (sb_i * 64'h0102_0304_0506_0708);
        @(negedge clk);
        stream_valid = 1; stream_data = stream_beats[0]; stream_keep = 8'hFF; stream_last = 0;
        fork
            begin : drv_cbd301
                tb_b = 0;
                while (tb_b < 19) begin
                    @(posedge clk);
                    if (stream_ready) begin
                        tb_b = tb_b + 1;
                        @(negedge clk);
                        if (tb_b < 19) stream_data = stream_beats[tb_b];
                    end else @(negedge clk);
                end
                stream_valid = 0;
            end
            begin
                coeff_cmd(4'd11, 13'h0, 13'h0, 13'hd00, 10'd301, 8'h08, 2'b00);
            end
        join
        tb_tmp = 0;
        for (tb_j = 0; tb_j < 301; tb_j = tb_j + 1) begin
            tb_nv = (stream_beats[tb_j / 16] >> ((tb_j % 16) * 4)) & 4'hF;
            tb_p0 = ((tb_nv[1:0] == 2'd3) ? 2 : ((tb_nv[1:0] == 2'd0) ? 0 : 1));
            tb_p1 = ((tb_nv[3:2] == 2'd3) ? 2 : ((tb_nv[3:2] == 2'd0) ? 0 : 1));
            tb_exp = (tb_p0 >= tb_p1) ? (tb_p0 - tb_p1) : (3329 + tb_p0 - tb_p1);
            if (mem[13'hd00 + tb_j] !== tb_exp) tb_tmp = tb_tmp + 1;
        end
        if (tb_tmp != 0) begin
            $display("FAIL coeff_cbd_fast301 mism=%0d", tb_tmp); errors = errors + 1;
        end else $display("PASS coeff_cbd_fast301");

        // Uniform q=65537 len=50 using constructed 23-bit stream values
        uni_bits = 1280'h0;
        for (tb_j = 0; tb_j < 50; tb_j = tb_j + 1) begin
            tb_exp = (tb_j * 131 + 7) % 65537;
            uni_bits[tb_j * 23 +: 23] = tb_exp[22:0];
        end
        for (sb_i = 0; sb_i < 18; sb_i = sb_i + 1)
            stream_beats[sb_i] = uni_bits[sb_i * 64 +: 64];
        @(negedge clk);
        stream_valid = 1; stream_data = stream_beats[0]; stream_keep = 8'hFF; stream_last = 0;
        fork
            begin : drv_unif50
                tb_b = 0;
                while (tb_b < 18) begin
                    @(posedge clk);
                    if (stream_ready) begin
                        tb_b = tb_b + 1;
                        @(negedge clk);
                        if (tb_b < 18) stream_data = stream_beats[tb_b];
                    end else @(negedge clk);
                end
                stream_valid = 0;
            end
            begin
                coeff_cmd(4'd12, 13'h0, 13'h0, 13'he00, 10'd50, 8'h03, 2'b00);
            end
        join
        tb_tmp = 0;
        for (tb_j = 0; tb_j < 50; tb_j = tb_j + 1) begin
            tb_exp = (tb_j * 131 + 7) % 65537;
            if (mem[13'he00 + tb_j] !== tb_exp) tb_tmp = tb_tmp + 1;
        end
        if (tb_tmp != 0) begin
            $display("FAIL coeff_uniform_fast50 mism=%0d", tb_tmp); errors = errors + 1;
        end else $display("PASS coeff_uniform_fast50");

        // Fast path 256-coeff ADD and MUL
        for (i = 0; i < 256; i = i + 1) begin
            mem[13'h400+i] = (i * 13 + 7) % 3329;
            mem[13'h500+i] = (i * 17 + 11) % 3329;
        end
        coeff_cmd(4'd0, 13'h400, 13'h500, 13'h600, 10'd256, 8'h00, 2'b00);
        mism = 0;
        for (i = 0; i < 256; i = i + 1) begin
            if (mem[13'h600+i] !== ((mem[13'h400+i] + mem[13'h500+i]) % 3329)) mism = mism + 1;
        end
        if (mism != 0) begin $display("FAIL coeff_fast_add256 mism=%0d", mism); errors = errors + 1; end
        else $display("PASS coeff_fast_add256");
        coeff_cmd(4'd4, 13'h400, 13'h500, 13'h700, 10'd256, 8'h00, 2'b00);
        mism = 0;
        for (i = 0; i < 256; i = i + 1) begin
            if (mem[13'h700+i] !== ((mem[13'h400+i] * mem[13'h500+i]) % 3329)) mism = mism + 1;
        end
        if (mism != 0) begin $display("FAIL coeff_fast_mul256 mism=%0d", mism); errors = errors + 1; end
        else $display("PASS coeff_fast_mul256");

        // Exhaustive 256-coeff fast-path functional checks over all supported ops
        coeff_fast_case(4'd0,  13'h400, 13'h800, 13'hC00, 10'd256, 8'h00);
        coeff_fast_case(4'd1,  13'h400, 13'h800, 13'hC00, 10'd256, 8'h00);
        coeff_fast_case(4'd2,  13'h400, 13'h800, 13'hC00, 10'd256, 8'h00);
        coeff_fast_case(4'd3,  13'h400, 13'h800, 13'hC00, 10'd256, 8'h00);
        coeff_fast_case(4'd4,  13'h400, 13'h800, 13'hC00, 10'd256, 8'h00);
        coeff_fast_case(4'd5,  13'h400, 13'h800, 13'hC00, 10'd256, 8'h08);
        coeff_fast_case(4'd6,  13'h400, 13'h800, 13'hC00, 10'd256, 8'h08);
        coeff_fast_case(4'd7,  13'h400, 13'h800, 13'hC00, 10'd256, 8'h08);
        coeff_fast_case(4'd8,  13'h400, 13'h800, 13'hC00, 10'd256, 8'h08);
        coeff_fast_case(4'd9,  13'h400, 13'h800, 13'hC00, 10'd256, 8'h00);
        coeff_fast_case(4'd10, 13'h400, 13'h800, 13'hC00, 10'd256, 8'h00);
        coeff_fast_case(4'd15, 13'h400, 13'h800, 13'hC00, 10'd256, 8'h00);
        // Multi-chunk (512) checks to exercise chunk offset reload
        coeff_fast_case(4'd0,  13'h400, 13'h800, 13'hC00, 10'd512, 8'h00);
        coeff_fast_case(4'd4,  13'h400, 13'h800, 13'hC00, 10'd512, 8'h00);
        coeff_fast_case(4'd15, 13'h400, 13'h800, 13'hC00, 10'd512, 8'h00);

        // len=0 error 2
        coeff_cmd(4'd0, 13'h100, 13'h110, 13'h120, 10'd0, 8'h00, 2'b10);

        if (errors == 0) $display("COEFF TESTS PASSED");
        else $display("COEFF TESTS FAILED: %0d errors", errors);
        $finish;
    end
    initial begin #2000000; $display("TIMEOUT"); $finish; end
endmodule