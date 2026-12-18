`timescale 1ns/1ps
module tb_std_coeff;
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
    integer fd, k, q, rc, pass_cnt, fail_cnt, e0, sb_idx;
    string nm, af, bf, ef, sf;
    integer op_i, len_i, param_i, err_i, al_i, bl_i, el_i, beats_i;
    reg [31:0] tmp [0:2047];
    reg [31:0] strm_words [0:4095];
    reg [63:0] sbeats [0:2047];
    reg cmd_finished;
    integer bs;
    initial begin
        errors = 0; pass_cnt = 0; fail_cnt = 0;
        rst_n = 0; cmd_valid = 0; cmd_op = 0; cmd_opa = 0; cmd_opb = 0; cmd_opr = 0; cmd_len = 0; cmd_param = 0;
        stream_valid = 0; stream_data = 0; stream_keep = 0; stream_last = 0;
        protect = 8'h0F;
        for (i = 0; i < 8192; i = i + 1) mem[i] = 32'h0;
        for (i = 0; i < 16; i = i + 1) vq_data[i] = 32'h0;
        for (i = 0; i < 4; i = i + 1) begin vq_wptr[i] = 0; vq_rptr[i] = 0; vq_cnt[i] = 0; end
        repeat (4) @(posedge clk); @(negedge clk); rst_n = 1; repeat (8) @(posedge clk);
        fd = $fopen("verify/standard/vectors/gen/coeff_manifest.txt", "r");
        rc = $fgets(nm, fd);
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%s %d %d %d %d %s %d %s %d %s %d\n",
                         nm, op_i, len_i, param_i, err_i, af, al_i, bf, bl_i, ef, el_i);
            if (rc != 11) begin if (rc > 0) $display("WARN coeff parse rc=%0d", rc); continue; end
            if (nm.substr(0,0) == "#") continue;
            for (k = 0; k < 8192; k = k + 1) mem[k] = 32'h0;
            if (af != "-") begin
                for (q = 0; q < 2048; q = q + 1) tmp[q] = 32'h0;
                $readmemh($sformatf("verify/standard/vectors/gen/%s", af), tmp);
                for (q = 0; q < al_i; q = q + 1) mem[13'h100 + q] = tmp[q];
            end
            if (bf != "-") begin
                for (q = 0; q < 2048; q = q + 1) tmp[q] = 32'h0;
                $readmemh($sformatf("verify/standard/vectors/gen/%s", bf), tmp);
                for (q = 0; q < bl_i; q = q + 1) mem[13'h200 + q] = tmp[q];
            end
            e0 = errors;
            coeff_cmd(op_i[3:0], 13'h100, 13'h200, 13'h400, len_i[9:0], param_i[7:0], err_i[1:0]);
            mism = errors - e0;
            if (el_i > 0) begin
                for (q = 0; q < 2048; q = q + 1) tmp[q] = 32'h0;
                $readmemh($sformatf("verify/standard/vectors/gen/%s", ef), tmp);
                for (q = 0; q < el_i; q = q + 1)
                    if (mem[13'h400 + q] !== tmp[q]) begin
                        if (mism < 8) $display("  MISMATCH %s [%0d] got=%08x exp=%08x", nm, q, mem[13'h400 + q], tmp[q]);
                        mism = mism + 1;
                    end
            end
            if (mism == 0) begin $display("STD_PASS coeff %s", nm); pass_cnt = pass_cnt + 1; end
            else begin $display("STD_FAIL coeff %s mism=%0d", nm, mism); fail_cnt = fail_cnt + 1; errors = errors + 1; end
        end
        $fclose(fd);
        // Stream-fed ops (CBD / uniform sampler)
        fd = $fopen("verify/standard/vectors/gen/coeff_stream_manifest.txt", "r");
        rc = $fgets(nm, fd);
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%s %d %d %d %s %d %s\n", nm, op_i, len_i, param_i, sf, beats_i, ef);
            if (rc != 7) begin if (rc > 0) $display("WARN stream parse rc=%0d", rc); continue; end
            if (nm.substr(0,0) == "#") continue;
            for (k = 0; k < 8192; k = k + 1) mem[k] = 32'h0;
            for (q = 0; q < 4096; q = q + 1) strm_words[q] = 32'h0;
            $readmemh($sformatf("verify/standard/vectors/gen/%s", sf), strm_words);
            for (bs = 0; bs < beats_i; bs = bs + 1)
                sbeats[bs] = {strm_words[2*bs+1], strm_words[2*bs]};
            @(negedge clk); rst_n = 0; stream_valid = 0;
            repeat (4) @(posedge clk); @(negedge clk); rst_n = 1;
            repeat (8) @(posedge clk);
            sb_idx = 0; cmd_finished = 0;
            fork
                begin : cmd_thread
                    e0 = errors;
                    coeff_cmd(op_i[3:0], 13'h000, 13'h000, 13'h400, len_i[9:0], param_i[7:0], err_i[1:0]);
                    cmd_finished = 1;
                end
                begin : drv_thread
                    @(negedge clk);
                    stream_valid = 1; stream_data = sbeats[0]; stream_keep = 8'hFF;
                    stream_last = (beats_i == 1);
                    while ((sb_idx < beats_i) && !cmd_finished) begin
                        @(posedge clk);
                        if (stream_valid && stream_ready) begin
                            sb_idx = sb_idx + 1;
                            @(negedge clk);
                            if (sb_idx < beats_i) begin
                                stream_data = sbeats[sb_idx];
                                stream_last = (sb_idx + 1 == beats_i);
                            end else begin
                                stream_valid = 0;
                            end
                        end else @(negedge clk);
                    end
                    @(negedge clk); stream_valid = 0;
                end
            join
            mism = errors - e0;
            for (q = 0; q < 2048; q = q + 1) tmp[q] = 32'h0;
            $readmemh($sformatf("verify/standard/vectors/gen/%s", ef), tmp);
            for (q = 0; q < len_i; q = q + 1)
                if (mem[13'h400 + q] !== tmp[q]) begin
                    if (mism < 8) $display("  MISMATCH %s [%0d] got=%08x exp=%08x", nm, q, mem[13'h400 + q], tmp[q]);
                    mism = mism + 1;
                end
            if (mism == 0) begin $display("STD_PASS coeff %s", nm); pass_cnt = pass_cnt + 1; end
            else begin $display("STD_FAIL coeff %s mism=%0d", nm, mism); fail_cnt = fail_cnt + 1; errors = errors + 1; end
        end
        $fclose(fd);
        $display("STD_SUMMARY coeff pass=%0d fail=%0d errors=%0d", pass_cnt, fail_cnt, errors);
        $finish;
    end
    initial begin #20000000; $display("TIMEOUT"); $finish; end
endmodule
