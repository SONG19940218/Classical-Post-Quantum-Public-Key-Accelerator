`timescale 1ns/1ps
module tb_std_fft;
    reg clk, rst_n;
    initial clk = 0;
    always #5 clk = ~clk;
    integer errors;
    integer cyc;
    initial cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    reg         cmd_valid;
    wire        cmd_ready;
    reg  [2:0]  cmd_op;
    reg  [12:0] cmd_opa, cmd_opb, cmd_opr;
    reg  [9:0]  cmd_len;
    reg  [7:0]  cmd_param;
    wire        rsp_done;
    wire [1:0]  rsp_error;
    wire [1:0]  mem_req_valid;
    reg  [1:0]  mem_req_ready;
    wire [1:0]  mem_we;
    wire [25:0] mem_addr;
    wire [7:0]  mem_be;
    wire [63:0] mem_wdata;
    reg  [1:0]  mem_rsp_valid;
    wire [1:0]  mem_rsp_ready;
    reg  [63:0] mem_rsp_rdata;
    reg  [7:0]  protect;
    wire [3:0]  fault;

    reg [31:0] mem [0:8191];
    reg [31:0] q_data [0:7];
    reg [1:0]  q_wptr [0:1];
    reg [1:0]  q_rptr [0:1];
    reg [2:0]  q_cnt [0:1];
    integer qi;
    integer ql;

    always @(*)
    begin
        mem_req_ready = 2'b11;
        mem_rsp_valid = 2'b00;
        mem_rsp_rdata = 64'h0;
        for (ql = 0; ql < 2; ql = ql + 1)
        begin
            if (q_cnt[ql] != 3'd0)
            begin
                mem_rsp_valid[ql] = 1'b1;
                if (ql == 0)
                    mem_rsp_rdata[31:0] = q_data[q_rptr[0]];
                else
                    mem_rsp_rdata[63:32] = q_data[4 + q_rptr[1]];
            end
        end
    end

    always @(posedge clk)
    begin
        for (ql = 0; ql < 2; ql = ql + 1)
        begin
            if (mem_req_valid[ql] && mem_req_ready[ql])
            begin
                if (mem_we[ql])
                    mem[mem_addr[ql*13 +: 13]] <= mem_wdata[ql*32 +: 32];
                else
                begin
                    q_data[ql*4 + q_wptr[ql]] <= mem[mem_addr[ql*13 +: 13]];
                    q_wptr[ql] <= q_wptr[ql] + 2'd1;
                end
            end
            if (mem_rsp_valid[ql] && mem_rsp_ready[ql])
                q_rptr[ql] <= q_rptr[ql] + 2'd1;
            q_cnt[ql] <= q_cnt[ql]
                + ((mem_req_valid[ql] && mem_req_ready[ql] && !mem_we[ql]) ? 3'd1 : 3'd0)
                - ((mem_rsp_valid[ql] && mem_rsp_ready[ql]) ? 3'd1 : 3'd0);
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

    pka_fft_unit #(.DATA_W(32), .MEM_AW(13), .FFT_LANES(2)) u_dut (
        .clk(clk), .rst_n(rst_n),
        .s_cmd_valid(cmd_valid), .s_cmd_ready(cmd_ready), .s_cmd_op(cmd_op),
        .s_cmd_opa(cmd_opa), .s_cmd_opb(cmd_opb), .s_cmd_opr(cmd_opr),
        .s_cmd_len(cmd_len), .s_cmd_param(cmd_param),
        .m_rsp_done(rsp_done), .m_rsp_error(rsp_error),
        .m_mem_req_valid(mem_req_valid), .m_mem_req_ready(mem_req_ready),
        .m_mem_we(mem_we), .m_mem_addr(mem_addr), .m_mem_be(mem_be),
        .m_mem_wdata(mem_wdata), .m_mem_rsp_valid(mem_rsp_valid),
        .m_mem_rsp_ready(mem_rsp_ready), .m_mem_rsp_rdata(mem_rsp_rdata),
        .m_fault(fault),
        .arith_req_valid(arith_req_valid), .arith_req_ready(arith_req_ready_all[0]),
        .arith_op(arith_op), .arith_mod_sel(arith_mod_sel), .arith_aux_d(arith_aux_d),
        .arith_a(arith_a), .arith_b(arith_b), .arith_rsp_data(arith_rsp_all)
    );

    task automatic fft_cmd(input [2:0] op, input [12:0] a, input [12:0] b, input [12:0] r, input [9:0] len, input [7:0] param, input [1:0] exp_err);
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
        while (!rsp_done && guard < 2000000) begin @(negedge clk); guard = guard + 1; end
        if (!rsp_done) begin $display("FAIL fft_cmd timeout op=%0d", op); errors = errors + 1; end
        else if (rsp_error !== exp_err) begin
            $display("FAIL fft_cmd op=%0d err=%0d exp=%0d", op, rsp_error, exp_err); errors = errors + 1;
        end else $display("PASS fft_cmd op=%0d err=%0d cycles=%0d", op, rsp_error, cyc - t0);
        while (rsp_done) @(negedge clk);
    end
    endtask

    integer i, mism;
    reg [31:0] mask_save;
    reg [47:0] mask48_save;
    reg [47:0] exp_share;
    integer signed v;
    reg signed [31:0] sr, si;
    integer fd, k, q, rc, pass_cnt, fail_cnt, e0, n_i, op_i, param_i, tol_i, mism2, sdv;
    string nm, af, bf, ef;
    reg [31:0] tmp [0:4095];
    reg [31:0] expw;
    reg [12:0] abase, bbase, rbase;
    integer len_arg;
    initial begin
        errors = 0; pass_cnt = 0; fail_cnt = 0;
        rst_n = 0; cmd_valid = 0; cmd_op = 0; cmd_opa = 0; cmd_opb = 0; cmd_opr = 0; cmd_len = 0; cmd_param = 0;
        protect = 8'h0F;
        for (i = 0; i < 8192; i = i + 1) mem[i] = 32'h0;
        for (i = 0; i < 8; i = i + 1) q_data[i] = 32'h0;
        for (i = 0; i < 2; i = i + 1) begin q_wptr[i] = 0; q_rptr[i] = 0; q_cnt[i] = 0; end
        repeat (4) @(posedge clk); @(negedge clk); rst_n = 1; repeat (8) @(posedge clk);
        fd = $fopen("verify/standard/vectors/gen/fft_manifest.txt", "r");
        rc = $fgets(nm, fd);
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%s %d %d %d %d %s %s %s\n", nm, op_i, n_i, param_i, tol_i, af, bf, ef);
            if (rc != 8) begin if (rc > 0) $display("WARN fft parse rc=%0d", rc); continue; end
            if (nm.substr(0,0) == "#") continue;
            for (k = 0; k < 8192; k = k + 1) mem[k] = 32'h0;
            if ((op_i == 0) && (n_i == 2048)) $readmemh("verify/tw1024_std.hex", mem, 13'h1000, 13'h13FF);
            else $readmemh("verify/tw512.hex", mem, 13'h1000, 13'h11FF);
            abase = 13'h000; bbase = 13'h080; rbase = 13'h200;
            if (op_i == 0) begin
                bbase = 13'h1000;
                rbase = (n_i == 2048) ? 13'h800 : 13'h400;
                len_arg = n_i / 2;
            end else if (op_i == 1) begin
                len_arg = n_i / 2;
            end else if (op_i == 3) begin
                len_arg = n_i / 2;
            end else begin
                len_arg = n_i;
            end
            for (q = 0; q < 4096; q = q + 1) tmp[q] = 32'h0;
            $readmemh($sformatf("verify/standard/vectors/gen/%s", af), tmp);
            for (q = 0; q < n_i; q = q + 1) mem[abase + q] = tmp[q];
            if ((bf != "-") && ((op_i == 1) || (op_i == 3))) begin
                for (q = 0; q < 4096; q = q + 1) tmp[q] = 32'h0;
                $readmemh($sformatf("verify/standard/vectors/gen/%s", bf), tmp);
                for (q = 0; q < n_i; q = q + 1) mem[bbase + q] = tmp[q];
            end
            for (q = 0; q < 4096; q = q + 1) tmp[q] = 32'h0;
            $readmemh($sformatf("verify/standard/vectors/gen/%s", ef), tmp);
            e0 = errors;
            fft_cmd(op_i[2:0], abase, bbase, rbase, len_arg[9:0], param_i[7:0], 2'b00);
            mism2 = errors - e0;
            if (op_i == 3) begin
                sdv = $signed(mem[rbase]) - $signed(tmp[0]);
                if (sdv < 0) sdv = -sdv;
                if (sdv > tol_i) begin
                    $display("  MISMATCH %s [0] got=%08x exp=%08x", nm, mem[rbase], tmp[0]);
                    mism2 = mism2 + 1;
                end
            end else if (op_i == 2) begin
                for (q = 0; q < n_i; q = q + 1) begin
                    sdv = $signed(mem[rbase + q]) - $signed(tmp[q]);
                    if (sdv < 0) sdv = -sdv;
                    if (sdv > tol_i) begin
                        if (mism2 < 8) $display("  MISMATCH %s [%0d] got=%08x exp=%08x", nm, q, mem[rbase+q], tmp[q]);
                        mism2 = mism2 + 1;
                    end
                end
            end else begin
                for (q = 0; q < n_i; q = q + 1) begin
                    sdv = $signed(mem[rbase + q]) - $signed(tmp[q]);
                    if (sdv < 0) sdv = -sdv;
                    if (sdv > tol_i) begin
                        if (mism2 < 8) $display("  MISMATCH %s [%0d] got=%08x exp=%08x", nm, q, mem[rbase+q], tmp[q]);
                        mism2 = mism2 + 1;
                    end
                end
            end
            if (mism2 == 0) begin $display("STD_PASS fft %s", nm); pass_cnt = pass_cnt + 1; end
            else begin $display("STD_FAIL fft %s mism=%0d", nm, mism2); fail_cnt = fail_cnt + 1; errors = errors + 1; end
        end
        $fclose(fd);
        $display("STD_SUMMARY fft pass=%0d fail=%0d errors=%0d", pass_cnt, fail_cnt, errors);
        $finish;
    end
    initial begin #50000000; $display("TIMEOUT"); $finish; end
endmodule
