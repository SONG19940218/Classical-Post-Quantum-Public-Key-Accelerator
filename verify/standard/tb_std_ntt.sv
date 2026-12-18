`timescale 1ns/1ps
module tb_std_ntt;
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
    wire [3:0]  mem_req_valid;
    reg  [3:0]  mem_req_ready;
    wire [3:0]  mem_we;
    wire [51:0] mem_addr;
    wire [15:0] mem_be;
    wire [127:0] mem_wdata;
    reg  [3:0]  mem_rsp_valid;
    reg  [3:0]  mem_rsp_ready;
    reg  [127:0] mem_rsp_rdata;
    reg  [7:0]  protect;
    wire [3:0]  fault;

    wire        arith_req_valid;
    wire [3:0]  arith_op;
    wire [1:0]  arith_mod_sel;
    wire [3:0]  arith_aux_d;
    wire [191:0] arith_a;
    wire [191:0] arith_b;
    wire [383:0] arith_rsp_all;
    wire [3:0]  arith_req_ready_all;
    wire [4*4*96-1:0] arith_rsp_bus;
    reg  [3:0]  z_req_valid;
    reg  [4*4-1:0] z_op;
    reg  [4*2-1:0] z_mod_sel;
    reg  [4*4-1:0] z_aux_d;
    reg  [4*192-1:0] z_a;
    reg  [4*192-1:0] z_b;
    initial begin
        z_req_valid = 4'b0000;
        z_op = 16'd0;
        z_mod_sel = 8'd0;
        z_aux_d = 16'd0;
        z_a = 768'd0;
        z_b = 768'd0;
    end

    pka_arith_unit u_arith (
        .clk(clk), .rst_n(rst_n),
        .c_req_valid({z_req_valid[3:1], arith_req_valid}),
        .c_req_ready({arith_req_ready_all[3:1], arith_req_ready_all[0]}),
        .c_op({z_op[3*4 +: 12], arith_op}),
        .c_mod_sel({z_mod_sel[3*2 +: 6], arith_mod_sel}),
        .c_aux_d({z_aux_d[3*4 +: 12], arith_aux_d}),
        .c_a({z_a[3*192 +: 576], arith_a}),
        .c_b({z_b[3*192 +: 576], arith_b}),
        .c_rsp_data(arith_rsp_bus)
    );
    assign arith_rsp_all = arith_rsp_bus[383:0];

    reg [31:0] mem [0:8191];
    reg [31:0] q_data [0:15];
    reg [1:0]  q_wptr [0:3];
    reg [1:0]  q_rptr [0:3];
    reg [2:0]  q_cnt [0:3];
    integer qi;
    integer ql;

    always @(*)
    begin
        mem_req_ready = 4'b1111;
        mem_rsp_valid = 4'b0000;
        mem_rsp_rdata = 128'h0;
        for (ql = 0; ql < 4; ql = ql + 1)
        begin
            if (q_cnt[ql] != 3'd0)
            begin
                mem_rsp_valid[ql] = 1'b1;
                mem_rsp_rdata[ql*32 +: 32] = q_data[ql*4 + q_rptr[ql]];
            end
        end
    end

    always @(posedge clk)
    begin
        for (ql = 0; ql < 4; ql = ql + 1)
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

    pka_ntt_unit #(.DATA_W(32), .MEM_AW(13), .NTT_LANES(4)) u_dut (
        .clk(clk), .rst_n(rst_n),
        .s_cmd_valid(cmd_valid), .s_cmd_ready(cmd_ready), .s_cmd_op(cmd_op),
        .s_cmd_opa(cmd_opa), .s_cmd_opb(cmd_opb), .s_cmd_opr(cmd_opr),
        .s_cmd_len(cmd_len), .s_cmd_param(cmd_param),
        .m_rsp_done(rsp_done), .m_rsp_error(rsp_error),
        .m_mem_req_valid(mem_req_valid), .m_mem_req_ready(mem_req_ready),
        .m_mem_we(mem_we), .m_mem_addr(mem_addr), .m_mem_be(mem_be),
        .m_mem_wdata(mem_wdata),
        .m_mem_rsp_valid(mem_rsp_valid), .m_mem_rsp_ready(mem_rsp_ready),
        .m_mem_rsp_rdata(mem_rsp_rdata),
        .m_fault(fault),
        .arith_req_valid(arith_req_valid), .arith_req_ready(arith_req_ready_all[0]),
        .arith_op(arith_op), .arith_mod_sel(arith_mod_sel), .arith_aux_d(arith_aux_d),
        .arith_a(arith_a), .arith_b(arith_b), .arith_rsp_data(arith_rsp_all)
    );

    task automatic ntt_cmd(input [2:0] op, input [12:0] a, input [12:0] b, input [12:0] r, input [9:0] len, input [7:0] param, input [1:0] exp_err);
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
        while (!rsp_done && guard < 500000) begin @(negedge clk); guard = guard + 1; end
        if (!rsp_done) begin $display("FAIL ntt_cmd timeout op=%0d", op); errors = errors + 1; end
        else if (rsp_error !== exp_err) begin
            $display("FAIL ntt_cmd op=%0d err=%0d exp=%0d", op, rsp_error, exp_err); errors = errors + 1;
        end else $display("PASS ntt_cmd op=%0d err=%0d cycles=%0d", op, rsp_error, cyc - t0);
        while (rsp_done) @(negedge clk);
    end
    endtask

    integer fd, i, k, q, rc, pass_cnt, fail_cnt, mism, e0;
    string nm, af, bf, cf, ef;
    integer op_i, len_i, param_i, err_i;
    reg [31:0] tmp [0:2047];
    initial begin
        errors = 0; pass_cnt = 0; fail_cnt = 0;
        rst_n = 0; cmd_valid = 0; cmd_op = 0; cmd_opa = 0; cmd_opb = 0; cmd_opr = 0; cmd_len = 0; cmd_param = 0;
        protect = 8'h0F;
        for (i = 0; i < 8192; i = i + 1) mem[i] = 32'h0;
        for (i = 0; i < 16; i = i + 1) q_data[i] = 32'h0;
        for (i = 0; i < 4; i = i + 1) begin q_wptr[i] = 0; q_rptr[i] = 0; q_cnt[i] = 0; end
        repeat (4) @(posedge clk); @(negedge clk); rst_n = 1; repeat (8) @(posedge clk);
        fd = $fopen("verify/standard/vectors/gen/ntt_manifest.txt", "r");
        rc = $fgets(nm, fd);
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%s %d %d %d %d %s %s %s %s\n",
                         nm, op_i, len_i, param_i, err_i, af, bf, cf, ef);
            if (rc != 9) begin if (rc > 0) $display("WARN parse rc=%0d", rc); continue; end
            if (nm.substr(0,0) == "#") continue;
            for (k = 0; k < 8192; k = k + 1) mem[k] = 32'h0;
            for (q = 0; q < 2048; q = q + 1) tmp[q] = 32'h0;
            $readmemh($sformatf("verify/standard/vectors/gen/%s", af), tmp);
            for (q = 0; q < len_i; q = q + 1) mem[q] = tmp[q];
            for (q = 0; q < 2048; q = q + 1) tmp[q] = 32'h0;
            $readmemh($sformatf("verify/standard/vectors/gen/%s", bf), tmp);
            for (q = 0; q < len_i; q = q + 1) mem[13'h400 + q] = tmp[q];
            for (q = 0; q < 2048; q = q + 1) tmp[q] = 32'h0;
            $readmemh($sformatf("verify/standard/vectors/gen/%s", cf), tmp);
            for (q = 0; q < len_i; q = q + 1) mem[13'h800 + q] = tmp[q];
            e0 = errors;
            ntt_cmd(op_i[2:0], 13'h000, 13'h400, 13'h800, len_i[9:0], param_i[7:0], err_i[1:0]);
            mism = errors - e0;
            for (q = 0; q < 2048; q = q + 1) tmp[q] = 32'h0;
            $readmemh($sformatf("verify/standard/vectors/gen/%s", ef), tmp);
            for (q = 0; q < len_i; q = q + 1)
                if (mem[13'h800 + q] !== tmp[q]) begin
                    if (mism < 5) $display("  MISMATCH %s [%0d] got=%08x exp=%08x", nm, q, mem[13'h800 + q], tmp[q]);
                    mism = mism + 1;
                end
            if (mism == 0) begin $display("STD_PASS ntt %s", nm); pass_cnt = pass_cnt + 1; end
            else begin $display("STD_FAIL ntt %s mism=%0d", nm, mism); fail_cnt = fail_cnt + 1; errors = errors + 1; end
        end
        $fclose(fd);
        $display("STD_SUMMARY ntt pass=%0d fail=%0d errors=%0d", pass_cnt, fail_cnt, errors);
        $finish;
    end
    initial begin #20000000; $display("TIMEOUT"); $finish; end
endmodule
