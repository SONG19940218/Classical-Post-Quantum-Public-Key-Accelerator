`timescale 1ns/1ps
module tb_fft;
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
    initial begin
        errors = 0;
        rst_n = 0;
        cmd_valid = 0; cmd_op = 0; cmd_opa = 0; cmd_opb = 0; cmd_opr = 0; cmd_len = 0; cmd_param = 0;
        protect = 8'h0F;
        for (i = 0; i < 8192; i = i + 1) mem[i] = 32'h0;
        for (i = 0; i < 8; i = i + 1) q_data[i] = 32'h0;
        for (i = 0; i < 2; i = i + 1) begin q_wptr[i] = 0; q_rptr[i] = 0; q_cnt[i] = 0; end
        $readmemh("verify/tw512.hex", mem, 13'h1000, 13'h11FF);
        repeat (4) @(posedge clk);
        @(negedge clk); rst_n = 1;
        repeat (8) @(posedge clk);

        // op1 complex multiply n=2: A=(1+2i), B=(3-i) => 5+5i in Q16
        mem[13'h000]=32'sd65536; mem[13'h001]=32'sd131072;
        mem[13'h002]=32'sd65536; mem[13'h003]=32'sd0;
        mem[13'h010]=32'sd196608; mem[13'h011]=-32'sd65536;
        fft_cmd(3'd1, 13'h000, 13'h010, 13'h020, 10'd2, 8'h00, 2'b00);
        if ($signed(mem[13'h020]) != 327680 || $signed(mem[13'h021]) != 327680) begin
            $display("FAIL fft_mul %0d %0d", $signed(mem[13'h020]), $signed(mem[13'h021])); errors = errors + 1;
        end else $display("PASS fft_mul");
        exp_share = 48'h0000_0001_0000 + u_dut.fft_mask48_r;
        if ((u_dut.ms_ur_s !== exp_share) ||
            (u_dut.ms_ui_s !== u_dut.fft_mask48_r) ||
            (u_dut.ms_tr_s !== u_dut.fft_mask48_r) ||
            (u_dut.ms_ti_s !== u_dut.fft_mask48_r)) begin
            $display("FAIL fft_arith_share_capture ur=%012x exp=%012x mask48=%012x",
                     u_dut.ms_ur_s, exp_share, u_dut.fft_mask48_r); errors = errors + 1;
        end else $display("PASS fft_arith_share_capture mask48=%012x", u_dut.fft_mask48_r);
        // op1 accumulate mode: result = A*B + R; R=(1, -1) => 6 + 4i
        mem[13'h020]=32'sd65536; mem[13'h021]=-32'sd65536;
        fft_cmd(3'd1, 13'h000, 13'h010, 13'h020, 10'd2, 8'h08, 2'b00);
        if ($signed(mem[13'h020]) != 393216 || $signed(mem[13'h021]) != 262144) begin
            $display("FAIL fft_mul_acc %0d %0d", $signed(mem[13'h020]), $signed(mem[13'h021])); errors = errors + 1;
        end else $display("PASS fft_mul_acc");

        // op3 norm check n=4: points (3,4) => 25, others 0; threshold 20 => 0, threshold 25 => 1
        mem[13'h000]=3; mem[13'h001]=4;
        mem[13'h002]=0; mem[13'h003]=0; mem[13'h004]=0; mem[13'h005]=0; mem[13'h006]=0; mem[13'h007]=0;
        mem[13'h040]=20;
        fft_cmd(3'd3, 13'h000, 13'h040, 13'h060, 10'd4, 8'h00, 2'b00);
        if (mem[13'h060] !== 0) begin $display("FAIL fft_norm_gt %0d", mem[13'h060]); errors = errors + 1; end
        else $display("PASS fft_norm_gt");
        mem[13'h040]=25;
        fft_cmd(3'd3, 13'h000, 13'h040, 13'h060, 10'd4, 8'h00, 2'b00);
        if (mem[13'h060] !== 1) begin $display("FAIL fft_norm_le %0d", mem[13'h060]); errors = errors + 1; end
        else $display("PASS fft_norm_le");

        // op2 gaussian sampler n=4 writes 4 words in range [-12,12]
        fft_cmd(3'd2, 13'h0, 13'h0, 13'h080, 10'd4, 8'h00, 2'b00);
        for (i=0;i<4;i=i+1) begin
            v = $signed(mem[13'h080+i]);
            if (v < -12 || v > 12) begin $display("FAIL fft_gauss idx=%0d val=%0d", i, v); errors = errors + 1; end
        end
        $display("PASS fft_gauss sample0=%0d", $signed(mem[13'h080]));

        // op0 FFT n=512 impulse then inverse, tolerance check
        for (i = 0; i < 1024; i = i + 1) mem[i] = 0;
        mem[0] = 32'sd65536; mem[1] = 0;
        fft_cmd(3'd0, 13'h000, 13'h1000, 13'h400, 10'd512, 8'h00, 2'b00);
        mism = 0;
        for (i = 0; i < 512; i = i + 1) begin
            sr = $signed(mem[13'h400 + 2*i]);
            si = $signed(mem[13'h400 + 2*i + 1]);
            if (sr < 65536-4000 || sr > 65536+4000 || si < -4000 || si > 4000) mism = mism + 1;
        end
        $display("FFT bins: 0=(%0d,%0d) 1=(%0d,%0d) 2=(%0d,%0d) 8=(%0d,%0d) 255=(%0d,%0d)",
            $signed(mem[13'h400]), $signed(mem[13'h401]), $signed(mem[13'h402]), $signed(mem[13'h403]),
            $signed(mem[13'h404]), $signed(mem[13'h405]), $signed(mem[13'h410]), $signed(mem[13'h411]),
            $signed(mem[13'h5FE]), $signed(mem[13'h5FF]));
        if (mism > 0) begin $display("FAIL fft_spectrum mism=%0d", mism); errors = errors + 1; end
        else $display("PASS fft_spectrum");
        if ((u_dut.fft_mask_r === 32'h0) || (u_dut.fft_mask48_r === 48'h0) ||
            ((u_dut.bf_ur[0] === 48'h0) && (u_dut.bf_ui[0] === 48'h0) &&
             (u_dut.bf_vr[0] === 48'h0) && (u_dut.bf_vi[0] === 48'h0)) ||
            ((u_dut.stream_buf0[0] === 48'h0) && (u_dut.stream_buf1[0] === 48'h0))) begin
            $display("FAIL fft_masked_buffers mask=%08x mask48=%012x",
                     u_dut.fft_mask_r, u_dut.fft_mask48_r); errors = errors + 1;
        end else begin
            $display("PASS fft_masked_buffers mask=%08x mask48=%012x",
                     u_dut.fft_mask_r, u_dut.fft_mask48_r);
            mask_save = u_dut.fft_mask_r;
            mask48_save = u_dut.fft_mask48_r;
        end
        fft_cmd(3'd0, 13'h400, 13'h1000, 13'h800, 10'd512, 8'h01, 2'b00);
        sr = $signed(mem[13'h800]); si = $signed(mem[13'h801]);
        if (sr < 65536-8000 || sr > 65536+8000 || si < -8000 || si > 8000) begin
            $display("FAIL fft_roundtrip x0=(%0d,%0d)", sr, si); errors = errors + 1;
        end else $display("PASS fft_roundtrip x0=(%0d,%0d)", sr, si);
        if ((u_dut.fft_mask_r === 32'h0) || (u_dut.fft_mask_r === mask_save) ||
            (u_dut.fft_mask48_r === 48'h0) || (u_dut.fft_mask48_r === mask48_save)) begin
            $display("FAIL fft_mask_rotation old=%08x/%012x new=%08x/%012x",
                     mask_save, mask48_save, u_dut.fft_mask_r, u_dut.fft_mask48_r);
            errors = errors + 1;
        end else $display("PASS fft_mask_rotation old=%08x/%012x new=%08x/%012x",
                          mask_save, mask48_save, u_dut.fft_mask_r, u_dut.fft_mask48_r);
        // check other time samples near zero
        mism = 0;
        for (i = 1; i < 512; i = i + 1) begin
            sr = $signed(mem[13'h800 + 2*i]);
            si = $signed(mem[13'h800 + 2*i + 1]);
            if (sr < -6000 || sr > 6000 || si < -6000 || si > 6000) mism = mism + 1;
        end
        if (mism > 0) begin $display("FAIL fft_roundtrip_noise mism=%0d", mism); errors = errors + 1; end
        else $display("PASS fft_roundtrip_noise");

        // error cases
        fft_cmd(3'd0, 13'h000, 13'h1000, 13'h400, 10'd256, 8'h00, 2'b10);
        fft_cmd(3'd7, 13'h000, 13'h0, 13'h400, 10'd8, 8'h00, 2'b01);

        if (errors == 0) $display("FFT TESTS PASSED");
        else $display("FFT TESTS FAILED: %0d errors", errors);
        $finish;
    end
    initial begin #50000000; $display("TIMEOUT"); $finish; end
endmodule
