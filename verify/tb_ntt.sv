`timescale 1ns/1ps
module tb_ntt;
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

    function automatic integer fpowmod(input integer b, input integer e, input integer m);
        integer r, base, ee;
        begin
            r = 1; base = b % m; ee = e;
            while (ee > 0) begin
                if (ee & 1) r = (r * base) % m;
                base = (base * base) % m;
                ee = ee >> 1;
            end
            fpowmod = r;
        end
    endfunction
    function automatic integer fbitrev7(input integer x);
        integer i, r;
        begin
            r = 0;
            for (i = 0; i < 7; i = i + 1) r = r | (((x >> i) & 1) << (6 - i));
            fbitrev7 = r;
        end
    endfunction
    integer pz, pa0, pa1, pb0, pb1, po0, po1;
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

    integer i, mism;
    reg [31:0] tmp;
    initial begin
        errors = 0;
        rst_n = 0;
        cmd_valid = 0; cmd_op = 0; cmd_opa = 0; cmd_opb = 0; cmd_opr = 0; cmd_len = 0; cmd_param = 0;
        protect = 8'h0F;
        for (i = 0; i < 8192; i = i + 1) mem[i] = 32'h0;
        for (i = 0; i < 16; i = i + 1) q_data[i] = 32'h0;
        for (i = 0; i < 4; i = i + 1) begin q_wptr[i] = 0; q_rptr[i] = 0; q_cnt[i] = 0; end
        repeat (4) @(posedge clk);
        @(negedge clk); rst_n = 1;
        repeat (8) @(posedge clk);

        // prepare input poly
        for (i = 0; i < 256; i = i + 1) mem[i] = (i * 37 + 5) % 3329;
        // NTT (op 0) q=3329 n=256
        ntt_cmd(3'd0, 13'h000, 13'h000, 13'h200, 10'd256, 8'h00, 2'b00);
        if (((u_dut.fast_mask_r % 3329) === 24'h0) ||
            (u_dut.g_cb_sram[0].u_cb_bank.mem[0] !== ((mem[13'h200][23:0] % 3329 +
                                       (u_dut.fast_mask_r % 3329)) % 3329))) begin
            $display("FAIL ntt_bf_masked_arith mask=%06x coeff=%06x raw=%06x",
                     u_dut.fast_mask_r, u_dut.g_cb_sram[0].u_cb_bank.mem[0], mem[13'h200][23:0]);
            errors = errors + 1;
        end else $display("PASS ntt_bf_masked_arith");
        // INTT (op 1)
        ntt_cmd(3'd1, 13'h200, 13'h000, 13'h400, 10'd256, 8'h00, 2'b00);
        mism = 0;
        for (i = 0; i < 256; i = i + 1) begin
            tmp = (i * 37 + 5) % 3329;
            if (mem[13'h400+i] !== tmp) begin
                if (mism < 5) $display("NTT ROUNDTRIP mismatch idx=%0d got=%0d exp=%0d", i, mem[13'h400+i], tmp);
                mism = mism + 1;
            end
        end
        if (mism != 0) begin $display("FAIL ntt_intt_roundtrip mism=%0d", mism); errors = errors + 1; end
        else $display("PASS ntt_intt_roundtrip");

        // Pointwise multiply NTT(A) * B -> R, verify 0..255
        for (i = 0; i < 256; i = i + 1) mem[13'h300+i] = (i * 11 + 3) % 3329;
        ntt_cmd(3'd3, 13'h200, 13'h300, 13'h500, 10'd256, 8'h00, 2'b00);
        mism = 0;
        for (i = 0; i < 128; i = i + 1) begin
            pz = fpowmod(17, 2*fbitrev7(i)+1, 3329);
            pa0 = mem[13'h200 + 2*i] % 3329;
            pa1 = mem[13'h200 + 2*i + 1] % 3329;
            pb0 = mem[13'h300 + 2*i] % 3329;
            pb1 = mem[13'h300 + 2*i + 1] % 3329;
            po0 = ((pa0 * pb0) % 3329 + (((pa1 * pb1) % 3329) * pz) % 3329) % 3329;
            po1 = ((pa0 * pb1) % 3329 + (pa1 * pb0) % 3329) % 3329;
            if (mem[13'h500 + 2*i] !== po0) begin
                if (mism < 5) $display("PWM mismatch idx=%0d got=%0d exp=%0d", 2*i, mem[13'h500+2*i], po0);
                mism = mism + 1;
            end
            if (mem[13'h500 + 2*i + 1] !== po1) begin
                if (mism < 5) $display("PWM mismatch idx=%0d got=%0d exp=%0d", 2*i+1, mem[13'h500+2*i+1], po1);
                mism = mism + 1;
            end
        end
        if (mism != 0) begin $display("FAIL ntt_pwm mism=%0d", mism); errors = errors + 1; end
        else begin
            $display("PASS ntt_pwm");
            if (((u_dut.fast_mask_r % 3329) === 24'h0) ||
                (u_dut.g_cb_sram[0].u_cb_bank.mem[0] !== ((mem[13'h500][23:0] % 3329 +
                                           (u_dut.fast_mask_r % 3329)) % 3329)) ||
                (u_dut.g_cb_sram[0].u_cb_bank.mem[0] === (mem[13'h500][23:0] % 3329))) begin
                $display("FAIL ntt_coeff_masked_storage mask=%06x coeff=%06x raw=%06x",
                         u_dut.fast_mask_r, u_dut.g_cb_sram[0].u_cb_bank.mem[0], mem[13'h500][23:0]);
                errors = errors + 1;
            end else $display("PASS ntt_coeff_masked_storage_arith");
        end

        // Accumulating PWM: R = R + A*B mod q
        for (i = 0; i < 256; i = i + 1) mem[13'h500+i] = (i * 7 + 1) % 3329;
        ntt_cmd(3'd3, 13'h200, 13'h300, 13'h500, 10'd256, 8'h08, 2'b00);
        mism = 0;
        for (i = 0; i < 128; i = i + 1) begin
            pz = fpowmod(17, 2*fbitrev7(i)+1, 3329);
            pa0 = mem[13'h200 + 2*i] % 3329;
            pa1 = mem[13'h200 + 2*i + 1] % 3329;
            pb0 = mem[13'h300 + 2*i] % 3329;
            pb1 = mem[13'h300 + 2*i + 1] % 3329;
            po0 = (((pa0 * pb0) % 3329 + (((pa1 * pb1) % 3329) * pz) % 3329) % 3329 +
                   ((2*i*7+1) % 3329)) % 3329;
            po1 = (((pa0 * pb1) % 3329 + (pa1 * pb0) % 3329) % 3329 +
                   (((2*i+1)*7+1) % 3329)) % 3329;
            if (mem[13'h500 + 2*i] !== po0) begin
                if (mism < 5) $display("Accum PWM mismatch idx=%0d got=%0d exp=%0d", 2*i, mem[13'h500+2*i], po0);
                mism = mism + 1;
            end
            if (mem[13'h500 + 2*i + 1] !== po1) begin
                if (mism < 5) $display("Accum PWM mismatch idx=%0d got=%0d exp=%0d", 2*i+1, mem[13'h500+2*i+1], po1);
                mism = mism + 1;
            end
        end
        if (mism != 0) begin $display("FAIL ntt_pwm_accum mism=%0d", mism); errors = errors + 1; end
        else $display("PASS ntt_pwm_accum");

        // NTT/INTT roundtrip q=12289 n=512 (param mod_sel=2)
        for (i = 0; i < 512; i = i + 1) mem[13'h800+i] = (i * 29 + 7) % 12289;
        ntt_cmd(3'd0, 13'h800, 13'h000, 13'hC00, 10'd512, 8'h02, 2'b00);
        ntt_cmd(3'd1, 13'hC00, 13'h000, 13'hE00, 10'd512, 8'h02, 2'b00);
        mism = 0;
        for (i = 0; i < 512; i = i + 1) begin
            tmp = (i * 29 + 7) % 12289;
            if (mem[13'hE00+i] !== tmp) begin
                if (mism < 5) $display("NTT512 mismatch idx=%0d got=%0d exp=%0d", i, mem[13'hE00+i], tmp);
                mism = mism + 1;
            end
        end
        if (mism != 0) begin $display("FAIL ntt512_roundtrip mism=%0d", mism); errors = errors + 1; end
        else $display("PASS ntt512_roundtrip");

        // Raw/layer op2: inverse with bitrev (param=0x04) matches op1 behavior
        ntt_cmd(3'd2, 13'hC00, 13'h000, 13'h700, 10'd512, 8'h06, 2'b00);
        mism = 0;
        for (i = 0; i < 512; i = i + 1) begin
            tmp = (i * 29 + 7) % 12289;
            if (mem[13'h700+i] !== tmp) mism = mism + 1;
        end
        if (mism != 0) begin $display("FAIL ntt_raw_inv_bitrev mism=%0d", mism); errors = errors + 1; end
        else $display("PASS ntt_raw_inv_bitrev");

        // Raw/layer op2: forward bitrev-disabled (param=0x08) equals bit-reversed op0 output order
        for (i = 0; i < 256; i = i + 1) mem[13'h000+i] = (i * 41 + 3) % 3329;
        ntt_cmd(3'd0, 13'h000, 13'h000, 13'h400, 10'd256, 8'h00, 2'b00);
        ntt_cmd(3'd2, 13'h000, 13'h000, 13'h500, 10'd256, 8'h08, 2'b00);
        mism = 0;
        begin : raw_chk
            integer ri, rj, rv;
            for (ri = 0; ri < 256; ri = ri + 1) begin
                rj = 0;
                for (rv = 0; rv < 8; rv = rv + 1)
                    rj = rj | (((ri >> rv) & 1) << (7 - rv));
                if (mem[13'h500+ri] !== mem[13'h400+rj]) mism = mism + 1;
            end
        end
        if (mism != 0) begin $display("FAIL ntt_raw_fwd_nobitrev mism=%0d", mism); errors = errors + 1; end
        else $display("PASS ntt_raw_fwd_nobitrev");

        // NTT/INTT roundtrip q=12289 n=1024 (len=0 encodes 1024)
        for (i = 0; i < 1024; i = i + 1) mem[13'h1000+i] = (i * 53 + 11) % 12289;
        ntt_cmd(3'd0, 13'h1000, 13'h000, 13'h1400, 10'd0, 8'h02, 2'b00);
        ntt_cmd(3'd1, 13'h1400, 13'h000, 13'h1800, 10'd0, 8'h02, 2'b00);
        mism = 0;
        for (i = 0; i < 1024; i = i + 1) begin
            tmp = (i * 53 + 11) % 12289;
            if (mem[13'h1800+i] !== tmp) begin
                if (mism < 5) $display("NTT1024 mismatch idx=%0d got=%0d exp=%0d", i, mem[13'h1800+i], tmp);
                mism = mism + 1;
            end
        end
        if (mism != 0) begin $display("FAIL ntt1024_roundtrip mism=%0d", mism); errors = errors + 1; end
        else $display("PASS ntt1024_roundtrip");

        // NTT/INTT roundtrip q=8380417 n=256 (param mod_sel=1)
        for (i = 0; i < 256; i = i + 1) mem[13'h000+i] = (i * 31 + 9) % 8380417;
        ntt_cmd(3'd0, 13'h000, 13'h000, 13'h600, 10'd256, 8'h01, 2'b00);
        ntt_cmd(3'd1, 13'h600, 13'h000, 13'h700, 10'd256, 8'h01, 2'b00);
        mism = 0;
        for (i = 0; i < 256; i = i + 1) begin
            tmp = (i * 31 + 9) % 8380417;
            if (mem[13'h700+i] !== tmp) begin
                if (mism < 5) $display("NTTQ1 mismatch idx=%0d got=%0d exp=%0d", i, mem[13'h700+i], tmp);
                mism = mism + 1;
            end
        end
        if (mism != 0) begin $display("FAIL nttq1_roundtrip mism=%0d", mism); errors = errors + 1; end
        else $display("PASS nttq1_roundtrip");

        // Extended fast PWM: q=12289 n=512/1024 and q=8380417 n=512, non-accum & accum
        for (i = 0; i < 512; i = i + 1) begin
            mem[13'h100+i] = (i * 17 + 3) % 12289;
            mem[13'h500+i] = (i * 23 + 5) % 12289;
            mem[13'h900+i] = (i * 7 + 1) % 12289;
        end
        ntt_cmd(3'd3, 13'h100, 13'h500, 13'h900, 10'd512, 8'h02, 2'b00); // q12289 n512 non-accum
        mism = 0;
        for (i = 0; i < 512; i = i + 1) begin
            tmp = ((i * 17 + 3) * (i * 23 + 5)) % 12289;
            if (mem[13'h900+i] !== tmp) begin
                if (mism < 3) $display("PWM512 mismatch idx=%0d got=%0d exp=%0d", i, mem[13'h900+i], tmp);
                mism = mism + 1;
            end
        end
        if (mism != 0) begin $display("FAIL ntt_pwm_q2_512 mism=%0d", mism); errors = errors + 1; end
        else $display("PASS ntt_pwm_q2_512");

        for (i = 0; i < 512; i = i + 1) mem[13'h900+i] = (i * 13 + 9) % 12289;
        ntt_cmd(3'd3, 13'h100, 13'h500, 13'h900, 10'd512, 8'h0A, 2'b00); // q12289 n512 accum
        mism = 0;
        for (i = 0; i < 512; i = i + 1) begin
            tmp = (((i * 17 + 3) * (i * 23 + 5)) % 12289 + (i * 13 + 9)) % 12289;
            if (mem[13'h900+i] !== tmp) begin
                if (mism < 3) $display("PWM512A mismatch idx=%0d got=%0d exp=%0d", i, mem[13'h900+i], tmp);
                mism = mism + 1;
            end
        end
        if (mism != 0) begin $display("FAIL ntt_pwm_q2_512_accum mism=%0d", mism); errors = errors + 1; end
        else $display("PASS ntt_pwm_q2_512_accum");

        for (i = 0; i < 512; i = i + 1) begin
            mem[13'h100+i] = (i * 29 + 7) % 8380417;
            mem[13'h500+i] = (i * 31 + 11) % 8380417;
            mem[13'h900+i] = (i * 19 + 2) % 8380417;
        end
        ntt_cmd(3'd3, 13'h100, 13'h500, 13'h900, 10'd512, 8'h09, 2'b00); // q8380417 n512 accum (param[3] accum, mod_sel1)
        mism = 0;
        for (i = 0; i < 512; i = i + 1) begin
            tmp = (((i * 29 + 7) * (i * 31 + 11)) % 8380417 + (i * 19 + 2)) % 8380417;
            if (mem[13'h900+i] !== tmp) begin
                if (mism < 3) $display("PWMQ1_512A mismatch idx=%0d got=%0d exp=%0d", i, mem[13'h900+i], tmp);
                mism = mism + 1;
            end
        end
        if (mism != 0) begin $display("FAIL ntt_pwm_q1_512_accum mism=%0d", mism); errors = errors + 1; end
        else $display("PASS ntt_pwm_q1_512_accum");

        for (i = 0; i < 1024; i = i + 1) begin
            mem[13'h000+i] = (i * 37 + 5) % 12289;
            mem[13'h400+i] = (i * 41 + 7) % 12289;
            mem[13'h800+i] = (i * 43 + 9) % 12289;
        end
        ntt_cmd(3'd3, 13'h000, 13'h400, 13'h800, 10'd0, 8'h02, 2'b00); // q12289 n1024 non-accum
        mism = 0;
        for (i = 0; i < 1024; i = i + 1) begin
            tmp = ((i * 37 + 5) * (i * 41 + 7)) % 12289;
            if (mem[13'h800+i] !== tmp) begin
                if (mism < 3) $display("PWM1024 mismatch idx=%0d got=%0d exp=%0d", i, mem[13'h800+i], tmp);
                mism = mism + 1;
            end
        end
        if (mism != 0) begin $display("FAIL ntt_pwm_q2_1024 mism=%0d", mism); errors = errors + 1; end
        else $display("PASS ntt_pwm_q2_1024");

        for (i = 0; i < 1024; i = i + 1) mem[13'h800+i] = (i * 47 + 13) % 12289;
        ntt_cmd(3'd3, 13'h000, 13'h400, 13'h800, 10'd0, 8'h0A, 2'b00); // q12289 n1024 accum
        mism = 0;
        for (i = 0; i < 1024; i = i + 1) begin
            tmp = (((i * 37 + 5) * (i * 41 + 7)) % 12289 + (i * 47 + 13)) % 12289;
            if (mem[13'h800+i] !== tmp) begin
                if (mism < 3) $display("PWM1024A mismatch idx=%0d got=%0d exp=%0d", i, mem[13'h800+i], tmp);
                mism = mism + 1;
            end
        end
        if (mism != 0) begin $display("FAIL ntt_pwm_q2_1024_accum mism=%0d", mism); errors = errors + 1; end
        else $display("PASS ntt_pwm_q2_1024_accum");

        // Invalid N (100) -> error2
        ntt_cmd(3'd0, 13'h000, 13'h000, 13'h600, 10'd100, 8'h00, 2'b10);
        // Invalid mod sel 3 -> error1
        ntt_cmd(3'd0, 13'h000, 13'h000, 13'h600, 10'd256, 8'h03, 2'b01);
        // Address overflow: dst 0x1F80 + 256 > 8192 -> error3
        ntt_cmd(3'd0, 13'h000, 13'h000, 13'h1F80, 10'd256, 8'h00, 2'b11);

        if (errors == 0) $display("NTT TESTS PASSED");
        else $display("NTT TESTS FAILED: %0d errors", errors);
        $finish;
    end
    initial begin #20000000; $display("TIMEOUT"); $finish; end
endmodule