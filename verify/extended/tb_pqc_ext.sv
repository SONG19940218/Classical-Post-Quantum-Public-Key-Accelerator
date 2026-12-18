`timescale 1ns/1ps
module tb_pqc_ext;
    reg clk, rst_n;
    initial clk = 0;
    always #5 clk = ~clk;
    integer errors;
    reg cmd_valid;
    wire cmd_ready;
    reg [5:0] cmd_op;
    reg [12:0] cmd_opa, cmd_opb, cmd_opr, cmd_opext;
    reg [13:0] cmd_len, cmd_bits;
    wire rsp_done;
    wire [1:0] rsp_error;
    wire mem_req, mem_gnt, mem_we;
    wire [12:0] mem_addr;
    wire [3:0] mem_be;
    wire [31:0] mem_wdata;
    reg [31:0] mem_rdata;
    wire [7:0] protect;
    wire [3:0] fault;
    reg [31:0] mem [0:8191];
    reg [31:0] exp_mem [0:8191];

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
                vq_wr[qi] <= 0;
                vq_rd[qi] <= 0;
                vq_cnt[qi] <= 0;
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

    pka_scalar_unit #(.MEM_AW(13), .ACC_LANES(2), .SCALAR_LANES(4)) u_dut (
        .clk(clk),
        .rst_n(rst_n),
        .s_cmd_valid(cmd_valid),
        .s_cmd_ready(cmd_ready),
        .s_cmd_op(cmd_op),
        .s_cmd_opa(cmd_opa),
        .s_cmd_opb(cmd_opb),
        .s_cmd_opr(cmd_opr),
        .s_cmd_opext(cmd_opext),
        .s_cmd_param(8'd0),
        .s_cmd_len(cmd_len),
        .s_cmd_bits(cmd_bits),
        .m_rsp_done(rsp_done),
        .m_rsp_error(rsp_error),
        .m_mem_req(mem_req),
        .m_mem_gnt(mem_gnt),
        .m_mem_we(mem_we),
        .m_mem_addr(mem_addr),
        .m_mem_be(mem_be),
        .m_mem_wdata(mem_wdata),
        .m_mem_rdata(mem_rdata),
        .m_vec_req_valid(vec_req_valid),
        .m_vec_req_ready(vec_req_ready),
        .m_vec_we(vec_we),
        .m_vec_addr(vec_addr),
        .m_vec_be(vec_be),
        .m_vec_wdata(vec_wdata),
        .m_vec_rsp_valid(vec_rsp_valid),
        .m_vec_rsp_ready(vec_rsp_ready),
        .m_vec_rsp_rdata(vec_rsp_rdata),
        .s_protect(protect),
        .m_fault(fault),
        .arith_req_valid(),
        .arith_req_ready(1'b0),
        .arith_op(),
        .arith_mod_sel(),
        .arith_aux_d(),
        .arith_a(),
        .arith_b(),
        .arith_rsp_data(256'h0)
    );

    integer i;
    integer guard;
    integer total_pass;

    task automatic ecmd(
        input [5:0] op,
        input [12:0] a,
        input [12:0] b,
        input [12:0] r,
        input [12:0] ex,
        input [11:0] ln,
        input [13:0] bs,
        input [1:0] exp_err
    );
    begin
        @(negedge clk);
        while (!cmd_ready) @(negedge clk);
        cmd_op = op;
        cmd_opa = a;
        cmd_opb = b;
        cmd_opr = r;
        cmd_opext = ex;
        cmd_len = {2'b00, ln};
        cmd_bits = bs;
        cmd_valid = 1;
        @(posedge clk);
        @(negedge clk);
        cmd_valid = 0;
        guard = 0;
        while (!rsp_done && (guard < 600000)) begin
            @(negedge clk);
            guard = guard + 1;
        end
        if (!rsp_done) begin
            $display("FAIL ext timeout op=%0d", op);
            errors = errors + 1;
        end else if (rsp_error !== exp_err) begin
            $display("FAIL ext op=%0d err=%0d exp=%0d", op, rsp_error, exp_err);
            errors = errors + 1;
        end else begin
            total_pass = total_pass + 1;
        end
        while (rsp_done) @(negedge clk);
    end
    endtask

    task automatic chk_range(input integer base, input integer count, input integer tag);
    integer j;
    begin
        for (j = 0; j < count; j = j + 1) begin
            if (mem[base + j] !== exp_mem[base + j]) begin
                $display("FAIL chk tag=%0d addr=%0d got=%08x exp=%08x",
                         tag, base + j, mem[base + j], exp_mem[base + j]);
                errors = errors + 1;
            end
        end
    end
    endtask

    initial begin
        errors = 0;
        total_pass = 0;
        rst_n = 0;
        cmd_valid = 0;
        cmd_op = 0;
        cmd_opa = 0;
        cmd_opb = 0;
        cmd_opr = 0;
        cmd_opext = 0;
        cmd_len = 0;
        cmd_bits = 0;
        $readmemh("verify/extended/pqc_ext_mem.hex", mem);
        $readmemh("verify/extended/pqc_ext_exp.hex", exp_mem);
        repeat (4) @(posedge clk);
        @(negedge clk);
        rst_n = 1;
        repeat (8) @(posedge clk);

        // GF(2) polynomial ops
        ecmd(6'd58, 13'h020, 13'h030, 13'h040, 13'h0, 12'd3, 14'h000, 2'b00);
        chk_range(32'h040, 3, 1);
        ecmd(6'd58, 13'h050, 13'h051, 13'h052, 13'h0, 12'd1, 14'h001, 2'b00);
        chk_range(32'h052, 2, 2);
        ecmd(6'd58, 13'h060, 13'h068, 13'h070, 13'h0, 12'd3, 14'h001, 2'b00);
        chk_range(32'h070, 6, 3);
        ecmd(6'd58, 13'h080, 13'h090, 13'h0A0, 13'h0, 12'd4, 14'h002, 2'b00);
        chk_range(32'h0A0, 1, 4);
        ecmd(6'd58, 13'h080, 13'h000, 13'h0A1, 13'h0, 12'd4, 14'h003, 2'b00);
        chk_range(32'h0A1, 1, 5);

        // Binary field ops GF(2^8) / GF(2^13)
        ecmd(6'd59, 13'h0B0, 13'h0B4, 13'h0B8, 13'h01D, 12'd4, 14'h080, 2'b00);
        chk_range(32'h0B8, 4, 6);
        ecmd(6'd59, 13'h0C0, 13'h000, 13'h0C4, 13'h01D, 12'd4, 14'h081, 2'b00);
        chk_range(32'h0C4, 4, 7);
        ecmd(6'd59, 13'h0D0, 13'h0D4, 13'h0D8, 13'h01B, 12'd4, 14'h0D0, 2'b00);
        chk_range(32'h0D8, 4, 8);
        ecmd(6'd59, 13'h0E0, 13'h000, 13'h0E4, 13'h01B, 12'd4, 14'h0D1, 2'b00);
        chk_range(32'h0E4, 4, 9);
        ecmd(6'd59, 13'h0F0, 13'h0F4, 13'h0F8, 13'h01D, 12'd4, 14'h082, 2'b00);
        chk_range(32'h0F8, 4, 10);

        // RM(1,7) soft decoder
        ecmd(6'd60, 13'h200, 13'h300, 13'h400, 13'h000, 12'd128, 14'h000, 2'b00);
        chk_range(32'h400, 4, 11);

        // RS[46,16] syndrome control
        ecmd(6'd60, 13'h500, 13'h540, 13'h000, 13'h01D, 12'd46, 14'h1E1, 2'b00);
        chk_range(32'h540, 30, 12);
        ecmd(6'd60, 13'h580, 13'h5C0, 13'h000, 13'h01D, 12'd46, 14'h1E1, 2'b00);
        chk_range(32'h5C0, 30, 13);

        // SLH-DSA hash chain and Merkle schedulers
        ecmd(6'd61, 13'h700, 13'h800, 13'h900, 13'h003, 12'd4, 14'h000, 2'b00);
        chk_range(32'h700, 24, 14);
        ecmd(6'd61, 13'hA00, 13'hC00, 13'hD00, 13'h002, 12'd8, 14'h031, 2'b00);
        chk_range(32'hA00, 42, 15);

        // Falcon RCDT sampler and FFT stage scheduler
        ecmd(6'd62, 13'hE00, 13'hE20, 13'h000, 13'h1234, 12'd6, 14'h000, 2'b00);
        chk_range(32'hE20, 6, 16);
        ecmd(6'd62, 13'hF00, 13'h1800, 13'h000, 13'h000, 12'd512, 14'h001, 2'b00);
        chk_range(32'hF00, 54, 17);

        // SQIsign isogeny-map microcode scheduler
        ecmd(6'd63, 13'h010, 13'h1100, 13'h000, 13'h000, 12'd0, 14'h000, 2'b00);
        chk_range(32'h1100, 48, 18);

        // Error handling paths
        ecmd(6'd58, 13'h020, 13'h030, 13'h040, 13'h000, 12'd3, 14'h004, 2'b01);
        ecmd(6'd59, 13'h0B0, 13'h0B4, 13'h0B8, 13'h01D, 12'd4, 14'h000, 2'b01);
        ecmd(6'd60, 13'h200, 13'h300, 13'h400, 13'h000, 12'd128, 14'h002, 2'b01);
        ecmd(6'd61, 13'h700, 13'h800, 13'h900, 13'h003, 12'd0, 14'h000, 2'b11);
        ecmd(6'd62, 13'hF00, 13'h1800, 13'h000, 13'h000, 12'd64, 14'h001, 2'b11);
        ecmd(6'd63, 13'h010, 13'h1100, 13'h000, 13'h000, 12'd0, 14'h001, 2'b01);

        if (errors == 0) begin
            $display("ALL_PQC_EXT_TESTS_PASS cmds=%0d", total_pass);
        end else begin
            $display("PQC_EXT_FAIL errors=%0d", errors);
        end
        $finish;
    end
endmodule
