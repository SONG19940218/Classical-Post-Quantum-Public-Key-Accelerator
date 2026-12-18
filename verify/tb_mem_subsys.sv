`timescale 1ns/1ps

module sram_bank (
    input  wire        clk,
    input  wire        en,
    input  wire        we,
    input  wire [9:0]  addr,
    input  wire [3:0]  be,
    input  wire [31:0] wdata,
    output reg  [31:0] rdata
);
    reg [31:0] mem [0:1023];
    integer i;
    initial begin
        rdata = 32'h0;
        for (i = 0; i < 1024; i = i + 1)
            mem[i] = 32'h0;
    end
    always @(posedge clk) begin
        if (en) begin
            if (we) begin
                if (be[0]) mem[addr][7:0]   <= wdata[7:0];
                if (be[1]) mem[addr][15:8]  <= wdata[15:8];
                if (be[2]) mem[addr][23:16] <= wdata[23:16];
                if (be[3]) mem[addr][31:24] <= wdata[31:24];
            end else begin
                rdata <= mem[addr];
            end
        end
    end
endmodule

module tb_mem_subsys;
    reg clk;
    reg rst_n;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer cyc;
    initial cyc = 0;
    always @(posedge clk) cyc = cyc + 1;

    reg        s_host_valid;
    wire       s_host_ready;
    reg        s_host_we;
    reg [12:0] s_host_addr;
    reg [3:0]  s_host_be;
    reg [31:0] s_host_wdata;
    wire [31:0] s_host_rdata;

    reg        s_scalar_req;
    wire       s_scalar_gnt;
    reg        s_scalar_we;
    reg [12:0] s_scalar_addr;
    reg [3:0]  s_scalar_be;
    reg [31:0] s_scalar_wdata;
    wire [31:0] s_scalar_rdata;

    reg  [3:0]  s_ntt_req_valid;
    wire [3:0]  s_ntt_req_ready;
    reg  [3:0]  s_ntt_we;
    reg  [51:0] s_ntt_addr;
    reg  [15:0] s_ntt_be;
    reg  [127:0] s_ntt_wdata;
    wire [3:0]  s_ntt_rsp_valid;
    reg  [3:0]  s_ntt_rsp_ready;
    wire [127:0] s_ntt_rsp_rdata;

    reg        s_coeff_req;
    wire       s_coeff_gnt;
    reg        s_coeff_we;
    reg [12:0] s_coeff_addr;
    reg [3:0]  s_coeff_be;
    reg [31:0] s_coeff_wdata;
    wire [31:0] s_coeff_rdata;

    reg [1:0]  s_fft_req_valid;
    wire [1:0] s_fft_req_ready;
    reg [1:0]  s_fft_we;
    reg [25:0] s_fft_addr;
    reg [7:0]  s_fft_be;
    reg [63:0] s_fft_wdata;
    wire [1:0] s_fft_rsp_valid;
    reg [1:0]  s_fft_rsp_ready;
    wire [63:0] s_fft_rsp_rdata;

    reg        s_hash_req;
    wire       s_hash_gnt;
    reg        s_hash_we;
    reg [12:0] s_hash_addr;
    reg [3:0]  s_hash_be;
    reg [31:0] s_hash_wdata;
    wire [31:0] s_hash_rdata;

    reg        s_key_req;
    wire       s_key_gnt;
    reg        s_key_we;
    reg [12:0] s_key_addr;
    reg [3:0]  s_key_be;
    reg [31:0] s_key_wdata;
    wire [31:0] s_key_rdata;
    reg  [3:0]  s_coeffv_req_valid, s_coeffv_we;
    reg  [51:0] s_coeffv_addr;
    reg  [15:0] s_coeffv_be;
    reg  [127:0] s_coeffv_wdata;
    wire [3:0]  s_coeffv_req_ready;
    wire [3:0]  s_coeffv_rsp_valid;
    reg  [3:0]  s_coeffv_rsp_ready;
    wire [127:0] s_coeffv_rsp_rdata;
    reg  [3:0]  s_map_cfg;
    reg  [5:0]  s_qos_cfg;
    reg  [31:0] s_qos_owner_cfg;
    reg  [31:0] s_qos_timeout_cfg;
    reg         s_perf_clr;
    wire [31:0] o_perf_cycles, o_perf_requests, o_perf_reads, o_perf_writes, o_perf_conflicts;

    wire       o_mem0_en, o_mem0_we;
    wire [9:0] o_mem0_addr;
    wire [3:0] o_mem0_be;
    wire [31:0] o_mem0_wdata, i_mem0_rdata;
    wire       o_mem1_en, o_mem1_we;
    wire [9:0] o_mem1_addr;
    wire [3:0] o_mem1_be;
    wire [31:0] o_mem1_wdata, i_mem1_rdata;
    wire       o_mem2_en, o_mem2_we;
    wire [9:0] o_mem2_addr;
    wire [3:0] o_mem2_be;
    wire [31:0] o_mem2_wdata, i_mem2_rdata;
    wire       o_mem3_en, o_mem3_we;
    wire [9:0] o_mem3_addr;
    wire [3:0] o_mem3_be;
    wire [31:0] o_mem3_wdata, i_mem3_rdata;
    wire       o_mem4_en, o_mem4_we;
    wire [9:0] o_mem4_addr;
    wire [3:0] o_mem4_be;
    wire [31:0] o_mem4_wdata, i_mem4_rdata;
    wire       o_mem5_en, o_mem5_we;
    wire [9:0] o_mem5_addr;
    wire [3:0] o_mem5_be;
    wire [31:0] o_mem5_wdata, i_mem5_rdata;
    wire       o_mem6_en, o_mem6_we;
    wire [9:0] o_mem6_addr;
    wire [3:0] o_mem6_be;
    wire [31:0] o_mem6_wdata, i_mem6_rdata;
    wire       o_mem7_en, o_mem7_we;
    wire [9:0] o_mem7_addr;
    wire [3:0] o_mem7_be;
    wire [31:0] o_mem7_wdata, i_mem7_rdata;

    reg [7:0] s_protect;
    reg       s_zeroize;
    wire [3:0] m_fault;

    sram_bank u_b0(.clk(clk), .en(o_mem0_en), .we(o_mem0_we), .addr(o_mem0_addr), .be(o_mem0_be), .wdata(o_mem0_wdata), .rdata(i_mem0_rdata));
    sram_bank u_b1(.clk(clk), .en(o_mem1_en), .we(o_mem1_we), .addr(o_mem1_addr), .be(o_mem1_be), .wdata(o_mem1_wdata), .rdata(i_mem1_rdata));
    sram_bank u_b2(.clk(clk), .en(o_mem2_en), .we(o_mem2_we), .addr(o_mem2_addr), .be(o_mem2_be), .wdata(o_mem2_wdata), .rdata(i_mem2_rdata));
    sram_bank u_b3(.clk(clk), .en(o_mem3_en), .we(o_mem3_we), .addr(o_mem3_addr), .be(o_mem3_be), .wdata(o_mem3_wdata), .rdata(i_mem3_rdata));
    sram_bank u_b4(.clk(clk), .en(o_mem4_en), .we(o_mem4_we), .addr(o_mem4_addr), .be(o_mem4_be), .wdata(o_mem4_wdata), .rdata(i_mem4_rdata));
    sram_bank u_b5(.clk(clk), .en(o_mem5_en), .we(o_mem5_we), .addr(o_mem5_addr), .be(o_mem5_be), .wdata(o_mem5_wdata), .rdata(i_mem5_rdata));
    sram_bank u_b6(.clk(clk), .en(o_mem6_en), .we(o_mem6_we), .addr(o_mem6_addr), .be(o_mem6_be), .wdata(o_mem6_wdata), .rdata(i_mem6_rdata));
    sram_bank u_b7(.clk(clk), .en(o_mem7_en), .we(o_mem7_we), .addr(o_mem7_addr), .be(o_mem7_be), .wdata(o_mem7_wdata), .rdata(i_mem7_rdata));

    pka_mem_subsys dut (
        .clk(clk), .rst_n(rst_n),
        .s_host_valid(s_host_valid), .s_host_ready(s_host_ready),
        .s_host_we(s_host_we), .s_host_addr(s_host_addr), .s_host_be(s_host_be),
        .s_host_wdata(s_host_wdata), .s_host_rdata(s_host_rdata),
        .s_scalar_req(s_scalar_req), .s_scalar_gnt(s_scalar_gnt),
        .s_scalar_we(s_scalar_we), .s_scalar_addr(s_scalar_addr), .s_scalar_be(s_scalar_be),
        .s_scalar_wdata(s_scalar_wdata), .s_scalar_rdata(s_scalar_rdata),
        .s_ntt_req_valid(s_ntt_req_valid), .s_ntt_req_ready(s_ntt_req_ready),
        .s_ntt_we(s_ntt_we), .s_ntt_addr(s_ntt_addr), .s_ntt_be(s_ntt_be),
        .s_ntt_wdata(s_ntt_wdata),
        .s_ntt_rsp_valid(s_ntt_rsp_valid), .s_ntt_rsp_ready(s_ntt_rsp_ready),
        .s_ntt_rsp_rdata(s_ntt_rsp_rdata),
        .s_coeff_req(s_coeff_req), .s_coeff_gnt(s_coeff_gnt),
        .s_coeff_we(s_coeff_we), .s_coeff_addr(s_coeff_addr), .s_coeff_be(s_coeff_be),
        .s_coeff_wdata(s_coeff_wdata), .s_coeff_rdata(s_coeff_rdata),
        .s_coeffv_req_valid(s_coeffv_req_valid), .s_coeffv_req_ready(s_coeffv_req_ready),
        .s_coeffv_we(s_coeffv_we), .s_coeffv_addr(s_coeffv_addr), .s_coeffv_be(s_coeffv_be),
        .s_coeffv_wdata(s_coeffv_wdata), .s_coeffv_rsp_valid(s_coeffv_rsp_valid),
        .s_coeffv_rsp_ready(s_coeffv_rsp_ready), .s_coeffv_rsp_rdata(s_coeffv_rsp_rdata),
        .s_fft_req_valid(s_fft_req_valid), .s_fft_req_ready(s_fft_req_ready),
        .s_fft_we(s_fft_we), .s_fft_addr(s_fft_addr), .s_fft_be(s_fft_be),
        .s_fft_wdata(s_fft_wdata), .s_fft_rsp_valid(s_fft_rsp_valid),
        .s_fft_rsp_ready(s_fft_rsp_ready), .s_fft_rsp_rdata(s_fft_rsp_rdata),
        .s_scalarv_req_valid(4'h0), .s_scalarv_req_ready(),
        .s_scalarv_we(4'h0), .s_scalarv_addr(52'h0), .s_scalarv_be(16'h0),
        .s_scalarv_wdata(128'h0), .s_scalarv_rsp_valid(),
        .s_scalarv_rsp_ready(4'h0), .s_scalarv_rsp_rdata(),
        .s_hash_req(s_hash_req), .s_hash_gnt(s_hash_gnt),
        .s_hash_we(s_hash_we), .s_hash_addr(s_hash_addr), .s_hash_be(s_hash_be),
        .s_hash_wdata(s_hash_wdata), .s_hash_rdata(s_hash_rdata),
        .s_key_req(s_key_req), .s_key_gnt(s_key_gnt),
        .s_key_we(s_key_we), .s_key_addr(s_key_addr), .s_key_be(s_key_be),
        .s_key_wdata(s_key_wdata), .s_key_rdata(s_key_rdata),
        .o_mem0_en(o_mem0_en), .o_mem0_we(o_mem0_we), .o_mem0_addr(o_mem0_addr),
        .o_mem0_be(o_mem0_be), .o_mem0_wdata(o_mem0_wdata), .i_mem0_rdata(i_mem0_rdata),
        .o_mem1_en(o_mem1_en), .o_mem1_we(o_mem1_we), .o_mem1_addr(o_mem1_addr),
        .o_mem1_be(o_mem1_be), .o_mem1_wdata(o_mem1_wdata), .i_mem1_rdata(i_mem1_rdata),
        .o_mem2_en(o_mem2_en), .o_mem2_we(o_mem2_we), .o_mem2_addr(o_mem2_addr),
        .o_mem2_be(o_mem2_be), .o_mem2_wdata(o_mem2_wdata), .i_mem2_rdata(i_mem2_rdata),
        .o_mem3_en(o_mem3_en), .o_mem3_we(o_mem3_we), .o_mem3_addr(o_mem3_addr),
        .o_mem3_be(o_mem3_be), .o_mem3_wdata(o_mem3_wdata), .i_mem3_rdata(i_mem3_rdata),
        .o_mem4_en(o_mem4_en), .o_mem4_we(o_mem4_we), .o_mem4_addr(o_mem4_addr),
        .o_mem4_be(o_mem4_be), .o_mem4_wdata(o_mem4_wdata), .i_mem4_rdata(i_mem4_rdata),
        .o_mem5_en(o_mem5_en), .o_mem5_we(o_mem5_we), .o_mem5_addr(o_mem5_addr),
        .o_mem5_be(o_mem5_be), .o_mem5_wdata(o_mem5_wdata), .i_mem5_rdata(i_mem5_rdata),
        .o_mem6_en(o_mem6_en), .o_mem6_we(o_mem6_we), .o_mem6_addr(o_mem6_addr),
        .o_mem6_be(o_mem6_be), .o_mem6_wdata(o_mem6_wdata), .i_mem6_rdata(i_mem6_rdata),
        .o_mem7_en(o_mem7_en), .o_mem7_we(o_mem7_we), .o_mem7_addr(o_mem7_addr),
        .o_mem7_be(o_mem7_be), .o_mem7_wdata(o_mem7_wdata), .i_mem7_rdata(i_mem7_rdata),
        .s_protect(s_protect), .s_zeroize(s_zeroize),
        .s_map_cfg(s_map_cfg), .s_qos_cfg(s_qos_cfg),
        .s_qos_owner_cfg(s_qos_owner_cfg), .s_qos_timeout_cfg(s_qos_timeout_cfg),
        .s_perf_clr(s_perf_clr),
        .o_perf_cycles(o_perf_cycles), .o_perf_requests(o_perf_requests), .o_perf_reads(o_perf_reads),
        .o_perf_writes(o_perf_writes), .o_perf_conflicts(o_perf_conflicts),
        .m_fault(m_fault)
    );

    integer errors;
    integer i;
    integer mb;
    integer rk;
    integer rb0, rb1, rb2, rb3;
    reg [31:0] rd;
    reg [12:0] addr;
    integer t0;
    integer t1;

    task automatic host_wr(input [12:0] a, input [31:0] d, input [3:0] be);
    begin
        @(negedge clk);
        s_host_valid = 1'b1; s_host_we = 1'b1;
        s_host_addr = a; s_host_be = be; s_host_wdata = d;
        @(posedge clk);
        while (!s_host_ready) @(posedge clk);
        @(negedge clk);
        s_host_valid = 1'b0; s_host_we = 1'b0;
        s_host_addr = 13'h0; s_host_be = 4'h0; s_host_wdata = 32'h0;
    end
    endtask

    task automatic host_rd(input [12:0] a, output [31:0] d);
    begin
        @(negedge clk);
        s_host_valid = 1'b1; s_host_we = 1'b0;
        s_host_addr = a; s_host_be = 4'hF; s_host_wdata = 32'h0;
        @(posedge clk);
        while (!s_host_ready) @(posedge clk);
        d = s_host_rdata;
        @(negedge clk);
        s_host_valid = 1'b0; s_host_addr = 13'h0; s_host_be = 4'h0;
    end
    endtask

    task automatic scalar_wr(input [12:0] a, input [31:0] d);
    begin
        @(negedge clk);
        s_scalar_req = 1'b1; s_scalar_we = 1'b1;
        s_scalar_addr = a; s_scalar_be = 4'hF; s_scalar_wdata = d;
        @(posedge clk);
        while (!s_scalar_gnt) @(posedge clk);
        @(negedge clk);
        s_scalar_req = 1'b0; s_scalar_we = 1'b0;
        s_scalar_addr = 13'h0; s_scalar_be = 4'h0; s_scalar_wdata = 32'h0;
    end
    endtask

    task automatic scalar_rd(input [12:0] a, output [31:0] d);
    begin
        @(negedge clk);
        s_scalar_req = 1'b1; s_scalar_we = 1'b0;
        s_scalar_addr = a; s_scalar_be = 4'hF; s_scalar_wdata = 32'h0;
        @(posedge clk);
        while (!s_scalar_gnt) @(posedge clk);
        d = s_scalar_rdata;
        @(negedge clk);
        s_scalar_req = 1'b0; s_scalar_addr = 13'h0; s_scalar_be = 4'h0;
    end
    endtask

    task automatic coeff_rd(input [12:0] a, output [31:0] d);
    begin
        @(negedge clk);
        s_coeff_req = 1'b1; s_coeff_we = 1'b0;
        s_coeff_addr = a; s_coeff_be = 4'hF; s_coeff_wdata = 32'h0;
        @(posedge clk);
        while (!s_coeff_gnt) @(posedge clk);
        d = s_coeff_rdata;
        @(negedge clk);
        s_coeff_req = 1'b0; s_coeff_addr = 13'h0; s_coeff_be = 4'h0;
    end
    endtask

    task automatic hash_rd(input [12:0] a, output [31:0] d);
    begin
        @(negedge clk);
        s_hash_req = 1'b1; s_hash_we = 1'b0;
        s_hash_addr = a; s_hash_be = 4'hF; s_hash_wdata = 32'h0;
        @(posedge clk);
        while (!s_hash_gnt) @(posedge clk);
        d = s_hash_rdata;
        @(negedge clk);
        s_hash_req = 1'b0; s_hash_addr = 13'h0; s_hash_be = 4'h0;
    end
    endtask

    task automatic key_rd(input [12:0] a, output [31:0] d);
    begin
        @(negedge clk);
        s_key_req = 1'b1; s_key_we = 1'b0;
        s_key_addr = a; s_key_be = 4'hF; s_key_wdata = 32'h0;
        @(posedge clk);
        while (!s_key_gnt) @(posedge clk);
        d = s_key_rdata;
        @(negedge clk);
        s_key_req = 1'b0; s_key_addr = 13'h0; s_key_be = 4'h0;
    end
    endtask

    task automatic check(input [31:0] got, input [31:0] exp, input [255:0] tag);
    begin
        if (got !== exp) begin
            $display("FAIL %0s: got=%08x exp=%08x cyc=%0d", tag, got, exp, cyc);
            errors = errors + 1;
        end else begin
            $display("PASS %0s: %08x", tag, got);
        end
    end
    endtask

    initial begin
        errors = 0;
        rst_n = 1'b0;
        s_host_valid = 0; s_host_we = 0; s_host_addr = 0; s_host_be = 0; s_host_wdata = 0;
        s_scalar_req = 0; s_scalar_we = 0; s_scalar_addr = 0; s_scalar_be = 0; s_scalar_wdata = 0;
        s_ntt_req_valid = 0; s_ntt_we = 0; s_ntt_addr = 0; s_ntt_be = 0; s_ntt_wdata = 0;
        s_ntt_rsp_ready = 4'b1111;
        s_coeff_req = 0; s_coeff_we = 0; s_coeff_addr = 0; s_coeff_be = 0; s_coeff_wdata = 0;
        s_fft_req_valid = 0; s_fft_we = 0; s_fft_addr = 0; s_fft_be = 0; s_fft_wdata = 0;
        s_fft_rsp_ready = 2'b11;
        s_hash_req = 0; s_hash_we = 0; s_hash_addr = 0; s_hash_be = 0; s_hash_wdata = 0;
        s_key_req = 0; s_key_we = 0; s_key_addr = 0; s_key_be = 0; s_key_wdata = 0;
        s_protect = 8'h00; s_zeroize = 1'b0;
        s_coeffv_req_valid = 4'h0; s_coeffv_we = 4'h0; s_coeffv_addr = 52'h0;
        s_coeffv_be = 16'h0; s_coeffv_wdata = 128'h0; s_coeffv_rsp_ready = 4'hF;
        s_map_cfg = 4'b0000; s_qos_cfg = 6'b000000; s_qos_owner_cfg = 32'h0; s_qos_timeout_cfg = 32'h0; s_perf_clr = 1'b0;

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (8) @(posedge clk);

        // 1. Host write/read across all 8 banks at word 0 and word 1023
        for (i = 0; i < 8; i = i + 1) begin
            host_wr((i[12:0]), 32'hA000_0000 + i, 4'hF);
            host_wr((13'd767 << 3) | i[12:0], 32'hB000_0000 + i, 4'hF);
        end
        for (i = 0; i < 8; i = i + 1) begin
            host_rd((i[12:0]), rd);
            check(rd, 32'hA000_0000 + i, "host_bank_w0");
            host_rd((13'd767 << 3) | i[12:0], rd);
            check(rd, 32'hB000_0000 + i, "host_bank_w767");
        end

        // 2. Byte enable partial write on bank 3
        host_wr(13'h0003, 32'h1122_3344, 4'hF);
        host_wr(13'h0003, 32'hAABB_CCDD, 4'b0101);
        host_rd(13'h0003, rd);
        check(rd, 32'h11BB_33DD, "host_byte_enable");

        // 3. Scalar / coeff / hash / key read paths
        scalar_rd(13'h0000, rd); check(rd, 32'hA000_0000, "scalar_rd");
        coeff_rd(13'h0001, rd);  check(rd, 32'hA000_0001, "coeff_rd");
        hash_rd(13'h0002, rd);   check(rd, 32'hA000_0002, "hash_rd");
        key_rd(13'h0003, rd);    check(rd, 32'h11BB_33DD, "key_rd");

        // 4. Four simple masters in parallel, distinct banks: expect same-cycle grants
        @(negedge clk);
        s_scalar_req = 1'b1; s_scalar_we = 1'b0; s_scalar_addr = 13'h0000; s_scalar_be = 4'hF;
        s_coeff_req  = 1'b1; s_coeff_we  = 1'b0; s_coeff_addr  = 13'h0001; s_coeff_be  = 4'hF;
        s_hash_req   = 1'b1; s_hash_we   = 1'b0; s_hash_addr   = 13'h0002; s_hash_be   = 4'hF;
        s_key_req    = 1'b1; s_key_we    = 1'b0; s_key_addr    = 13'h0004; s_key_be    = 4'hF;
        @(posedge clk);
        while (!(s_scalar_gnt || s_coeff_gnt || s_hash_gnt || s_key_gnt)) @(posedge clk);
        if (!(s_scalar_gnt && s_coeff_gnt && s_hash_gnt && s_key_gnt)) begin
            $display("FAIL parallel_simple: gnts scalar=%b coeff=%b hash=%b key=%b cyc=%0d",
                     s_scalar_gnt, s_coeff_gnt, s_hash_gnt, s_key_gnt, cyc);
            errors = errors + 1;
        end else begin
            $display("PASS parallel_simple: same-cycle 4-bank grant");
        end
        check(s_scalar_rdata, 32'hA000_0000, "parallel_scalar");
        check(s_coeff_rdata, 32'hA000_0001, "parallel_coeff");
        check(s_hash_rdata, 32'hA000_0002, "parallel_hash");
        check(s_key_rdata, 32'hA000_0004, "parallel_key");
        @(negedge clk);
        s_scalar_req = 0; s_coeff_req = 0; s_hash_req = 0; s_key_req = 0;

        // 5. NTT 4 lanes parallel write then read on banks 0..3 (decoupled protocol)
        @(negedge clk);
        s_ntt_req_valid = 4'b1111; s_ntt_we = 4'b1111; s_ntt_be = 16'hFFFF;
        s_ntt_addr = {13'h0203, 13'h0202, 13'h0201, 13'h0200};
        s_ntt_wdata = {32'hD000_0003, 32'hD000_0002, 32'hD000_0001, 32'hD000_0000};
        @(posedge clk);
        if (s_ntt_req_ready !== 4'b1111) begin
            $display("FAIL ntt_wr_parallel ready=%b", s_ntt_req_ready);
            errors = errors + 1;
        end else begin
            $display("PASS ntt_wr_parallel: ready=%b", s_ntt_req_ready);
        end
        @(negedge clk);
        s_ntt_req_valid = 0; s_ntt_we = 0; s_ntt_be = 0; s_ntt_addr = 0; s_ntt_wdata = 0;

        @(negedge clk);
        s_ntt_req_valid = 4'b1111; s_ntt_we = 4'b0000; s_ntt_be = 16'hFFFF;
        s_ntt_addr = {13'h0203, 13'h0202, 13'h0201, 13'h0200};
        @(posedge clk);
        if (s_ntt_req_ready !== 4'b1111) begin
            $display("FAIL ntt_rd_parallel ready=%b", s_ntt_req_ready);
            errors = errors + 1;
        end else begin
            $display("PASS ntt_rd_parallel: ready=%b", s_ntt_req_ready);
        end
        @(negedge clk);
        s_ntt_req_valid = 0;
        while (!(s_ntt_rsp_valid[0] && s_ntt_rsp_valid[1] && s_ntt_rsp_valid[2] && s_ntt_rsp_valid[3]))
            @(negedge clk);
        check(s_ntt_rsp_rdata[31:0],    32'hD000_0000, "ntt_lane0");
        check(s_ntt_rsp_rdata[63:32],   32'hD000_0001, "ntt_lane1");
        check(s_ntt_rsp_rdata[95:64],   32'hD000_0002, "ntt_lane2");
        check(s_ntt_rsp_rdata[127:96],  32'hD000_0003, "ntt_lane3");
        @(negedge clk);
        s_ntt_we = 0; s_ntt_be = 0; s_ntt_addr = 0;

        // 6. FFT 2 lanes parallel write/read on banks 4..5
        @(negedge clk);
        s_fft_req_valid = 2'b11; s_fft_we = 2'b11; s_fft_be = 8'hFF;
        s_fft_addr = {13'h0215, 13'h0214};
        s_fft_wdata = {32'hE000_0001, 32'hE000_0000};
        @(posedge clk);
        while (s_fft_req_ready !== 2'b11) @(posedge clk);
        $display("PASS fft_wr_parallel: ready=%b", s_fft_req_ready);
        @(negedge clk);
        s_fft_req_valid = 0; s_fft_we = 0; s_fft_be = 0; s_fft_addr = 0; s_fft_wdata = 0;

        @(negedge clk);
        s_fft_req_valid = 2'b11; s_fft_we = 2'b00; s_fft_be = 8'hFF;
        s_fft_addr = {13'h0215, 13'h0214};
        @(posedge clk);
        while (s_fft_req_ready !== 2'b11) @(posedge clk);
        $display("PASS fft_rd_parallel: ready=%b", s_fft_req_ready);
        @(negedge clk);
        s_fft_req_valid = 0; s_fft_we = 0; s_fft_be = 0; s_fft_addr = 0;
        while (!(s_fft_rsp_valid[0] && s_fft_rsp_valid[1])) @(negedge clk);
        check(s_fft_rsp_rdata[31:0],  32'hE000_0000, "fft_lane0");
        check(s_fft_rsp_rdata[63:32], 32'hE000_0001, "fft_lane1");
        @(posedge clk); @(negedge clk);

        // 7. Bank conflict: two masters same bank; both must complete correctly
        fork
            begin
                scalar_rd(13'h0000, rd);
                if (rd !== 32'hA000_0000) begin
                    $display("FAIL conflict_scalar got=%08x", rd); errors = errors + 1;
                end
            end
            begin
                reg [31:0] rd2;
                coeff_rd(13'h0000, rd2);
                if (rd2 !== 32'hA000_0000) begin
                    $display("FAIL conflict_coeff got=%08x", rd2); errors = errors + 1;
                end
            end
        join
        $display("PASS bank_conflict");

        // 7b. Scalar full 10-bit bank word address max (0x1FFF)
        scalar_wr(13'h1FFF, 32'hC000_7777);
        scalar_rd(13'h1FFF, rd);
        check(rd, 32'hC000_7777, "scalar_max_addr");

        // 7c. 4-read + 4-write concurrent bank access with vector lanes
        host_wr(13'h0304, 32'h4400_0004, 4'hF);
        host_wr(13'h0305, 32'h4400_0005, 4'hF);
        host_wr(13'h0306, 32'h4400_0006, 4'hF);
        host_wr(13'h0307, 32'h4400_0007, 4'hF);
        @(negedge clk);
        s_coeffv_req_valid = 4'hF; s_coeffv_we = 4'hF; s_coeffv_be = 16'hFFFF;
        s_coeffv_addr = {13'h0303, 13'h0302, 13'h0301, 13'h0300};
        s_coeffv_wdata = {32'h3300_0003, 32'h3300_0002, 32'h3300_0001, 32'h3300_0000};
        s_ntt_req_valid = 4'hF; s_ntt_we = 4'b0000; s_ntt_be = 16'hFFFF;
        s_ntt_addr = {13'h0307, 13'h0306, 13'h0305, 13'h0304};
        @(posedge clk);
        if (!(s_coeffv_req_ready == 4'hF && s_ntt_req_ready == 4'hF)) begin
            $display("FAIL 4r4w_parallel coeffv_ready=%b ntt_ready=%b cyc=%0d",
                     s_coeffv_req_ready, s_ntt_req_ready, cyc);
            errors = errors + 1;
        end else $display("PASS 4r4w_parallel: coeffv_ready=%b ntt_ready=%b", s_coeffv_req_ready, s_ntt_req_ready);
        @(negedge clk);
        s_coeffv_req_valid = 4'h0; s_ntt_req_valid = 4'h0;
        s_coeffv_we = 4'h0; s_coeffv_be = 16'h0; s_coeffv_addr = 52'h0; s_coeffv_wdata = 128'h0;
        s_ntt_we = 4'h0; s_ntt_be = 16'h0; s_ntt_addr = 52'h0;
        repeat (4) @(posedge clk);

        // 7d. Performance counters: clear, count, conflict detection
        @(negedge clk); s_perf_clr = 1'b1; @(negedge clk); s_perf_clr = 1'b0;
        host_wr(13'h0010, 32'h5151_0010, 4'hF);
        host_rd(13'h0010, rd); check(rd, 32'h5151_0010, "perf_host_rw");
        if ((o_perf_cycles == 32'd0) ||
            (o_perf_requests != (o_perf_reads + o_perf_writes)) ||
            (o_perf_reads == 32'd0) || (o_perf_writes == 32'd0)) begin
            $display("FAIL perf_counters cyc=%0d req=%0d rd=%0d wr=%0d conf=%0d",
                     o_perf_cycles, o_perf_requests, o_perf_reads, o_perf_writes, o_perf_conflicts);
            errors = errors + 1;
        end else $display("PASS perf_counters cyc=%0d req=%0d rd=%0d wr=%0d",
                          o_perf_cycles, o_perf_requests, o_perf_reads, o_perf_writes);
        fork
            begin
                reg [31:0] r1;
                scalar_rd(13'h0010, r1);
            end
            begin
                reg [31:0] r2;
                coeff_rd(13'h0010, r2);
            end
        join
        if (o_perf_conflicts == 32'd0) begin
            $display("FAIL perf_conflict_zero"); errors = errors + 1;
        end else $display("PASS perf_conflict_count=%0d", o_perf_conflicts);

        // 7e. Programmable bank mapping: all modes preserve logical addressing
        for (mb = 1; mb < 4; mb = mb + 1) begin
            s_map_cfg = {2'b00, mb[1:0]};
            for (i = 0; i < 8; i = i + 1) begin
                host_wr((13'h0040 | i[12:0]), 32'hD100_0000 + mb * 32'h100 + i, 4'hF);
                host_wr((13'h1000 | i[12:0]), 32'hD200_0000 + mb * 32'h100 + i, 4'hF);
            end
            for (i = 0; i < 8; i = i + 1) begin
                host_rd((13'h0040 | i[12:0]), rd);
                check(rd, 32'hD100_0000 + mb * 32'h100 + i, "map_swizzle_rd");
                host_rd((13'h1000 | i[12:0]), rd);
                check(rd, 32'hD200_0000 + mb * 32'h100 + i, "map_pingpong_rd");
            end
        end
        s_map_cfg = 4'b0000;

        // 7e2. Bank-pair organization mapping mode preserves logical data
        s_map_cfg = 4'b0100;
        for (i = 0; i < 8; i = i + 1) begin
            host_wr((13'h0500 | i[12:0]), 32'hE100_0000 + i, 4'hF);
            host_wr((13'h0F00 | (i << 3)), 32'hE200_0000 + i, 4'hF);
        end
        for (i = 0; i < 8; i = i + 1) begin
            host_rd((13'h0500 | i[12:0]), rd);
            check(rd, 32'hE100_0000 + i, "pair_map_rd_lo");
            host_rd((13'h0F00 | (i << 3)), rd);
            check(rd, 32'hE200_0000 + i, "pair_map_rd_hi");
        end
        s_map_cfg = 4'b0000;
        $display("PASS bank_pair_mapping_modes");

        // 7e3. QoS priority policy: control/host high vs vector high
        @(negedge clk);
        s_qos_cfg = 6'b000001; // enable, control/host priority
        s_host_valid = 1'b1; s_host_we = 1'b1; s_host_addr = 13'h0680;
        s_host_be = 4'hF; s_host_wdata = 32'h1111_0000;
        s_coeff_req = 1'b1; s_coeff_we = 1'b1; s_coeff_addr = 13'h0680;
        s_coeff_be = 4'hF; s_coeff_wdata = 32'h2222_0000;
        #1;
        if ((s_host_ready !== 1'b1) || (s_coeff_gnt !== 1'b0)) begin
            $display("FAIL qos_host_prio host_ready=%b coeff_gnt=%b", s_host_ready, s_coeff_gnt);
            errors = errors + 1;
        end else $display("PASS qos_host_priority");
        @(negedge clk);
        s_host_valid = 1'b0;
        #1;
        if (s_coeff_gnt !== 1'b1) begin
            $display("FAIL qos_host_prio_second coeff_gnt=%b", s_coeff_gnt); errors = errors + 1;
        end
        @(posedge clk);
        @(negedge clk);
        s_coeff_req = 1'b0;

        s_qos_cfg = 6'b000011; // enable, vector/coeff priority
        s_host_valid = 1'b1; s_host_we = 1'b1; s_host_addr = 13'h0681;
        s_host_be = 4'hF; s_host_wdata = 32'h3333_0000;
        s_coeff_req = 1'b1; s_coeff_we = 1'b1; s_coeff_addr = 13'h0681;
        s_coeff_be = 4'hF; s_coeff_wdata = 32'h4444_0000;
        #1;
        if ((s_host_ready !== 1'b0) || (s_coeff_gnt !== 1'b1)) begin
            $display("FAIL qos_coeff_prio host_ready=%b coeff_gnt=%b", s_host_ready, s_coeff_gnt);
            errors = errors + 1;
        end else $display("PASS qos_coeff_priority");
        @(negedge clk);
        s_coeff_req = 1'b0;
        #1;
        if (s_host_ready !== 1'b1) begin
            $display("FAIL qos_coeff_prio_second host_ready=%b", s_host_ready); errors = errors + 1;
        end
        @(posedge clk);
        @(negedge clk);
        s_host_valid = 1'b0;
        s_qos_cfg = 6'b000000;
        host_rd(13'h0681, rd);
        check(rd, 32'h3333_0000, "qos_final_value");

        // 7e4. QoS aging: low-priority coeff request eventually preempts continuous host writes
        begin : qos_aging_test
            integer ac;
            reg aging_granted;
            aging_granted = 1'b0;
            @(negedge clk);
            s_qos_cfg = 6'b001_001; // aging threshold code 1 (4 cycles), control priority
            s_host_valid = 1'b1; s_host_we = 1'b1; s_host_addr = 13'h0690;
            s_host_be = 4'hF; s_host_wdata = 32'h5555_0000;
            s_coeff_req = 1'b1; s_coeff_we = 1'b1; s_coeff_addr = 13'h0690;
            s_coeff_be = 4'hF; s_coeff_wdata = 32'h6666_0000;
            for (ac = 0; ac < 24; ac = ac + 1) begin
                #1;
                if (s_coeff_gnt === 1'b1) begin
                    aging_granted = 1'b1;
                    ac = 24;
                end else begin
                    @(negedge clk);
                end
            end
            if (!aging_granted) begin
                $display("FAIL qos_aging coeff starved");
                errors = errors + 1;
            end else $display("PASS qos_aging");
            @(negedge clk);
            s_host_valid = 1'b0; s_coeff_req = 1'b0;
            s_qos_cfg = 6'b000000;
        end

        // 7e5. Per-owner programmable priority weights (register 0x080 style)
        @(negedge clk);
        s_qos_cfg = 6'b000_001; // enable, control mode baseline
        s_qos_owner_cfg = 32'h8000_00C1; // enable weights: coeff=3, host=1
        s_host_valid = 1'b1; s_host_we = 1'b1; s_host_addr = 13'h06A0;
        s_host_be = 4'hF; s_host_wdata = 32'h7777_0000;
        s_coeff_req = 1'b1; s_coeff_we = 1'b1; s_coeff_addr = 13'h06A0;
        s_coeff_be = 4'hF; s_coeff_wdata = 32'h8888_0000;
        #1;
        if ((s_host_ready !== 1'b0) || (s_coeff_gnt !== 1'b1)) begin
            $display("FAIL qos_owner_weight1 host_ready=%b coeff_gnt=%b", s_host_ready, s_coeff_gnt);
            errors = errors + 1;
        end else $display("PASS qos_owner_weight_coeff");
        @(negedge clk);
        s_coeff_req = 1'b0;
        #1;
        if (s_host_ready !== 1'b1) begin
            $display("FAIL qos_owner_weight1_second host_ready=%b", s_host_ready); errors = errors + 1;
        end
        @(posedge clk);
        @(negedge clk);
        s_host_valid = 1'b0;
        s_qos_owner_cfg = 32'h8000_0001; // enable weights: coeff=0, host=1
        s_host_valid = 1'b1; s_host_we = 1'b1; s_host_addr = 13'h06A1;
        s_host_be = 4'hF; s_host_wdata = 32'h9999_0000;
        s_coeff_req = 1'b1; s_coeff_we = 1'b1; s_coeff_addr = 13'h06A1;
        s_coeff_be = 4'hF; s_coeff_wdata = 32'hAAAA_0000;
        #1;
        if ((s_host_ready !== 1'b1) || (s_coeff_gnt !== 1'b0)) begin
            $display("FAIL qos_owner_weight2 host_ready=%b coeff_gnt=%b", s_host_ready, s_coeff_gnt);
            errors = errors + 1;
        end else $display("PASS qos_owner_weight_host");
        @(negedge clk);
        s_host_valid = 1'b0;
        #1;
        if (s_coeff_gnt !== 1'b1) begin
            $display("FAIL qos_owner_weight2_second coeff_gnt=%b", s_coeff_gnt); errors = errors + 1;
        end
        @(posedge clk);
        @(negedge clk);
        s_coeff_req = 1'b0;
        s_qos_owner_cfg = 32'h0;
        s_qos_cfg = 6'b000000;

        // 7e6. Per-owner timeout override (register 0x084 style)
        begin : qos_owner_timeout_test
            integer ac;
            reg ot_granted;
            ot_granted = 1'b0;
            @(negedge clk);
            s_qos_cfg = 6'b000_001; // global aging off, control mode host high
            s_qos_owner_cfg = 32'h0;
            s_qos_timeout_cfg = 32'h0000_0200; // OWN_COEFF timeout code 1 (4 cycles)
            s_host_valid = 1'b1; s_host_we = 1'b1; s_host_addr = 13'h06B0;
            s_host_be = 4'hF; s_host_wdata = 32'hBBBB_0000;
            s_coeff_req = 1'b1; s_coeff_we = 1'b1; s_coeff_addr = 13'h06B0;
            s_coeff_be = 4'hF; s_coeff_wdata = 32'hCCCC_0000;
            for (ac = 0; ac < 24; ac = ac + 1) begin
                #1;
                if (s_coeff_gnt === 1'b1) begin
                    ot_granted = 1'b1;
                    ac = 24;
                end else begin
                    @(negedge clk);
                end
            end
            if (!ot_granted) begin
                $display("FAIL qos_owner_timeout coeff starved"); errors = errors + 1;
            end else $display("PASS qos_owner_timeout");
            @(negedge clk);
            s_host_valid = 1'b0; s_coeff_req = 1'b0;
            s_qos_timeout_cfg = 32'h0;
            s_qos_cfg = 6'b000000;
        end

        // 7f. Random concurrent 4-master stress with bank conflicts
        for (rk = 0; rk < 64; rk = rk + 1) begin
            rb0 = $urandom_range(0, 7);
            rb1 = $urandom_range(0, 7);
            rb2 = $urandom_range(0, 7);
            rb3 = $urandom_range(0, 7);
            fork
                begin
                    reg [31:0] rr0;
                    scalar_rd(rb0[12:0], rr0);
                    if (rr0 !== ((rb0 == 3) ? 32'h11BB_33DD : (32'hA000_0000 + rb0))) begin
                        $display("FAIL rand_stress scalar b=%0d got=%08x rk=%0d", rb0, rr0, rk);
                        errors = errors + 1;
                    end
                end
                begin
                    reg [31:0] rr1;
                    coeff_rd(rb1[12:0], rr1);
                    if (rr1 !== ((rb1 == 3) ? 32'h11BB_33DD : (32'hA000_0000 + rb1))) begin
                        $display("FAIL rand_stress coeff b=%0d got=%08x rk=%0d", rb1, rr1, rk);
                        errors = errors + 1;
                    end
                end
                begin
                    reg [31:0] rr2;
                    hash_rd(rb2[12:0], rr2);
                    if (rr2 !== ((rb2 == 3) ? 32'h11BB_33DD : (32'hA000_0000 + rb2))) begin
                        $display("FAIL rand_stress hash b=%0d got=%08x rk=%0d", rb2, rr2, rk);
                        errors = errors + 1;
                    end
                end
                begin
                    reg [31:0] rr3;
                    key_rd(rb3[12:0], rr3);
                    if (rr3 !== ((rb3 == 3) ? 32'h11BB_33DD : (32'hA000_0000 + rb3))) begin
                        $display("FAIL rand_stress key b=%0d got=%08x rk=%0d", rb3, rr3, rk);
                        errors = errors + 1;
                    end
                end
            join
        end
        $display("PASS random_concurrent_stress: 64 rounds x 4 masters");

        // 8. Protected host region default deny
        host_rd(13'h1800, rd);
        check(rd, 32'h0, "host_key_region_rd_denied");
        if (m_fault[0] !== 1'b1) begin
            $display("FAIL m_fault not set: %b", m_fault); errors = errors + 1;
        end else $display("PASS host_key_region_fault");

        // 9. Parallel zeroize and blocking of new access
        host_wr(13'h0005, 32'h1234_5678, 4'hF);
        host_wr(13'h0045, 32'h9ABC_DEF0, 4'hF);
        @(negedge clk);
        s_zeroize = 1'b1;
        @(negedge clk);
        s_zeroize = 1'b0;
        t0 = cyc;
        host_rd(13'h0025, rd);
        t1 = cyc;
        if ((t1 - t0) < 1000) begin
            $display("FAIL zeroize_blocking: latency=%0d", t1 - t0); errors = errors + 1;
        end else begin
            $display("PASS zeroize_blocking: latency=%0d", t1 - t0);
        end
        check(rd, 32'h0, "zeroize_read_zero");
        host_rd(13'h0005, rd); check(rd, 32'h0, "zeroized_bank5");
        host_rd(13'h0045, rd); check(rd, 32'h0, "zeroized_bank7?");
        scalar_rd(13'h0000, rd); check(rd, 32'h0, "zeroized_bank0");
        scalar_rd(13'h1FFF, rd); check(rd, 32'h0, "zeroized_max_addr");

        if (errors == 0)
            $display("ALL TESTS PASSED");
        else
            $display("TESTS FAILED: %0d errors", errors);
        $finish;
    end

    initial begin
        #2000000;
        $display("TIMEOUT");
        $finish;
    end
endmodule