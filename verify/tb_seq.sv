`timescale 1ns/1ps
module tb_seq;
    reg clk, rst_n;
    initial clk = 0;
    always #5 clk = ~clk;
    integer errors;
    integer cyc;
    always @(posedge clk) cyc <= cyc + 1;

    reg         cmd_valid;
    wire        cmd_ready;
    reg  [31:0] cmd_op;
    reg  [63:0] cmd_arg;
    wire        rsp_valid;
    reg         rsp_ready;
    wire [7:0]  rsp_status;

    reg         fw_valid;
    wire        fw_ready;
    reg         fw_we;
    reg  [11:0] fw_addr;
    reg  [31:0] fw_wdata;
    reg  [3:0]  fw_be;
    wire [31:0] fw_rdata;
    wire        fw_ram_en, fw_ram_we;
    wire [11:0] fw_ram_addr;
    wire [31:0] fw_ram_wdata;
    reg  [31:0] fw_ram_rdata;
    wire        fw_rom_en;
    wire [11:0] fw_rom_addr;
    reg  [31:0] fw_rom_rdata;

    reg [31:0] ram [0:4095];
    reg [31:0] rom [0:4095];
    always @(posedge clk) begin
        if (fw_ram_en) begin
            if (fw_ram_we) begin
                if (fw_be[0]) ram[fw_ram_addr][7:0]   <= fw_ram_wdata[7:0];
                if (fw_be[1]) ram[fw_ram_addr][15:8]  <= fw_ram_wdata[15:8];
                if (fw_be[2]) ram[fw_ram_addr][23:16] <= fw_ram_wdata[23:16];
                if (fw_be[3]) ram[fw_ram_addr][31:24] <= fw_ram_wdata[31:24];
            end else begin
                fw_ram_rdata <= ram[fw_ram_addr];
            end
        end
        if (fw_rom_en) fw_rom_rdata <= rom[fw_rom_addr];
    end

    wire        scalar_valid, ntt_valid, coeff_valid, fft_valid, hash_valid, key_valid, mon_valid;
    wire [5:0]  scalar_op; wire [12:0] scalar_opa, scalar_opb, scalar_opr, scalar_opext; wire [7:0] scalar_param; wire [13:0] scalar_len, scalar_bits;
    wire [2:0]  ntt_op; wire [12:0] ntt_opa, ntt_opb, ntt_opr; wire [9:0] ntt_len; wire [7:0] ntt_param;
    wire [3:0]  coeff_op; wire [12:0] coeff_opa, coeff_opb, coeff_opr; wire [9:0] coeff_len; wire [7:0] coeff_param;
    wire [2:0]  fft_op; wire [12:0] fft_opa, fft_opb, fft_opr; wire [9:0] fft_len; wire [7:0] fft_param;
    wire [1:0]  hash_op; wire [2:0] hash_alg; wire [12:0] hash_addr; wire [15:0] hash_len;
    wire [2:0]  key_op; wire [2:0] key_slot; wire [12:0] key_addr; wire [10:0] key_len;
    wire [2:0]  mon_op; wire [31:0] mon_param;
    reg s_scalar_done, s_ntt_done, s_coeff_done, s_fft_done, s_hash_done, s_key_done, s_mon_done;
    reg [1:0] s_scalar_error, s_ntt_error, s_coeff_error, s_fft_error, s_hash_error, s_key_error, s_mon_error;
    reg [3:0] s_mon_fault;

    pka_seq_ctrl #(.MEM_AW(13), .FW_AW(12)) u_dut (
        .clk(clk), .rst_n(rst_n),
        .s_cmd_valid(cmd_valid), .s_cmd_ready(cmd_ready), .s_cmd_op(cmd_op), .s_cmd_arg(cmd_arg),
        .m_rsp_valid(rsp_valid), .m_rsp_ready(rsp_ready), .m_rsp_status(rsp_status),
        .s_fw_valid(fw_valid), .s_fw_ready(fw_ready), .s_fw_we(fw_we), .s_fw_addr(fw_addr),
        .s_fw_wdata(fw_wdata), .s_fw_rdata(fw_rdata),
        .o_fw_ram_en(fw_ram_en), .o_fw_ram_we(fw_ram_we), .o_fw_ram_addr(fw_ram_addr),
        .o_fw_ram_wdata(fw_ram_wdata), .i_fw_ram_rdata(fw_ram_rdata),
        .o_fw_rom_en(fw_rom_en), .o_fw_rom_addr(fw_rom_addr), .i_fw_rom_rdata(fw_rom_rdata),
        .m_scalar_valid(scalar_valid), .m_scalar_ready(1'b1), .m_scalar_op(scalar_op),
        .m_scalar_opa(scalar_opa), .m_scalar_opb(scalar_opb), .m_scalar_opr(scalar_opr),
        .m_scalar_opext(scalar_opext), .m_scalar_param(scalar_param), .m_scalar_len(scalar_len), .m_scalar_bits(scalar_bits),
        .s_scalar_done(s_scalar_done), .s_scalar_error(s_scalar_error),
        .m_ntt_valid(ntt_valid), .m_ntt_ready(1'b1), .m_ntt_op(ntt_op), .m_ntt_opa(ntt_opa),
        .m_ntt_opb(ntt_opb), .m_ntt_opr(ntt_opr), .m_ntt_len(ntt_len), .m_ntt_param(ntt_param),
        .s_ntt_done(s_ntt_done), .s_ntt_error(s_ntt_error),
        .m_coeff_valid(coeff_valid), .m_coeff_ready(1'b1), .m_coeff_op(coeff_op),
        .m_coeff_opa(coeff_opa), .m_coeff_opb(coeff_opb), .m_coeff_opr(coeff_opr),
        .m_coeff_len(coeff_len), .m_coeff_param(coeff_param),
        .s_coeff_done(s_coeff_done), .s_coeff_error(s_coeff_error),
        .m_fft_valid(fft_valid), .m_fft_ready(1'b1), .m_fft_op(fft_op), .m_fft_opa(fft_opa),
        .m_fft_opb(fft_opb), .m_fft_opr(fft_opr), .m_fft_len(fft_len), .m_fft_param(fft_param),
        .s_fft_done(s_fft_done), .s_fft_error(s_fft_error),
        .m_hash_valid(hash_valid), .m_hash_ready(1'b1), .m_hash_op(hash_op), .m_hash_alg(hash_alg),
        .m_hash_addr(hash_addr), .m_hash_len(hash_len), .s_hash_done(s_hash_done), .s_hash_error(s_hash_error),
        .m_key_valid(key_valid), .m_key_ready(1'b1), .m_key_op(key_op), .m_key_slot(key_slot),
        .m_key_addr(key_addr), .m_key_len(key_len), .s_key_done(s_key_done), .s_key_error(s_key_error),
        .m_mon_valid(mon_valid), .m_mon_ready(1'b1), .m_mon_op(mon_op), .m_mon_param(mon_param),
        .s_mon_done(s_mon_done), .s_mon_error(s_mon_error), .s_mon_fault(s_mon_fault)
    );

    integer coeff_seen;
    reg [3:0] cap_coeff_op; reg [12:0] cap_coeff_opa, cap_coeff_opb, cap_coeff_opr; reg [9:0] cap_coeff_len; reg [7:0] cap_coeff_param;

    // Auto-respond to coeff engine one cycle after valid (also capture fields)
    always @(posedge clk) begin
        s_coeff_done <= coeff_valid;
        if (coeff_valid) begin
            coeff_seen = coeff_seen + 1;
            cap_coeff_op = coeff_op; cap_coeff_opa = coeff_opa; cap_coeff_opb = coeff_opb;
            cap_coeff_opr = coeff_opr; cap_coeff_len = coeff_len; cap_coeff_param = coeff_param;
        end
    end

    task automatic send_cmd(input [31:0] op, input [63:0] arg, output [7:0] status);
    integer guard;
    begin
        @(negedge clk);
        cmd_op = op; cmd_arg = arg; cmd_valid = 1;
        @(posedge clk);
        // wait for ready handshake
        guard = 0; while (!cmd_ready && guard < 50) begin @(posedge clk); guard = guard + 1; end
        @(negedge clk); cmd_valid = 0;
        guard = 0; while (!rsp_valid && guard < 200) begin @(negedge clk); guard = guard + 1; end
        if (!rsp_valid) begin $display("FAIL seq_cmd timeout op=%08x state=%0d pc=%x fwsel=%b", op, u_dut.state, u_dut.pc, u_dut.fw_sel); errors = errors + 1; status = 8'hFF; end
        else begin status = rsp_status; end
        rsp_ready = 1; @(posedge clk); @(negedge clk); rsp_ready = 0;
        repeat (2) @(negedge clk);
    end
    endtask

    task automatic fw_write(input [11:0] a, input [31:0] d, input [3:0] be);
    integer guard;
    begin
        @(negedge clk);
        fw_we = 1; fw_addr = a; fw_wdata = d; fw_be = be; fw_valid = 1;
        @(posedge clk);
        guard = 0; while (!fw_ready && guard < 100) begin @(posedge clk); guard = guard + 1; end
        @(negedge clk); fw_valid = 0; fw_we = 0;
        repeat (2) @(negedge clk);
    end
    endtask

    task automatic fw_read(input [11:0] a, output [31:0] d);
    integer guard;
    begin
        @(negedge clk);
        fw_we = 0; fw_addr = a; fw_be = 4'hF; fw_valid = 1;
        guard = 0;
        while (!fw_ready && guard < 100) begin @(negedge clk); guard = guard + 1; end
        if (!fw_ready) begin $display("FAIL fw_read timeout"); errors = errors + 1; end
        @(posedge clk);
        @(negedge clk); fw_valid = 0;
        repeat (2) @(negedge clk);
        d = fw_rdata;
    end
    endtask

    reg [7:0] st;
    reg [31:0] rdat;
    integer i;
    initial begin
        errors = 0; coeff_seen = 0; cyc = 0;
        rst_n = 0;
        cmd_valid = 0; cmd_op = 0; cmd_arg = 0; rsp_ready = 0;
        fw_valid = 0; fw_we = 0; fw_addr = 0; fw_wdata = 0; fw_be = 0;
        fw_ram_rdata = 0; fw_rom_rdata = 0;
        s_scalar_done = 0; s_ntt_done = 0; s_coeff_done = 0; s_fft_done = 0; s_hash_done = 0; s_key_done = 0; s_mon_done = 0;
        s_scalar_error = 0; s_ntt_error = 0; s_coeff_error = 0; s_fft_error = 0; s_hash_error = 0; s_key_error = 0; s_mon_error = 0;
        s_mon_fault = 0;
        for (i = 0; i < 4096; i = i + 1) begin ram[i] = 32'h0; rom[i] = 32'h0; end
        // FW program in RAM at 0
        ram[0] = {4'h0, 4'd3, 6'd5, 8'h02, 10'd4}; // COEFF op5 param2 len4
        ram[1] = 32'h248AC123;
        ram[2] = 32'h00055E1E;
        ram[3] = 32'hF000_0000;
        repeat (4) @(posedge clk);
        @(negedge clk); rst_n = 1;
        repeat (8) @(posedge clk);

        // FW write/read window test
        fw_write(12'h020, 32'h11223344, 4'hF);
        fw_read(12'h020, rdat);
        if (rdat !== 32'h11223344 || ram[12'h020] !== 32'h11223344) begin
            $display("FAIL seq_fw_rw rdata=%08x ram=%08x", rdat, ram[12'h020]); errors = errors + 1;
        end else $display("PASS seq_fw_rw");

        // Direct coeff command via host command interface
        coeff_seen = 0;
        send_cmd({4'h0,4'd3,6'd6,8'h55,10'h2A}, (64'hABC << 39) | (64'h789 << 26) | (64'h456 << 13) | 64'h123, st);
        if (st !== 8'h00 || coeff_seen != 1 || cap_coeff_op !== 6 || cap_coeff_param !== 8'h55 ||
            cap_coeff_len !== 10'h2A || cap_coeff_opa !== 13'h123 || cap_coeff_opb !== 13'h456 ||
            cap_coeff_opr !== 13'h789) begin
            $display("FAIL seq_direct_coeff st=%02x seen=%0d op=%0d param=%02x len=%0d opa=%x opb=%x opr=%x",
                     st, coeff_seen, cap_coeff_op, cap_coeff_param, cap_coeff_len, cap_coeff_opa, cap_coeff_opb, cap_coeff_opr);
            errors = errors + 1;
        end else $display("PASS seq_direct_coeff");

        // Invalid command class -> status 1
        coeff_seen = 0;
        send_cmd(32'h7000_0000, 64'h0, st);
        if (st !== 8'h01 || coeff_seen != 0) begin $display("FAIL seq_invalid_class st=%02x seen=%0d", st, coeff_seen); errors = errors + 1; end
        else $display("PASS seq_invalid_class");

        // RUN_FW from RAM starting at 0 (arg bit16=1), expect one coeff op then terminator
        coeff_seen = 0;
        send_cmd(32'hC000_0000, 64'h0000_0000_0001_0000, st);
        if (st !== 8'h00 || coeff_seen != 1 || cap_coeff_op !== 5 || cap_coeff_param !== 2 ||
            cap_coeff_len !== 4 || cap_coeff_opa !== 13'h123 || cap_coeff_opb !== 13'h456 ||
            cap_coeff_opr !== 13'h789 || cap_coeff_len !== 4) begin
            $display("FAIL seq_run_fw st=%02x seen=%0d op=%0d param=%0d len=%0d opa=%x opb=%x opr=%x",
                     st, coeff_seen, cap_coeff_op, cap_coeff_param, cap_coeff_len, cap_coeff_opa, cap_coeff_opb, cap_coeff_opr);
            errors = errors + 1;
        end else $display("PASS seq_run_fw_ram");

        // RUN_FW from ROM with branch: 0: D-word NOP? use E jump at 0 -> 2; at 2: F terminate
        rom[0] = 32'hE000_0000;
        rom[1] = 32'h0000_0002;
        rom[2] = 32'hF000_0000;
        send_cmd(32'hC000_0000, 64'h0000_0000_0000_0000, st);
        if (st !== 8'h00) begin $display("FAIL seq_run_fw_rom st=%02x", st); errors = errors + 1; end
        else $display("PASS seq_run_fw_rom_branch");

        // Pipelined multi-instruction firmware: D pair followed by 8 coeff macro-ops
        // and F terminator. Logs cycles for comparison.
        coeff_seen = 0;
        ram[12'h0FE] = 32'hD000_0000; ram[12'h0FF] = 32'h0000_0000;
        for (i = 0; i < 8; i = i + 1) begin
            ram[12'h100 + i*3]     = {4'h0, 4'd3, 6'd6, (8'h40 + i[7:0]), 10'd4};
            ram[12'h100 + i*3 + 1] = 32'h1234_5600 + i;
            ram[12'h100 + i*3 + 2] = 32'h0000_0000;
        end
        ram[12'h118] = 32'hF000_0000; ram[12'h119] = 32'hDEAD_BEEF;
        coeff_seen = 0;
        i = cyc;
        send_cmd(32'hC000_0000, 64'h0000_0000_0001_00FE, st);
        if (st !== 8'h00 || coeff_seen != 8 || cap_coeff_op !== 6 || cap_coeff_param !== 8'h47 ||
            cap_coeff_len !== 4) begin
            $display("FAIL seq_run_fw_pipeline st=%02x seen=%0d op=%0d param=%02x len=%0d",
                     st, coeff_seen, cap_coeff_op, cap_coeff_param, cap_coeff_len);
            errors = errors + 1;
        end else $display("PASS seq_run_fw_pipeline cycles=%0d", cyc - i);

        // Branch over garbage to a target macro-op, then F terminator
        ram[12'h180] = 32'hE000_0000; ram[12'h181] = 32'h0000_01C0;
        ram[12'h182] = {4'h0, 4'd3, 6'd6, 8'hAA, 10'd1};
        ram[12'h183] = 32'h0000_0111; ram[12'h184] = 32'h0000_0000;
        ram[12'h1C0] = {4'h0, 4'd3, 6'd6, 8'h22, 10'd5};
        ram[12'h1C1] = 32'h0400_0ABC; ram[12'h1C2] = 32'h0000_0000;
        ram[12'h1C3] = 32'hF000_0000; ram[12'h1C4] = 32'hDEAD_BEEF;
        coeff_seen = 0;
        send_cmd(32'hC000_0000, 64'h0000_0000_0001_0180, st);
        if (st !== 8'h00 || coeff_seen != 1 || cap_coeff_op !== 6 || cap_coeff_param !== 8'h22 ||
            cap_coeff_len !== 5 || cap_coeff_opa !== 13'h0ABC || cap_coeff_opb !== 13'h0 ||
            cap_coeff_opr !== 13'h1) begin
            $display("FAIL seq_run_fw_branch st=%02x seen=%0d op=%0d param=%02x len=%0d opa=%x opb=%x opr=%x",
                     st, coeff_seen, cap_coeff_op, cap_coeff_param, cap_coeff_len, cap_coeff_opa, cap_coeff_opb, cap_coeff_opr);
            errors = errors + 1;
        end else $display("PASS seq_run_fw_branch");

        // Invalid firmware class word after word1 -> error status 1
        ram[12'h200] = 32'h1000_0000; ram[12'h201] = 32'h0000_0000;
        send_cmd(32'hC000_0000, 64'h0000_0000_0001_0200, st);
        if (st !== 8'h01) begin $display("FAIL seq_run_fw_badclass st=%02x", st); errors = errors + 1; end
        else $display("PASS seq_run_fw_badclass");

        if (errors == 0) $display("SEQ TESTS PASSED");
        else $display("SEQ TESTS FAILED: %0d errors", errors);
        $finish;
    end
    initial begin #500000; $display("TIMEOUT"); $finish; end
endmodule