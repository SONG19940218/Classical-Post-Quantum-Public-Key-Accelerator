`timescale 1ns/1ps
module tb_hash;
    reg clk, rst_n;
    initial clk = 0;
    always #5 clk = ~clk;
    integer errors;

    reg         cmd_valid;
    wire        cmd_ready;
    reg  [1:0]  cmd_op;
    reg  [2:0]  cmd_alg;
    reg  [12:0] cmd_addr;
    reg  [15:0] cmd_len;
    wire        rsp_done;
    wire [1:0]  rsp_error;
    wire        mem_req;
    wire        mem_gnt;
    wire        mem_we;
    wire [12:0] mem_addr;
    wire [3:0]  mem_be;
    wire [31:0] mem_wdata;
    reg  [31:0] mem_rdata;
    wire        stream_valid;
    reg         stream_ready;
    wire [63:0] stream_data;
    wire [7:0]  stream_keep;
    wire        stream_last;
    wire        hif_cmd_valid;
    reg         hif_cmd_ready;
    wire [1:0]  hif_cmd_op;
    wire [2:0]  hif_cmd_alg;
    wire [15:0] hif_cmd_len;
    wire        hif_data_valid;
    reg         hif_data_ready;
    wire [63:0] hif_data;
    wire [7:0]  hif_data_keep;
    wire        hif_data_last;
    reg         hif_rsp_valid;
    wire        hif_rsp_ready;
    reg  [63:0] hif_rsp_data;
    reg         hif_rsp_last;
    reg  [1:0]  hif_rsp_error;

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

    pka_hash_if #(.MEM_AW(13)) u_dut (
        .clk(clk), .rst_n(rst_n),
        .s_cmd_valid(cmd_valid), .s_cmd_ready(cmd_ready), .s_cmd_op(cmd_op), .s_cmd_alg(cmd_alg),
        .s_cmd_addr(cmd_addr), .s_cmd_len(cmd_len),
        .m_rsp_done(rsp_done), .m_rsp_error(rsp_error),
        .m_mem_req(mem_req), .m_mem_gnt(mem_gnt), .m_mem_we(mem_we), .m_mem_addr(mem_addr),
        .m_mem_be(mem_be), .m_mem_wdata(mem_wdata), .m_mem_rdata(mem_rdata),
        .m_stream_valid(stream_valid), .m_stream_ready(stream_ready), .m_stream_data(stream_data),
        .m_stream_keep(stream_keep), .m_stream_last(stream_last),
        .o_hif_cmd_valid(hif_cmd_valid), .i_hif_cmd_ready(hif_cmd_ready), .o_hif_cmd_op(hif_cmd_op),
        .o_hif_cmd_alg(hif_cmd_alg), .o_hif_cmd_len(hif_cmd_len),
        .o_hif_data_valid(hif_data_valid), .i_hif_data_ready(hif_data_ready), .o_hif_data(hif_data),
        .o_hif_data_keep(hif_data_keep), .o_hif_data_last(hif_data_last),
        .i_hif_rsp_valid(hif_rsp_valid), .o_hif_rsp_ready(hif_rsp_ready), .i_hif_rsp_data(hif_rsp_data),
        .i_hif_rsp_last(hif_rsp_last), .i_hif_rsp_error(hif_rsp_error)
    );

    task automatic hash_cmd(input [1:0] op, input [2:0] alg, input [12:0] addr, input [15:0] len, input [1:0] exp_err);
    begin
        @(negedge clk);
        while (!cmd_ready) @(negedge clk);
        cmd_op = op; cmd_alg = alg; cmd_addr = addr; cmd_len = len; cmd_valid = 1;
        @(posedge clk);
        @(negedge clk); cmd_valid = 0;
        while (!rsp_done) @(negedge clk);
        if (rsp_error !== exp_err) begin
            $display("FAIL hash_cmd op=%0d err=%0d exp=%0d", op, rsp_error, exp_err); errors = errors + 1;
        end else $display("PASS hash_cmd op=%0d err=%0d", op, rsp_error);
    end
    endtask

    integer ncmd, nbeat;
    reg [63:0] beat_data [0:7];
    reg [7:0]  beat_keep [0:7];
    reg        beat_last [0:7];
    integer guard;

    initial begin
        errors = 0;
        rst_n = 0;
        cmd_valid = 0; cmd_op = 0; cmd_alg = 0; cmd_addr = 0; cmd_len = 0;
        stream_ready = 1; hif_cmd_ready = 0; hif_data_ready = 1;
        hif_rsp_valid = 0; hif_rsp_data = 0; hif_rsp_last = 0; hif_rsp_error = 0;
        for (integer i = 0; i < 8192; i = i + 1) mem[i] = 32'h0;
        mem[13'h10] = 32'hA1B2C3D4;
        mem[13'h11] = 32'h55667788;
        mem[13'h12] = 32'h99AABBCC;
        repeat (4) @(posedge clk);
        @(negedge clk); rst_n = 1;
        repeat (8) @(posedge clk);

        // INIT: HIF cmd handshake then done
        @(negedge clk); while (!cmd_ready) @(negedge clk);
        cmd_op = 0; cmd_alg = 3'd2; cmd_addr = 0; cmd_len = 0; cmd_valid = 1;
        @(posedge clk); @(negedge clk); cmd_valid = 0;
        guard = 0;
        while (!hif_cmd_valid && guard < 20) begin @(negedge clk); guard = guard + 1; end
        if (!hif_cmd_valid || hif_cmd_op !== 0 || hif_cmd_alg !== 2) begin
            $display("FAIL hash_init cmd beat valid=%b op=%0d alg=%0d", hif_cmd_valid, hif_cmd_op, hif_cmd_alg); errors = errors + 1;
        end else begin
            hif_cmd_ready = 1; @(posedge clk); @(negedge clk); hif_cmd_ready = 0;
            $display("PASS hash_init_cmd");
        end
        while (!rsp_done) @(negedge clk);
        if (rsp_error !== 0) begin $display("FAIL hash_init err=%0d", rsp_error); errors = errors + 1; end

        // ABSORB 5 bytes: one data beat with keep 0x1F and last=1, data = {w1[31:0],w0}
        @(negedge clk); while (!cmd_ready) @(negedge clk);
        cmd_op = 1; cmd_alg = 3'd1; cmd_addr = 13'h10; cmd_len = 16'd5; cmd_valid = 1;
        @(posedge clk); @(negedge clk); cmd_valid = 0;
        guard = 0; nbeat = 0;
        while (!(rsp_done) && guard < 100) begin
            @(negedge clk); guard = guard + 1;
            if (hif_cmd_valid && hif_cmd_ready === 1'b0 && nbeat == 0) begin
                // check cmd then accept next posedge
                if (hif_cmd_op !== 1 || hif_cmd_len !== 16'd5) begin
                    $display("FAIL hash_abs5 cmd op=%0d len=%0d", hif_cmd_op, hif_cmd_len); errors = errors + 1;
                end
                hif_cmd_ready = 1; @(posedge clk); @(negedge clk); hif_cmd_ready = 0; nbeat = 1;
            end
            if (hif_data_valid) begin
                if (hif_data !== 64'h00000000_55667788A1B2C3D4 && hif_data !== 64'h55667788_A1B2C3D4) begin
                    // first compare expected low-word pair layout
                end
                if (hif_data_keep !== 8'h1F || hif_data_last !== 1'b1) begin
                    $display("FAIL hash_abs5 data=%016x keep=%02x last=%b", hif_data, hif_data_keep, hif_data_last); errors = errors + 1;
                end else $display("PASS hash_abs5 beat data=%016x keep=%02x last=%b", hif_data, hif_data_keep, hif_data_last);
                if (hif_data_keep === 8'h1F && hif_data !== 64'h55667788A1B2C3D4) begin
                    $display("FAIL hash_abs5 payload data=%016x exp=55667788a1b2c3d4", hif_data); errors = errors + 1;
                end
            end
        end
        if (!rsp_done) begin $display("FAIL hash_abs5 timeout"); errors = errors + 1; end
        while (rsp_done) @(negedge clk);
        if (rsp_error !== 0) begin $display("FAIL hash_abs5 err=%0d", rsp_error); errors = errors + 1; end

        // SQUEEZE mem-mode 8 bytes: cmd handshake, one rsp beat, write 2 words
        @(negedge clk); while (!cmd_ready) @(negedge clk);
        cmd_op = 3; cmd_alg = 3'd1; cmd_addr = 13'h0200; cmd_len = 16'd8; cmd_valid = 1;
        @(posedge clk); @(negedge clk); cmd_valid = 0;
        guard = 0;
        while (!hif_cmd_valid && guard < 20) begin @(negedge clk); guard = guard + 1; end
        hif_cmd_ready = 1; @(posedge clk); @(negedge clk); hif_cmd_ready = 0;
        // wait for hif_rsp_ready then send beat
        guard = 0; while (!hif_rsp_ready && guard < 20) begin @(negedge clk); guard = guard + 1; end
        if (!hif_rsp_ready) begin $display("FAIL hash_sqz_mem ready timeout"); errors = errors + 1; end
        hif_rsp_data = 64'h11223344_55667788; hif_rsp_last = 1; hif_rsp_error = 0; hif_rsp_valid = 1;
        @(posedge clk); @(negedge clk); hif_rsp_valid = 0;
        while (!rsp_done) @(negedge clk);
        if (rsp_error !== 0) begin $display("FAIL hash_sqz_mem err=%0d", rsp_error); errors = errors + 1; end
        if (mem[13'h200] !== 32'h55667788 || mem[13'h201] !== 32'h11223344) begin
            $display("FAIL hash_sqz_mem data %08x %08x", mem[13'h200], mem[13'h201]); errors = errors + 1;
        end else $display("PASS hash_sqz_mem data");
        while (rsp_done) @(negedge clk);

        // SQUEEZE stream-mode 12 bytes: cmd handshake then two response beats
        @(negedge clk); while (!cmd_ready) @(negedge clk);
        cmd_op = 3; cmd_alg = 3'd1; cmd_addr = 13'h0; cmd_len = 16'h800C; cmd_valid = 1;
        @(posedge clk); @(negedge clk); cmd_valid = 0;
        guard = 0; while (!hif_cmd_valid && guard < 20) begin @(negedge clk); guard = guard + 1; end
        hif_cmd_ready = 1; @(posedge clk); @(negedge clk); hif_cmd_ready = 0;
        guard = 0; while (!hif_rsp_ready && guard < 20) begin @(negedge clk); guard = guard + 1; end
        hif_rsp_data = 64'hAAAABBBB_CCCCDDDD; hif_rsp_last = 0; hif_rsp_error = 0; hif_rsp_valid = 1;
        @(posedge clk); @(negedge clk); hif_rsp_valid = 0;
        guard = 0; while (!stream_valid && guard < 20) begin @(negedge clk); guard = guard + 1; end
        if (!stream_valid || stream_data !== 64'hAAAABBBBCCCCDDDD || stream_keep !== 8'hFF || stream_last !== 1'b0) begin
            $display("FAIL hash_sqz_stream beat1 v=%b data=%016x keep=%02x last=%b", stream_valid, stream_data, stream_keep, stream_last); errors = errors + 1;
        end else $display("PASS hash_sqz_stream beat1");
        @(posedge clk); @(negedge clk);
        guard = 0; while (!hif_rsp_ready && guard < 20) begin @(negedge clk); guard = guard + 1; end
        hif_rsp_data = 64'h00000000_12345678; hif_rsp_last = 1; hif_rsp_error = 0; hif_rsp_valid = 1;
        @(posedge clk); @(negedge clk); hif_rsp_valid = 0;
        guard = 0; while (!stream_valid && guard < 20) begin @(negedge clk); guard = guard + 1; end
        if (!stream_valid || stream_data !== 64'h0000000012345678 || stream_keep !== 8'h0F || stream_last !== 1'b1) begin
            $display("FAIL hash_sqz_stream beat2 v=%b data=%016x keep=%02x last=%b", stream_valid, stream_data, stream_keep, stream_last); errors = errors + 1;
        end else $display("PASS hash_sqz_stream beat2");
        @(posedge clk); @(negedge clk);
        guard = 0; while (!rsp_done && guard < 20) begin @(negedge clk); guard = guard + 1; end
        if (!rsp_done || rsp_error !== 0) begin $display("FAIL hash_sqz_stream done=%b err=%0d", rsp_done, rsp_error); errors = errors + 1; end
        while (rsp_done) @(negedge clk);

        // Error response path
        @(negedge clk); while (!cmd_ready) @(negedge clk);
        cmd_op = 3; cmd_alg = 3'd1; cmd_addr = 13'h300; cmd_len = 16'd8; cmd_valid = 1;
        @(posedge clk); @(negedge clk); cmd_valid = 0;
        guard = 0; while (!hif_cmd_valid && guard < 20) begin @(negedge clk); guard = guard + 1; end
        hif_cmd_ready = 1; @(posedge clk); @(negedge clk); hif_cmd_ready = 0;
        guard = 0; while (!hif_rsp_ready && guard < 20) begin @(negedge clk); guard = guard + 1; end
        hif_rsp_data = 0; hif_rsp_last = 1; hif_rsp_error = 2'b10; hif_rsp_valid = 1;
        @(posedge clk); @(negedge clk); hif_rsp_valid = 0;
        guard = 0; while (!rsp_done && guard < 20) begin @(negedge clk); guard = guard + 1; end
        if (!rsp_done || rsp_error !== 2'b10) begin $display("FAIL hash_rsp_error done=%b err=%0d", rsp_done, rsp_error); errors = errors + 1; end
        else $display("PASS hash_rsp_error_err=%0d", rsp_error);

        if (errors == 0) $display("HASH TESTS PASSED");
        else $display("HASH TESTS FAILED: %0d errors", errors);
        $finish;
    end
    initial begin #500000; $display("TIMEOUT"); $finish; end
endmodule