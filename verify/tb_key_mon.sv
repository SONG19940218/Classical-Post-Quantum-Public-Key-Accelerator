`timescale 1ns/1ps
module tb_key_mon;
    reg clk;
    reg rst_n;
    initial clk = 0;
    always #5 clk = ~clk;
    integer errors;

    // key_mgmt signals
    reg         k_cmd_valid;
    wire        k_cmd_ready;
    reg  [2:0]  k_cmd_op;
    reg  [2:0]  k_cmd_slot;
    reg  [12:0] k_cmd_addr;
    reg  [10:0] k_cmd_len;
    wire        k_rsp_done;
    wire [1:0]  k_rsp_error;
    wire        k_mem_req;
    wire        k_mem_gnt;
    wire        k_mem_we;
    wire [12:0] k_mem_addr;
    wire [3:0]  k_mem_be;
    wire [31:0] k_mem_wdata;
    reg  [31:0] k_mem_rdata;
    reg         k_zeroize;
    reg         k_key_valid;
    wire        k_key_ready;
    reg  [3:0]  k_key_op;
    reg  [2:0]  k_key_slot;
    reg  [63:0] k_key_data;
    reg         k_key_last;
    wire        k_rsp_valid;
    reg         k_key_rsp_ready;
    wire [1:0]  k_rsp_status;
    wire [63:0] k_rdata;
    wire        k_rsp_last;
    wire [3:0]  k_fault;

    reg [31:0] kmem [0:8191];
    assign k_mem_gnt = k_mem_req;
    always @(*) k_mem_rdata = kmem[k_mem_addr];
    always @(posedge clk) begin
        if (k_mem_req && k_mem_gnt && k_mem_we) begin
            if (k_mem_be[0]) kmem[k_mem_addr][7:0]   <= k_mem_wdata[7:0];
            if (k_mem_be[1]) kmem[k_mem_addr][15:8]  <= k_mem_wdata[15:8];
            if (k_mem_be[2]) kmem[k_mem_addr][23:16] <= k_mem_wdata[23:16];
            if (k_mem_be[3]) kmem[k_mem_addr][31:24] <= k_mem_wdata[31:24];
        end
    end

    pka_key_mgmt #(.MEM_AW(13), .KEY_SLOTS(8)) u_key (
        .clk(clk), .rst_n(rst_n),
        .s_cmd_valid(k_cmd_valid), .s_cmd_ready(k_cmd_ready), .s_cmd_op(k_cmd_op),
        .s_cmd_slot(k_cmd_slot), .s_cmd_addr(k_cmd_addr), .s_cmd_len(k_cmd_len),
        .m_rsp_done(k_rsp_done), .m_rsp_error(k_rsp_error),
        .m_mem_req(k_mem_req), .m_mem_gnt(k_mem_gnt), .m_mem_we(k_mem_we),
        .m_mem_addr(k_mem_addr), .m_mem_be(k_mem_be), .m_mem_wdata(k_mem_wdata), .m_mem_rdata(k_mem_rdata),
        .s_zeroize(k_zeroize),
        .i_key_valid(k_key_valid), .o_key_ready(k_key_ready), .i_key_op(k_key_op),
        .i_key_slot(k_key_slot), .i_key_data(k_key_data), .i_key_last(k_key_last),
        .o_key_rsp_valid(k_rsp_valid), .i_key_rsp_ready(k_key_rsp_ready),
        .o_key_rsp_status(k_rsp_status), .o_key_rdata(k_rdata), .o_key_rsp_last(k_rsp_last),
        .m_fault(k_fault)
    );

    // monitor signals
    reg         m_cmd_valid;
    wire        m_cmd_ready;
    reg  [2:0]  m_cmd_op;
    reg  [31:0] m_cmd_param;
    wire        m_rsp_done;
    wire [1:0]  m_rsp_error;
    wire [3:0]  m_rsp_fault;
    reg  [3:0]  s_scalar_fault, s_ntt_fault, s_coeff_fault, s_fft_fault, s_mem_fault, s_key_fault;
    wire [7:0]  m_protect;
    wire        m_key_zeroize;
    wire [31:0] m_fault_count;
    wire [31:0] m_status;
    reg  [31:0] i_noise_src;
    reg         i_noise_src_valid;
    reg         i_dpa_disable;

    pka_monitor u_mon (
        .clk(clk), .rst_n(rst_n),
        .s_cmd_valid(m_cmd_valid), .s_cmd_ready(m_cmd_ready), .s_cmd_op(m_cmd_op), .s_cmd_param(m_cmd_param),
        .m_rsp_done(m_rsp_done), .m_rsp_error(m_rsp_error), .m_rsp_fault(m_rsp_fault),
        .s_scalar_fault(s_scalar_fault), .s_ntt_fault(s_ntt_fault), .s_coeff_fault(s_coeff_fault),
        .s_fft_fault(s_fft_fault), .s_mem_fault(s_mem_fault), .s_key_fault(s_key_fault),
        .m_protect(m_protect), .m_key_zeroize(m_key_zeroize),
        .o_fault_count(m_fault_count), .o_status(m_status),
        .i_noise_src(i_noise_src), .i_noise_src_valid(i_noise_src_valid), .i_dpa_disable(i_dpa_disable)
    );

    integer i;
    task automatic key_cmd(input [2:0] op, input [2:0] slot, input [12:0] addr, input [10:0] len, input [1:0] exp_err);
    begin
        @(negedge clk);
        k_cmd_op = op; k_cmd_slot = slot; k_cmd_addr = addr; k_cmd_len = len; k_cmd_valid = 1;
        while (!k_cmd_ready) @(negedge clk);
        @(posedge clk);
        @(negedge clk); k_cmd_valid = 0;
        while (!k_rsp_done) @(negedge clk);
        if (k_rsp_error !== exp_err) begin
            $display("FAIL key_cmd op=%0d error=%0d exp=%0d", op, k_rsp_error, exp_err); errors = errors + 1;
        end else $display("PASS key_cmd op=%0d error=%0d", op, k_rsp_error);
    end
    endtask

    task automatic key_send_beat(input [63:0] d, input last);
    begin
        @(negedge clk);
        while (!k_key_ready) @(negedge clk);
        k_key_data = d; k_key_last = last; k_key_valid = 1;
        @(posedge clk);
        @(negedge clk); k_key_valid = 0;
    end
    endtask

    task automatic key_get_rsp(input [1:0] exp_st, input [63:0] exp_d, input exp_last);
        integer guard;
    begin
        k_key_rsp_ready = 0;
        guard = 0;
        while (!k_rsp_valid && guard < 1000) begin @(negedge clk); guard = guard + 1; end
        if (!k_rsp_valid) begin
            $display("FAIL key_get_rsp timeout"); errors = errors + 1;
        end else begin
            if (k_rsp_status !== exp_st || k_rdata !== exp_d || k_rsp_last !== exp_last) begin
                $display("FAIL key_get_rsp st=%0d exp=%0d data=%016x exp=%016x last=%b exp=%b",
                         k_rsp_status, exp_st, k_rdata, exp_d, k_rsp_last, exp_last);
                errors = errors + 1;
            end else $display("PASS key_get_rsp st=%0d data=%016x last=%b", k_rsp_status, k_rdata, k_rsp_last);
            k_key_rsp_ready = 1;
            @(posedge clk);
            @(negedge clk); k_key_rsp_ready = 0;
        end
    end
    endtask

    task automatic mon_cmd(input [2:0] op, input [31:0] param, input [1:0] exp_err);
    begin
        @(negedge clk);
        while (!m_cmd_ready) @(negedge clk);
        m_cmd_op = op; m_cmd_param = param; m_cmd_valid = 1;
        @(posedge clk);
        @(negedge clk); m_cmd_valid = 0;
        while (!m_rsp_done) @(negedge clk);
        if (m_rsp_error !== exp_err) begin
            $display("FAIL mon_cmd op=%0d err=%0d exp=%0d", op, m_rsp_error, exp_err); errors = errors + 1;
        end else $display("PASS mon_cmd op=%0d err=%0d protect=%02x", op, m_rsp_error, m_protect);
    end
    endtask

    integer seq_done_count;
    always @(posedge clk) begin
    end
    always @(posedge clk) if (k_rsp_done) seq_done_count = seq_done_count + 1;

    initial begin
        errors = 0; seq_done_count = 0;
        rst_n = 0;
        k_cmd_valid = 0; k_cmd_op = 0; k_cmd_slot = 0; k_cmd_addr = 0; k_cmd_len = 0;
        k_zeroize = 0; k_key_valid = 0; k_key_op = 0; k_key_slot = 0; k_key_data = 0; k_key_last = 0; k_key_rsp_ready = 0;
        m_cmd_valid = 0; m_cmd_op = 0; m_cmd_param = 0;
        s_scalar_fault = 0; s_ntt_fault = 0; s_coeff_fault = 0; s_fft_fault = 0; s_mem_fault = 0; s_key_fault = 0;
        i_noise_src = 0; i_noise_src_valid = 0; i_dpa_disable = 0;
        for (i = 0; i < 8192; i = i + 1) kmem[i] = 32'hA5A50000 + i[15:0];
        repeat (5) @(posedge clk);
        @(negedge clk); rst_n = 1;
        repeat (8) @(posedge clk);

        // ---- monitor tests ----
        if (m_protect !== 8'h07) begin $display("FAIL mon reset protect=%02x", m_protect); errors = errors + 1; end
        else $display("PASS mon_reset_protect=%02x", m_protect);
        mon_cmd(3'd1, 32'h0, 2'b00);
        mon_cmd(3'd2, 32'h0000_000B, 2'b00);
        if (m_protect !== 8'h0B) begin $display("FAIL mon set_protect=%02x", m_protect); errors = errors + 1; end
        // force zeroize
        mon_cmd(3'd4, 32'h0, 2'b00);
        if (!m_key_zeroize) begin $display("FAIL mon force_zeroize no pulse"); errors = errors + 1; end
        else $display("PASS mon_force_zeroize_pulse");
        // KAT with no fault -> pass
        mon_cmd(3'd0, 32'h0, 2'b00);
        // fault aggregation + auto-zeroize when protect bit3 set (protect=0x0B has bit3=1)
        @(negedge clk); s_ntt_fault = 4'b0100; @(posedge clk); @(negedge clk); s_ntt_fault = 0;
        if (m_rsp_fault !== 4'b0100) begin $display("FAIL mon fault sticky=%b", m_rsp_fault); errors = errors + 1; end
        else $display("PASS mon_fault_sticky=%b", m_rsp_fault);
        if (m_fault_count == 32'h0) begin $display("FAIL mon fault_count zero"); errors = errors + 1; end
        else $display("PASS mon_fault_count=%0d", m_fault_count);
        if (!m_key_zeroize) begin $display("FAIL mon auto zeroize on fault"); errors = errors + 1; end
        else $display("PASS mon_auto_zeroize_on_fault");
        // KAT with fault during KAT -> error 2
        mon_cmd(3'd3, 32'h0, 2'b00); // clear fault
        @(negedge clk); while (!m_cmd_ready) @(negedge clk);
        m_cmd_op = 3'd0; m_cmd_valid = 1; @(posedge clk); @(negedge clk); m_cmd_valid = 0;
        repeat (3) @(posedge clk);
        @(negedge clk); s_mem_fault = 4'b0001; @(posedge clk); @(negedge clk); s_mem_fault = 0;
        while (!m_rsp_done) @(negedge clk);
        if (m_rsp_error !== 2'b10) begin $display("FAIL mon KAT fault err=%b", m_rsp_error); errors = errors + 1; end
        else $display("PASS mon_kat_fault_err=%b", m_rsp_error);
        mon_cmd(3'd3, 32'h0, 2'b00);
        if (m_rsp_fault !== 4'b0000) begin $display("FAIL mon clear_fault=%b", m_rsp_fault); errors = errors + 1; end
        else if (m_fault_count !== 32'h0) begin $display("FAIL mon fault_count clear=%0d", m_fault_count); errors = errors + 1; end
        else $display("PASS mon_fault_count_clear");
        mon_cmd(3'd7, 32'h0, 2'b01); // bad op

        // ---- key_mgmt tests ----
        // Initial key region values known pattern; do seq STATUS (sets rsp_seq_r stale)
        key_cmd(3'd3, 3'd2, 13'h0, 11'd0, 2'b00);

        // Import 2 beats into slot 2
        k_key_op = 4'd0; k_key_slot = 3'd2;
        key_send_beat(64'h1111222233334444, 1'b0);
        key_send_beat(64'hAAAABBBBCCCCDDDD, 1'b1);
        key_get_rsp(2'b00, 64'h0, 1'b1);
        repeat (2) @(posedge clk);
        if (u_key.u_key_ram.mem[512] === 32'h33334444 || u_key.u_key_ram.mem[513] === 32'h11112222 ||
            u_key.u_key_ram.mem[514] === 32'hCCCCDDDD || u_key.u_key_ram.mem[515] === 32'hAAAABBBB) begin
            $display("FAIL key import internal storage plaintext %08x %08x %08x %08x",
                     u_key.u_key_ram.mem[512], u_key.u_key_ram.mem[513], u_key.u_key_ram.mem[514], u_key.u_key_ram.mem[515]);
            errors = errors + 1;
        end else if ((u_key.u_key_ram.mem[512] ^ u_key.u_key_ram.mem[513]) === 32'h0) begin
            $display("FAIL key import internal masked degenerate %08x", u_key.u_key_ram.mem[512]); errors = errors + 1;
        end else if (kmem[13'h1A00] === 32'h33334444 || kmem[13'h1A01] === 32'h11112222) begin
            $display("FAIL key import leaked to external SRAM"); errors = errors + 1;
        end else $display("PASS key_import_internal_masked_storage");

        // Lock slot2
        @(negedge clk); k_key_op = 4'd2; k_key_slot = 3'd2; k_key_valid = 1;
        @(posedge clk); @(negedge clk); k_key_valid = 0;
        key_get_rsp(2'b00, 64'h0, 1'b1);

        // Interleave a STATUS seq command so stale rsp_seq_r=1 must not leak into external rsp
        key_cmd(3'd3, 3'd2, 13'h0, 11'd0, 2'b00);
        // Settle prior done pulse before clearing the counter
        @(posedge clk); @(negedge clk); seq_done_count = 0;
        // Locked slot import must return LOCKED and must not pulse seq rsp_done
        @(negedge clk); k_key_op = 4'd0; k_key_slot = 3'd2; k_key_data = 64'hDEAD; k_key_last = 1; k_key_valid = 1;
        @(posedge clk); @(negedge clk); k_key_valid = 0;
        key_get_rsp(2'b01, 64'h0, 1'b1);
        repeat (2) @(posedge clk);
        if (seq_done_count != 0) begin
            $display("FAIL key locked_import spurious seq_done=%0d", seq_done_count); errors = errors + 1;
        end else $display("PASS key_no_spurious_seq_done_on_external_error");

        // Seq STORE_FROM_MEM to locked slot -> error 2, fault bit0
        key_cmd(3'd1, 3'd2, 13'h0100, 11'd4, 2'b10);
        if (k_fault[0] !== 1'b1) begin $display("FAIL key locked_store fault=%b", k_fault); errors = errors + 1; end

        // Unlock and export
        @(negedge clk); k_key_op = 4'd3; k_key_slot = 3'd2; k_key_valid = 1;
        @(posedge clk); @(negedge clk); k_key_valid = 0;
        key_get_rsp(2'b00, 64'h0, 1'b1);
        @(negedge clk); k_key_op = 4'd1; k_key_slot = 3'd2; k_key_valid = 1;
        @(posedge clk); @(negedge clk); k_key_valid = 0;
        key_get_rsp(2'b00, 64'h1111222233334444, 1'b0);
        key_get_rsp(2'b00, 64'hAAAABBBBCCCCDDDD, 1'b1);

        // Seq LOAD_TO_MEM slot2 to 0x100 len 4
        key_cmd(3'd0, 3'd2, 13'h0100, 11'd4, 2'b00);
        repeat (2) @(posedge clk);
        if (kmem[13'h100] !== 32'h33334444 || kmem[13'h101] !== 32'h11112222 ||
            kmem[13'h102] !== 32'hCCCCDDDD || kmem[13'h103] !== 32'hAAAABBBB) begin
            $display("FAIL key load_to_mem %08x %08x %08x %08x",
                     kmem[13'h100], kmem[13'h101], kmem[13'h102], kmem[13'h103]); errors = errors + 1;
        end else $display("PASS key_load_to_mem");

        // Seq STORE_FROM_MEM into unlocked slot2, raw SRAM must remain masked
        for (i = 0; i < 4; i = i + 1) kmem[13'h0200 + i] = 32'h5A5A0000 + i;
        key_cmd(3'd1, 3'd2, 13'h0200, 11'd4, 2'b00);
        repeat (2) @(posedge clk);
        if (u_key.u_key_ram.mem[512] === 32'h5A5A0000 || u_key.u_key_ram.mem[513] === 32'h5A5A0001) begin
            $display("FAIL key store internal plaintext %08x %08x", u_key.u_key_ram.mem[512], u_key.u_key_ram.mem[513]);
            errors = errors + 1;
        end else if (kmem[13'h1A00] === 32'h5A5A0000 || kmem[13'h1A01] === 32'h5A5A0001) begin
            $display("FAIL key store leaked to external SRAM %08x %08x", kmem[13'h1A00], kmem[13'h1A01]);
            errors = errors + 1;
        end else $display("PASS key_store_internal_masked_storage");
        key_cmd(3'd0, 3'd2, 13'h0210, 11'd4, 2'b00);
        repeat (2) @(posedge clk);
        if (kmem[13'h0210] !== 32'h5A5A0000 || kmem[13'h0211] !== 32'h5A5A0001 ||
            kmem[13'h0212] !== 32'h5A5A0002 || kmem[13'h0213] !== 32'h5A5A0003) begin
            $display("FAIL key store/load roundtrip %08x %08x %08x %08x",
                     kmem[13'h0210], kmem[13'h0211], kmem[13'h0212], kmem[13'h0213]);
            errors = errors + 1;
        end else $display("PASS key_store_load_roundtrip");

        // Seq zeroize slot2
        key_cmd(3'd2, 3'd2, 13'h0, 11'd0, 2'b00);
        repeat (2) @(posedge clk);
        if (u_key.u_key_ram.mem[512] !== 32'h0 || u_key.u_key_ram.mem[767] !== 32'h0) begin
            $display("FAIL key slot zeroize internal %08x %08x", u_key.u_key_ram.mem[512], u_key.u_key_ram.mem[767]);
            errors = errors + 1;
        end else if (kmem[13'h1A00] === 32'h0) begin
            $display("FAIL key zeroize touched external SRAM"); errors = errors + 1;
        end else $display("PASS key_slot_zeroize");
        key_cmd(3'd0, 3'd2, 13'h0100, 11'd4, 2'b01); // empty slot load error

        if (errors == 0) $display("KEY_MON TESTS PASSED");
        else $display("KEY_MON TESTS FAILED: %0d errors", errors);
        $finish;
    end
    initial begin #2000000; $display("TIMEOUT"); $finish; end
endmodule