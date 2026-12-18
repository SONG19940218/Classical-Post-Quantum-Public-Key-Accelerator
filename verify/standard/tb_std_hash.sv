`timescale 1ns/1ps
module tb_std_hash;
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

    integer cyc, hcyc0, hcyc_tot;
    initial cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    task automatic hash_cmd(input [1:0] op, input [2:0] alg, input [12:0] addr, input [15:0] len, input [1:0] exp_err);
    integer t0;
    begin
        @(negedge clk);
        while (!cmd_ready) @(negedge clk);
        cmd_op = op; cmd_alg = alg; cmd_addr = addr; cmd_len = len; cmd_valid = 1;
        @(posedge clk);
        @(negedge clk); cmd_valid = 0;
        t0 = cyc;
        while (!rsp_done) @(negedge clk);
        if (rsp_error !== exp_err) begin
            $display("FAIL hash_cmd op=%0d err=%0d exp=%0d", op, rsp_error, exp_err); errors = errors + 1;
        end else $display("PASS hash_cmd op=%0d err=%0d cycles=%0d", op, rsp_error, cyc - t0);
    end
    endtask

    // Add standard-vector scratch/model storage
    reg [7:0]  msg_buf [0:1023];
    reg [31:0] md_words_buf [0:255];
    integer model_err_cnt;
    integer rd, k, q, rc, pass_cnt, fail_cnt, e0, alg_i, msg_b, md_b, msg_w, md_w;
    string nm, mf, df;
    reg [31:0] tmpw [0:1023];
    integer bb, ai_calc;
    reg [1:0] m_op;
    reg [15:0] m_len;
    integer m_abs_idx, m_sqz_beat, m_sqz_rem, cur_msg_bytes, cur_md_bytes;
    reg [2:0] exp_cmd_alg;
    reg [15:0] exp_cmd_len;
    reg hif_run;
    integer hc;

    always @(posedge clk) begin
        if (!rst_n) begin
            m_op <= 0; m_len <= 0; m_abs_idx <= 0; m_sqz_beat <= 0; m_sqz_rem <= 0;
            hif_rsp_valid <= 0; hif_rsp_data <= 0; hif_rsp_last <= 0; hif_rsp_error <= 0;
        end else begin
            if (hif_rsp_valid && hif_rsp_ready) begin
                hif_rsp_valid <= 0;
                m_sqz_beat <= m_sqz_beat + 1;
                if (m_sqz_rem >= 8) m_sqz_rem <= m_sqz_rem - 8;
                else m_sqz_rem <= 0;
            end
            if (hif_cmd_valid && hif_cmd_ready) begin
                m_op <= hif_cmd_op;
                m_len <= hif_cmd_len;
                if (hif_cmd_op == 1) m_abs_idx <= 0;
                if (hif_cmd_op == 3) begin
                    m_sqz_beat <= 0;
                    m_sqz_rem <= hif_cmd_len;
                end
                if ((hif_cmd_alg !== exp_cmd_alg) || (hif_cmd_len !== exp_cmd_len))
                    model_err_cnt <= model_err_cnt + 1;
            end
            if (hif_data_valid && hif_data_ready) begin
                ai_calc = m_abs_idx;
                for (bb = 0; bb < 8; bb = bb + 1) begin
                    if (hif_data_keep[bb]) begin
                        if ((ai_calc < 1024) && (hif_data[8*bb +: 8] === msg_buf[ai_calc]))
                            ai_calc = ai_calc + 1;
                        else begin
                            model_err_cnt <= model_err_cnt + 1;
                            ai_calc = ai_calc + 1;
                        end
                    end
                end
                m_abs_idx <= ai_calc;
                if (hif_data_last && (ai_calc != cur_msg_bytes))
                    model_err_cnt <= model_err_cnt + 1;
            end
            if (hif_rsp_ready && (m_op == 3) && (m_sqz_rem != 0) && !hif_rsp_valid) begin
                hif_rsp_valid <= 1;
                hif_rsp_data <= {md_words_buf[2*m_sqz_beat+1], md_words_buf[2*m_sqz_beat]};
                hif_rsp_last <= (m_sqz_rem <= 8);
                hif_rsp_error <= 0;
            end
        end
    end

    task automatic run_hash_cmd(input [1:0] op, input [2:0] alg, input [12:0] addr,
                                input [15:0] len, input [15:0] ecmd_len);
    begin
        exp_cmd_alg = alg;
        exp_cmd_len = ecmd_len;
        hash_cmd(op, alg, addr, len, 2'b00);
    end
    endtask

    initial begin
        errors = 0; pass_cnt = 0; fail_cnt = 0; model_err_cnt = 0;
        rst_n = 0;
        cmd_valid = 0; cmd_op = 0; cmd_alg = 0; cmd_addr = 0; cmd_len = 0;
        stream_ready = 1; hif_cmd_ready = 1; hif_data_ready = 1;
        hif_rsp_valid = 0; hif_rsp_data = 0; hif_rsp_last = 0; hif_rsp_error = 0;
        exp_cmd_alg = 0; exp_cmd_len = 0;
        for (k = 0; k < 8192; k = k + 1) mem[k] = 32'h0;
        for (k = 0; k < 1024; k = k + 1) msg_buf[k] = 8'h0;
        for (k = 0; k < 256; k = k + 1) md_words_buf[k] = 32'h0;
        repeat (4) @(posedge clk);
        @(negedge clk); rst_n = 1;
        repeat (8) @(posedge clk);
        rd = $fopen("verify/standard/vectors/gen/hash_manifest.txt", "r");
        rc = $fgets(nm, rd);
        while (!$feof(rd)) begin
            rc = $fscanf(rd, "%s %d %d %d %s %d %s %d\n", nm, alg_i, msg_b, md_b, mf, msg_w, df, md_w);
            if (rc != 8) begin if (rc > 0) $display("WARN hash parse rc=%0d", rc); continue; end
            if (nm.substr(0,0) == "#") continue;
            for (k = 0; k < 8192; k = k + 1) mem[k] = 32'h0;
            for (k = 0; k < 1024; k = k + 1) tmpw[k] = 32'h0;
            if (msg_w > 0) $readmemh($sformatf("verify/standard/vectors/gen/%s", mf), tmpw, 0, msg_w-1);
            for (k = 0; k < msg_w; k = k + 1) mem[13'h000 + k] = tmpw[k];
            for (k = 0; k < msg_b; k = k + 1)
                msg_buf[k] = tmpw[k >> 2] >> (8 * (k & 3));
            for (k = 0; k < 256; k = k + 1) tmpw[k] = 32'h0;
            if (md_w > 0) $readmemh($sformatf("verify/standard/vectors/gen/%s", df), tmpw, 0, md_w-1);
            for (k = 0; k < md_w; k = k + 1) md_words_buf[k] = tmpw[k];
            for (k = 0; k < 2048; k = k + 1) mem[13'h400 + k] = 32'h0;
            cur_msg_bytes = msg_b; cur_md_bytes = md_b;
            e0 = model_err_cnt;
            hc = errors;
            hcyc0 = cyc;
            run_hash_cmd(2'd0, alg_i[2:0], 13'h0, 16'd0, 16'd0);
            if (msg_b > 0)
                run_hash_cmd(2'd1, alg_i[2:0], 13'h000, msg_b[15:0], msg_b[15:0]);
            else
                run_hash_cmd(2'd1, alg_i[2:0], 13'h000, 16'd0, 16'd0);
            run_hash_cmd(2'd2, alg_i[2:0], 13'h0, 16'd0, 16'd0);
            run_hash_cmd(2'd3, alg_i[2:0], 13'h400, md_b[15:0], md_b[15:0]);
            hcyc_tot = cyc - hcyc0;
            for (k = 0; k < 32; k = k + 1) @(negedge clk);
            if (model_err_cnt != e0) begin
                $display("  MODEL_ERR %s count=%0d", nm, model_err_cnt - e0);
            end
            for (k = 0; k < md_w; k = k + 1) begin
                if (mem[13'h400 + k] !== md_words_buf[k]) begin
                    if ((errors - hc) < 4) $display("  MISMATCH %s [%0d] got=%08x exp=%08x", nm, k, mem[13'h400+k], md_words_buf[k]);
                    errors = errors + 1;
                end
            end
            if (errors != hc) begin
                $display("STD_FAIL hash %s mism=%0d", nm, errors - hc);
                fail_cnt = fail_cnt + 1;
            end else begin
                $display("STD_PASS hash %s bytes=%0d cycles=%0d", nm, msg_b, hcyc_tot);
                pass_cnt = pass_cnt + 1;
            end
        end
        $fclose(rd);
        $display("STD_SUMMARY hash pass=%0d fail=%0d errors=%0d model_err=%0d", pass_cnt, fail_cnt, errors, model_err_cnt);
        $finish;
    end
    initial begin #20000000; $display("TIMEOUT"); $finish; end
endmodule
