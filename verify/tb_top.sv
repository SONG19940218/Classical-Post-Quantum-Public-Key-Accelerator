`timescale 1ns/1ps
module sram_bank_top (
    input wire clk, input wire en, input wire we,
    input wire [9:0] addr, input wire [3:0] be, input wire [31:0] wdata,
    output reg [31:0] rdata
);
    reg [31:0] mem [0:1023];
    integer i;
    initial begin
        rdata = 32'h0;
        for (i = 0; i < 1024; i = i + 1) mem[i] = 32'h0;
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

module tb_top;
    reg clk;
    reg rst_n;
    initial clk = 0;
    always #5 clk = ~clk;

    reg [3:0]  awid;
    reg [14:0] awaddr;
    reg [7:0]  awlen;
    reg        awvalid;
    wire       awready;
    reg [3:0]  wid;
    reg [31:0] wdata;
    reg [3:0]  wstrb;
    reg        wlast;
    reg        wvalid;
    wire       wready;
    wire [3:0] bid;
    wire [1:0] bresp;
    wire       bvalid;
    reg        bready;
    reg [3:0]  arid;
    reg [14:0] araddr;
    reg [7:0]  arlen;
    reg        arvalid;
    wire       arready;
    wire [3:0] rid;
    wire [31:0] rdata;
    wire [1:0] rresp;
    wire       rlast;
    wire       rvalid;
    reg        rready;

    wire o_mem0_en, o_mem0_we;
    wire [9:0] o_mem0_addr; wire [3:0] o_mem0_be; wire [31:0] o_mem0_wdata, i_mem0_rdata;
    wire o_mem1_en, o_mem1_we;
    wire [9:0] o_mem1_addr; wire [3:0] o_mem1_be; wire [31:0] o_mem1_wdata, i_mem1_rdata;
    wire o_mem2_en, o_mem2_we;
    wire [9:0] o_mem2_addr; wire [3:0] o_mem2_be; wire [31:0] o_mem2_wdata, i_mem2_rdata;
    wire o_mem3_en, o_mem3_we;
    wire [9:0] o_mem3_addr; wire [3:0] o_mem3_be; wire [31:0] o_mem3_wdata, i_mem3_rdata;
    wire o_mem4_en, o_mem4_we;
    wire [9:0] o_mem4_addr; wire [3:0] o_mem4_be; wire [31:0] o_mem4_wdata, i_mem4_rdata;
    wire o_mem5_en, o_mem5_we;
    wire [9:0] o_mem5_addr; wire [3:0] o_mem5_be; wire [31:0] o_mem5_wdata, i_mem5_rdata;
    wire o_mem6_en, o_mem6_we;
    wire [9:0] o_mem6_addr; wire [3:0] o_mem6_be; wire [31:0] o_mem6_wdata, i_mem6_rdata;
    wire o_mem7_en, o_mem7_we;
    wire [9:0] o_mem7_addr; wire [3:0] o_mem7_be; wire [31:0] o_mem7_wdata, i_mem7_rdata;

    wire o_fw_ram_en, o_fw_ram_we;
    wire [11:0] o_fw_ram_addr;
    wire [31:0] o_fw_ram_wdata;
    reg [31:0] fw_mem [0:4095];
    reg [31:0] fw_rdata;
    integer fi;
    initial begin
        fw_rdata = 0;
        for (fi = 0; fi < 4096; fi = fi + 1) fw_mem[fi] = 0;
    end
    always @(posedge clk) begin
        if (o_fw_ram_en) begin
            if (o_fw_ram_we) fw_mem[o_fw_ram_addr] <= o_fw_ram_wdata;
            else fw_rdata <= fw_mem[o_fw_ram_addr];
        end
    end
    wire o_fw_rom_en;
    wire [11:0] o_fw_rom_addr;

    // HASH / key / side-channel / monitor
    wire o_hif_cmd_valid;
    wire [1:0] o_hif_cmd_op;
    wire [2:0] o_hif_cmd_alg;
    wire [15:0] o_hif_cmd_len;
    wire o_hif_data_valid;
    wire o_hif_rsp_ready;
    reg i_hif_cmd_ready;
    reg i_hif_data_ready;
    reg i_hif_rsp_valid;
    reg [63:0] i_hif_rsp_data;
    reg i_hif_rsp_last;
    reg [1:0] i_hif_rsp_error;
    wire [63:0] o_hif_data;
    wire [7:0] o_hif_data_keep;
    wire o_hif_data_last;
    reg i_key_valid;
    reg [3:0] i_key_op;
    reg [2:0] i_key_slot;
    reg [63:0] i_key_data;
    reg i_key_last;
    reg i_key_rsp_ready;
    wire o_key_ready;
    wire o_key_rsp_valid;
    wire [1:0] o_key_rsp_status;
    wire [63:0] o_key_rdata;
    wire o_key_rsp_last;
    reg [31:0] i_noise_src;
    reg i_noise_src_valid;
    reg i_dpa_disable;
    wire o_irq;

    sram_bank_top u_b0(.clk(clk), .en(o_mem0_en), .we(o_mem0_we), .addr(o_mem0_addr), .be(o_mem0_be), .wdata(o_mem0_wdata), .rdata(i_mem0_rdata));
    sram_bank_top u_b1(.clk(clk), .en(o_mem1_en), .we(o_mem1_we), .addr(o_mem1_addr), .be(o_mem1_be), .wdata(o_mem1_wdata), .rdata(i_mem1_rdata));
    sram_bank_top u_b2(.clk(clk), .en(o_mem2_en), .we(o_mem2_we), .addr(o_mem2_addr), .be(o_mem2_be), .wdata(o_mem2_wdata), .rdata(i_mem2_rdata));
    sram_bank_top u_b3(.clk(clk), .en(o_mem3_en), .we(o_mem3_we), .addr(o_mem3_addr), .be(o_mem3_be), .wdata(o_mem3_wdata), .rdata(i_mem3_rdata));
    sram_bank_top u_b4(.clk(clk), .en(o_mem4_en), .we(o_mem4_we), .addr(o_mem4_addr), .be(o_mem4_be), .wdata(o_mem4_wdata), .rdata(i_mem4_rdata));
    sram_bank_top u_b5(.clk(clk), .en(o_mem5_en), .we(o_mem5_we), .addr(o_mem5_addr), .be(o_mem5_be), .wdata(o_mem5_wdata), .rdata(i_mem5_rdata));
    sram_bank_top u_b6(.clk(clk), .en(o_mem6_en), .we(o_mem6_we), .addr(o_mem6_addr), .be(o_mem6_be), .wdata(o_mem6_wdata), .rdata(i_mem6_rdata));
    sram_bank_top u_b7(.clk(clk), .en(o_mem7_en), .we(o_mem7_we), .addr(o_mem7_addr), .be(o_mem7_be), .wdata(o_mem7_wdata), .rdata(i_mem7_rdata));

    pka_pqc_ip_top dut (
        .clk(clk), .rst_n(rst_n),
        .s_axi_awid(awid), .s_axi_awaddr(awaddr), .s_axi_awlen(awlen), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wid(wid), .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wlast(wlast), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bid(bid), .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
        .s_axi_arid(arid), .s_axi_araddr(araddr), .s_axi_arlen(arlen), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rid(rid), .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rlast(rlast), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
        .o_mem0_en(o_mem0_en), .o_mem0_we(o_mem0_we), .o_mem0_addr(o_mem0_addr), .o_mem0_be(o_mem0_be), .o_mem0_wdata(o_mem0_wdata), .i_mem0_rdata(i_mem0_rdata),
        .o_mem1_en(o_mem1_en), .o_mem1_we(o_mem1_we), .o_mem1_addr(o_mem1_addr), .o_mem1_be(o_mem1_be), .o_mem1_wdata(o_mem1_wdata), .i_mem1_rdata(i_mem1_rdata),
        .o_mem2_en(o_mem2_en), .o_mem2_we(o_mem2_we), .o_mem2_addr(o_mem2_addr), .o_mem2_be(o_mem2_be), .o_mem2_wdata(o_mem2_wdata), .i_mem2_rdata(i_mem2_rdata),
        .o_mem3_en(o_mem3_en), .o_mem3_we(o_mem3_we), .o_mem3_addr(o_mem3_addr), .o_mem3_be(o_mem3_be), .o_mem3_wdata(o_mem3_wdata), .i_mem3_rdata(i_mem3_rdata),
        .o_mem4_en(o_mem4_en), .o_mem4_we(o_mem4_we), .o_mem4_addr(o_mem4_addr), .o_mem4_be(o_mem4_be), .o_mem4_wdata(o_mem4_wdata), .i_mem4_rdata(i_mem4_rdata),
        .o_mem5_en(o_mem5_en), .o_mem5_we(o_mem5_we), .o_mem5_addr(o_mem5_addr), .o_mem5_be(o_mem5_be), .o_mem5_wdata(o_mem5_wdata), .i_mem5_rdata(i_mem5_rdata),
        .o_mem6_en(o_mem6_en), .o_mem6_we(o_mem6_we), .o_mem6_addr(o_mem6_addr), .o_mem6_be(o_mem6_be), .o_mem6_wdata(o_mem6_wdata), .i_mem6_rdata(i_mem6_rdata),
        .o_mem7_en(o_mem7_en), .o_mem7_we(o_mem7_we), .o_mem7_addr(o_mem7_addr), .o_mem7_be(o_mem7_be), .o_mem7_wdata(o_mem7_wdata), .i_mem7_rdata(i_mem7_rdata),
        .o_fw_ram_en(o_fw_ram_en), .o_fw_ram_we(o_fw_ram_we), .o_fw_ram_addr(o_fw_ram_addr), .o_fw_ram_wdata(o_fw_ram_wdata), .i_fw_ram_rdata(fw_rdata),
        .o_fw_rom_en(o_fw_rom_en), .o_fw_rom_addr(o_fw_rom_addr), .i_fw_rom_rdata(32'h0),
        .o_hif_cmd_valid(o_hif_cmd_valid), .i_hif_cmd_ready(i_hif_cmd_ready), .o_hif_cmd_op(o_hif_cmd_op), .o_hif_cmd_alg(o_hif_cmd_alg), .o_hif_cmd_len(o_hif_cmd_len),
        .o_hif_data_valid(o_hif_data_valid), .i_hif_data_ready(i_hif_data_ready), .o_hif_data(o_hif_data), .o_hif_data_keep(o_hif_data_keep), .o_hif_data_last(o_hif_data_last),
        .i_hif_rsp_valid(i_hif_rsp_valid), .o_hif_rsp_ready(o_hif_rsp_ready), .i_hif_rsp_data(i_hif_rsp_data), .i_hif_rsp_last(i_hif_rsp_last), .i_hif_rsp_error(i_hif_rsp_error),
        .i_key_valid(i_key_valid), .o_key_ready(o_key_ready), .i_key_op(i_key_op), .i_key_slot(i_key_slot), .i_key_data(i_key_data), .i_key_last(i_key_last),
        .o_key_rsp_valid(o_key_rsp_valid), .i_key_rsp_ready(i_key_rsp_ready), .o_key_rsp_status(o_key_rsp_status), .o_key_rdata(o_key_rdata), .o_key_rsp_last(o_key_rsp_last),
        .i_noise_src(i_noise_src), .i_noise_src_valid(i_noise_src_valid), .i_dpa_disable(i_dpa_disable), .o_irq(o_irq)
    );

    integer errors;
    integer timeout;
    reg [31:0] rd;

    task automatic axi_wr(input [14:0] a, input [31:0] d);
    begin
        @(negedge clk);
        awid = 4'h0; awaddr = a; awlen = 8'h0; awvalid = 1'b1;
        wid = 4'h0; wdata = d; wstrb = 4'hF; wlast = 1'b1; wvalid = 1'b1;
        bready = 1'b1;
        @(posedge clk);
        while (!(awready && wready)) @(posedge clk);
        @(negedge clk);
        awvalid = 1'b0; wvalid = 1'b0;
        @(posedge clk);
        while (!bvalid) @(posedge clk);
        if (bresp !== 2'b00) begin
            $display("FAIL axi_wr bresp=%b addr=%h", bresp, a); errors = errors + 1;
        end
        @(negedge clk);
        bready = 1'b0; wlast = 1'b0; wstrb = 4'h0; wdata = 32'h0; awaddr = 15'h0;
    end
    endtask

    task automatic axi_rd(input [14:0] a, output [31:0] d);
    begin
        @(negedge clk);
        arid = 4'h0; araddr = a; arlen = 8'h0; arvalid = 1'b1; rready = 1'b1;
        @(posedge clk);
        while (!arready) @(posedge clk);
        @(negedge clk);
        arvalid = 1'b0;
        @(posedge clk);
        while (!rvalid) @(posedge clk);
        d = rdata;
        if (rresp !== 2'b00) begin
            $display("FAIL axi_rd rresp=%b addr=%h", rresp, a); errors = errors + 1;
        end
        @(negedge clk);
        rready = 1'b0; araddr = 15'h0;
    end
    endtask

    initial begin
        errors = 0;
        rst_n = 1'b0;
        awid = 0; awaddr = 0; awlen = 0; awvalid = 0;
        wid = 0; wdata = 0; wstrb = 0; wlast = 0; wvalid = 0; bready = 0;
        arid = 0; araddr = 0; arlen = 0; arvalid = 0; rready = 0;
        i_hif_cmd_ready = 0; i_hif_data_ready = 0; i_hif_rsp_valid = 0;
        i_hif_rsp_data = 0; i_hif_rsp_last = 0; i_hif_rsp_error = 0;
        i_key_valid = 0; i_key_op = 0; i_key_slot = 0; i_key_data = 0; i_key_last = 0; i_key_rsp_ready = 0;
        i_noise_src = 0; i_noise_src_valid = 0; i_dpa_disable = 0;

        repeat (10) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (8) @(posedge clk);

        axi_rd(15'h0000, rd);
        if (rd !== 32'h504B4101) begin
            $display("FAIL top id reg: got=%08x", rd); errors = errors + 1;
        end else $display("PASS top_id: %08x", rd);

        // Host memory window write: addr=5, data=DEADBEEF, command=start+write (3)
        axi_wr(15'h0040, 32'h0000_0005);
        axi_wr(15'h0044, 32'hDEAD_BEEF);
        axi_wr(15'h0048, 32'h0000_0003);
        timeout = 0;
        rd = 0;
        while (((rd & 32'h8) == 0) && (timeout < 100)) begin
            axi_rd(15'h000C, rd);
            timeout = timeout + 1;
        end
        if ((rd & 32'h8) == 0) begin
            $display("FAIL top mem write irq timeout"); errors = errors + 1;
        end else $display("PASS top_mem_write_done");

        // Read back via memory window
        axi_wr(15'h0040, 32'h0000_0005);
        axi_wr(15'h0048, 32'h0000_0001);
        // clear irq status bit3
        axi_wr(15'h000C, 32'h0000_0008);
        timeout = 0;
        rd = 0;
        while (((rd & 32'h8) == 0) && (timeout < 100)) begin
            axi_rd(15'h000C, rd);
            timeout = timeout + 1;
        end
        if ((rd & 32'h8) == 0) begin
            $display("FAIL top mem read irq timeout"); errors = errors + 1;
        end
        axi_rd(15'h002C, rd);
        if (rd !== 32'hDEAD_BEEF) begin
            $display("FAIL top mem read: got=%08x", rd); errors = errors + 1;
        end else $display("PASS top_mem_read: %08x", rd);

        // FW window write then read through AXI
        axi_wr(15'h0030, 32'h0000_0020);
        axi_wr(15'h0034, 32'hCAFE_BABE);
        axi_wr(15'h0038, 32'h0000_0003);
        timeout = 0; rd = 0;
        while (((rd & 32'h4) == 0) && (timeout < 100)) begin axi_rd(15'h000C, rd); timeout = timeout + 1; end
        if ((rd & 32'h4) == 0) begin $display("FAIL top fw write irq timeout"); errors = errors + 1; end
        else if (fw_mem[12'h020] !== 32'hCAFE_BABE) begin $display("FAIL top fw write mem=%08x", fw_mem[12'h020]); errors = errors + 1; end
        else $display("PASS top_fw_write");
        axi_wr(15'h0030, 32'h0000_0020);
        axi_wr(15'h0038, 32'h0000_0001);
        timeout = 0; rd = 0;
        while (((rd & 32'h4) == 0) && (timeout < 100)) begin axi_rd(15'h000C, rd); timeout = timeout + 1; end
        axi_rd(15'h0028, rd);
        if (rd !== 32'hCAFE_BABE) begin $display("FAIL top fw read data=%08x", rd); errors = errors + 1; end
        else $display("PASS top_fw_read");

        // IRQ output mask/enable and clear behavior
        axi_wr(15'h0010, 32'h0000_0008); // enable mem done irq
        axi_wr(15'h000C, 32'h0000_0008); // clear pending bit3
        axi_rd(15'h000C, rd);
        if (o_irq !== 1'b0) begin $display("FAIL top irq should be low after clear"); errors = errors + 1; end
        axi_wr(15'h0040, 32'h0000_0005);
        axi_wr(15'h0048, 32'h0000_0001);
        timeout = 0;
        while ((o_irq !== 1'b1) && (timeout < 100)) begin @(posedge clk); timeout = timeout + 1; end
        if (o_irq !== 1'b1) begin $display("FAIL top irq not asserted on mem done"); errors = errors + 1; end
        else $display("PASS top_irq_assert");
        axi_wr(15'h000C, 32'h0000_0008);
        @(posedge clk);
        if (o_irq !== 1'b0) begin $display("FAIL top irq not cleared"); errors = errors + 1; end
        else $display("PASS top_irq_clear");

        if (errors == 0) $display("TOP SMOKE PASSED");
        else $display("TOP SMOKE FAILED: %0d errors", errors);
        $finish;
    end

    initial begin
        #500000;
        $display("TOP TIMEOUT");
        $finish;
    end
endmodule