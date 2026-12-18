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

module tb_top_cmd;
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
    reg [31:0] d0, d1, d2, d3;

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

    task automatic flat_write(input [12:0] a, input [31:0] d);
    begin
        case (a[2:0])
        3'd0: u_b0.mem[a[12:3]] = d;
        3'd1: u_b1.mem[a[12:3]] = d;
        3'd2: u_b2.mem[a[12:3]] = d;
        3'd3: u_b3.mem[a[12:3]] = d;
        3'd4: u_b4.mem[a[12:3]] = d;
        3'd5: u_b5.mem[a[12:3]] = d;
        3'd6: u_b6.mem[a[12:3]] = d;
        3'd7: u_b7.mem[a[12:3]] = d;
        endcase
    end
    endtask

    task automatic flat_read(input [12:0] a, output [31:0] d);
    begin
        case (a[2:0])
        3'd0: d = u_b0.mem[a[12:3]];
        3'd1: d = u_b1.mem[a[12:3]];
        3'd2: d = u_b2.mem[a[12:3]];
        3'd3: d = u_b3.mem[a[12:3]];
        3'd4: d = u_b4.mem[a[12:3]];
        3'd5: d = u_b5.mem[a[12:3]];
        3'd6: d = u_b6.mem[a[12:3]];
        3'd7: d = u_b7.mem[a[12:3]];
        endcase
    end
    endtask

    task automatic host_cmd(input [31:0] op, input [63:0] arg, input [7:0] exp_status);
    integer guard;
    begin
        axi_wr(15'h0014, op);
        axi_wr(15'h0018, arg[31:0]);
        axi_wr(15'h001C, arg[63:32]);
        axi_wr(15'h000C, 32'h3);
        axi_wr(15'h0020, 32'h1);
        guard = 0; rd = 0;
        while (((rd & 32'h3) == 0) && (guard < 200000)) begin
            axi_rd(15'h000C, rd);
            guard = guard + 1;
        end
        if ((rd & 32'h3) == 0) begin
            $display("FAIL host_cmd timeout op=%08x", op); errors = errors + 1;
        end else begin
            axi_rd(15'h0024, rd);
            if (rd[7:0] !== exp_status) begin
                $display("FAIL host_cmd op=%08x status=%02x exp=%02x irq=%x", op, rd[7:0], exp_status, 0);
                errors = errors + 1;
            end else $display("PASS host_cmd op=%08x status=%02x", op, rd[7:0]);
        end
        axi_wr(15'h000C, 32'h3);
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

        // End-to-end host command: COEFF ADD via sequencer -> coeff_unit -> mem_subsys -> SRAM
        flat_write(13'h100, 32'd3328); flat_write(13'h101, 32'd100);
        flat_write(13'h102, 32'd3329); flat_write(13'h103, 32'd0);
        flat_write(13'h200, 32'd1);    flat_write(13'h201, 32'd200);
        flat_write(13'h202, 32'd5);    flat_write(13'h203, 32'd0);
        // opcode: class 0, eng COEFF(3), op ADD(0), param 0, len 4
        // arg: opa=0x100, opb=0x200, opr=0x300
        host_cmd(32'h0300_0004, (64'h100 | (64'h200 << 13) | (64'h300 << 26)), 8'h00);
        flat_read(13'h300, rd);
        if (rd !== 32'd0) begin $display("FAIL top_coeff_add r0=%08x", rd); errors = errors + 1; end
        flat_read(13'h301, rd);
        if (rd !== 32'd300) begin $display("FAIL top_coeff_add r1=%08x", rd); errors = errors + 1; end
        else $display("PASS top_coeff_add");

        // End-to-end host NTT + INTT roundtrip (n=256, q=3329)
        for (timeout = 0; timeout < 256; timeout = timeout + 1)
            flat_write(timeout[12:0], (timeout * 37 + 5) % 3329);
        // NTT: eng=2 op=0 param=0 len=256, opa=0, opr=0x200
        host_cmd(32'h0200_0100, (64'h200 << 26), 8'h00);
        // INTT: eng=2 op=1 param=0 len=256, opa=0x200, opr=0x400
        host_cmd(32'h0204_0100, (64'h200 | (64'h400 << 26)), 8'h00);
        // verify via integer loop
        begin : verify_ntt
            integer vi;
            reg [31:0] vd;
            timeout = 0;
            for (vi = 0; vi < 256; vi = vi + 1) begin
                flat_read(13'h400 + vi[12:0], vd);
                if (vd !== ((vi * 37 + 5) % 3329)) timeout = timeout + 1;
            end
            if (timeout != 0) begin $display("FAIL top_ntt_roundtrip mism=%0d", timeout); errors = errors + 1; end
            else $display("PASS top_ntt_roundtrip");
        end

        // End-to-end host SCALAR MEM_ZERO via sequencer -> scalar_unit -> mem_subsys -> SRAM
        flat_write(13'h680, 32'h1111_1111);
        flat_write(13'h681, 32'h2222_2222);
        flat_write(13'h682, 32'h3333_3333);
        flat_write(13'h683, 32'h4444_4444);
        flat_write(13'h684, 32'h5555_5555);
        // opcode: class0 eng SCALAR(1) op MEM_ZERO(33) param0 len4; arg opb=0x680
        host_cmd(32'h0184_0004, (64'h680 << 13), 8'h00);
        flat_read(13'h680, d0); flat_read(13'h681, d1); flat_read(13'h682, d2); flat_read(13'h683, d3); flat_read(13'h684, rd);
        if (d0 !== 32'd0 || d1 !== 32'd0 || d2 !== 32'd0 || d3 !== 32'd0 || rd !== 32'h5555_5555) begin
            $display("FAIL top_scalar_zero data=%08x %08x %08x %08x guard=%08x", d0, d1, d2, d3, rd); errors = errors + 1;
        end else $display("PASS top_scalar_zero");

        // End-to-end host scalar COPY/CMP (len=13) through 4-lane scalar vector memory channel
        for (timeout = 0; timeout < 13; timeout = timeout + 1)
            flat_write(13'h700 + timeout[12:0], 32'h5C00_0000 + timeout);
        host_cmd(32'h0188_000D, (64'h700 | (64'h740 << 13)), 8'h00);
        begin : verify_scalar_copy
            integer vi;
            reg [31:0] vd;
            timeout = 0;
            for (vi = 0; vi < 13; vi = vi + 1) begin
                flat_read(13'h740 + vi[12:0], vd);
                if (vd !== (32'h5C00_0000 + vi)) timeout = timeout + 1;
            end
            if (timeout != 0) begin $display("FAIL top_scalar_copy mism=%0d", timeout); errors = errors + 1; end
            else $display("PASS top_scalar_copy");
        end
        host_cmd(32'h0180_000D, (64'h700 | (64'h740 << 13)), 8'h00);
        $display("PASS top_scalar_cmp");

        // End-to-end CPU host calls to scalar big-number basic operations:
        // BIG_CMP(11), BIG_SHL(12), BIG_SHR(13), BIG_ADD(14), BIG_SUB(15).
        // opcode word: {class=0, eng=1(SCALAR), op[5:0], param[7:0], len[9:0]}
        flat_write(13'h800, 32'd5); flat_write(13'h801, 32'd0); flat_write(13'h802, 32'd1);
        flat_write(13'h810, 32'hFFFFFFFF); flat_write(13'h811, 32'hFFFFFFFF); flat_write(13'h812, 32'd1);
        host_cmd(32'h012C_0003, (64'h800 | (64'h810 << 13) | (64'h820 << 26)), 8'h00);
        flat_read(13'h820, rd);
        if (rd !== 32'd1) begin $display("FAIL top_big_cmp got=%0d", rd); errors = errors + 1; end
        else $display("PASS top_big_cmp");

        flat_write(13'h830, 32'hFFFFFFFF); flat_write(13'h831, 32'd0); flat_write(13'h832, 32'd2);
        flat_write(13'h840, 32'd1);        flat_write(13'h841, 32'hFFFFFFFF); flat_write(13'h842, 32'd1);
        host_cmd(32'h0138_0003, (64'h830 | (64'h840 << 13) | (64'h850 << 26)), 8'h00);
        flat_read(13'h850, d0); flat_read(13'h851, d1); flat_read(13'h852, d2); flat_read(13'h853, rd);
        if (d0 !== 32'd0 || d1 !== 32'd0 || d2 !== 32'd4 || rd !== 32'd0) begin
            $display("FAIL top_big_add data=%08x %08x %08x flag=%08x", d0, d1, d2, rd); errors = errors + 1;
        end else $display("PASS top_big_add");

        flat_write(13'h860, 32'hFFFFFFFF); flat_write(13'h861, 32'd1);
        host_cmd(32'h0138_0001, (64'h860 | (64'h861 << 13) | (64'h862 << 26)), 8'h00);
        flat_read(13'h862, d0); flat_read(13'h863, rd);
        if (d0 !== 32'd0 || rd !== 32'd1) begin
            $display("FAIL top_big_add_carry data=%08x flag=%08x", d0, rd); errors = errors + 1;
        end else $display("PASS top_big_add_carry");

        flat_write(13'h870, 32'd0); flat_write(13'h871, 32'd1); flat_write(13'h872, 32'd5);
        flat_write(13'h880, 32'd1); flat_write(13'h881, 32'd0); flat_write(13'h882, 32'd5);
        host_cmd(32'h013C_0003, (64'h870 | (64'h880 << 13) | (64'h890 << 26)), 8'h00);
        flat_read(13'h890, d0); flat_read(13'h891, d1); flat_read(13'h892, d2); flat_read(13'h893, rd);
        if (d0 !== 32'hFFFFFFFF || d1 !== 32'd0 || d2 !== 32'd0 || rd !== 32'd0) begin
            $display("FAIL top_big_sub data=%08x %08x %08x flag=%08x", d0, d1, d2, rd); errors = errors + 1;
        end else $display("PASS top_big_sub");

        flat_write(13'h8A0, 32'd0); flat_write(13'h8A1, 32'd0);
        host_cmd(32'h013C_0001, (64'h8A0 | (64'h8A1 << 13) | (64'h8A2 << 26) | (64'd1 << 39)), 8'h00);
        flat_read(13'h8A2, d0); flat_read(13'h8A3, rd);
        if (d0 !== 32'hFFFFFFFF || rd !== 32'd1) begin
            $display("FAIL top_big_sub_borrow data=%08x flag=%08x", d0, rd); errors = errors + 1;
        end else $display("PASS top_big_sub_borrow");

        // 257-word BIG_SHL shift=8223 bits: param=1, opext=31 => {param,opext}=8223.
        for (timeout = 0; timeout < 257; timeout = timeout + 1) begin
            flat_write(13'h1000 + timeout[12:0], 32'h0);
            flat_write(13'h1200 + timeout[12:0], 32'h0);
            flat_write(13'h1400 + timeout[12:0], 32'h0);
        end
        flat_write(13'h1000, 32'd1);
        host_cmd(32'h0130_0501, (64'h1000 | (64'h1200 << 26) | (64'd31 << 39)), 8'h00);
        flat_read(13'h1300, rd);
        if (rd !== 32'h80000000) begin
            $display("FAIL top_big_shl_8223 word256=%08x", rd); errors = errors + 1;
        end else begin
            flat_read(13'h1200, d0); flat_read(13'h12FF, d1);
            if (d0 !== 32'd0 || d1 !== 32'd0) begin
                $display("FAIL top_big_shl_8223 low data=%08x/%08x", d0, d1); errors = errors + 1;
            end else $display("PASS top_big_shl_8223");
        end

        // 257-word BIG_SHR shift=8192 bits: param=1, opext=0.
        flat_write(13'h1000, 32'd0); flat_write(13'h1100, 32'd1);
        host_cmd(32'h0134_0501, (64'h1000 | (64'h1400 << 26)), 8'h00);
        flat_read(13'h1400, d0); flat_read(13'h1401, d1); flat_read(13'h1500, d2);
        if (d0 !== 32'd1 || d1 !== 32'd0 || d2 !== 32'd0) begin
            $display("FAIL top_big_shr_8192 data=%08x/%08x/%08x", d0, d1, d2); errors = errors + 1;
        end else $display("PASS top_big_shr_8192");

        // End-to-end host FFT complex multiply (op1, n=2) via sequencer -> fft_unit -> mem_subsys -> SRAM
        flat_write(13'h600, 32'sd65536); flat_write(13'h601, 32'sd131072);
        flat_write(13'h610, 32'sd196608); flat_write(13'h611, -32'sd65536);
        // opcode: class0 eng FFT(4) op1 param0 len2; arg opa=0x600 opb=0x610 opr=0x620
        host_cmd(32'h0404_0002, (64'h600 | (64'h610 << 13) | (64'h620 << 26)), 8'h00);
        flat_read(13'h620, d0); flat_read(13'h621, d1);
        if ($signed(d0) != 327680 || $signed(d1) != 327680) begin
            $display("FAIL top_fft_mul (%0d,%0d)", $signed(d0), $signed(d1)); errors = errors + 1;
        end else $display("PASS top_fft_mul");

        // Host command error path: invalid class 7 -> status 1 and IRQ error bit
        host_cmd(32'h7000_0000, 64'h0, 8'h01);

        // End-to-end FW macro program: load operand SRAM 0x100/0x101, place 4-word program in FW RAM, then RUN_FW(PC=0,RAM)
        flat_write(13'h100, 32'h8765_4321);
        flat_write(13'h101, 32'h2233_4455);
        // program: word0 COEFF COPY(op15) param0 len2 src0x100 dst0x500; word1/2 arg; word3 terminators
        fw_mem[12'h000] = {4'h0, 4'd3, 6'd15, 8'h00, 10'd2};
        fw_mem[12'h001] = 32'h0000_0100;
        fw_mem[12'h002] = 32'h0000_0014; // opr[12:6]=0x14 -> dst 0x500
        fw_mem[12'h003] = 32'hF000_0000;
        host_cmd(32'hC000_0000, 64'h0000_0000_0001_0000, 8'h00);
        flat_read(13'h500, rd);
        if (rd !== 32'h8765_4321) begin $display("FAIL top_fw_run r0=%08x", rd); errors = errors + 1; end
        else begin
            flat_read(13'h501, rd);
            if (rd !== 32'h2233_4455) begin $display("FAIL top_fw_run r1=%08x", rd); errors = errors + 1; end
            else $display("PASS top_fw_run: 2 words copied 0x100->0x500");
        end

        // Host-visible memory performance counters and monitor status registers
        axi_rd(15'h0060, d0); axi_rd(15'h0064, d1);
        axi_rd(15'h0068, d2); axi_rd(15'h006C, d3);
        if ((d0 == 32'd0) || (d1 != (d2 + d3)) || (d1 == 32'd0)) begin
            $display("FAIL top_perf_regs cyc=%0d req=%0d rd=%0d wr=%0d", d0, d1, d2, d3);
            errors = errors + 1;
        end else $display("PASS top_perf_regs cyc=%0d req=%0d rd=%0d wr=%0d", d0, d1, d2, d3);
        axi_wr(15'h0074, 32'h1);
        repeat (2) @(posedge clk);
        axi_rd(15'h0060, d0);
        if (d0 > 32'd4) begin
            $display("FAIL top_perf_clr cyc=%0d", d0); errors = errors + 1;
        end else $display("PASS top_perf_clr cyc=%0d", d0);
        axi_rd(15'h007C, d0);
        if (d0[2:0] !== 3'b111) begin
            $display("FAIL top_mon_status protect=%02x", d0[7:0]); errors = errors + 1;
        end else $display("PASS top_mon_status=%08x", d0);

        // Per-owner QoS priority and timeout configuration registers (0x080/0x084)
        axi_wr(15'h0080, 32'h8000_00C1);
        axi_wr(15'h0084, 32'h0000_0200);
        axi_rd(15'h0080, d0); axi_rd(15'h0084, d1);
        if ((d0 !== 32'h8000_00C1) || (d1 !== 32'h0000_0200)) begin
            $display("FAIL top_qos_owner_regs prio=%08x tout=%08x", d0, d1);
            errors = errors + 1;
        end else $display("PASS top_qos_owner_regs prio=%08x tout=%08x", d0, d1);
        axi_wr(15'h0080, 32'h0); axi_wr(15'h0084, 32'h0);
        axi_rd(15'h0080, d0); axi_rd(15'h0084, d1);
        if ((d0 !== 32'h0) || (d1 !== 32'h0)) begin
            $display("FAIL top_qos_owner_regs_clear prio=%08x tout=%08x", d0, d1);
            errors = errors + 1;
        end

        if (errors == 0) $display("TOP CMD TESTS PASSED");
        else $display("TOP SMOKE FAILED: %0d errors", errors);
        $finish;
    end

    initial begin
        #20000000;
        $display("TOP TIMEOUT");
        $finish;
    end
endmodule