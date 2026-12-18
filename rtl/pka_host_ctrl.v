//==============================================================================
// Copyright K.K.
//
// Module      : pka_host_ctrl
// Description : AXI slave register bank, command queue, firmware/memory access
//               windows, status and interrupt control.
//
//==============================================================================

module pka_host_ctrl #(
    parameter AXI_ID_W   = 4,
    parameter AXI_ADDR_W = 15,
    parameter DATA_W     = 32,
    parameter MEM_AW     = 13,
    parameter FW_AW      = 12
) (
    input  wire                    clk,
    input  wire                    rst_n,

    input  wire [AXI_ID_W-1:0]     s_axi_awid,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [AXI_ADDR_W-1:0]   s_axi_awaddr,
    /* verilator lint_on UNUSEDSIGNAL */
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [7:0]              s_axi_awlen,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire                    s_axi_awvalid,
    output wire                    s_axi_awready,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [AXI_ID_W-1:0]     s_axi_wid,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire [DATA_W-1:0]       s_axi_wdata,
    input  wire [(DATA_W >> 3)-1:0]     s_axi_wstrb,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire                    s_axi_wlast,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire                    s_axi_wvalid,
    output wire                    s_axi_wready,
    output wire [AXI_ID_W-1:0]     s_axi_bid,
    output wire [1:0]              s_axi_bresp,
    output wire                    s_axi_bvalid,
    input  wire                    s_axi_bready,
    input  wire [AXI_ID_W-1:0]     s_axi_arid,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [AXI_ADDR_W-1:0]   s_axi_araddr,
    /* verilator lint_on UNUSEDSIGNAL */
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [7:0]              s_axi_arlen,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire                    s_axi_arvalid,
    output wire                    s_axi_arready,
    output wire [AXI_ID_W-1:0]     s_axi_rid,
    output wire [DATA_W-1:0]       s_axi_rdata,
    output wire [1:0]              s_axi_rresp,
    output wire                    s_axi_rlast,
    output wire                    s_axi_rvalid,
    input  wire                    s_axi_rready,

    output wire                    m_cmd_valid,
    input  wire                    m_cmd_ready,
    output wire [31:0]             m_cmd_op,
    output wire [63:0]             m_cmd_arg,
    input  wire                    s_rsp_valid,
    output wire                    s_rsp_ready,
    input  wire [7:0]              s_rsp_status,

    output wire                    m_fw_valid,
    input  wire                    m_fw_ready,
    output wire                    m_fw_we,
    output wire [FW_AW-1:0]        m_fw_addr,
    output wire [31:0]             m_fw_wdata,
    input  wire [31:0]             m_fw_rdata,

    output wire                    m_mem_valid,
    input  wire                    m_mem_ready,
    output wire                    m_mem_we,
    output wire [MEM_AW-1:0]       m_mem_addr,
    output wire [3:0]              m_mem_be,
    output wire [31:0]             m_mem_wdata,
    input  wire [31:0]             m_mem_rdata,

    input  wire [31:0]             s_perf_cycles,
    input  wire [31:0]             s_perf_requests,
    input  wire [31:0]             s_perf_reads,
    input  wire [31:0]             s_perf_writes,
    input  wire [31:0]             s_perf_conflicts,
    input  wire [31:0]             s_mon_fault_count,
    input  wire [31:0]             s_mon_status,
    output wire [3:0]              o_map_cfg,
    output wire [5:0]              o_qos_cfg,
    output wire [31:0]             o_qos_owner_cfg,
    output wire [31:0]             o_qos_timeout_cfg,
    output wire                    o_perf_clr,

    output wire                    o_irq
);

    localparam [5:0] FW_IDLE  = 6'd0;
    localparam [5:0] FW_REQ   = 6'd1;
    localparam [5:0] FW_WAIT  = 6'd2;
    localparam [5:0] MEM_IDLE = 6'd0;
    localparam [5:0] MEM_REQ  = 6'd1;
    localparam [5:0] MEM_WAIT = 6'd2;
    localparam [5:0] CMD_IDLE = 6'd0;
    localparam [5:0] CMD_ISSUE = 6'd1;
    localparam [5:0] CMD_WAIT = 6'd2;

    localparam integer LP_ITER_4 = 4;
    integer idx;

    wire rst_i;
    wire [31:0] wmask;
    wire cmd_q_empty;
    wire cmd_q_full;
    wire [11:0] wr_reg_addr;
    wire do_axi_write;
    wire axi_cmd_push;

    reg [2:0] rst_sync_r;
    reg                     aw_pending;
    reg [AXI_ID_W-1:0]      awid_r;
    reg [11:0]              awaddr_r;
    reg                     w_pending;
    reg [31:0]              wdata_r;
    reg [3:0]               wstrb_r;
    reg                     bvalid_r;
    reg [AXI_ID_W-1:0]      bid_r;
    reg [1:0]               bresp_r;
    reg                     rvalid_r;
    reg [AXI_ID_W-1:0]      rid_r;
    reg [31:0]              rdata_r;
    reg [1:0]               rresp_r;
    reg [31:0]              ctrl_r;
    reg [31:0]              qos_owner_r;
    reg [31:0]              qos_timeout_r;
    reg [31:0]              irq_status_r;
    reg [31:0]              irq_enable_r;
    reg [31:0]              cmd_op_r;
    reg [31:0]              cmd_arg_lo_r;
    reg [31:0]              cmd_arg_hi_r;
    reg [31:0]              status_r;
    reg [7:0]               last_status_r;
    reg [31:0]              fw_addr_r;
    reg [31:0]              fw_wdata_r;
    reg [31:0]              fw_rdata_r;
    reg                     fw_start_r;
    reg                     fw_we_r;
    reg [31:0]              mem_addr_r;
    reg [31:0]              mem_wdata_r;
    reg [31:0]              mem_rdata_r;
    reg                     mem_start_r;
    reg                     mem_we_r;
    reg [31:0]              q_op [0:3];
    reg [63:0]              q_arg [0:3];
    reg [2:0]               q_wr_ptr;
    reg [2:0]               q_rd_ptr;
    reg [2:0]               q_count;
    reg [5:0]               cmd_state;
    reg [5:0]               fw_state;
    reg [5:0]               mem_state;
    reg [31:0] rd_mux;

    always @(posedge clk or negedge rst_n)
    begin
        if (!rst_n)
        begin
            rst_sync_r <= 3'b000;
        end
        else
        begin
            rst_sync_r <= {rst_sync_r[1:0], 1'b1};
        end
    end
    assign rst_i = ~rst_sync_r[2];




    // AXI write channel

    // AXI read channel

    // Register bank

    // Command queue (depth 4)

    // Sub-FSM state


    assign wmask = {{8{wstrb_r[3]}}, {8{wstrb_r[2]}}, {8{wstrb_r[1]}}, {8{wstrb_r[0]}}};

    // AXI handshake outputs
    assign s_axi_awready = (~aw_pending) & (~bvalid_r);
    assign s_axi_wready  = (~w_pending) & (~bvalid_r);
    assign s_axi_bvalid  = bvalid_r;
    assign s_axi_bid     = bid_r;
    assign s_axi_bresp   = bresp_r;

    assign s_axi_arready = (~rvalid_r);
    assign s_axi_rvalid  = rvalid_r;
    assign s_axi_rid     = rid_r;
    assign s_axi_rdata   = rdata_r;
    assign s_axi_rresp   = rresp_r;
    assign s_axi_rlast   = 1'b1;

    // Command queue outputs
    assign cmd_q_empty = (q_count == 3'd0);
    assign cmd_q_full  = (q_count == 3'd4);

    assign m_cmd_valid = (cmd_state == CMD_ISSUE);
    assign m_cmd_op    = q_op[q_rd_ptr[1:0]];
    assign m_cmd_arg   = q_arg[q_rd_ptr[1:0]];
    assign s_rsp_ready = (cmd_state == CMD_WAIT);

    // FW interface
    assign m_fw_valid = (fw_state == FW_REQ);
    assign m_fw_we    = fw_we_r;
    assign m_fw_addr  = fw_addr_r[FW_AW-1:0];
    assign m_fw_wdata = fw_wdata_r;

    // Memory interface
    assign m_mem_valid = (mem_state == MEM_REQ);
    assign m_mem_we    = mem_we_r;
    assign m_mem_addr  = mem_addr_r[MEM_AW-1:0];
    assign m_mem_be    = 4'hF;
    assign m_mem_wdata = mem_wdata_r;

    assign o_irq = |(irq_status_r & irq_enable_r);
    assign o_map_cfg = ctrl_r[3:0];
    assign o_qos_cfg = {ctrl_r[9:7], ctrl_r[6:4]};
    assign o_qos_owner_cfg = qos_owner_r;
    assign o_qos_timeout_cfg = qos_timeout_r;

    // Register write decode (combinational on AXI write data)
    assign wr_reg_addr = awaddr_r;

    assign do_axi_write = aw_pending & w_pending & (~bvalid_r);
    assign o_perf_clr = do_axi_write && (wr_reg_addr == 12'h074);

    assign axi_cmd_push = do_axi_write && (wr_reg_addr == 12'h020) &&
                          wdata_r[0] && (!cmd_q_full);

    // Register read mux
    always @(*)
    begin
        rd_mux = 32'h0;
        case (s_axi_araddr[11:0])
        12'h000:
        begin
            rd_mux = 32'h504B4101;
        end
        12'h004:
        begin
            rd_mux = ctrl_r;
        end
        12'h008:
        begin
            rd_mux = status_r;
        end
        12'h00C:
        begin
            rd_mux = irq_status_r;
        end
        12'h010:
        begin
            rd_mux = irq_enable_r;
        end
        12'h014:
        begin
            rd_mux = cmd_op_r;
        end
        12'h018:
        begin
            rd_mux = cmd_arg_lo_r;
        end
        12'h01C:
        begin
            rd_mux = cmd_arg_hi_r;
        end
        12'h020:
        begin
            rd_mux = {16'h0, q_count, 5'h0, |(irq_status_r & irq_enable_r), 4'h0};
        end
        12'h024:
        begin
            rd_mux = {24'h0, last_status_r};
        end
        12'h028:
        begin
            rd_mux = fw_rdata_r;
        end
        12'h02C:
        begin
            rd_mux = mem_rdata_r;
        end
        12'h030:
        begin
            rd_mux = fw_addr_r;
        end
        12'h034:
        begin
            rd_mux = mem_addr_r;
        end
        12'h060:
        begin
            rd_mux = s_perf_cycles;
        end
        12'h064:
        begin
            rd_mux = s_perf_requests;
        end
        12'h068:
        begin
            rd_mux = s_perf_reads;
        end
        12'h06C:
        begin
            rd_mux = s_perf_writes;
        end
        12'h070:
        begin
            rd_mux = s_perf_conflicts;
        end
        12'h078:
        begin
            rd_mux = s_mon_fault_count;
        end
        12'h07C:
        begin
            rd_mux = s_mon_status;
        end
        12'h080:
        begin
            rd_mux = qos_owner_r;
        end
        12'h084:
        begin
            rd_mux = qos_timeout_r;
        end
        default:
        begin
            rd_mux = 32'h0;
        end
        endcase
    end

    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            aw_pending   <= 1'b0;
            awid_r       <= {AXI_ID_W{1'b0}};
            awaddr_r     <= 12'h0;
            w_pending    <= 1'b0;
            wdata_r      <= 32'h0;
            wstrb_r      <= 4'h0;
            bvalid_r     <= 1'b0;
            bid_r        <= {AXI_ID_W{1'b0}};
            bresp_r      <= 2'b00;
            rvalid_r     <= 1'b0;
            rid_r        <= {AXI_ID_W{1'b0}};
            rdata_r      <= 32'h0;
            rresp_r      <= 2'b00;
            ctrl_r       <= 32'h0;
            qos_owner_r  <= 32'h0;
            qos_timeout_r <= 32'h0;
            irq_status_r <= 32'h0;
            irq_enable_r <= 32'h0;
            cmd_op_r     <= 32'h0;
            cmd_arg_lo_r <= 32'h0;
            cmd_arg_hi_r <= 32'h0;
            status_r     <= 32'h0;
            last_status_r <= 8'h0;
            fw_addr_r    <= 32'h0;
            fw_wdata_r   <= 32'h0;
            fw_rdata_r   <= 32'h0;
            fw_start_r   <= 1'b0;
            fw_we_r      <= 1'b0;
            mem_addr_r   <= 32'h0;
            mem_wdata_r  <= 32'h0;
            mem_rdata_r  <= 32'h0;
            mem_start_r  <= 1'b0;
            mem_we_r     <= 1'b0;
            q_wr_ptr     <= 3'd0;
            q_rd_ptr     <= 3'd0;
            q_count      <= 3'd0;
            cmd_state    <= CMD_IDLE;
            fw_state     <= FW_IDLE;
            mem_state    <= MEM_IDLE;
            for (idx = 0; idx < LP_ITER_4; idx = idx + 1)
            begin
                q_op[idx]  <= 32'h0;
                q_arg[idx] <= 64'h0;
            end
        end
        else
        begin
            // AXI AW capture
            if (s_axi_awvalid && s_axi_awready)
            begin
                aw_pending <= 1'b1;
                awid_r     <= s_axi_awid;
                awaddr_r   <= s_axi_awaddr[11:0];
            end
            // AXI W capture
            if (s_axi_wvalid && s_axi_wready)
            begin
                w_pending <= 1'b1;
                wdata_r   <= s_axi_wdata;
                wstrb_r   <= s_axi_wstrb;
            end

            // AXI write execution
            if (do_axi_write)
            begin
                aw_pending <= 1'b0;
                w_pending  <= 1'b0;
                bvalid_r   <= 1'b1;
                bid_r      <= awid_r;
                bresp_r    <= 2'b00;

                case (wr_reg_addr)
                12'h004:
                begin
                    ctrl_r <= (wdata_r & wmask) | (ctrl_r & ~wmask);
                end
                12'h080:
                begin
                    qos_owner_r <= (wdata_r & wmask) | (qos_owner_r & ~wmask);
                end
                12'h084:
                begin
                    qos_timeout_r <= (wdata_r & wmask) | (qos_timeout_r & ~wmask);
                end
                12'h00C:
                begin
                    irq_status_r <= irq_status_r & ~(wdata_r & wmask);
                end
                12'h010:
                begin
                    irq_enable_r <= (wdata_r & wmask) | (irq_enable_r & ~wmask);
                end
                12'h014:
                begin
                    cmd_op_r <= (wdata_r & wmask) | (cmd_op_r & ~wmask);
                end
                12'h018:
                begin
                    cmd_arg_lo_r <= (wdata_r & wmask) | (cmd_arg_lo_r & ~wmask);
                end
                12'h01C:
                begin
                    cmd_arg_hi_r <= (wdata_r & wmask) | (cmd_arg_hi_r & ~wmask);
                end
                12'h020:
                begin
                    if (wdata_r[0])
                    begin
                        if (!cmd_q_full)
                        begin
                            q_op[q_wr_ptr[1:0]]  <= cmd_op_r;
                            q_arg[q_wr_ptr[1:0]] <= {cmd_arg_hi_r, cmd_arg_lo_r};
                            q_wr_ptr <= q_wr_ptr + 3'd1;
                            q_count  <= q_count + 3'd1;
                        end
                        else
                        begin
                            last_status_r <= 8'h40; // queue full
                            irq_status_r  <= irq_status_r | 32'h2;
                        end
                    end
                end
                12'h030:
                begin
                    fw_addr_r <= (wdata_r & wmask) | (fw_addr_r & ~wmask);
                end
                12'h034:
                begin
                    fw_wdata_r <= (wdata_r & wmask) | (fw_wdata_r & ~wmask);
                end
                12'h038:
                begin
                    // FW command: bit0 start, bit1 write
                    fw_start_r <= wdata_r[0];
                    fw_we_r    <= wdata_r[1];
                    if (wdata_r[0])
                    begin
                        irq_status_r <= irq_status_r & ~32'h4;
                    end
                end
                12'h040:
                begin
                    mem_addr_r <= (wdata_r & wmask) | (mem_addr_r & ~wmask);
                end
                12'h044:
                begin
                    mem_wdata_r <= (wdata_r & wmask) | (mem_wdata_r & ~wmask);
                end
                12'h048:
                begin
                    // MEM command: bit0 start, bit1 write
                    mem_start_r <= wdata_r[0];
                    mem_we_r    <= wdata_r[1];
                    if (wdata_r[0])
                    begin
                        irq_status_r <= irq_status_r & ~32'h8;
                    end
                end
                default:
                begin
                    ;
                end
                endcase
            end

            if (bvalid_r && s_axi_bready)
            begin
                bvalid_r <= 1'b0;
            end

            // AXI AR capture / read
            if (s_axi_arvalid && s_axi_arready)
            begin
                rvalid_r <= 1'b1;
                rid_r    <= s_axi_arid;
                rdata_r  <= rd_mux;
                rresp_r  <= 2'b00;
            end
            if (rvalid_r && s_axi_rready)
            begin
                rvalid_r <= 1'b0;
            end

            // Command FIFO issue FSM
            case (cmd_state)
            CMD_IDLE:
            begin
                if (!cmd_q_empty)
                begin
                    cmd_state <= CMD_ISSUE;
                end
            end
            CMD_ISSUE:
            begin
                if (m_cmd_ready)
                begin
                    cmd_state <= CMD_WAIT;
                end
            end
            CMD_WAIT:
            begin
                if (s_rsp_valid)
                begin
                    last_status_r <= s_rsp_status;
                    status_r[0]   <= 1'b0;
                    if (s_rsp_status != 8'h0)
                    begin
                        irq_status_r <= irq_status_r | 32'h2;
                    end
                    else
                    begin
                        irq_status_r <= irq_status_r | 32'h1;
                    end
                    q_rd_ptr  <= q_rd_ptr + 3'd1;
                    if (!axi_cmd_push)
                    begin
                        q_count <= q_count - 3'd1;
                    end
                    cmd_state <= CMD_IDLE;
                end
            end
            default:
            begin
                cmd_state <= CMD_IDLE;
            end
            endcase

            // FW window FSM
            case (fw_state)
            FW_IDLE:
            begin
                if (fw_start_r)
                begin
                    fw_start_r <= 1'b0;
                    fw_state   <= FW_REQ;
                end
            end
            FW_REQ:
            begin
                if (m_fw_ready)
                begin
                    fw_state <= FW_WAIT;
                end
            end
            FW_WAIT:
            begin
                fw_rdata_r <= m_fw_rdata;
                irq_status_r <= irq_status_r | 32'h4;
                fw_state <= FW_IDLE;
            end
            default:
            begin
                fw_state <= FW_IDLE;
            end
            endcase

            // Memory window FSM
            case (mem_state)
            MEM_IDLE:
            begin
                if (mem_start_r)
                begin
                    mem_start_r <= 1'b0;
                    mem_state   <= MEM_REQ;
                end
            end
            MEM_REQ:
            begin
                if (m_mem_ready)
                begin
                    mem_state <= MEM_WAIT;
                end
            end
            MEM_WAIT:
            begin
                mem_rdata_r <= m_mem_rdata;
                irq_status_r <= irq_status_r | 32'h8;
                mem_state <= MEM_IDLE;
            end
            default:
            begin
                mem_state <= MEM_IDLE;
            end
            endcase

        end
    end

endmodule
