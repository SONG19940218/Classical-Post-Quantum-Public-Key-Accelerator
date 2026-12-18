//==============================================================================
// Copyright K.K.
//
// Module      : pka_seq_ctrl
// Description : Micro-programmed sequencer and macro-op dispatcher for the
//               scalar, NTT, coefficient, FFT, hash, key and monitor units.
//               Firmware words are streamed through a four-deep prefetch
//               queue that runs concurrently with engine execution.
//
//==============================================================================

module pka_seq_ctrl #(
    parameter MEM_AW = 13,
    parameter FW_AW  = 12
) (
    input  wire                    clk,
    input  wire                    rst_n,

    input  wire                    s_cmd_valid,
    output wire                    s_cmd_ready,
    input  wire [31:0]             s_cmd_op,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [63:0]             s_cmd_arg,
    /* verilator lint_on UNUSEDSIGNAL */
    output wire                    m_rsp_valid,
    input  wire                    m_rsp_ready,
    output wire [7:0]              m_rsp_status,

    input  wire                    s_fw_valid,
    output wire                    s_fw_ready,
    input  wire                    s_fw_we,
    input  wire [FW_AW-1:0]        s_fw_addr,
    input  wire [31:0]             s_fw_wdata,
    output wire [31:0]             s_fw_rdata,

    output wire                    o_fw_ram_en,
    output wire                    o_fw_ram_we,
    output wire [FW_AW-1:0]        o_fw_ram_addr,
    output wire [31:0]             o_fw_ram_wdata,
    input  wire [31:0]             i_fw_ram_rdata,
    output wire                    o_fw_rom_en,
    output wire [FW_AW-1:0]        o_fw_rom_addr,
    input  wire [31:0]             i_fw_rom_rdata,

    output wire                    m_scalar_valid,
    input  wire                    m_scalar_ready,
    output wire [5:0]              m_scalar_op,
    output wire [MEM_AW-1:0]       m_scalar_opa,
    output wire [MEM_AW-1:0]       m_scalar_opb,
    output wire [MEM_AW-1:0]       m_scalar_opr,
    output wire [MEM_AW-1:0]       m_scalar_opext,
    output wire [7:0]              m_scalar_param,
    output wire [13:0]             m_scalar_len,
    output wire [13:0]             m_scalar_bits,
    input  wire                    s_scalar_done,
    input  wire [1:0]              s_scalar_error,

    output wire                    m_ntt_valid,
    input  wire                    m_ntt_ready,
    output wire [2:0]              m_ntt_op,
    output wire [MEM_AW-1:0]       m_ntt_opa,
    output wire [MEM_AW-1:0]       m_ntt_opb,
    output wire [MEM_AW-1:0]       m_ntt_opr,
    output wire [9:0]              m_ntt_len,
    output wire [7:0]              m_ntt_param,
    input  wire                    s_ntt_done,
    input  wire [1:0]              s_ntt_error,

    output wire                    m_coeff_valid,
    input  wire                    m_coeff_ready,
    output wire [3:0]              m_coeff_op,
    output wire [MEM_AW-1:0]       m_coeff_opa,
    output wire [MEM_AW-1:0]       m_coeff_opb,
    output wire [MEM_AW-1:0]       m_coeff_opr,
    output wire [9:0]              m_coeff_len,
    output wire [7:0]              m_coeff_param,
    input  wire                    s_coeff_done,
    input  wire [1:0]              s_coeff_error,

    output wire                    m_fft_valid,
    input  wire                    m_fft_ready,
    output wire [2:0]              m_fft_op,
    output wire [MEM_AW-1:0]       m_fft_opa,
    output wire [MEM_AW-1:0]       m_fft_opb,
    output wire [MEM_AW-1:0]       m_fft_opr,
    output wire [9:0]              m_fft_len,
    output wire [7:0]              m_fft_param,
    input  wire                    s_fft_done,
    input  wire [1:0]              s_fft_error,

    output wire                    m_hash_valid,
    input  wire                    m_hash_ready,
    output wire [1:0]              m_hash_op,
    output wire [2:0]              m_hash_alg,
    output wire [MEM_AW-1:0]       m_hash_addr,
    output wire [15:0]             m_hash_len,
    input  wire                    s_hash_done,
    input  wire [1:0]              s_hash_error,

    output wire                    m_key_valid,
    input  wire                    m_key_ready,
    output wire [2:0]              m_key_op,
    output wire [2:0]              m_key_slot,
    output wire [MEM_AW-1:0]       m_key_addr,
    output wire [10:0]             m_key_len,
    input  wire                    s_key_done,
    input  wire [1:0]              s_key_error,

    output wire                    m_mon_valid,
    input  wire                    m_mon_ready,
    output wire [2:0]              m_mon_op,
    output wire [31:0]             m_mon_param,
    input  wire                    s_mon_done,
    input  wire [1:0]              s_mon_error,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [3:0]              s_mon_fault
    /* verilator lint_on UNUSEDSIGNAL */
);

    localparam [5:0] S_IDLE       = 6'd0;
    localparam [5:0] S_DEC        = 6'd1;
    localparam [5:0] S_ENG_REQ    = 6'd5;
    localparam [5:0] S_ENG_WAIT   = 6'd6;
    localparam [5:0] S_RESP       = 6'd7;
    localparam [5:0] S_DONE       = 6'd8;
    localparam [3:0] ENG_SCALAR = 4'd1;
    localparam [3:0] ENG_NTT    = 4'd2;
    localparam [3:0] ENG_COEFF  = 4'd3;
    localparam [3:0] ENG_FFT    = 4'd4;
    localparam [3:0] ENG_HASH   = 4'd5;
    localparam [3:0] ENG_KEY    = 4'd6;
    localparam [3:0] ENG_MON    = 4'd7;
    localparam [1:0] FWS_IDLE   = 2'd0;
    localparam [1:0] FWS_RD_REQ = 2'd1;
    localparam [1:0] FWS_RD_CAP = 2'd2;
    localparam [1:0] FWS_WR_REQ = 2'd3;

    localparam integer LP_ITER_8 = 8;
    integer    pi;

    wire rst_i;
    wire [2:0] pf_rptr1;
    wire [2:0] pf_rptr2;
    wire [31:0] pf_head0;
    wire [31:0] pf_head1;
    wire [4*MEM_AW-33:0] pf_head2_lo;
    wire [4*MEM_AW-1:0] pf_arg;
    wire [FW_AW-1:0] pf_jmp_target;
    wire [3:0] pf_class;
    wire pf_have1;
    wire pf_have2;
    wire pf_have3;
    wire [3:0] pf_used;
    wire pf_issue;
    wire [31:0] pf_rd_word;
    wire pf_act_macro;
    wire pf_act_del;
    wire pf_act_jmp;
    wire pf_act_term;
    wire pf_act_bad;
    wire [3:0] pf_pop;
    wire cmd_start_fw;
    wire sel_done;
    wire [1:0] sel_error;
    wire sel_ready;
    wire pf_eng_abort;
    wire pf_stop;
    wire pf_flush;
    wire fws_rd_req;
    wire fws_wr_req;

    reg [2:0] rst_sync_r;
    reg [5:0]  state;
    reg [1:0]  fw_serv_state;
    reg        fw_mode;
    reg        fw_sel; // 0 = ROM, 1 = RAM
    reg [FW_AW-1:0] pc;
    reg [3:0]  cur_eng;
    reg [5:0]  cur_op;
    reg [7:0]  cur_param;
    reg [9:0]  cur_len;
    reg [MEM_AW-1:0] cur_opa;
    reg [MEM_AW-1:0] cur_opb;
    reg [MEM_AW-1:0] cur_opr;
    reg [MEM_AW-1:0] cur_opext;
    reg [7:0]  rsp_status;
    reg        rsp_valid_r;
    reg        cmd_ready_r;
    reg [31:0] fw_rdata_r;
    reg [FW_AW-1:0] fw_addr_r;
    reg [31:0] fw_wdata_r;
    reg [31:0] pf_mem [0:7];
    reg [2:0]  pf_rptr_r;
    reg [2:0]  pf_wptr_r;
    reg [3:0]  pf_count_r;
    reg        pf_issue_d1;
    reg [FW_AW-1:0] pf_fetch_addr_r;
    reg        fw_active_r;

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








    // Firmware prefetch queue state

    assign pf_rptr1 = pf_rptr_r + 3'd1;
    assign pf_rptr2 = pf_rptr_r + 3'd2;
    assign pf_head0 = pf_mem[pf_rptr_r];
    assign pf_head1 = pf_mem[pf_rptr1];
    assign pf_head2_lo = pf_mem[pf_rptr2][4*MEM_AW-33:0];
    assign pf_arg = {pf_head2_lo, pf_head1};
    assign pf_jmp_target = pf_head1[FW_AW-1:0];

    assign pf_class = pf_head0[31:28];
    assign pf_have1 = (pf_count_r >= 4'd1);
    assign pf_have2 = (pf_count_r >= 4'd2);
    assign pf_have3 = (pf_count_r >= 4'd3);

    assign pf_used = pf_count_r + {3'b0, pf_issue_d1};
    assign pf_issue = fw_active_r &&
                      ((state == S_DEC) || (state == S_ENG_REQ) || (state == S_ENG_WAIT)) &&
                      (pf_used < 4'd8);
    assign pf_rd_word = fw_sel ? i_fw_ram_rdata : i_fw_rom_rdata;

    assign pf_act_macro = (state == S_DEC) && fw_active_r && (pf_class == 4'h0) && pf_have3;
    assign pf_act_del   = (state == S_DEC) && fw_active_r && (pf_class == 4'hD) && pf_have2;
    assign pf_act_jmp   = (state == S_DEC) && fw_active_r && (pf_class == 4'hE) && pf_have2;
    assign pf_act_term  = (state == S_DEC) && fw_active_r && (pf_class == 4'hF) && pf_have1;
    assign pf_act_bad   = (state == S_DEC) && fw_active_r &&
                          (pf_class != 4'h0) && (pf_class != 4'hD) &&
                          (pf_class != 4'hE) && (pf_class != 4'hF) && pf_have2;
    assign pf_pop = pf_act_macro ? 4'd3 : (pf_act_del ? 4'd2 : 4'd0);

    assign cmd_start_fw = (state == S_IDLE) && s_cmd_valid &&
                          (fw_serv_state == FWS_IDLE) && (s_cmd_op[31:28] == 4'hC);

    assign pf_eng_abort = (state == S_ENG_WAIT) && sel_done && (sel_error != 2'b00);
    assign pf_stop  = pf_act_term || pf_act_bad || pf_eng_abort;
    assign pf_flush = pf_act_jmp || pf_stop;

    assign fws_rd_req = (fw_serv_state == FWS_RD_REQ);
    assign fws_wr_req = (fw_serv_state == FWS_WR_REQ);

    assign o_fw_ram_en    = pf_issue || fws_rd_req || fws_wr_req;
    assign o_fw_ram_we    = fws_wr_req;
    assign o_fw_ram_addr  = pf_issue ? pf_fetch_addr_r : fw_addr_r;
    assign o_fw_ram_wdata = fw_wdata_r;
    assign o_fw_rom_en    = pf_issue && (!fw_sel);
    assign o_fw_rom_addr  = pf_fetch_addr_r;

    assign s_fw_ready = (fw_serv_state == FWS_RD_CAP) || (fw_serv_state == FWS_WR_REQ);
    assign s_fw_rdata = fw_rdata_r;

    assign s_cmd_ready = cmd_ready_r;
    assign m_rsp_valid = rsp_valid_r;
    assign m_rsp_status = rsp_status;

    // Engine command buses
    assign m_scalar_valid = (state == S_ENG_REQ) && (cur_eng == ENG_SCALAR);
    assign m_scalar_op    = cur_op;
    assign m_scalar_opa   = cur_opa;
    assign m_scalar_opb   = cur_opb;
    assign m_scalar_opr   = cur_opr;
    assign m_scalar_opext = cur_opext;
    assign m_scalar_param = cur_param;
    assign m_scalar_len   = {4'b0, cur_len};
    assign m_scalar_bits  = {4'b0, cur_len} << 5;

    assign m_ntt_valid = (state == S_ENG_REQ) && (cur_eng == ENG_NTT);
    assign m_ntt_op    = cur_op[2:0];
    assign m_ntt_opa   = cur_opa;
    assign m_ntt_opb   = cur_opb;
    assign m_ntt_opr   = cur_opr;
    assign m_ntt_len   = cur_len;
    assign m_ntt_param = cur_param;

    assign m_coeff_valid = (state == S_ENG_REQ) && (cur_eng == ENG_COEFF);
    assign m_coeff_op    = cur_op[3:0];
    assign m_coeff_opa   = cur_opa;
    assign m_coeff_opb   = cur_opb;
    assign m_coeff_opr   = cur_opr;
    assign m_coeff_len   = cur_len;
    assign m_coeff_param = cur_param;

    assign m_fft_valid = (state == S_ENG_REQ) && (cur_eng == ENG_FFT);
    assign m_fft_op    = cur_op[2:0];
    assign m_fft_opa   = cur_opa;
    assign m_fft_opb   = cur_opb;
    assign m_fft_opr   = cur_opr;
    assign m_fft_len   = cur_len;
    assign m_fft_param = cur_param;

    assign m_hash_valid = (state == S_ENG_REQ) && (cur_eng == ENG_HASH);
    assign m_hash_op    = cur_op[1:0];
    assign m_hash_alg   = cur_param[2:0];
    assign m_hash_addr  = cur_opa;
    assign m_hash_len   = {6'b0, cur_len};

    assign m_key_valid = (state == S_ENG_REQ) && (cur_eng == ENG_KEY);
    assign m_key_op    = cur_op[2:0];
    assign m_key_slot  = cur_param[2:0];
    assign m_key_addr  = cur_opa;
    assign m_key_len   = {1'b0, cur_len};

    assign m_mon_valid = (state == S_ENG_REQ) && (cur_eng == ENG_MON);
    assign m_mon_op    = cur_op[2:0];
    assign m_mon_param = {24'h0, cur_param};

    assign sel_done = (cur_eng == ENG_SCALAR) ? s_scalar_done :
                      (cur_eng == ENG_NTT)    ? s_ntt_done :
                      (cur_eng == ENG_COEFF)  ? s_coeff_done :
                      (cur_eng == ENG_FFT)    ? s_fft_done :
                      (cur_eng == ENG_HASH)   ? s_hash_done :
                      (cur_eng == ENG_KEY)    ? s_key_done :
                      (cur_eng == ENG_MON)    ? s_mon_done : 1'b0;
    assign sel_error = (cur_eng == ENG_SCALAR) ? s_scalar_error :
                       (cur_eng == ENG_NTT)    ? s_ntt_error :
                       (cur_eng == ENG_COEFF)  ? s_coeff_error :
                       (cur_eng == ENG_FFT)    ? s_fft_error :
                       (cur_eng == ENG_HASH)   ? s_hash_error :
                       (cur_eng == ENG_KEY)    ? s_key_error :
                       (cur_eng == ENG_MON)    ? s_mon_error : 2'b0;
    assign sel_ready = (cur_eng == ENG_SCALAR) ? m_scalar_ready :
                       (cur_eng == ENG_NTT)    ? m_ntt_ready :
                       (cur_eng == ENG_COEFF)  ? m_coeff_ready :
                       (cur_eng == ENG_FFT)    ? m_fft_ready :
                       (cur_eng == ENG_HASH)   ? m_hash_ready :
                       (cur_eng == ENG_KEY)    ? m_key_ready :
                       (cur_eng == ENG_MON)    ? m_mon_ready : 1'b0;

    // Firmware prefetch queue update
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            fw_active_r     <= 1'b0;
            pf_rptr_r       <= 3'd0;
            pf_wptr_r       <= 3'd0;
            pf_count_r      <= 4'd0;
            pf_issue_d1     <= 1'b0;
            pf_fetch_addr_r <= {FW_AW{1'b0}};
            for (pi = 0; pi < LP_ITER_8; pi = pi + 1)
                pf_mem[pi] <= 32'h0;
        end
        else if (cmd_start_fw)
        begin
            fw_active_r     <= 1'b1;
            pf_rptr_r       <= 3'd0;
            pf_wptr_r       <= 3'd0;
            pf_count_r      <= 4'd0;
            pf_issue_d1     <= 1'b0;
            pf_fetch_addr_r <= s_cmd_arg[FW_AW-1:0];
        end
        else if (pf_flush)
        begin
            fw_active_r     <= ~pf_stop;
            pf_rptr_r       <= 3'd0;
            pf_wptr_r       <= 3'd0;
            pf_count_r      <= 4'd0;
            pf_issue_d1     <= 1'b0;
            if (pf_act_jmp)
            begin
                pf_fetch_addr_r <= pf_jmp_target;
            end
        end
        else if (fw_active_r)
        begin
            if (pf_issue_d1)
            begin
                pf_mem[pf_wptr_r] <= pf_rd_word;
                pf_wptr_r         <= pf_wptr_r + 3'd1;
            end
            if (pf_pop != 4'd0)
            begin
                pf_rptr_r <= pf_rptr_r + pf_pop[2:0];
            end
            pf_count_r  <= pf_count_r + (pf_issue_d1 ? 4'd1 : 4'd0) - pf_pop;
            if (pf_issue)
            begin
                pf_fetch_addr_r <= pf_fetch_addr_r + 1'b1;
            end
            pf_issue_d1 <= pf_issue;
        end
        else
        begin
            pf_issue_d1 <= 1'b0;
        end
    end

    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            state         <= S_IDLE;
            fw_serv_state <= FWS_IDLE;
            fw_mode       <= 1'b0;
            fw_sel        <= 1'b0;
            pc            <= {FW_AW{1'b0}};
            cur_eng       <= 4'h0;
            cur_op        <= 6'h0;
            cur_param     <= 8'h0;
            cur_len       <= 10'h0;
            cur_opa       <= {MEM_AW{1'b0}};
            cur_opb       <= {MEM_AW{1'b0}};
            cur_opr       <= {MEM_AW{1'b0}};
            cur_opext     <= {MEM_AW{1'b0}};
            rsp_status    <= 8'h0;
            rsp_valid_r   <= 1'b0;
            cmd_ready_r   <= 1'b0;
            fw_rdata_r    <= 32'h0;
            fw_addr_r     <= {FW_AW{1'b0}};
            fw_wdata_r    <= 32'h0;
        end
        else
        begin
            cmd_ready_r <= 1'b0;

            // Host firmware access window (only while sequencer idle)
            case (fw_serv_state)
            FWS_IDLE:
            begin
                if (s_fw_valid && (state == S_IDLE) && (!s_cmd_valid))
                begin
                    fw_addr_r  <= s_fw_addr;
                    fw_wdata_r <= s_fw_wdata;
                    if (s_fw_we)
                    begin
                        fw_serv_state <= FWS_WR_REQ;
                    end
                    else
                    begin
                        fw_serv_state <= FWS_RD_REQ;
                    end
                end
            end
            FWS_RD_REQ:
            begin
                fw_serv_state <= FWS_RD_CAP;
            end
            FWS_RD_CAP:
            begin
                fw_rdata_r    <= i_fw_ram_rdata;
                fw_serv_state <= FWS_IDLE;
            end
            FWS_WR_REQ:
            begin
                fw_serv_state <= FWS_IDLE;
            end
            default:
            begin
                fw_serv_state <= FWS_IDLE;
            end
            endcase

            case (state)
            S_IDLE:
            begin
                if (s_cmd_valid && (fw_serv_state == FWS_IDLE))
                begin
                    cmd_ready_r <= 1'b1;
                    // Host command decode
                    if (s_cmd_op[31:28] == 4'hC)
                    begin
                        // RUN_FW: arg[FW_AW-1:0] = start PC, arg[16] = RAM select
                        pc            <= s_cmd_arg[FW_AW-1:0];
                        fw_sel        <= s_cmd_arg[16];
                        fw_mode       <= 1'b1;
                        state         <= S_DEC;
                    end
                    else if (s_cmd_op[31:28] == 4'h0)
                    begin
                        cur_eng   <= s_cmd_op[27:24];
                        cur_op    <= s_cmd_op[23:18];
                        cur_param <= s_cmd_op[17:10];
                        cur_len   <= s_cmd_op[9:0];
                        cur_opa   <= s_cmd_arg[MEM_AW-1:0];
                        cur_opb   <= s_cmd_arg[2*MEM_AW-1:MEM_AW];
                        cur_opr   <= s_cmd_arg[3*MEM_AW-1:2*MEM_AW];
                        cur_opext <= s_cmd_arg[4*MEM_AW-1:3*MEM_AW];
                        fw_mode   <= 1'b0;
                        state     <= S_ENG_REQ;
                    end
                    else if (s_cmd_op[31:28] == 4'hD)
                    begin
                        rsp_status  <= 8'h0;
                        rsp_valid_r <= 1'b1;
                        state       <= S_RESP;
                    end
                    else
                    begin
                        rsp_status  <= 8'h01;
                        rsp_valid_r <= 1'b1;
                        state       <= S_RESP;
                    end
                end
            end

            S_DEC:
            begin
                if (pf_act_macro)
                begin
                    cur_eng   <= pf_head0[27:24];
                    cur_op    <= pf_head0[23:18];
                    cur_param <= pf_head0[17:10];
                    cur_len   <= pf_head0[9:0];
                    cur_opa   <= pf_arg[MEM_AW-1:0];
                    cur_opb   <= pf_arg[2*MEM_AW-1:MEM_AW];
                    cur_opr   <= pf_arg[3*MEM_AW-1:2*MEM_AW];
                    cur_opext <= pf_arg[4*MEM_AW-1:3*MEM_AW];
                    pc        <= pc + 3'd3;
                    state     <= S_ENG_REQ;
                end
                else if (pf_act_del)
                begin
                    pc    <= pc + 3'd2;
                end
                else if (pf_act_jmp)
                begin
                    pc    <= pf_jmp_target;
                end
                else if (pf_act_term)
                begin
                    rsp_status  <= 8'h0;
                    rsp_valid_r <= 1'b1;
                    state       <= S_RESP;
                end
                else if (pf_act_bad)
                begin
                    rsp_status  <= 8'h01;
                    rsp_valid_r <= 1'b1;
                    state       <= S_RESP;
                end
            end

            S_ENG_REQ:
            begin
                if (sel_ready)
                begin
                    state <= S_ENG_WAIT;
                end
            end

            S_ENG_WAIT:
            begin
                if (sel_done)
                begin
                    if (sel_error != 2'b00)
                    begin
                        rsp_status  <= {6'b0, sel_error};
                        rsp_valid_r <= 1'b1;
                        state       <= S_RESP;
                    end
                    else if (fw_mode)
                    begin
                        state <= S_DEC;
                    end
                    else
                    begin
                        rsp_status  <= 8'h0;
                        rsp_valid_r <= 1'b1;
                        state       <= S_RESP;
                    end
                end
            end

            S_RESP:
            begin
                if (m_rsp_ready)
                begin
                    rsp_valid_r <= 1'b0;
                    fw_mode     <= 1'b0;
                    state       <= S_IDLE;
                end
            end

            S_DONE:
            begin
                state <= S_IDLE;
            end

            default:
            begin
                state <= S_IDLE;
            end
            endcase
        end
    end

endmodule
