//==============================================================================
// Copyright K.K.
//
// Module      : pka_key_mgmt
// Description : Secure key interface and key-slot manager. Key payloads are
//               stored in the protected key region of the operand memory.
//
//==============================================================================

module pka_key_mgmt #(
    parameter MEM_AW    = 13,
    parameter KEY_SLOTS = 8
) (
    input  wire                    clk,
    input  wire                    rst_n,

    input  wire                    s_cmd_valid,
    output wire                    s_cmd_ready,
    input  wire [2:0]              s_cmd_op,
    input  wire [2:0]              s_cmd_slot,
    input  wire [MEM_AW-1:0]       s_cmd_addr,
    input  wire [10:0]             s_cmd_len,
    output wire                    m_rsp_done,
    output wire [1:0]              m_rsp_error,

    output wire                    m_mem_req,
    input  wire                    m_mem_gnt,
    output wire                    m_mem_we,
    output wire [MEM_AW-1:0]       m_mem_addr,
    output wire [3:0]              m_mem_be,
    output wire [31:0]             m_mem_wdata,
    input  wire [31:0]             m_mem_rdata,

    input  wire                    s_zeroize,

    input  wire                    i_key_valid,
    output wire                    o_key_ready,
    input  wire [3:0]              i_key_op,
    input  wire [2:0]              i_key_slot,
    input  wire [63:0]             i_key_data,
    input  wire                    i_key_last,
    output wire                    o_key_rsp_valid,
    input  wire                    i_key_rsp_ready,
    output wire [1:0]              o_key_rsp_status,
    output wire [63:0]             o_key_rdata,
    output wire                    o_key_rsp_last,

    output wire [3:0]              m_fault
);

    localparam [3:0] ST_IDLE       = 4'd0;
    localparam [3:0] ST_RESP       = 4'd1;
    localparam [3:0] ST_COPY_RD    = 4'd2;
    localparam [3:0] ST_COPY_WR    = 4'd3;
    localparam [3:0] ST_ZERO       = 4'd4;
    localparam [3:0] ST_IMP_ACC    = 4'd5;
    localparam [3:0] ST_IMP_W0     = 4'd6;
    localparam [3:0] ST_IMP_W1     = 4'd7;
    localparam [3:0] ST_EXP_RD0    = 4'd8;
    localparam [3:0] ST_EXP_CAP0   = 4'd9;
    localparam [3:0] ST_EXP_CAP1   = 4'd10;
    localparam [3:0] ST_EXP_SND    = 4'd11;
    localparam [1:0] KS_EMPTY   = 2'd0;
    localparam [1:0] KS_LOADED  = 2'd1;
    localparam [1:0] KS_LOCKED  = 2'd2;
    localparam [1:0] RSP_OK      = 2'b00;
    localparam [1:0] RSP_LOCKED  = 2'b01;
    localparam [1:0] RSP_BADSLOT = 2'b10;
    localparam [1:0] RSP_AUTH    = 2'b11;
    localparam [MEM_AW-1:0] KEY_BASE = (1 << MEM_AW) - (KEY_SLOTS << 8);

    integer idx;
    integer idx_1;

    wire rst_i;
    wire [10:0] slot_base_idx;
    wire [10:0] beat_idx0;
    wire [10:0] beat_idx1;
    wire [10:0] copy_idx;
    wire [10:0] zero_idx;
    wire [31:0] slot_mask_sel;
    wire [15:0] mask_word_idx;
    wire [31:0] mask_word_c;

    reg [2:0] rst_sync_r;
    reg [3:0]  state;
    reg [2:0]  slot_r;
    reg [10:0] len_r;
    reg [10:0] cnt_r;
    reg [MEM_AW-1:0] src_base_r;
    reg [MEM_AW-1:0] dst_base_r;
    reg [10:0] zero_base_r;
    reg [10:0] zero_left_r;
    reg [31:0] word_r;
    reg [63:0] key_data_r;
    reg        key_last_r;
    reg        rsp_seq_r;      // 1 = response to seq command, 0 = response to external key port
    reg [1:0]  rsp_status_r;
    reg        seq_done_r;
    reg [1:0]  seq_error_r;
    reg        ext_rsp_valid_r;
    reg [63:0] ext_rdata_r;
    reg        ext_rsp_last_r;
    reg [3:0]  fault_r;
    reg [1:0]  slot_state [0:KEY_SLOTS-1];
    reg [10:0] slot_len   [0:KEY_SLOTS-1];
    reg [31:0] slot_mask  [0:KEY_SLOTS-1];
    reg        copy_from_slot_r;
    reg [31:0] dpa_lfsr_r;
    wire [31:0] key_rd_r;
    reg  [31:0] key_mask_rd_r;
    reg         key_we_c;
    reg         key_re_c;
    reg  [10:0] key_addr_c;
    reg  [31:0] key_wdata_c;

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



    // Single-port synchronous key payload storage (KEY_SLOTS x 256 x 32-bit).
    // The payload array has no asynchronous reset so synthesis can map it to a
    // compiled SRAM. Slot state/metadata reset invalidates every slot; the
    // ZEROIZE command scrubs all words and every write is masked.
    assign slot_base_idx = {slot_r, 8'h00};
    assign beat_idx0 = slot_base_idx + {cnt_r[8:0], 1'b0};
    assign beat_idx1 = beat_idx0 + 11'd1;
    assign copy_idx  = slot_base_idx + {3'd0, cnt_r[7:0]};
    assign zero_idx  = zero_base_r + zero_left_r[10:0];

    // Internal per-slot mask and per-word keystream. Key payloads are never
    // written to SRAM in plaintext; masks stay inside the key manager.
    assign slot_mask_sel = slot_mask[slot_r];
    assign mask_word_idx = {8'd0, key_addr_c[7:0]};
    assign mask_word_c = slot_mask_sel ^ {mask_word_idx, ~mask_word_idx} ^
                         {slot_mask_sel[23:0], slot_mask_sel[31:24]};

    assign s_cmd_ready   = (state == ST_IDLE) && (!s_zeroize) && (!i_key_valid);
    assign m_rsp_done    = seq_done_r;
    assign m_rsp_error   = seq_error_r;
    assign o_key_ready   = (state == ST_IDLE) || (state == ST_IMP_ACC);
    assign o_key_rsp_valid = ext_rsp_valid_r;
    assign o_key_rsp_status = rsp_status_r;
    assign o_key_rdata   = ext_rdata_r;
    assign o_key_rsp_last = ext_rsp_last_r;
    assign m_fault       = fault_r;

    assign m_mem_req   = ((state == ST_COPY_RD) && (!copy_from_slot_r)) ||
                         ((state == ST_COPY_WR) && (copy_from_slot_r));
    assign m_mem_we    = (state == ST_COPY_WR) && (copy_from_slot_r);
    assign m_mem_be    = 4'hF;
    assign m_mem_wdata = ((state == ST_COPY_WR) && copy_from_slot_r) ?
                         (key_rd_r ^ mask_word_c) : 32'h0;
    assign m_mem_addr  = (state == ST_COPY_RD) ? (src_base_r + cnt_r) :
                         (state == ST_COPY_WR) ? (dst_base_r + cnt_r) :
                         {MEM_AW{1'b0}};

    // Single-port SRAM-style access mux. Only one read or one write occurs per
    // cycle, matching the key command serialization.
    always @(*)
    begin
        key_we_c    = 1'b0;
        key_re_c    = 1'b0;
        key_addr_c  = 11'd0;
        key_wdata_c = 32'h0;
        case (state)
        ST_IMP_W0:
        begin
            key_we_c    = 1'b1;
            key_addr_c  = beat_idx0;
            key_wdata_c = key_data_r[31:0] ^ mask_word_c;
        end
        ST_IMP_W1:
        begin
            key_we_c    = 1'b1;
            key_addr_c  = beat_idx1;
            key_wdata_c = key_data_r[63:32] ^ mask_word_c;
        end
        ST_COPY_RD:
        begin
            key_addr_c = copy_idx;
            if (copy_from_slot_r)
            begin
                key_re_c = 1'b1;
            end
        end
        ST_COPY_WR:
        begin
            key_addr_c = copy_idx;
            if (!copy_from_slot_r)
            begin
                key_we_c    = 1'b1;
                key_wdata_c = word_r ^ mask_word_c;
            end
        end
        ST_ZERO:
        begin
            key_we_c    = 1'b1;
            key_addr_c  = zero_idx;
            key_wdata_c = 32'h0;
        end
        ST_EXP_RD0:
        begin
            key_re_c   = 1'b1;
            key_addr_c = beat_idx0;
        end
        ST_EXP_CAP0:
        begin
            key_re_c   = 1'b1;
            key_addr_c = beat_idx1;
        end
        default:
        begin
            key_we_c    = 1'b0;
            key_re_c    = 1'b0;
            key_addr_c  = 11'd0;
            key_wdata_c = 32'h0;
        end
        endcase
    end

    // Key payload storage: dedicated 1R1W SRAM wrapper (KEY_SLOTS x 256 x 32).
    pka_sram_1r1w #(
        .DATA_W (32),
        .DEPTH  (KEY_SLOTS * 256),
        .ADDR_W (11)
    ) u_key_ram (
        .clk   (clk),
        .we    (key_we_c),
        .waddr (key_addr_c),
        .wdata (key_wdata_c),
        .re    (key_re_c),
        .raddr (key_addr_c),
        .rdata (key_rd_r)
    );

    // Mask keystream must stay aligned with the SRAM read data.
    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            key_mask_rd_r <= 32'h0;
        end
        else if (key_re_c)
        begin
            key_mask_rd_r <= mask_word_c;
        end
    end


    always @(posedge clk or posedge rst_i)
    begin
        if (rst_i)
        begin
            state          <= ST_IDLE;
            slot_r         <= 3'd0;
            len_r          <= 11'h0;
            cnt_r          <= 11'h0;
            src_base_r     <= {MEM_AW{1'b0}};
            dst_base_r     <= {MEM_AW{1'b0}};
            zero_base_r    <= 11'd0;
            zero_left_r    <= 11'h0;
            word_r         <= 32'h0;
            key_data_r     <= 64'h0;
            key_last_r     <= 1'b0;
            copy_from_slot_r <= 1'b0;
            dpa_lfsr_r     <= 32'h1F123BB5;
            rsp_seq_r      <= 1'b0;
            rsp_status_r   <= 2'b00;
            seq_done_r     <= 1'b0;
            seq_error_r    <= 2'b00;
            ext_rsp_valid_r <= 1'b0;
            ext_rdata_r    <= 64'h0;
            ext_rsp_last_r <= 1'b0;
            fault_r        <= 4'h0;
            for (idx = 0; idx < KEY_SLOTS; idx = idx + 1)
            begin
                slot_state[idx] <= KS_EMPTY;
                slot_len[idx]   <= 11'h0;
                case (idx)
                0:
                begin
                    slot_mask[idx] <= 32'h6D2B79F5;
                end
                1:
                begin
                    slot_mask[idx] <= 32'hF31C004C;
                end
                2:
                begin
                    slot_mask[idx] <= 32'h51458A87;
                end
                3:
                begin
                    slot_mask[idx] <= 32'hB78D14DE;
                end
                4:
                begin
                    slot_mask[idx] <= 32'h15F69F11;
                end
                5:
                begin
                    slot_mask[idx] <= 32'h7A3E1968;
                end
                6:
                begin
                    slot_mask[idx] <= 32'hD867A3A3;
                end
                7:
                begin
                    slot_mask[idx] <= 32'h3EAF2DFA;
                end
                default:
                begin
                    slot_mask[idx] <= 32'h6D2B79F5;
                end
                endcase
            end
        end
        else
        begin
            seq_done_r      <= 1'b0;
            dpa_lfsr_r      <= {dpa_lfsr_r[30:0],
                                dpa_lfsr_r[31] ^ dpa_lfsr_r[21] ^
                                dpa_lfsr_r[1] ^ dpa_lfsr_r[0]};
            if (ext_rsp_valid_r && i_key_rsp_ready)
            begin
                ext_rsp_valid_r <= 1'b0;
            end

            case (state)
            ST_IDLE:
            begin
                rsp_status_r <= RSP_OK;
                if (s_zeroize)
                begin
                    zero_base_r <= 11'd0;
                    zero_left_r <= (KEY_SLOTS << 8) - 1;
                    for (idx_1 = 0; idx_1 < KEY_SLOTS; idx_1 = idx_1 + 1)
                    begin
                        slot_state[idx_1] <= KS_EMPTY;
                        slot_len[idx_1]   <= 11'h0;
                        slot_mask[idx_1]  <= slot_mask[idx_1] ^ dpa_lfsr_r ^ 32'h7F4A7C15;
                    end
                    rsp_seq_r     <= 1'b0;
                    state         <= ST_ZERO;
                end
                else if (s_cmd_valid && s_cmd_ready)
                begin
                    slot_r     <= s_cmd_slot;
                    len_r      <= s_cmd_len;
                    cnt_r      <= 11'h0;
                    rsp_seq_r  <= 1'b1;
                    if (s_cmd_slot >= KEY_SLOTS)
                    begin
                        seq_done_r  <= 1'b1;
                        seq_error_r <= 2'b01;
                        state       <= ST_IDLE;
                    end
                    else
                    begin
                        case (s_cmd_op)
                        3'd0: // LOAD_TO_MEM
                        begin
                            if (slot_state[s_cmd_slot] == KS_EMPTY)
                            begin
                                seq_done_r  <= 1'b1;
                                seq_error_r <= 2'b01;
                            end
                            else
                            begin
                                src_base_r <= KEY_BASE + (s_cmd_slot << 8);
                                dst_base_r <= s_cmd_addr;
                                copy_from_slot_r <= 1'b1;
                                state <= ST_COPY_RD;
                            end
                        end
                        3'd1: // STORE_FROM_MEM
                        begin
                            if (slot_state[s_cmd_slot] == KS_LOCKED)
                            begin
                                seq_done_r  <= 1'b1;
                                seq_error_r <= 2'b10;
                                fault_r     <= fault_r | 4'b0001;
                            end
                            else
                            begin
                                src_base_r <= s_cmd_addr;
                                dst_base_r <= KEY_BASE + (s_cmd_slot << 8);
                                    copy_from_slot_r <= 1'b0;
                                slot_state[s_cmd_slot] <= KS_LOADED;
                                slot_len[s_cmd_slot]   <= s_cmd_len;
                                slot_mask[s_cmd_slot]  <= slot_mask[s_cmd_slot] ^ dpa_lfsr_r ^ 32'h9E3779B1;
                                state <= ST_COPY_RD;
                            end
                        end
                        3'd2: // ZEROIZE single slot
                        begin
                            zero_base_r <= {s_cmd_slot, 8'h00};
                            zero_left_r <= 11'd255;
                            slot_state[s_cmd_slot] <= KS_EMPTY;
                            slot_len[s_cmd_slot]   <= 11'h0;
                            slot_mask[s_cmd_slot]  <= slot_mask[s_cmd_slot] ^ dpa_lfsr_r ^ 32'h7F4A7C15;
                            state <= ST_ZERO;
                        end
                        3'd3: // STATUS
                        begin
                            seq_done_r  <= 1'b1;
                            seq_error_r <= 2'b00;
                            state       <= ST_IDLE;
                        end
                        default:
                        begin
                            seq_done_r  <= 1'b1;
                            seq_error_r <= 2'b01;
                        end
                        endcase
                    end
                end
                else if (i_key_valid)
                begin
                    rsp_seq_r <= 1'b0;
                    slot_r <= i_key_slot;
                    if (i_key_slot >= KEY_SLOTS)
                    begin
                        rsp_status_r    <= RSP_BADSLOT;
                        rsp_seq_r       <= 1'b0;
                        ext_rsp_valid_r <= 1'b1;
                        ext_rsp_last_r  <= 1'b1;
                        state           <= ST_RESP;
                    end
                    else if (i_key_op == 4'd0) // IMPORT
                    begin
                        if (slot_state[i_key_slot] == KS_LOCKED)
                        begin
                            rsp_status_r    <= RSP_LOCKED;
                            ext_rsp_valid_r <= 1'b1;
                            ext_rsp_last_r  <= 1'b1;
                            state           <= ST_RESP;
                        end
                        else
                        begin
                            slot_r        <= i_key_slot;
                            cnt_r         <= 11'h0;
                            key_data_r    <= i_key_data;
                            key_last_r    <= i_key_last;
                            rsp_seq_r     <= 1'b0;
                            slot_mask[i_key_slot] <= slot_mask[i_key_slot] ^ dpa_lfsr_r ^ 32'h9E3779B1;
                            state         <= ST_IMP_W0;
                        end
                    end
                    else if (i_key_op == 4'd1) // EXPORT
                    begin
                        if (slot_state[i_key_slot] == KS_EMPTY)
                        begin
                            rsp_status_r    <= RSP_BADSLOT;
                            ext_rsp_valid_r <= 1'b1;
                            ext_rsp_last_r  <= 1'b1;
                            state           <= ST_RESP;
                        end
                        else if (slot_state[i_key_slot] == KS_LOCKED)
                        begin
                            rsp_status_r    <= RSP_LOCKED;
                            ext_rsp_valid_r <= 1'b1;
                            ext_rsp_last_r  <= 1'b1;
                            state           <= ST_RESP;
                        end
                        else
                        begin
                            slot_r    <= i_key_slot;
                            cnt_r     <= 11'h0;
                            rsp_seq_r <= 1'b0;
                            state     <= ST_EXP_RD0;
                        end
                    end
                    else if (i_key_op == 4'd2) // LOCK
                    begin
                        if (slot_state[i_key_slot] == KS_LOADED)
                        begin
                            slot_state[i_key_slot] <= KS_LOCKED;
                        end
                        rsp_status_r <= RSP_OK;
                        ext_rsp_valid_r <= 1'b1;
                        ext_rsp_last_r <= 1'b1;
                        state <= ST_RESP;
                    end
                    else if (i_key_op == 4'd3) // UNLOCK
                    begin
                        if (slot_state[i_key_slot] == KS_LOCKED)
                        begin
                            slot_state[i_key_slot] <= KS_LOADED;
                        end
                        rsp_status_r <= RSP_OK;
                        ext_rsp_valid_r <= 1'b1;
                        ext_rsp_last_r <= 1'b1;
                        state <= ST_RESP;
                    end
                    else if (i_key_op == 4'd4) // ZEROIZE
                    begin
                        zero_base_r <= {i_key_slot, 8'h00};
                        zero_left_r <= 11'd255;
                        slot_state[i_key_slot] <= KS_EMPTY;
                        slot_len[i_key_slot]   <= 11'h0;
                        slot_mask[i_key_slot]  <= slot_mask[i_key_slot] ^ dpa_lfsr_r ^ 32'h7F4A7C15;
                        ext_rsp_valid_r <= 1'b1;
                        ext_rsp_last_r <= 1'b1;
                        rsp_status_r <= RSP_OK;
                        state <= ST_ZERO;
                    end
                    else if (i_key_op == 4'd5) // STATUS
                    begin
                        rsp_status_r <= RSP_OK;
                        ext_rsp_valid_r <= 1'b1;
                        ext_rsp_last_r <= 1'b1;
                        state <= ST_RESP;
                    end
                    else
                    begin
                        rsp_status_r <= RSP_AUTH;
                        ext_rsp_valid_r <= 1'b1;
                        ext_rsp_last_r <= 1'b1;
                        state <= ST_RESP;
                    end
                end
            end

            ST_RESP:
            begin
                if (rsp_seq_r)
                begin
                    seq_done_r <= 1'b1;
                    state <= ST_IDLE;
                end
                else if (ext_rsp_valid_r && i_key_rsp_ready)
                begin
                    ext_rsp_valid_r <= 1'b0;
                    state <= ST_IDLE;
                end
            end

            ST_IMP_ACC:
            begin
                if (i_key_valid)
                begin
                    key_data_r <= i_key_data;
                    key_last_r <= i_key_last;
                    state      <= ST_IMP_W0;
                end
            end

            ST_IMP_W0:
            begin
                state <= ST_IMP_W1;
            end

            ST_IMP_W1:
            begin
                if (key_last_r)
                begin
                    slot_state[slot_r] <= KS_LOADED;
                    slot_len[slot_r]   <= (cnt_r << 1) + 11'd2;
                    ext_rsp_valid_r    <= 1'b1;
                    ext_rsp_last_r     <= 1'b1;
                    rsp_status_r       <= RSP_OK;
                    ext_rdata_r        <= 64'h0;
                    state              <= ST_RESP;
                end
                else
                begin
                    cnt_r <= cnt_r + 11'd1;
                    state <= ST_IMP_ACC;
                end
            end

            ST_EXP_RD0:
            begin
                state <= ST_EXP_CAP0;
            end

            ST_EXP_CAP0:
            begin
                word_r <= key_rd_r ^ key_mask_rd_r;
                state  <= ST_EXP_CAP1;
            end

            ST_EXP_CAP1:
            begin
                ext_rdata_r     <= {(key_rd_r ^ key_mask_rd_r), word_r};
                ext_rsp_valid_r <= 1'b1;
                ext_rsp_last_r  <= ((cnt_r << 1) + 11'd2 >= slot_len[slot_r]);
                rsp_status_r    <= RSP_OK;
                state           <= ST_EXP_SND;
            end

            ST_EXP_SND:
            begin
                if (ext_rsp_valid_r && i_key_rsp_ready)
                begin
                    ext_rsp_valid_r <= 1'b0;
                    if (ext_rsp_last_r)
                    begin
                        state <= ST_IDLE;
                    end
                    else
                    begin
                        cnt_r <= cnt_r + 11'd1;
                        state <= ST_EXP_RD0;
                    end
                end
            end

            ST_COPY_RD:
            begin
                if (copy_from_slot_r)
                begin
                    state <= ST_COPY_WR;
                end
                else if (m_mem_gnt)
                begin
                    word_r <= m_mem_rdata;
                    state  <= ST_COPY_WR;
                end
            end

            ST_COPY_WR:
            begin
                if (copy_from_slot_r)
                begin
                    if (m_mem_gnt)
                    begin
                        if (cnt_r + 11'd1 >= len_r)
                        begin
                            seq_done_r  <= 1'b1;
                            seq_error_r <= 2'b00;
                            state       <= ST_IDLE;
                        end
                        else
                        begin
                            cnt_r <= cnt_r + 11'd1;
                            state <= ST_COPY_RD;
                        end
                    end
                end
                else
                begin
                    if (cnt_r + 11'd1 >= len_r)
                    begin
                        seq_done_r  <= 1'b1;
                        seq_error_r <= 2'b00;
                        state       <= ST_IDLE;
                    end
                    else
                    begin
                        cnt_r <= cnt_r + 11'd1;
                        state <= ST_COPY_RD;
                    end
                end
            end

            ST_ZERO:
            begin
                if (zero_left_r == 11'h0)
                begin
                    if (rsp_seq_r)
                    begin
                        seq_done_r  <= 1'b1;
                        seq_error_r <= 2'b00;
                    end
                    state <= ST_IDLE;
                end
                else
                begin
                    zero_left_r <= zero_left_r - 11'd1;
                end
            end

            default:
            begin
                state <= ST_IDLE;
            end
            endcase

            if (s_zeroize)
            begin
                fault_r <= fault_r | 4'b0010;
            end
        end
    end

endmodule
