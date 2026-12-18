//==============================================================================
// Copyright K.K.
//
// Module      : pka_arith_unit
// Description : Central PKA shared arithmetic fabric. Four shared arithmetic
//               lanes plus shared constant-modulus reducers serve
//               the scalar, NTT, coefficient and FFT engines through a
//               round-robin batch arbiter. No PQC engine instantiates its own
//               multiplier or divider.
//
//==============================================================================

module pka_arith_unit (
    input  wire          clk,
    input  wire          rst_n,

    input  wire [3:0]    c_req_valid,
    output reg  [3:0]    c_req_ready,
    input  wire [15:0]   c_op,
    input  wire [7:0]    c_mod_sel,
    input  wire [15:0]   c_aux_d,
    input  wire [767:0]  c_a,
    input  wire [767:0]  c_b,
    output reg  [1535:0] c_rsp_data
);

    localparam integer LP_ITER_4 = 4;
    integer ci;

    wire      rst_n_s;

    reg  [1:0] rr_r;
    reg  [1:0] sel;
    reg        sel_valid;
    reg  [1:0] cand;
    reg  [3:0] sel_op;
    reg  [1:0] sel_mod;
    reg  [3:0] sel_aux;
    reg  [191:0] sel_a;
    reg  [191:0] sel_b;
    reg  [383:0] lane_res;
    reg [2:0] rst_sync_r;

always @(*)
begin
    sel_valid = 1'b0;
    sel       = 2'd0;
    cand      = 2'd0;
    for (ci = 0; ci < LP_ITER_4; ci = ci + 1)
    begin
        cand = rr_r + ci[1:0];
        if ((!sel_valid) && c_req_valid[cand])
        begin
            sel       = cand;
            sel_valid = 1'b1;
        end
    end
end

always @(*)
begin
    sel_op  = 4'h0;
    sel_mod = 2'b00;
    sel_aux = 4'h0;
    sel_a   = 192'd0;
    sel_b   = 192'd0;
    case (sel)
    2'd0:
    begin
        sel_op  = c_op[3:0];
        sel_mod = c_mod_sel[1:0];
        sel_aux = c_aux_d[3:0];
        sel_a   = c_a[191:0];
        sel_b   = c_b[191:0];
    end
    2'd1:
    begin
        sel_op  = c_op[7:4];
        sel_mod = c_mod_sel[3:2];
        sel_aux = c_aux_d[7:4];
        sel_a   = c_a[383:192];
        sel_b   = c_b[383:192];
    end
    2'd2:
    begin
        sel_op  = c_op[11:8];
        sel_mod = c_mod_sel[5:4];
        sel_aux = c_aux_d[11:8];
        sel_a   = c_a[575:384];
        sel_b   = c_b[575:384];
    end
    2'd3:
    begin
        sel_op  = c_op[15:12];
        sel_mod = c_mod_sel[7:6];
        sel_aux = c_aux_d[15:12];
        sel_a   = c_a[767:576];
        sel_b   = c_b[767:576];
    end
    default:
    begin
        sel_op  = c_op[3:0];
        sel_mod = c_mod_sel[1:0];
        sel_aux = c_aux_d[3:0];
        sel_a   = c_a[191:0];
        sel_b   = c_b[191:0];
    end
    endcase
end

pka_arith_lane u_lane0 (
    .op      (sel_op),
    .mod_sel (sel_mod),
    .aux_d   (sel_aux),
    .a       (sel_a[47:0]),
    .b       (sel_b[47:0]),
    .res     (lane_res[95:0])
);

pka_arith_lane u_lane1 (
    .op      (sel_op),
    .mod_sel (sel_mod),
    .aux_d   (sel_aux),
    .a       (sel_a[95:48]),
    .b       (sel_b[95:48]),
    .res     (lane_res[191:96])
);

pka_arith_lane u_lane2 (
    .op      (sel_op),
    .mod_sel (sel_mod),
    .aux_d   (sel_aux),
    .a       (sel_a[143:96]),
    .b       (sel_b[143:96]),
    .res     (lane_res[287:192])
);

pka_arith_lane u_lane3 (
    .op      (sel_op),
    .mod_sel (sel_mod),
    .aux_d   (sel_aux),
    .a       (sel_a[191:144]),
    .b       (sel_b[191:144]),
    .res     (lane_res[383:288])
);

always @(*)
begin
    c_req_ready = 4'h0;
    c_rsp_data  = {1536{1'b0}};
    if (sel_valid)
    begin
        case (sel)
        2'd0:
        begin
            c_req_ready = 4'b0001;
            c_rsp_data[383:0] = lane_res;
        end
        2'd1:
        begin
            c_req_ready = 4'b0010;
            c_rsp_data[767:384] = lane_res;
        end
        2'd2:
        begin
            c_req_ready = 4'b0100;
            c_rsp_data[1151:768] = lane_res;
        end
        2'd3:
        begin
            c_req_ready = 4'b1000;
            c_rsp_data[1535:1152] = lane_res;
        end
        default:
        begin
            c_req_ready = 4'b0000;
            c_rsp_data  = {1536{1'b0}};
        end
        endcase
    end
end

/* verilator lint_off SYNCASYNCNET */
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
assign rst_n_s = rst_sync_r[2];
/* verilator lint_on SYNCASYNCNET */

always @(posedge clk or negedge rst_n_s)
begin
    if (!rst_n_s)
    begin
        rr_r <= 2'd0;
    end
    else if (sel_valid)
    begin
        rr_r <= sel + 2'd1;
    end
end

endmodule
