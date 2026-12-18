//==============================================================================
// Copyright K.K.
//
// Module      : pka_mod_reduce
// Description : Shared constant-modulus combinational remainder unit for the
//               four coefficient primes (3329, 8380417, 12289, 65537). The
//               Barrett branches for 3329 and 12289 share one modulus-muxed
//               shift/add multiply stage, and the final quotient*modulus
//               product is supplied by the lane-level shared pka_qmul unit so
//               the same constant-multiply hardware also serves coefficient
//               compression. Only shift/add networks are used (no divider,
//               modulo or multiplier operator).
//
//==============================================================================

module pka_mod_reduce (
    input  wire [47:0] din,
    input  wire [1:0]  mod_sel,
    input  wire [48:0] prod_hi_i,
    output reg  [23:0] dout,
    output reg  [37:0] qhat_o
);

    reg [17:0] fold16;
    reg [24:0] v23_w;
    reg [38:0] x1_23;
    reg [28:0] x2_23;
    reg [28:0] x3_23;
    reg        bar_sel12;
    reg [61:0] din62;
    reg [61:0] bt0;
    reg [61:0] bt1;
    reg [61:0] bt2;
    reg [61:0] bt3;
    reg [61:0] bt4;
    reg [61:0] bt5;
    reg [61:0] bt6;
    reg [61:0] bt7;
    reg [61:0] bt8;
    reg [61:0] cs_s0;
    reg [61:0] cs_c0;
    reg [61:0] cs_s1;
    reg [61:0] cs_c1;
    reg [61:0] cs_s2;
    reg [61:0] cs_c2;
    reg [61:0] cs_s3;
    reg [61:0] cs_c3;
    reg [61:0] cs_s4;
    reg [61:0] cs_c4;
    reg [61:0] cs_s5;
    reg [61:0] cs_c5;
    reg [61:0] cs_s6;
    reg [61:0] cs_c6;
    reg [37:0] bar_mul_shr;
    reg [37:0] bar_qhat;
    reg [17:0] rem_lo;
    reg [17:0] bar_q18;
    reg [17:0] bar_q2_18;

always @(*)
begin
    fold16    = 18'd0;
    v23_w     = 25'd0;
    x1_23     = 39'd0;
    x2_23     = 29'd0;
    x3_23     = 29'd0;
    bar_sel12 = (mod_sel == 2'd2);
    din62     = {14'd0, din};
    bt0       = 62'd0;
    bt1       = 62'd0;
    bt2       = 62'd0;
    bt3       = 62'd0;
    bt4       = 62'd0;
    bt5       = 62'd0;
    bt6       = 62'd0;
    bt7       = 62'd0;
    bt8       = 62'd0;
    cs_s0     = 62'd0;
    cs_c0     = 62'd0;
    cs_s1     = 62'd0;
    cs_c1     = 62'd0;
    cs_s2     = 62'd0;
    cs_c2     = 62'd0;
    cs_s3     = 62'd0;
    cs_c3     = 62'd0;
    cs_s4     = 62'd0;
    cs_c4     = 62'd0;
    cs_s5     = 62'd0;
    cs_c5     = 62'd0;
    cs_s6     = 62'd0;
    cs_c6     = 62'd0;
    bar_mul_shr = 38'd0;
    bar_qhat  = 38'd0;
    rem_lo    = 18'd0;
    bar_q18   = 18'd3329;
    bar_q2_18 = 18'd6658;
    dout      = 24'd0;
    qhat_o    = 38'd0;
    case (mod_sel)
    2'd3:
    begin
        // q = 65537 = 2^16 + 1; 2^16 == -1 (mod q).
        fold16 = {2'd0, din[15:0]} + {1'b0, din[47:32]};
        if (fold16 < {2'd0, din[31:16]})
        begin
            fold16 = fold16 + 18'd65537 - {2'd0, din[31:16]};
        end
        else
        begin
            fold16 = fold16 - {2'd0, din[31:16]};
        end
        rem_lo = fold16;
        if (rem_lo >= 18'd131074)
        begin
            rem_lo = rem_lo - 18'd131074;
        end
        else if (rem_lo >= 18'd65537)
        begin
            rem_lo = rem_lo - 18'd65537;
        end
        dout = {6'd0, rem_lo[17:0]};
    end
    2'd1:
    begin
        // q = 8380417 = 2^23 - 2^13 + 1; 2^23 == 8191 (mod q), so a fold is
        // (x >> 23) * 8191 + (x mod 2^23) built from shift/subtract only.
        v23_w = {3'd0, din[47:23]};
        x1_23 = ({14'd0, v23_w} << 13) - {14'd0, v23_w} + {16'd0, din[22:0]};
        x2_23 = ({23'd0, x1_23[38:23]} << 13) - {23'd0, x1_23[38:23]} +
                {6'd0, x1_23[22:0]};
        x3_23 = ({23'd0, x2_23[28:23]} << 13) - {23'd0, x2_23[28:23]} +
                {6'd0, x2_23[22:0]};
        if ({1'b0, x3_23} >= 30'd8380417)
        begin
            x3_23 = x3_23 - 29'd8380417;
        end
        dout = {1'd0, x3_23[22:0]};
    end
    default:
    begin
        // Shared Barrett branch for the two 15-bit-range primes:
        //   3329  mu = floor(2^24/3329)  = 5039  = 2^12+2^9+2^8+2^7+2^5+2^3+2^2+2^1+1
        //   12289 mu = floor(2^28/12289) = 21843 = 2^14+2^12+2^10+2^8+2^6+2^4+2^1+1
        // Each term slot selects its shift amount by mod_sel; the nine
        // terms are summed by a balanced tree and the quotient slice is
        // chosen per prime.
        bt0 = bar_sel12 ? (din62 << 14) : (din62 << 12);
        bt1 = bar_sel12 ? (din62 << 12) : (din62 << 9);
        bt2 = bar_sel12 ? (din62 << 10) : (din62 << 8);
        bt3 = bar_sel12 ? (din62 << 8)  : (din62 << 7);
        bt4 = bar_sel12 ? (din62 << 6)  : (din62 << 5);
        bt5 = bar_sel12 ? (din62 << 4)  : (din62 << 3);
        bt6 = bar_sel12 ? (din62 << 1)  : (din62 << 2);
        bt7 = bar_sel12 ? din62         : (din62 << 1);
        bt8 = bar_sel12 ? 62'd0         : din62;
        cs_s0 = bt0 ^ bt1 ^ bt2;
        cs_c0 = ((bt0 & bt1) | (bt0 & bt2) | (bt1 & bt2)) << 1;
        cs_s1 = bt3 ^ bt4 ^ bt5;
        cs_c1 = ((bt3 & bt4) | (bt3 & bt5) | (bt4 & bt5)) << 1;
        cs_s2 = bt6 ^ bt7 ^ bt8;
        cs_c2 = ((bt6 & bt7) | (bt6 & bt8) | (bt7 & bt8)) << 1;
        cs_s3 = cs_s0 ^ cs_c0 ^ cs_s1;
        cs_c3 = ((cs_s0 & cs_c0) | (cs_s0 & cs_s1) | (cs_c0 & cs_s1)) << 1;
        cs_s4 = cs_c1 ^ cs_s2 ^ cs_c2;
        cs_c4 = ((cs_c1 & cs_s2) | (cs_c1 & cs_c2) | (cs_s2 & cs_c2)) << 1;
        cs_s5 = cs_s3 ^ cs_c3 ^ cs_s4;
        cs_c5 = ((cs_s3 & cs_c3) | (cs_s3 & cs_s4) | (cs_c3 & cs_s4)) << 1;
        cs_s6 = cs_s5 ^ cs_c5 ^ cs_c4;
        cs_c6 = ((cs_s5 & cs_c5) | (cs_s5 & cs_c4) | (cs_c5 & cs_c4)) << 1;
        bar_mul_shr = (cs_s6 + cs_c6) >> 24;
        bar_qhat = bar_sel12 ? {4'd0, bar_mul_shr[37:4]} : bar_mul_shr;
        qhat_o   = bar_qhat;
        bar_q18  = bar_sel12 ? 18'd12289 : 18'd3329;
        bar_q2_18 = bar_sel12 ? 18'd24578 : 18'd6658;
        if ({1'b0, din} < prod_hi_i)
        begin
            rem_lo = {3'd0, din[14:0] + bar_q18[14:0] - prod_hi_i[14:0]};
        end
        else
        begin
            rem_lo = {3'd0, din[14:0] - prod_hi_i[14:0]};
        end
        if (rem_lo >= bar_q2_18)
        begin
            rem_lo = rem_lo - bar_q2_18;
        end
        else if (rem_lo >= bar_q18)
        begin
            rem_lo = rem_lo - bar_q18;
        end
        dout = {6'd0, rem_lo[17:0]};
    end
    endcase
end

endmodule
