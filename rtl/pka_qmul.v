//==============================================================================
// Copyright K.K.
//
// Module      : pka_qmul
// Description : Shared per-lane constant multiply by the active coefficient
//               modulus q. Four coefficient-prime products are expressed as a
//               four-term shift/add/sub network selected by mod_sel. Carry-save
//               compression reduces the four terms to one final carry-propagate
//               addition to shorten the multiply-to-reduce critical path.
//                 q = 3329    = 2^11 + 2^10 + 2^8 + 1
//                 q = 8380417 = 2^23 - 2^13 + 1
//                 q = 12289   = 2^13 + 2^12 + 1
//                 q = 65537   = 2^16 + 1
//               No multiplier or divider operator is used.
//
//==============================================================================

module pka_qmul (
    input  wire [1:0]  mod_sel,
    input  wire [39:0] x,
    output reg  [63:0] prod
);

    reg [63:0] x64;
    reg [63:0] t0;
    reg [63:0] t1;
    reg [63:0] t2;
    reg [63:0] t3;
    reg [63:0] cs0_s;
    reg [63:0] cs0_c;
    reg [63:0] cs1_s;
    reg [63:0] cs1_c;

always @(*)
begin
    x64   = {24'd0, x};
    t0    = 64'd0;
    t1    = 64'd0;
    t2    = 64'd0;
    t3    = 64'd0;
    case (mod_sel)
    2'd1:
    begin
        t0 = x64 << 23;
        t1 = ~(x64 << 13);
        t2 = x64;
        t3 = 64'd1;
    end
    2'd2:
    begin
        t0 = x64 << 13;
        t1 = x64 << 12;
        t2 = x64;
        t3 = 64'd0;
    end
    2'd3:
    begin
        t0 = x64 << 16;
        t1 = x64;
        t2 = 64'd0;
        t3 = 64'd0;
    end
    default:
    begin
        t0 = x64 << 11;
        t1 = x64 << 10;
        t2 = x64 << 8;
        t3 = x64;
    end
    endcase
    cs0_s = t0 ^ t1 ^ t2;
    cs0_c = ((t0 & t1) | (t0 & t2) | (t1 & t2)) << 1;
    cs1_s = cs0_s ^ cs0_c ^ t3;
    cs1_c = ((cs0_s & cs0_c) | (cs0_s & t3) | (cs0_c & t3)) << 1;
    prod  = cs1_s + cs1_c;
end

endmodule
