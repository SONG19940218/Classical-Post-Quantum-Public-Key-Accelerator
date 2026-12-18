//==============================================================================
// Copyright K.K.
//
// Module      : pka_gf_mul
// Description : Shared GF(2) polynomial multiplier. The 32x32 carryless
//               product is formed by parallel partial products and a balanced
//               XOR tree. Variable GF(2^m) multiplication (m=1..16) uses a
//               16-step reduction chain with a balanced accumulation tree.
//               The datapath contains no divider, modulo operator or wide
//               integer multiplier.
//
//==============================================================================

module pka_gf_mul (
    input  wire        gf_mode,
    input  wire [31:0] a,
    input  wire [31:0] b,
    input  wire [5:0]  m,
    input  wire [15:0] poly,
    output reg  [63:0] product
);

    wire [15:0] mask16;
    wire [15:0] poly16;
    wire [15:0] carry_bit16;
    wire [63:0] clmul_p;

    assign mask16      = 16'hFFFF >> (6'd16 - m);
    assign poly16      = poly & mask16;
    assign carry_bit16 = 16'd1 << (m - 6'd1);

    // Parallel 32x32 carryless product with a balanced XOR tree.
    wire [63:0] pp [0:31];
    genvar gi;
    generate
        for (gi = 0; gi < 32; gi = gi + 1) begin : g_clmul_pp
            assign pp[gi] = b[gi] ? ({32'd0, a} << gi) : 64'd0;
        end
    endgenerate
    wire [63:0] pt1 [0:15];
    wire [63:0] pt2 [0:7];
    wire [63:0] pt3 [0:3];
    wire [63:0] pt4 [0:1];
    generate
        for (gi = 0; gi < 16; gi = gi + 1) begin : g_xor1
            assign pt1[gi] = pp[2*gi] ^ pp[2*gi+1];
        end
        for (gi = 0; gi < 8; gi = gi + 1) begin : g_xor2
            assign pt2[gi] = pt1[2*gi] ^ pt1[2*gi+1];
        end
        for (gi = 0; gi < 4; gi = gi + 1) begin : g_xor3
            assign pt3[gi] = pt2[2*gi] ^ pt2[2*gi+1];
        end
        for (gi = 0; gi < 2; gi = gi + 1) begin : g_xor4
            assign pt4[gi] = pt3[2*gi] ^ pt3[2*gi+1];
        end
    endgenerate
    assign clmul_p = pt4[0] ^ pt4[1];

    // GF(2^m) variable modulus product: only m <= 16 low bits are active.
    wire [15:0] gx [0:15];
    wire [15:0] by16;
    assign by16  = b[15:0] & mask16;
    assign gx[0] = a[15:0] & mask16;
    generate
        for (gi = 1; gi < 16; gi = gi + 1) begin : g_mod_step
            assign gx[gi] = ((gx[gi-1] << 1) & mask16) ^
                            (((gx[gi-1] & carry_bit16) != 16'd0) ? poly16 : 16'd0);
        end
    endgenerate
    wire [15:0] gt [0:15];
    generate
        for (gi = 0; gi < 16; gi = gi + 1) begin : g_mod_term
            assign gt[gi] = by16[gi] ? gx[gi] : 16'd0;
        end
    endgenerate
    wire [15:0] gm1 [0:7];
    wire [15:0] gm2 [0:3];
    wire [15:0] gm3 [0:1];
    wire [15:0] gfmul_p;
    generate
        for (gi = 0; gi < 8; gi = gi + 1) begin : g_mxor1
            assign gm1[gi] = gt[2*gi] ^ gt[2*gi+1];
        end
        for (gi = 0; gi < 4; gi = gi + 1) begin : g_mxor2
            assign gm2[gi] = gm1[2*gi] ^ gm1[2*gi+1];
        end
        for (gi = 0; gi < 2; gi = gi + 1) begin : g_mxor3
            assign gm3[gi] = gm2[2*gi] ^ gm2[2*gi+1];
        end
    endgenerate
    assign gfmul_p = (gm3[0] ^ gm3[1]) & mask16;

    always @(*)
    begin
        product = gf_mode ? {48'd0, gfmul_p} : clmul_p;
    end

endmodule
