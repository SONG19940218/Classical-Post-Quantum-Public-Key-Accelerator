//==============================================================================
// Copyright K.K.
//
// Module      : pka_arith_lane
// Description : One lane of the shared PKA arithmetic fabric. The lane uses a
//               native 32-bit PKA multiplier and two small 16-bit cross-term
//               multipliers. It serves fixed-point FFT low-48 products,
//               modular NTT/coefficient products and coefficient compression
//               without any divider, modulo operator or 48-bit wide multiplier.
//
//==============================================================================

module pka_arith_lane (
    input  wire [3:0]  op,
    input  wire [1:0]  mod_sel,
    input  wire [3:0]  aux_d,
    input  wire [47:0] a,
    input  wire [47:0] b,
    output reg  [95:0] res
);

    localparam [3:0] OP_RAW32      = 4'd0;
    localparam [3:0] OP_MODMUL     = 4'd1;
    localparam [3:0] OP_COMPRESS   = 4'd2;
    localparam [3:0] OP_DECOMPRESS = 4'd3;
    localparam [3:0] OP_LOW48      = 4'd4;
    localparam [3:0] OP_POWER2ROUND = 4'd5;
    localparam [3:0] OP_DECOMPOSE  = 4'd6;
    localparam [3:0] OP_MAKEHINT   = 4'd7;
    localparam [3:0] OP_USEHINT    = 4'd8;

    wire [63:0] mul32_p;
    wire [31:0] mul16_p0;
    wire [31:0] mul16_p1;
    wire [23:0] red_out;
    wire [47:0] red_in;
    wire [37:0] red_qhat_w;
    wire [39:0] qm_x_w;
    wire [63:0] qm_prod_w;

    reg  [63:0] q64;
    reg  [31:0] q32;
    reg  [31:0] r0_32;
    reg  [47:0] dmask;
    reg  [47:0] dround;
    reg  [63:0] comp_x;
    reg  [31:0] comp_x0;
    reg  [15:0] comp_x1;
    reg  [55:0] p01_c;
    reg  [55:0] p10_c;
    reg  [55:0] p11_c;
    reg  [39:0] prod_hi;
    reg  [63:0] ph_t0;
    reg  [63:0] ph_t1;
    reg  [63:0] ph_t2;
    reg  [63:0] ph_t3;
    reg  [63:0] ph_s0;
    reg  [63:0] ph_c0;
    reg  [63:0] ph_s1;
    reg  [63:0] ph_c1;
    reg  [63:0] ph_sum;
    reg  [47:0] comp_qhat;
    reg  [47:0] comp_qadj;
    reg  [63:0] corr_q;
    reg  [63:0] comp_rem;
    reg  [47:0] decomp_sum;
    reg  [47:0] low48_sum;
    reg  [15:0] cross16;
    reg  [31:0] m32_x;
    reg  [31:0] m32_y;
    reg  [15:0] m16_x0;
    reg  [15:0] m16_y0;
    reg  [15:0] m16_x1;
    reg  [15:0] m16_y1;
    reg  [31:0] coef_res;
    reg  [31:0] coef_fa;
    reg  [31:0] coef_fb;
    reg  [31:0] coef_qround;
    reg  [31:0] coef_qmask;
    reg  [31:0] coef_sum;
    reg  [31:0] coef_unit;
    reg  [31:0] coef_mask;
    reg  [31:0] coef_half;
    reg  [31:0] coef_r0raw;
    reg  [31:0] coef_r0out;
    reg  [31:0] coef_t;
    reg  [31:0] coef_prod;
    reg  [31:0] coef_k;
    reg  [31:0] coef_k93;
    reg  [31:0] coef_rem;
    reg  [31:0] coef_h1a;
    reg  [31:0] coef_h1b;
    reg  [31:0] coef_rp;
    reg         coef_r0gt;

assign mul32_p  = m32_x * m32_y;
assign mul16_p0 = m16_x0 * m16_y0;
assign mul16_p1 = m16_x1 * m16_y1;

always @(*)
begin
    case (mod_sel)
    2'd1:
    begin
        q64    = 64'd8380417;
        q32    = 32'd8380417;
        r0_32  = 32'h0200_801C;
    end
    2'd2:
    begin
        q64    = 64'd12289;
        q32    = 32'd12289;
        r0_32  = 32'h5538_E425;
    end
    2'd3:
    begin
        q64    = 64'd65537;
        q32    = 32'd65537;
        r0_32  = 32'hFFFF_0000;
    end
    default:
    begin
        q64    = 64'd3329;
        q32    = 32'd3329;
        r0_32  = 32'hAFB7_680B;
    end
    endcase

    dmask    = {32'd0, (16'd1 << aux_d) - 16'd1};
    dround   = (aux_d == 4'd0) ? 48'd0 : {32'd0, 16'd1 << (aux_d - 4'd1)};

    comp_x  = ({24'd0, a[23:0]} << aux_d) + {25'd0, q32[23:1]};
    comp_x0 = comp_x[31:0];
    comp_x1 = comp_x[47:32];

    m32_x  = 32'd0;
    m32_y  = 32'd0;
    m16_x0 = 16'd0;
    m16_y0 = 16'd0;
    m16_x1 = 16'd0;
    m16_y1 = 16'd0;

    case (op)
    OP_RAW32:
    begin
        m32_x = a[31:0];
        m32_y = b[31:0];
    end
    OP_MODMUL:
    begin
        m32_x = a[31:0];
        m32_y = b[31:0];
    end
    OP_COMPRESS:
    begin
        m32_x  = comp_x0;
        m32_y  = r0_32;
        m16_x0 = comp_x1;
        m16_y0 = r0_32[15:0];
        m16_x1 = comp_x1;
        m16_y1 = r0_32[31:16];
    end
    OP_DECOMPRESS:
    begin
        m32_x = a[31:0] & dmask[31:0];
        m32_y = q32;
    end
    OP_LOW48:
    begin
        m32_x  = a[31:0];
        m32_y  = b[31:0];
        m16_x0 = a[47:32];
        m16_y0 = b[15:0];
        m16_x1 = b[47:32];
        m16_y1 = a[15:0];
    end
    default:
    begin
        m32_x = a[31:0];
        m32_y = b[31:0];
    end
    endcase
end

// The NTT/COEFF shared reducer sees the low 48 bits of the modular product.
assign red_in = mul32_p[47:0];

// One shared constant q-multiply network per lane serves both the Barrett
// quotient*modulus term of the reducer and the compression quotient*modulus
// term; the input is selected by the active operation.
assign qm_x_w = (op == OP_COMPRESS) ? comp_qhat[39:0] : {2'b0, red_qhat_w};

pka_qmul u_qmul (
    .mod_sel (mod_sel),
    .x       (qm_x_w),
    .prod    (qm_prod_w)
);

pka_mod_reduce u_mod_reduce (
    .din       (red_in),
    .mod_sel   (mod_sel),
    .prod_hi_i (qm_prod_w[48:0]),
    .dout      (red_out),
    .qhat_o    (red_qhat_w)
);

// Compression quotient/multiplier term assembly.
always @(*)
begin
    p01_c     = 56'd0;
    p10_c     = 56'd0;
    p11_c     = 56'd0;
    prod_hi   = 40'd0;
    ph_t0     = 64'd0;
    ph_t1     = 64'd0;
    ph_t2     = 64'd0;
    ph_t3     = 64'd0;
    ph_s0     = 64'd0;
    ph_c0     = 64'd0;
    ph_s1     = 64'd0;
    ph_c1     = 64'd0;
    ph_sum    = 64'd0;
    comp_qhat = 48'd0;
    if (op == OP_COMPRESS)
    begin
        if (mod_sel == 2'd0)
        begin
            p01_c = ({40'd0, comp_x0} << 4) +
                    ({40'd0, comp_x0} << 1) + {40'd0, comp_x0};
            p11_c = ({40'd0, comp_x1} << 4) +
                    ({40'd0, comp_x1} << 1) + {40'd0, comp_x1};
        end
        else if (mod_sel == 2'd2)
        begin
            p01_c = ({40'd0, comp_x0} << 2) + {40'd0, comp_x0};
            p11_c = ({40'd0, comp_x1} << 2) + {40'd0, comp_x1};
        end
        p10_c = {24'd0, mul16_p0} + ({16'd0, mul16_p1} << 16);
        ph_t0 = {32'd0, mul32_p[63:32]};
        ph_t1 = {8'd0, p10_c};
        ph_t2 = {8'd0, p01_c};
        ph_t3 = {8'd0, (p11_c << 32)};
        ph_s0 = ph_t0 ^ ph_t1 ^ ph_t2;
        ph_c0 = ((ph_t0 & ph_t1) | (ph_t0 & ph_t2) | (ph_t1 & ph_t2)) << 1;
        ph_s1 = ph_s0 ^ ph_c0 ^ ph_t3;
        ph_c1 = ((ph_s0 & ph_c0) | (ph_s0 & ph_t3) | (ph_c0 & ph_t3)) << 1;
        ph_sum = ph_s1 + ph_c1;
        prod_hi = ph_sum[55:16];
        comp_qhat = {8'd0, prod_hi};
    end
end

// Coefficient compression, rounding and hint arithmetic shared through this
// lane. Only add/sub/shift networks are used; no divider or modulo operator.
always @(*)
begin
    coef_res    = 32'd0;
    coef_fa     = a[31:0];
    coef_fb     = b[31:0];
    coef_qround = (aux_d == 4'd0) ? 32'd0 : (32'd1 << (aux_d - 4'd1));
    coef_qmask  = (32'd1 << aux_d) - 32'd1;
    coef_sum    = 32'd0;
    coef_unit   = 32'd0;
    coef_mask   = 32'd0;
    coef_half   = 32'd0;
    coef_r0raw  = 32'd0;
    coef_r0out  = 32'd0;
    coef_t      = 32'd0;
    coef_prod   = 32'd0;
    coef_k      = 32'd0;
    coef_k93    = 32'd0;
    coef_rem    = 32'd0;
    coef_h1a    = 32'd0;
    coef_h1b    = 32'd0;
    coef_rp     = 32'd0;
    coef_r0gt   = 1'b0;
    case (op)
    OP_POWER2ROUND:
    begin
        if (mod_sel == 2'd1)
        begin
            coef_unit  = 32'd1 << aux_d;
            coef_mask  = coef_unit - 32'd1;
            coef_half  = coef_unit >> 1;
            coef_r0raw = coef_fa & coef_mask;
            if (coef_r0raw > coef_half)
            begin
                coef_res = (coef_fa + coef_unit - coef_r0raw) >> aux_d;
            end
            else
            begin
                coef_res = (coef_fa - coef_r0raw) >> aux_d;
            end
        end
        else
        begin
            coef_sum = coef_fa + coef_qround;
            coef_res = coef_sum >> aux_d;
        end
    end
    OP_DECOMPOSE:
    begin
        if ((mod_sel == 2'd1) && (aux_d == 4'd13))
        begin
            coef_unit  = 32'd1 << aux_d;
            coef_mask  = coef_unit - 32'd1;
            coef_half  = coef_unit >> 1;
            coef_r0raw = coef_fa & coef_mask;
            if (coef_r0raw > coef_half)
            begin
                coef_res = 32'd0 - (coef_unit - coef_r0raw);
            end
            else
            begin
                coef_res = coef_r0raw;
            end
        end
        else if ((mod_sel == 2'd1) && (aux_d == 4'd8))
        begin
            coef_t    = coef_fa >> 11;
            coef_prod = (coef_t << 11) + (coef_t << 9) + (coef_t << 8) +
                        (coef_t << 1) + coef_t;
            coef_k    = coef_prod >> 18;
            coef_k93  = (coef_k << 6) + (coef_k << 4) + (coef_k << 3) +
                        (coef_k << 2) + coef_k;
            coef_rem  = coef_fa - (coef_k93 << 11);
            if (coef_fa == 32'd8380416)
            begin
                coef_res = 32'hFFFF_FFFF;
            end
            else if (coef_rem > 32'd95232)
            begin
                if (coef_k == 32'd43)
                begin
                    coef_res = 32'd0 - (32'd190464 - coef_rem + 32'd1);
                end
                else
                begin
                    coef_res = 32'd0 - (32'd190464 - coef_rem);
                end
            end
            else
            begin
                coef_res = coef_rem;
            end
        end
        else
        begin
            coef_sum = coef_fa + coef_qround;
            coef_mask = coef_sum & (~coef_qmask);
            coef_res = coef_fa - coef_mask;
        end
    end
    OP_MAKEHINT:
    begin
        if (mod_sel == 2'd1)
        begin
            coef_rp   = coef_fa;
            coef_t    = coef_rp >> 11;
            coef_prod = (coef_t << 11) + (coef_t << 9) + (coef_t << 8) +
                        (coef_t << 1) + coef_t;
            coef_k    = coef_prod >> 18;
            coef_k93  = (coef_k << 6) + (coef_k << 4) + (coef_k << 3) +
                        (coef_k << 2) + coef_k;
            coef_rem  = coef_rp - (coef_k93 << 11);
            if ((coef_rp == 32'd8380416) ||
                ((coef_rem > 32'd95232) && (coef_k == 32'd43)))
            begin
                coef_h1a = 32'd0;
            end
            else if (coef_rem > 32'd95232)
            begin
                coef_h1a = coef_k + 32'd1;
            end
            else
            begin
                coef_h1a = coef_k;
            end
            coef_sum = coef_fa + coef_fb;
            if (coef_sum >= 32'd8380417)
            begin
                coef_sum = coef_sum - 32'd8380417;
            end
            coef_rp   = coef_sum;
            coef_t    = coef_rp >> 11;
            coef_prod = (coef_t << 11) + (coef_t << 9) + (coef_t << 8) +
                        (coef_t << 1) + coef_t;
            coef_k    = coef_prod >> 18;
            coef_k93  = (coef_k << 6) + (coef_k << 4) + (coef_k << 3) +
                        (coef_k << 2) + coef_k;
            coef_rem  = coef_rp - (coef_k93 << 11);
            if ((coef_rp == 32'd8380416) ||
                ((coef_rem > 32'd95232) && (coef_k == 32'd43)))
            begin
                coef_h1b = 32'd0;
            end
            else if (coef_rem > 32'd95232)
            begin
                coef_h1b = coef_k + 32'd1;
            end
            else
            begin
                coef_h1b = coef_k;
            end
            coef_res = (coef_h1a != coef_h1b) ? 32'd1 : 32'd0;
        end
        else
        begin
            coef_res = (coef_fa > coef_fb) ? 32'd1 : 32'd0;
        end
    end
    OP_USEHINT:
    begin
        if (mod_sel == 2'd1)
        begin
            coef_rp   = coef_fa;
            coef_t    = coef_rp >> 11;
            coef_prod = (coef_t << 11) + (coef_t << 9) + (coef_t << 8) +
                        (coef_t << 1) + coef_t;
            coef_k    = coef_prod >> 18;
            coef_k93  = (coef_k << 6) + (coef_k << 4) + (coef_k << 3) +
                        (coef_k << 2) + coef_k;
            coef_rem  = coef_rp - (coef_k93 << 11);
            if ((coef_rp == 32'd8380416) ||
                ((coef_rem > 32'd95232) && (coef_k == 32'd43)))
            begin
                coef_h1a = 32'd0;
                coef_r0gt = 1'b0;
            end
            else if (coef_rem > 32'd95232)
            begin
                coef_h1a = coef_k + 32'd1;
                coef_r0gt = 1'b0;
            end
            else
            begin
                coef_h1a = coef_k;
                coef_r0gt = (coef_rem != 32'd0);
            end
            if (coef_fb == 32'd0)
            begin
                coef_res = coef_h1a;
            end
            else if (coef_r0gt)
            begin
                coef_res = (coef_h1a >= 32'd43) ? 32'd0 : (coef_h1a + 32'd1);
            end
            else
            begin
                coef_res = (coef_h1a == 32'd0) ? 32'd43 : (coef_h1a - 32'd1);
            end
        end
        else
        begin
            coef_res = (coef_fa != 32'd0) ? coef_fb : 32'd0;
        end
    end
    default:
    begin
        coef_res = 32'd0;
    end
    endcase
end

// Final per-operation result selection.
always @(*)
begin
    res        = 96'd0;
    cross16    = 16'd0;
    low48_sum  = 48'd0;
    decomp_sum = 48'd0;
    corr_q     = 64'd0;
    comp_rem   = 64'd0;
    comp_qadj  = 48'd0;
    case (op)
    OP_MODMUL:
    begin
        res = {72'd0, red_out};
    end
    OP_COMPRESS:
    begin
        corr_q   = qm_prod_w;
        comp_rem = comp_x - corr_q;
        if (comp_rem >= q64)
        begin
            comp_qadj = comp_qhat[47:0] + 48'd1;
        end
        else
        begin
            comp_qadj = comp_qhat[47:0];
        end
        res = {48'd0, (comp_qadj & dmask)};
    end
    OP_DECOMPRESS:
    begin
        decomp_sum = mul32_p[47:0] + dround;
        res = {48'd0, (decomp_sum >> aux_d)};
        res[95:64] = 32'd0;
    end
    OP_LOW48:
    begin
        cross16 = mul16_p0[15:0] + mul16_p1[15:0];
        low48_sum = mul32_p[47:0] + {cross16, 32'd0};
        res = {48'd0, low48_sum};
    end
    OP_POWER2ROUND, OP_DECOMPOSE, OP_MAKEHINT, OP_USEHINT:
    begin
        res = {64'd0, coef_res};
    end
    default:
    begin
        res = {32'd0, mul32_p};
    end
    endcase
end

endmodule
