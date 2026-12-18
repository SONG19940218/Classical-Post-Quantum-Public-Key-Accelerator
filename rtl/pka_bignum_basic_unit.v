//==============================================================================
// Copyright K.K.
//
// Module      : pka_bignum_basic_unit
// Description : Shared 32-bit word-level basic-operation unit for big-number
//               engines. Big operands live in SRAM banks and are processed
//               word-serially through these shared compare, shift and add/sub
//               primitives, so no wide register file or wide datapath is
//               required. No divider, modulo operator or multiplier is used.
//
//==============================================================================

module pka_bignum_basic_unit (
    input  wire [1:0]                   wcmp_state_in,
    input  wire [31:0]                  wcmp_a,
    input  wire [31:0]                  wcmp_b,
    output reg  [1:0]                   wcmp_state_out,
    input  wire [63:0]                  wsh_in,
    input  wire [4:0]                   wsh_amt,
    input  wire                         wsh_dir,
    output reg  [31:0]                  wsh_out,
    input  wire                         wadd_mode,
    input  wire [31:0]                  wadd_a,
    input  wire [31:0]                  wadd_b,
    input  wire                         wadd_cin,
    output reg  [31:0]                  wadd_res,
    output reg                          wadd_cout,
    input  wire [95:0]                  wmac_a,
    input  wire [95:0]                  wmac_b,
    input  wire [95:0]                  wmac_c,
    input  wire [95:0]                  wmac_d,
    input  wire [95:0]                  wmac_e,
    output wire [95:0]                  wmac_sum
);

    reg [63:0] wsh_tmp;
    reg [32:0] wadd_tmp;

    // Word-serial big-number compare step: words are consumed from least
    // significant to most significant; a higher differing word overrides the
    // accumulated comparison state.
    always @(*)
    begin
        wcmp_state_out = wcmp_state_in;
        if (wcmp_a > wcmp_b)
        begin
            wcmp_state_out = 2'b10;
        end
        else if (wcmp_a < wcmp_b)
        begin
            wcmp_state_out = 2'b01;
        end
    end

    // Word-level shift primitive for multi-word shift controllers. The 64-bit
    // input carries the adjacent source word; for right shift the low word is
    // returned and for left shift the high word is returned.
    always @(*)
    begin
        wsh_tmp = 64'h0;
        wsh_out = 32'h0;
        if (wsh_dir)
        begin
            wsh_tmp = wsh_in << wsh_amt;
            wsh_out = wsh_tmp[63:32];
        end
        else
        begin
            wsh_tmp = wsh_in >> wsh_amt;
            wsh_out = wsh_tmp[31:0];
        end
    end

    // Word-level add/sub primitive for multi-word add/sub controllers.
    always @(*)
    begin
        wadd_tmp  = 33'h0;
        wadd_res  = 32'h0;
        wadd_cout = 1'b0;
        if (wadd_mode)
        begin
            wadd_tmp  = {1'b0, wadd_a} - {1'b0, wadd_b} - wadd_cin;
        end
        else
        begin
            wadd_tmp  = {1'b0, wadd_a} + {1'b0, wadd_b} + wadd_cin;
        end
        wadd_res  = wadd_tmp[31:0];
        wadd_cout = wadd_tmp[32];
    end


    // Shared 96-bit multi-operand word MAC / accumulate adder. The balanced
    // tree is time-shared by the Montgomery CIOS word MAC, Hensel 96-bit
    // accumulator updates and the polynomial four-product accumulator.
    wire [95:0] wmac_s0;
    wire [95:0] wmac_s1;
    wire [95:0] wmac_s2;

    assign wmac_s0 = wmac_a + wmac_b;
    assign wmac_s1 = wmac_c + wmac_d;
    assign wmac_s2 = wmac_e + wmac_s1;
    assign wmac_sum = wmac_s0 + wmac_s2;

endmodule
