//==============================================================================
// Copyright K.K.
//
// Module      : pka_sram_1r1w
// Description : Single-clock simple dual-port SRAM wrapper (one read port and
//               one write port). Used as the process-data store for engines
//               that keep operands and intermediates in RAM instead of
//               register arrays. The array has no reset so synthesis can map
//               it directly to a compiled 1R1W SRAM macro.
//
//==============================================================================

module pka_sram_1r1w #(
    parameter DATA_W = 32,
    parameter DEPTH  = 258,
    parameter ADDR_W = 9
) (
    input  wire                  clk,
    input  wire                  we,
    input  wire [ADDR_W-1:0]     waddr,
    input  wire [DATA_W-1:0]     wdata,
    input  wire                  re,
    input  wire [ADDR_W-1:0]     raddr,
    output reg  [DATA_W-1:0]     rdata
);

reg [DATA_W-1:0] mem [0:DEPTH-1];

always @(posedge clk)
begin
    if (we)
    begin
        mem[waddr] <= wdata;
    end
    if (re)
    begin
        rdata <= mem[raddr];
    end
end

endmodule
