// Free-running digital IF carrier oscillator

module nco_carrier #(
    parameter PHASE_WIDTH    = 32,
    parameter LUT_ADDR_WIDTH = 10,
    parameter LUT_SIZE       = 1024,
    parameter [31:0] CARRIER_PHASE_INC = 32'd134217728 // 2^32/32 -> fs/32
)(
    input                    clk,
    input                    rst,
    output reg signed [15:0] cos_out,
    output reg signed [15:0] sin_out,
    output reg               valid,
    output [PHASE_WIDTH-1:0] phase_acc_out  // raw free-running phase, for cross-run phase-coherence calibration
);

    reg [PHASE_WIDTH-1:0] phase_acc;
    assign phase_acc_out = phase_acc;

    reg [15:0] sine_lut [0:LUT_SIZE-1];
    initial $readmemh("sine_lut.mem", sine_lut);

    wire [LUT_ADDR_WIDTH-1:0] sin_addr = phase_acc[PHASE_WIDTH-1 -: LUT_ADDR_WIDTH];
    wire [LUT_ADDR_WIDTH:0]   cos_addr_ext = sin_addr + (LUT_SIZE/4);
    wire [LUT_ADDR_WIDTH-1:0] cos_addr = cos_addr_ext[LUT_ADDR_WIDTH-1:0];

    always @(posedge clk) begin
        if (rst) begin
            phase_acc <= 0;
            cos_out   <= 0;
            sin_out   <= 0;
            valid     <= 0;
        end else begin
            cos_out   <= $signed(sine_lut[cos_addr]);
            sin_out   <= $signed(sine_lut[sin_addr]);
            valid     <= 1'b1;
            phase_acc <= phase_acc + CARRIER_PHASE_INC;
        end
    end
endmodule