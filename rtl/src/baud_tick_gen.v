// Generates a single-cycle tick at the baud rate for RX oversampling (16x) and TX bit timing
module baud_tick_gen #(
    parameter CLK_FREQ  = 100_000_000,
    parameter BAUD_RATE = 115200,
    parameter OVERSAMPLE = 16
)(
    input     clk,
    input      rst,
    output reg tick  // pulses at BAUD_RATE * OVERSAMPLE
);
    localparam integer DIVISOR = CLK_FREQ / (BAUD_RATE * OVERSAMPLE);
    reg [$clog2(DIVISOR)-1:0] count;

    always @(posedge clk) begin
        if (rst) begin
            count <= 0;
            tick  <= 0;
        end else if (count == DIVISOR - 1) begin
            count <= 0;
            tick  <= 1;
        end else begin
            count <= count + 1;
            tick  <= 0;
        end
    end
endmodule
