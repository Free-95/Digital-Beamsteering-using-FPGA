// Writes incoming samples into BRAM, one per data_valid pulse, starting
// when start_capture pulses, until num_samples samples have been written,
// then asserts capture_done. A separate combinational read port lets
// the data-response sender read samples back out by address after capture completes.

module capture_buffer #(
    parameter DEPTH      = 4096,
    parameter ADDR_WIDTH = 12   // must satisfy 2^ADDR_WIDTH >= DEPTH
)(
    input clk,
    input rst,

    input               start_capture, // begin a new capture
    input        [15:0] num_samples,   // samples to capture this run
    input signed [15:0] data_in,
    input               data_valid,

    output reg capturing,
    output reg capture_done,  // pulses once, run complete

    input [ADDR_WIDTH-1:0]   rd_addr,
    output reg signed [15:0] rd_data   // registered, 1-cycle read latency
);

    reg signed [15:0] mem [0:DEPTH-1];
    reg [ADDR_WIDTH-1:0] wr_addr;
    reg [15:0] num_samples_latched; // snapshot of num_samples at start_capture,
                                     // so a later change to the input doesn't
                                     // corrupt an in-progress capture's length

    always @(posedge clk) begin
        if (rst) begin
            wr_addr             <= 0;
            capturing           <= 0;
            capture_done        <= 0;
            num_samples_latched <= 0;
        end else begin
            capture_done <= 0;

            if (start_capture && !capturing) begin
                wr_addr              <= 0;
                capturing            <= 1;
                num_samples_latched <= num_samples; // latch once, at acceptance
            end else if (capturing && data_valid) begin
                mem[wr_addr] <= data_in;
                if (wr_addr == num_samples_latched - 1) begin
                    capturing    <= 0;
                    capture_done <= 1;
                end else begin
                    wr_addr <= wr_addr + 1;
                end
            end
        end
    end

    // Registered read port: 1-cycle latency
    always @(posedge clk) begin
        if (rst)
            rd_data <= 0;
        else
            rd_data <= mem[rd_addr];
    end

endmodule
