// Reset bridge: asserts asynchronously, releases synchronously

module reset_sync (
    input      clk,
    input      async_rst_n, // raw CPU_RESETN, active-low, asynchronous
    output reg rst          // synchronous, active-high
);
    reg rst_meta;

    always @(posedge clk or negedge async_rst_n) begin
        if (!async_rst_n) begin
            rst_meta <= 1'b1;
            rst      <= 1'b1;
        end else begin
            rst_meta <= 1'b0;
            rst      <= rst_meta;
        end
    end
endmodule
