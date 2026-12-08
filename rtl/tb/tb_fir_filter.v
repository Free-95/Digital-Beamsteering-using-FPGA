`timescale 1ns/1ps
// Uses fir_filter instantiated with NUM_TAPS=4 and test_fir_coeffs.mem
// = [8192, 16384, -8192, 4096] (Q1.15). Impulse amplitude = 16384 (0.5
// exactly), so expected outputs are exact: [4096, 8192, -4096, 2048].

module tb_fir_filter;

    localparam NUM_TAPS = 4;

    reg clk, rst;
    reg signed [15:0] sample_in;
    reg in_valid;
    wire signed [15:0] sample_out;
    wire out_valid;

    integer errors;
    integer k;

    fir_filter #(.NUM_TAPS(NUM_TAPS), .COEFF_FILE("test_fir_coeffs.mem")) dut (
        .clk(clk), .rst(rst),
        .sample_in(sample_in), .in_valid(in_valid),
        .sample_out(sample_out), .out_valid(out_valid)
    );

    always #5 clk = ~clk;

    task check(input cond, input [599:0] msg);
        begin
            if (cond) $display("  PASS: %0s", msg);
            else begin
                $display("  FAIL: %0s", msg);
                errors = errors + 1;
            end
        end
    endtask

    reg signed [15:0] expected [0:3];
    reg signed [15:0] captured [0:63];
    integer cap_cnt;
    integer first_nonzero_idx;

    initial begin
        expected[0] = 16'sd4096;   // 8192 * 0.5
        expected[1] = 16'sd8192;   // 16384 * 0.5
        expected[2] = -16'sd4096;  // -8192 * 0.5
        expected[3] = 16'sd2048;   // 4096 * 0.5

        clk = 0; rst = 1; in_valid = 0; sample_in = 0;
        errors = 0;
        repeat (5) @(negedge clk);
        rst = 0;
        repeat (5) @(negedge clk);

        $display("\n--- TEST: FIR impulse response (4 taps) ---");

        cap_cnt = 0;
        first_nonzero_idx = -1;

        // Drive in_valid continuously: impulse on sample 0, zeros after,
        // for enough cycles to see the full response decay to zero.
        @(negedge clk);
        in_valid  = 1;
        sample_in = 16'sd16384; // impulse, 0.5 exactly

        repeat (40) begin
            @(negedge clk);
            if (out_valid) begin
                captured[cap_cnt] = sample_out;
                if (first_nonzero_idx == -1 && sample_out !== 16'sd0)
                    first_nonzero_idx = cap_cnt;
                cap_cnt = cap_cnt + 1;
            end
            sample_in = 0; // impulse only on the very first cycle
        end
        in_valid = 0;

        // Drain the pipeline: a couple more in_valid cycles' worth of
        // out_valid pulses still arrive after in_valid itself drops low,
        // because of the fixed 2-cycle latency through the FIR's two
        // pipeline stages. Keep capturing (with in_valid now low, so no
        // new samples enter the delay line) until that catches up, or a
        // safety bound trips.
        begin : drain
            integer drain_cycles;
            drain_cycles = 0;
            while (cap_cnt < 40 && drain_cycles < 10) begin
                @(negedge clk);
                if (out_valid) begin
                    captured[cap_cnt] = sample_out;
                    if (first_nonzero_idx == -1 && sample_out !== 16'sd0)
                        first_nonzero_idx = cap_cnt;
                    cap_cnt = cap_cnt + 1;
                end
                drain_cycles = drain_cycles + 1;
            end
        end

        check(first_nonzero_idx != -1, "found a nonzero output (impulse response started)");

        if (first_nonzero_idx != -1) begin
            for (k = 0; k < NUM_TAPS; k = k + 1) begin
                check(captured[first_nonzero_idx + k] === expected[k],
                      {"output at response index matches expected coefficient-scaled value"});
            end

            // after NUM_TAPS samples, response must return to exact zero
            // and stay there (delay line fully flushed of the impulse)
            begin : tail_check
                integer all_zero;
                all_zero = 1;
                for (k = NUM_TAPS; k < 10; k = k + 1) begin
                    if (captured[first_nonzero_idx + k] !== 16'sd0)
                        all_zero = 0;
                end
                check(all_zero == 1, "response returns to exact zero after NUM_TAPS samples");
            end
        end

        check(cap_cnt == 40, "out_valid pulsed exactly once per in_valid cycle (continuous operation)");

        $display("\n=========================================");
        if (errors == 0) $display("ALL TESTS PASSED");
        else $display("%0d TEST(S) FAILED", errors);
        $display("=========================================\n");

        $finish;
    end

    initial begin
        #100000;
        $display("GLOBAL TIMEOUT - simulation did not finish in time");
        $finish;
    end

endmodule