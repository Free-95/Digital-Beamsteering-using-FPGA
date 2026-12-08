`timescale 1ns/1ps

module tb_capture_buffer;

    localparam DEPTH      = 4096;
    localparam ADDR_WIDTH = 12;

    reg clk, rst;
    reg start_capture;
    reg [15:0] num_samples;
    reg signed [15:0] data_in;
    reg data_valid;
    wire capturing, capture_done;
    reg [ADDR_WIDTH-1:0] rd_addr;
    wire signed [15:0] rd_data;

    integer errors;
    integer k;

    capture_buffer #(.DEPTH(DEPTH), .ADDR_WIDTH(ADDR_WIDTH)) dut (
        .clk(clk), .rst(rst),
        .start_capture(start_capture), .num_samples(num_samples),
        .data_in(data_in), .data_valid(data_valid),
        .capturing(capturing), .capture_done(capture_done),
        .rd_addr(rd_addr), .rd_data(rd_data)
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

    // Run one full capture of N samples with a known pattern
    // (sample k = k*4 - 500, just an easy-to-generate, easy-to-verify
    // sequence with both positive and negative values), check capture_done
    // timing, then read back and verify every sample exactly.
    task run_capture_test(input [15:0] n, input [511:0] label);
        integer done_seen;
        integer samples_written;
        begin
            @(negedge clk);
            start_capture = 1;
            num_samples   = n;
            @(negedge clk);
            start_capture = 0;

            check(capturing === 1'b1, {label, ": capturing asserted after start_capture"});

            done_seen = 0;
            samples_written = 0;

            data_valid = 1;
            while (!done_seen) begin
                data_in = (samples_written * 4) - 500;
                @(negedge clk);
                if (capture_done) done_seen = 1;
                samples_written = samples_written + 1;
            end
            data_valid = 0;

            check(samples_written === n, {label, ": capture_done fired after exactly N data_valid cycles"});
            check(capturing === 1'b0, {label, ": capturing deasserts after capture_done"});

            // Read back every sample and verify exact match. rd_data is
            // now registered (1-cycle read latency): set rd_addr, wait one
            // clock edge for it to settle, then check.
            begin : readback_check
                integer all_match;
                all_match = 1;
                for (k = 0; k < n; k = k + 1) begin
                    rd_addr = k[ADDR_WIDTH-1:0];
                    @(negedge clk); // wait for registered read to update
                    if (rd_data !== (k*4 - 500))
                        all_match = 0;
                end
                check(all_match === 1, {label, ": all captured samples read back exactly"});
            end
        end
    endtask

    initial begin
        clk = 0; rst = 1;
        start_capture = 0; num_samples = 0; data_in = 0; data_valid = 0; rd_addr = 0;
        errors = 0;
        repeat (5) @(negedge clk);
        rst = 0;
        repeat (5) @(negedge clk);

        $display("\n--- TEST 1: Capture 10 samples ---");
        run_capture_test(16'd10, "TEST 1");

        repeat (5) @(negedge clk);

        $display("\n--- TEST 2: start_capture ignored while already capturing ---");
        // Start a capture, then try to re-trigger start_capture mid-run;
        // it should be ignored (capturing stays on its original count).
        @(negedge clk);
        start_capture = 1;
        num_samples   = 16'd20;
        @(negedge clk);
        start_capture = 0;
        data_valid = 1;
        data_in = 16'sd111;
        @(negedge clk); // one sample written (index 0)

        // attempt a spurious re-trigger mid-capture - this is ALSO a
        // capturing&&data_valid cycle, so a second write still happens
        // here too (a duplicate of index 0's value, since data_in hasn't
        // been updated yet); only the restart itself is ignored, not this
        // cycle's write. So 2 real samples are written before drain2, not 1.
        start_capture = 1;
        num_samples   = 16'd5; // if this were honored, it would corrupt the run
        @(negedge clk); // second sample written (index 1, duplicate value)
        start_capture = 0;

        check(capturing === 1'b1, "TEST 2: still capturing (spurious start_capture had no effect)");

        // drain the rest of this 20-sample run
        begin : drain2
            integer done2, cnt2;
            done2 = 0; cnt2 = 2; // 2 samples already written above (index 0 and the duplicate index 1)
            while (!done2) begin
                data_in = 16'sd111 + cnt2;
                @(negedge clk);
                if (capture_done) done2 = 1;
                cnt2 = cnt2 + 1;
            end
            check(cnt2 === 20, "TEST 2: original 20-sample count honored despite spurious retrigger");
        end
        data_valid = 0;

        repeat (5) @(negedge clk);

        $display("\n--- TEST 3: Second independent capture run works correctly (no stale state) ---");
        run_capture_test(16'd6, "TEST 3");

        $display("\n=========================================");
        if (errors == 0) $display("ALL TESTS PASSED");
        else $display("%0d TEST(S) FAILED", errors);
        $display("=========================================\n");

        $finish;
    end

    initial begin
        #200000;
        $display("GLOBAL TIMEOUT - simulation did not finish in time");
        $finish;
    end

endmodule
