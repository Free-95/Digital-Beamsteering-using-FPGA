`timescale 1ns/1ps

module tb_nco_waveform_gen;

    reg clk, rst, start, waveform_sel;
    reg [15:0] num_samples;
    wire signed [15:0] i_out, q_out;
    wire sample_valid, done;

    integer errors;
    integer k;

    nco_waveform_gen dut (
        .clk(clk), .rst(rst),
        .start(start), .waveform_sel(waveform_sel),
        .num_samples(num_samples),
        .i_out(i_out), .q_out(q_out),
        .sample_valid(sample_valid), .done(done)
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

    // Storage for captured samples (tone test)
    reg signed [15:0] cap_i [0:255];
    reg signed [15:0] cap_q [0:255];
    integer cap_cnt;
    integer done_cnt;

    // Storage for chirp phase_inc progression check
    integer chirp_idx;
    reg [31:0] expected_phase_inc;

    initial begin
//        $dumpfile("nco.vcd");
//        $dumpvars(0, tb_nco_waveform_gen);

        clk = 0; rst = 1; start = 0; waveform_sel = 0; num_samples = 0;
        errors = 0;
        repeat (5) @(negedge clk);
        rst = 0;
        repeat (5) @(negedge clk);

        // =====================================================
        // TEST 1: Tone mode, 128 samples (= 2 full periods at fs/64)
        // Expect exact bit-for-bit repetition every 64 samples.
        // =====================================================
        $display("\n--- TEST 1: Tone mode, exact periodicity over 64 samples ---");
        waveform_sel = 0;
        num_samples  = 128;
        cap_cnt = 0;
        done_cnt = 0;

        @(negedge clk);
        start = 1;
        @(negedge clk);
        start = 0;

        while (done_cnt == 0) begin
            @(negedge clk);
            if (sample_valid) begin
                cap_i[cap_cnt] = i_out;
                cap_q[cap_cnt] = q_out;
                cap_cnt = cap_cnt + 1;
            end
            if (done) done_cnt = 1;
        end

        check(cap_cnt == 128, "captured exactly 128 samples before done");

        begin : periodicity_check
            integer all_match;
            all_match = 1;
            for (k = 0; k < 64; k = k + 1) begin
                if (cap_i[k] !== cap_i[k+64] || cap_q[k] !== cap_q[k+64])
                    all_match = 0;
            end
            check(all_match == 1, "samples repeat exactly every 64 samples (fs/64 tone)");
        end

        begin : variation_check
            integer all_same;
            all_same = 1;
            for (k = 1; k < 64; k = k + 1) begin
                if (cap_i[k] !== cap_i[0] || cap_q[k] !== cap_q[0])
                    all_same = 0;
            end
            check(all_same == 0, "samples are not all identical (NCO actually running)");
        end

        repeat (10) @(negedge clk);

        // =====================================================
        // TEST 2: Done/sample_valid count integrity, smaller run
        // =====================================================
        $display("\n--- TEST 2: Sample count / done timing, 10 samples ---");
        waveform_sel = 0;
        num_samples  = 10;
        cap_cnt = 0;
        done_cnt = 0;

        @(negedge clk);
        start = 1;
        @(negedge clk);
        start = 0;

        while (done_cnt == 0) begin
            @(negedge clk);
            if (sample_valid) cap_cnt = cap_cnt + 1;
            if (done) done_cnt = 1;
        end

        check(cap_cnt == 10, "exactly 10 sample_valid pulses for num_samples=10");

        // confirm no stray sample_valid/done after completion
        begin : no_stray
            integer stray;
            stray = 0;
            repeat (20) begin
                @(negedge clk);
                if (sample_valid || done) stray = 1;
            end
            check(stray == 0, "no stray sample_valid/done pulses after run completes");
        end

        repeat (10) @(negedge clk);

        // =====================================================
        // TEST 3: Chirp mode - phase_inc progresses exactly as expected
        // dut.phase_inc observed at sample i's sample_valid equals
        // CHIRP_PHASE_INC_START + (i+1)*CHIRP_PHASE_STEP, because the
        // increment-of-phase_inc happens in the same cycle that produces
        // sample i's output (one step "ahead" of the value actually used
        // to advance phase_acc for that sample).
        // =====================================================
        $display("\n--- TEST 3: Chirp phase_inc progression ---");
        waveform_sel = 1;
        num_samples  = 20;
        chirp_idx = 0;
        done_cnt = 0;

        @(negedge clk);
        start = 1;
        @(negedge clk);
        start = 0;

        while (done_cnt == 0) begin
            @(negedge clk);
            if (sample_valid) begin
                expected_phase_inc = dut.CHIRP_PHASE_INC_START
                                    + (chirp_idx + 1) * dut.CHIRP_PHASE_STEP;
                check(dut.phase_inc === expected_phase_inc,
                      "chirp phase_inc matches expected linear progression at this sample");
                chirp_idx = chirp_idx + 1;
            end
            if (done) done_cnt = 1;
        end

        check(chirp_idx == 20, "chirp run produced exactly 20 samples");

        repeat (10) @(negedge clk);

        $display("\n=========================================");
        if (errors == 0) $display("ALL TESTS PASSED");
        else $display("%0d TEST(S) FAILED", errors);
        $display("=========================================\n");

        $finish;
    end

    initial begin
        #2_000_000;
        $display("GLOBAL TIMEOUT - simulation did not finish in time");
        $finish;
    end

endmodule
