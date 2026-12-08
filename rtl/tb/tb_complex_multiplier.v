`timescale 1ns/1ps

module tb_complex_multiplier;

    reg clk, rst;
    reg signed [15:0] i_in, q_in, w_re, w_im;
    reg in_valid;
    wire signed [15:0] i_out, q_out;
    wire out_valid;

    integer errors;

    complex_multiplier dut (
        .clk(clk), .rst(rst),
        .i_in(i_in), .q_in(q_in), .w_re(w_re), .w_im(w_im),
        .in_valid(in_valid),
        .i_out(i_out), .q_out(q_out), .out_valid(out_valid)
    );

    always #5 clk = ~clk;

    task check(input cond, input [511:0] msg);
        begin
            if (cond) $display("  PASS: %0s", msg);
            else begin
                $display("  FAIL: %0s", msg);
                errors = errors + 1;
            end
        end
    endtask

    // Apply one input set for one cycle, wait 2 cycles for the pipeline,
    // then compare against expected exact values.
    task run_case(
        input signed [15:0] ti, input signed [15:0] tq,
        input signed [15:0] twre, input signed [15:0] twim,
        input signed [15:0] exp_i, input signed [15:0] exp_q,
        input [511:0] label
    );
        begin
            @(negedge clk);
            i_in = ti; q_in = tq; w_re = twre; w_im = twim;
            in_valid = 1;
            @(negedge clk);
            in_valid = 0;
            i_in = 0; q_in = 0; w_re = 0; w_im = 0;

            @(negedge clk); // stage2 settles

            check(out_valid === 1'b1, {label, ": out_valid pulsed at expected cycle"});
            check(i_out === exp_i, {label, ": i_out matches expected exact value"});
            check(q_out === exp_q, {label, ": q_out matches expected exact value"});

            @(negedge clk);
            check(out_valid === 1'b0, {label, ": out_valid deasserts after one cycle"});
        end
    endtask

    initial begin
//        $dumpfile("cmult.vcd");
//        $dumpvars(0, tb_complex_multiplier);

        clk = 0; rst = 1; in_valid = 0;
        i_in = 0; q_in = 0; w_re = 0; w_im = 0;
        errors = 0;
        repeat (5) @(negedge clk);
        rst = 0;
        repeat (5) @(negedge clk);

        // --- TEST A: (0.5+0j) * (0.5+0j) = 0.25+0j ---
        // i=16384(0.5), q=0, wre=16384(0.5), wim=0
        // real = 0.5*0.5 - 0*0 = 0.25 -> 8192 ; imag = 0.5*0+0*0.5=0
        $display("\n--- TEST A: (0.5+0j)*(0.5+0j) = 0.25+0j ---");
        run_case(16384, 0, 16384, 0, 8192, 0, "TEST A");

        // --- TEST B: (0+0.5j) * (0+0.5j) = -0.25+0j ---
        // i=0,q=16384(0.5), wre=0, wim=16384(0.5)
        // real = 0*0 - 0.5*0.5 = -0.25 -> -8192 ; imag = 0*0.5+0.5*0=0
        $display("\n--- TEST B: (0+0.5j)*(0+0.5j) = -0.25+0j ---");
        run_case(0, 16384, 0, 16384, -8192, 0, "TEST B");

        // --- TEST C: (0.5+0j) * (-0.5+0j) = -0.25+0j ---
        $display("\n--- TEST C: (0.5+0j)*(-0.5+0j) = -0.25+0j ---");
        run_case(16384, 0, -16384, 0, -8192, 0, "TEST C");

        // --- TEST D: saturation edge case: (-1.0+0j) * (-1.0+0j) ---
        // i=-32768(-1.0), q=0, wre=-32768(-1.0), wim=0
        // real = (-1.0)*(-1.0) = 1.0, NOT representable in Q1.15 -> saturates to 32767
        $display("\n--- TEST D: (-1.0+0j)*(-1.0+0j) saturates to 32767 ---");
        run_case(-32768, 0, -32768, 0, 32767, 0, "TEST D");

        // --- TEST E: a case exercising all four partial products nonzero ---
        // (0.5+0.5j) * (0.5-0.5j): i=16384,q=16384, wre=16384, wim=-16384
        // real = 0.5*0.5 - 0.5*(-0.5) = 0.25+0.25 = 0.5 -> 16384
        // imag = 0.5*(-0.5) + 0.5*0.5 = -0.25+0.25 = 0 -> 0
        $display("\n--- TEST E: (0.5+0.5j)*(0.5-0.5j) = 0.5+0j ---");
        run_case(16384, 16384, 16384, -16384, 16384, 0, "TEST E");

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
