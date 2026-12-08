`timescale 1ns/1ps

module tb_duc_mixer;

    reg clk, rst;
    reg signed [15:0] i_in, q_in, cos_in, sin_in;
    reg in_valid;
    wire signed [15:0] real_out;
    wire out_valid;

    integer errors;

    duc_mixer dut (
        .clk(clk), .rst(rst),
        .i_in(i_in), .q_in(q_in), .cos_in(cos_in), .sin_in(sin_in),
        .in_valid(in_valid),
        .real_out(real_out), .out_valid(out_valid)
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

    task run_case(
        input signed [15:0] ti, input signed [15:0] tq,
        input signed [15:0] tcos, input signed [15:0] tsin,
        input signed [15:0] exp_real,
        input [511:0] label
    );
        begin
            @(negedge clk);
            i_in = ti; q_in = tq; cos_in = tcos; sin_in = tsin;
            in_valid = 1;
            @(negedge clk);
            in_valid = 0;
            i_in = 0; q_in = 0; cos_in = 0; sin_in = 0;

            @(negedge clk); // stage2 settles

            check(out_valid === 1'b1, {label, ": out_valid pulsed at expected cycle"});
            check(real_out === exp_real, {label, ": real_out matches expected exact value"});

            @(negedge clk);
            check(out_valid === 1'b0, {label, ": out_valid deasserts after one cycle"});
        end
    endtask

    initial begin
        clk = 0; rst = 1; in_valid = 0;
        i_in = 0; q_in = 0; cos_in = 0; sin_in = 0;
        errors = 0;
        repeat (5) @(negedge clk);
        rst = 0;
        repeat (5) @(negedge clk);

        // TEST A: I=0.5, Q=0, cos=0.5, sin=0 -> real = 0.5*0.5 - 0*0 = 0.25 -> 8192
        $display("\n--- TEST A: I=0.5,Q=0 * cos=0.5,sin=0 -> 0.25 ---");
        run_case(16384, 0, 16384, 0, 8192, "TEST A");

        // TEST B: I=0, Q=0.5, cos=0, sin=0.5 -> real = 0*0 - 0.5*0.5 = -0.25 -> -8192
        $display("\n--- TEST B: I=0,Q=0.5 * cos=0,sin=0.5 -> -0.25 ---");
        run_case(0, 16384, 0, 16384, -8192, "TEST B");

        // TEST C: I=0.5, Q=0.5, cos=0.5, sin=-0.5 -> real = 0.25 - (-0.25) = 0.5 -> 16384
        $display("\n--- TEST C: I=0.5,Q=0.5 * cos=0.5,sin=-0.5 -> 0.5 ---");
        run_case(16384, 16384, 16384, -16384, 16384, "TEST C");

        // TEST D: saturation: I=-1.0, Q=0, cos=-1.0, sin=0 -> real=1.0 -> saturates to 32767
        $display("\n--- TEST D: saturation edge case ---");
        run_case(-32768, 0, -32768, 0, 32767, "TEST D");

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
