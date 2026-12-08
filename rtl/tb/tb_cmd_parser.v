`timescale 1ns/1ps
// Drives rx_data/rx_valid directly (bypassing real UART bit timing,
// exactly as this module is fed by uart_rx - that link was already
// verified separately).
//
//   TEST 1: a complete, valid packet parses every field correctly and
//           pulses cmd_valid (not cmd_error).
//   TEST 2: a complete packet with a corrupted checksum pulses cmd_error
//           (not cmd_valid), and leaves the previous valid fields intact
//           (a failed packet must not clobber the last good command).
//   TEST 3: a stray byte that isn't the sync byte, sent while idle, is
//           ignored - the next real sync byte still starts a fresh
//           packet correctly.
//   TEST 4: a lone sync byte followed by silence - the watchdog must
//           abandon it at exactly TIMEOUT_CYCLES cycles, with no
//           cmd_valid/cmd_error ever asserted for the abandoned packet.
//   TEST 5: immediately after that timeout, a fresh complete valid packet
//           parses correctly (the watchdog firing leaves no stale state).
//   TEST 6: a complete, valid packet sent with large (but
//           sub-TIMEOUT_CYCLES) gaps between every byte - confirms the
//           watchdog does NOT fire for ordinary slow-but-still-arriving
//           traffic, only for a packet that truly stops.

module tb_cmd_parser;

    localparam TIMEOUT_CYCLES_TEST = 50;

    reg clk, rst;
    reg [7:0] rx_data;
    reg       rx_valid;

    wire [7:0]  reg_opcode;
    wire [15:0] reg_weight0_re, reg_weight0_im, reg_weight1_re, reg_weight1_im;
    wire [7:0]  reg_waveform_sel;
    wire [15:0] reg_num_samples;
    wire [7:0]  reg_control;
    wire        cmd_valid, cmd_error;

    integer errors;

    cmd_parser #(.TIMEOUT_CYCLES(TIMEOUT_CYCLES_TEST)) dut (
        .clk(clk), .rst(rst),
        .rx_data(rx_data), .rx_valid(rx_valid),
        .reg_opcode(reg_opcode),
        .reg_weight0_re(reg_weight0_re), .reg_weight0_im(reg_weight0_im),
        .reg_weight1_re(reg_weight1_re), .reg_weight1_im(reg_weight1_im),
        .reg_waveform_sel(reg_waveform_sel),
        .reg_num_samples(reg_num_samples),
        .reg_control(reg_control),
        .cmd_valid(cmd_valid), .cmd_error(cmd_error)
    );

    always #5 clk = ~clk;

    task check(input cond, input [699:0] msg);
        begin
            if (cond) $display("  PASS: %0s", msg);
            else begin
                $display("  FAIL: %0s", msg);
                errors = errors + 1;
            end
        end
    endtask

    task send_byte(input [7:0] b);
        begin
            @(negedge clk);
            rx_data  = b;
            rx_valid = 1;
            @(negedge clk);
            rx_valid = 0;
        end
    endtask

    // Builds one 16-byte packet (valid unless corrupt_checksum is set),
    // with `gap` idle clock cycles between each byte (0 = back-to-back).
    task send_packet(input integer gap, input corrupt_checksum);
        reg [7:0] pkt [0:15];
        integer i;
        reg [7:0] cks;
        begin
            pkt[0]  = 8'hAA;
            pkt[1]  = 8'h01;                 // opcode
            pkt[2]  = 8'hFF; pkt[3] = 8'h7F; // weight0_re = 0x7FFF
            pkt[4]  = 8'h00; pkt[5] = 8'h00; // weight0_im = 0
            pkt[6]  = 8'h00; pkt[7] = 8'h00; // weight1_re = 0
            pkt[8]  = 8'h00; pkt[9] = 8'h00; // weight1_im = 0
            pkt[10] = 8'h00;                 // waveform_sel
            pkt[11] = 8'h04; pkt[12] = 8'h00; // num_samples = 4
            pkt[13] = 8'h01;                 // control: start
            pkt[14] = 8'h00;                 // reserved
            cks = 8'h00;
            for (i = 0; i < 15; i = i + 1) cks = cks ^ pkt[i];
            if (corrupt_checksum) cks = cks ^ 8'hFF;
            pkt[15] = cks;

            for (i = 0; i < 16; i = i + 1) begin
                send_byte(pkt[i]);
                // No gap after the LAST (checksum) byte: cmd_valid/
                // cmd_error pulse for exactly one cycle right as that
                // byte is validated, and callers check them immediately
                // after this task returns - a trailing gap here would
                // let that single-cycle pulse come and go unseen before
                // the check ever runs, which is exactly what tripped
                // TEST 6 the first time (the DUT was fine; the gap was
                // being applied after byte 16 too).
                if (i < 15) repeat (gap) @(negedge clk);
            end
        end
    endtask

    initial begin
        clk = 0; rst = 1;
        rx_data = 0; rx_valid = 0;
        errors = 0;

        repeat (5) @(negedge clk);
        rst = 0;
        repeat (5) @(negedge clk);

        // ================= TEST 1 =================
        $display("\n--- TEST 1: complete, valid packet parses every field correctly ---");
        send_packet(0, 1'b0);
        check(cmd_valid === 1'b1, "TEST 1: cmd_valid pulses");
        check(cmd_error === 1'b0, "TEST 1: cmd_error does not pulse");
        check(reg_opcode === 8'h01, "TEST 1: reg_opcode parsed correctly");
        check(reg_weight0_re === 16'h7FFF, "TEST 1: reg_weight0_re parsed correctly");
        check(reg_weight0_im === 16'h0000, "TEST 1: reg_weight0_im parsed correctly");
        check(reg_waveform_sel === 8'h00, "TEST 1: reg_waveform_sel parsed correctly");
        check(reg_num_samples === 16'd4, "TEST 1: reg_num_samples parsed correctly");
        check(reg_control === 8'h01, "TEST 1: reg_control parsed correctly");

        repeat (5) @(negedge clk);

        // ================= TEST 2 =================
        $display("\n--- TEST 2: corrupted checksum pulses cmd_error, not cmd_valid, and leaves prior fields intact ---");
        send_packet(0, 1'b1); // corrupt checksum
        check(cmd_valid === 1'b0, "TEST 2: cmd_valid does not pulse for a bad checksum");
        check(cmd_error === 1'b1, "TEST 2: cmd_error pulses for a bad checksum");
        check(reg_num_samples === 16'd4, "TEST 2: previous valid fields are untouched by the rejected packet");

        repeat (5) @(negedge clk);

        // ================= TEST 3 =================
        $display("\n--- TEST 3: a stray non-sync byte while idle is ignored; the next real sync still starts cleanly ---");
        send_byte(8'h42); // not 0xAA, and we're idle (not collecting) - should be ignored
        check(dut.collecting === 1'b0, "TEST 3: a stray non-sync byte does not start collection");
        send_packet(0, 1'b0);
        check(cmd_valid === 1'b1, "TEST 3: a valid packet right after the stray byte still parses correctly");
        check(reg_num_samples === 16'd4, "TEST 3: fields parsed correctly despite the preceding stray byte");

        repeat (5) @(negedge clk);

        // ================= TEST 4 =================
        $display("\n--- TEST 4: lone sync byte, then silence - watchdog must abandon it ---");
        send_byte(8'hAA); // sync only, nothing more
        check(dut.collecting === 1'b1, "TEST 4: collecting asserted right after the sync byte");

        begin : wait_timeout
            integer n;
            integer dropped;
            dropped = 0;
            for (n = 0; n < TIMEOUT_CYCLES_TEST + 5; n = n + 1) begin
                @(negedge clk);
                if (!dut.collecting && !dropped) begin
                    dropped = 1;
                    check(n === TIMEOUT_CYCLES_TEST - 1,
                        "TEST 4: collecting drops back to 0 at exactly TIMEOUT_CYCLES cycles after the last byte");
                end
            end
            check(dropped === 1, "TEST 4: watchdog actually fired within the expected window");
        end
        check(cmd_valid === 1'b0 && cmd_error === 1'b0,
              "TEST 4: an abandoned partial packet never asserts cmd_valid or cmd_error");

        // ================= TEST 5 =================
        $display("\n--- TEST 5: a fresh, complete, valid packet right after the timeout parses correctly ---");
        send_packet(0, 1'b0);
        check(cmd_valid === 1'b1, "TEST 5: cmd_valid pulses for the fresh valid packet");
        check(cmd_error === 1'b0, "TEST 5: cmd_error does not pulse");
        check(reg_num_samples === 16'd4, "TEST 5: reg_num_samples parsed correctly (watchdog firing left no stale state)");
        check(reg_weight0_re === 16'h7FFF, "TEST 5: reg_weight0_re parsed correctly");

        repeat (5) @(negedge clk);

        // ================= TEST 6 =================
        $display("\n--- TEST 6: valid packet with large (but sub-timeout) inter-byte gaps - watchdog must NOT fire ---");
        send_packet(TIMEOUT_CYCLES_TEST - 5, 1'b0); // close to the limit, but never reaching it
        check(cmd_valid === 1'b1, "TEST 6: cmd_valid still pulses despite slow (but non-stalled) byte arrival");
        check(cmd_error === 1'b0, "TEST 6: cmd_error does not pulse");
        check(reg_num_samples === 16'd4, "TEST 6: fields still parsed correctly");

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