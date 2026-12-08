`timescale 1ns/1ps

module tb_tx_system_top;

    // ---- Clock / reset ----
    reg clk, resetn;
    wire CLK100MHZ = clk;
    always #5 clk = ~clk; // 100MHz

    // ---- UART lines ----
    reg  txd_in;            // drives DUT's UART_TXD_IN (host -> FPGA)
    wire rxd_out;            // DUT's UART_RXD_OUT (FPGA -> host)

    integer errors;

    tx_system_top dut (
        .CLK100MHZ(CLK100MHZ), .CPU_RESETN(resetn),
        .UART_TXD_IN(txd_in), .UART_RXD_OUT(rxd_out)
    );

    // ---- Golden reference DSP chain. Parameters are latched from the
    //      DUT's OWN parsed command registers at the exact same moment
    //      (dut.start_fire) the DUT itself latches them - this is the
    //      testbench-side mirror of tx_system_top's lat_* latch, so the
    //      reference always uses exactly what the DUT used for that run,
    //      however many commands have queued up by the time it fires. ----
    reg  [7:0]  tb_lat_waveform_sel;
    reg  [15:0] tb_lat_num_samples;
    reg signed [15:0] tb_lat_w0_re, tb_lat_w0_im, tb_lat_w1_re, tb_lat_w1_im;

    always @(posedge clk) begin
        if (~resetn) begin
            tb_lat_waveform_sel <= 0;
            tb_lat_num_samples  <= 0;
            tb_lat_w0_re <= 0; tb_lat_w0_im <= 0;
            tb_lat_w1_re <= 0; tb_lat_w1_im <= 0;
        end else if (dut.start_fire) begin
            tb_lat_waveform_sel <= dut.reg_waveform_sel;
            tb_lat_num_samples  <= dut.reg_num_samples;
            tb_lat_w0_re <= dut.reg_weight0_re; tb_lat_w0_im <= dut.reg_weight0_im;
            tb_lat_w1_re <= dut.reg_weight1_re; tb_lat_w1_im <= dut.reg_weight1_im;
        end
    end

    wire        ref_start = dut.start_fire;
    wire signed [15:0] ref_real_out0, ref_real_out1;
    wire               ref_real_out0_valid, ref_real_out1_valid;
    wire               ref_nco_done;
    wire        [31:0] ref_carrier_phase_acc;

    element_tx_chain u_ref (
        // IMPORTANT: this must be dut.rst (the DUT's own, now-synchronized
        // reset output), NOT the testbench's raw ~resetn. nco_carrier is
        // free-running - its phase starts evolving the instant it leaves
        // reset, with no start trigger - so if the reference's reset
        // released even 1 cycle earlier or later than the DUT's own
        // internal reset, the two carrier NCOs would drift out of phase
        // alignment relative to each other, and every DUC-mixed sample
        // would mismatch even though each side's own output is perfectly
        // self-consistent (this is exactly what started happening once
        // reset_sync.v was added: dut.rst became delayed by 2 cycles
        // relative to ~resetn, and this line hadn't been updated to match).
        .clk(CLK100MHZ), .rst(dut.rst),
        .start(ref_start),
        .waveform_sel(tb_lat_waveform_sel[0]),
        .num_samples(tb_lat_num_samples),
        .weight0_re(tb_lat_w0_re), .weight0_im(tb_lat_w0_im),
        .weight1_re(tb_lat_w1_re), .weight1_im(tb_lat_w1_im),
        .real_out0(ref_real_out0), .real_out0_valid(ref_real_out0_valid),
        .real_out1(ref_real_out1), .real_out1_valid(ref_real_out1_valid),
        .nco_done(ref_nco_done),
        .carrier_phase_acc(ref_carrier_phase_acc)
    );

    // Capture the reference stream as it comes out, continuously - tests
    // that need to check one transaction's worth take exactly as many
    // entries off the front of these arrays as that transaction's
    // num_samples, then reset the counters before the next transaction's
    // run actually starts (safe to reset any time strictly between two
    // start_fire pulses, which "after this transaction's bytes are fully
    // received and checked, before sending the next command" always is).
    reg signed [15:0] ref_samples0 [0:255];
    reg signed [15:0] ref_samples1 [0:255];
    integer ref_cnt0, ref_cnt1;

    always @(posedge clk) begin
        if (~resetn) begin
            ref_cnt0 <= 0;
            ref_cnt1 <= 0;
        end else begin
            if (ref_real_out0_valid) begin
                ref_samples0[ref_cnt0] <= ref_real_out0;
                ref_cnt0 <= ref_cnt0 + 1;
            end
            if (ref_real_out1_valid) begin
                ref_samples1[ref_cnt1] <= ref_real_out1;
                ref_cnt1 <= ref_cnt1 + 1;
            end
        end
    end

    // One entry per start_fire (not per sample), captured from the golden
    // reference's OWN carrier (ref_carrier_phase_acc) - an independent
    // check of the new phase-readback field, not just a loopback of what
    // the DUT itself latched. Same "ever-growing queue, read by a
    // subtract-based index" pattern as ref_samples0/1 above: start_fire
    // for a later command cannot occur until the current transaction's
    // data_send_done (see tx_system_top.v's lat_* comment), so a run's
    // entry is always written and safely read before any later run's
    // start_fire could overwrite the index being read.
    reg [31:0] ref_phase_stream [0:31];
    integer ref_phase_cnt;

    always @(posedge clk) begin
        if (~resetn) begin
            ref_phase_cnt <= 0;
        end else if (dut.start_fire) begin
            ref_phase_stream[ref_phase_cnt] <= ref_carrier_phase_acc;
            ref_phase_cnt <= ref_phase_cnt + 1;
        end
    end

    // ---- Sticky "has start_fire pulsed since last cleared" monitor ----
    // Deliberately NOT implemented with a fork/poll-loop run concurrently
    // with expect_ack: expect_ack calls receive_byte, which itself uses a
    // fork/join_any + disable fork internally for its own per-byte
    // timeout. Nesting another fork around that (an outer fork with one
    // branch polling for start_fire, the other branch running
    // expect_ack->receive_byte->its own inner fork) risks a known
    // simulator pitfall: "disable fork" is not always scoped strictly to
    // descendants of the process that calls it, and can tear down a
    // sibling branch of an outer fork too. A plain always-on monitor
    // needs no forking at all and is immune to that class of bug.
    reg clear_start_fire_seen;
    reg start_fire_seen;
    always @(posedge clk) begin
        if (~resetn || clear_start_fire_seen) start_fire_seen <= 1'b0;
        else if (dut.start_fire) start_fire_seen <= 1'b1;
    end

    // Same idea for "did both capture_buffers finish their run cleanly" -
    // for a long run (e.g. num_samples=4096, ~41us of capture time) the
    // ACK alone takes ~259us to transmit, so by the time expect_ack
    // returns the capture has long since finished and gone back to idle;
    // checking "capturing === 1" at that point is simply checking too
    // late. Checking that capture_done pulsed at some point since the
    // last clear is both race-free and a stronger confirmation (proves
    // the run actually completed, not just that it was mid-flight at one
    // arbitrary instant).
    reg clear_capture_done_seen;
    reg capture_done0_seen, capture_done1_seen;
    always @(posedge clk) begin
        if (~resetn || clear_capture_done_seen) begin
            capture_done0_seen <= 1'b0;
            capture_done1_seen <= 1'b0;
        end else begin
            if (dut.capture_done0) capture_done0_seen <= 1'b1;
            if (dut.capture_done1) capture_done1_seen <= 1'b1;
        end
    end

    task check(input cond, input [1023:0] msg);
        begin
            if (cond) $display("  PASS: %0s", msg);
            else begin
                $display("  FAIL: %0s", msg);
                errors = errors + 1;
            end
        end
    endtask

    // ---- Real bit-level UART TX (testbench acting as the host) ----
    // 115200 baud, 8N1. IMPORTANT: this must match the ACTUAL hardware bit
    // period, not the idealized 1e9/115200 ns. baud_tick_gen computes
    // DIVISOR = CLK_FREQ/(BAUD_RATE*OVERSAMPLE) using INTEGER division,
    // which truncates (100_000_000/(115200*16) = 54.25... -> 54), so the
    // real oversample tick period is 54 clock cycles, and the real bit
    // period is 16 of those ticks - noticeably different from the
    // idealized value (8640ns vs ~8680.56ns), enough to misalign bit
    // sampling within a single byte if left unmatched.
    localparam integer CLK_FREQ_HZ  = 100_000_000;
    localparam integer BAUD_RATE_HZ = 115200;
    localparam integer OVERSAMPLE_N = 16;
    localparam integer BAUD_DIVISOR = CLK_FREQ_HZ / (BAUD_RATE_HZ * OVERSAMPLE_N);
    real BIT_PERIOD;
    initial BIT_PERIOD = OVERSAMPLE_N * BAUD_DIVISOR * (1.0e9 / CLK_FREQ_HZ);

    task send_byte(input [7:0] data);
        integer b;
        begin
            txd_in = 1'b0;           // start bit
            #(BIT_PERIOD);
            for (b = 0; b < 8; b = b + 1) begin
                txd_in = data[b];     // LSB first
                #(BIT_PERIOD);
            end
            txd_in = 1'b1;           // stop bit
            #(BIT_PERIOD);
        end
    endtask

    // ---- Real bit-level UART RX (testbench decoding the FPGA's response) ----
    task receive_byte(output [7:0] data, output timed_out);
        integer b;
        reg got_start;
        begin
            got_start = 0;
            timed_out = 0;
    
            begin : wait_for_start
                fork
                    begin
                        wait (rxd_out === 1'b0);
                        got_start = 1;
                        disable wait_for_start;
                    end
                    begin
                        #(200 * BIT_PERIOD);
                        disable wait_for_start;
                    end
                join
            end
    
            if (!got_start) begin
                timed_out = 1;
                data = 8'hXX;
            end else begin
                #(BIT_PERIOD * 1.5); // middle of bit 0
                for (b = 0; b < 8; b = b + 1) begin
                    data[b] = rxd_out;
                    #(BIT_PERIOD);
                end
                // now centered on the stop bit; don't bother checking it,
                // the sender side (uart_tx) was already verified standalone
            end
        end
    endtask

    // Returns 1 if no start bit appears within the timeout window (used to
    // confirm an *absence* of further transmission, e.g. after an error ACK
    // or a no-start command).
    task expect_silence(input [1023:0] msg, input real window_ns);
        begin
            fork : silence_fork
                begin
                    wait (rxd_out === 1'b0);
                    disable silence_fork;
                    check(1'b0, {msg, " (unexpected byte arrived)"});
                end
                begin
                    #(window_ns);
                    disable silence_fork;
                    check(1'b1, msg);
                end
            join
        end
    endtask

    // ---- Command packet builder ----
    // [0xAA][opcode][w0_re(2B)][w0_im(2B)][w1_re(2B)][w1_im(2B)]
    // [waveform_sel][num_samples(2B)][control][reserved][checksum]
    reg [7:0] pkt [0:15];

    task build_packet(
        input [7:0]  opcode,
        input [15:0] w0_re, input [15:0] w0_im,
        input [15:0] w1_re, input [15:0] w1_im,
        input [7:0]  waveform_sel,
        input [15:0] num_samples,
        input [7:0]  control,
        input        corrupt_checksum
    );
        integer i;
        reg [7:0] cks;
        begin
            pkt[0]  = 8'hAA;
            pkt[1]  = opcode;
            pkt[2]  = w0_re[7:0];   pkt[3]  = w0_re[15:8];
            pkt[4]  = w0_im[7:0];   pkt[5]  = w0_im[15:8];
            pkt[6]  = w1_re[7:0];   pkt[7]  = w1_re[15:8];
            pkt[8]  = w1_im[7:0];   pkt[9]  = w1_im[15:8];
            pkt[10] = waveform_sel;
            pkt[11] = num_samples[7:0]; pkt[12] = num_samples[15:8];
            pkt[13] = control;
            pkt[14] = 8'h00; // reserved
            cks = 8'h00;
            for (i = 0; i < 15; i = i + 1) cks = cks ^ pkt[i];
            if (corrupt_checksum) cks = cks ^ 8'hFF;
            pkt[15] = cks;
        end
    endtask

    task send_packet;
        integer i;
        begin
            for (i = 0; i < 16; i = i + 1) send_byte(pkt[i]);
        end
    endtask

    // ---- Receive + check one full ACK (3 bytes) ----
    task expect_ack(input [7:0] exp_status, input [1023:0] label);
        reg [7:0] b;
        reg       to;
        reg [7:0] exp_cks;
        begin
            exp_cks = 8'h55 ^ exp_status;
            receive_byte(b, to);
            check(!to && b === 8'h55, {label, ": ACK byte0 == 0x55"});
            receive_byte(b, to);
            check(!to && b === exp_status, {label, ": ACK status byte matches expected"});
            receive_byte(b, to);
            check(!to && b === exp_cks, {label, ": ACK checksum byte matches expected"});
        end
    endtask

    // ---- Receive + check one full data response for `n` samples against
    //      the golden reference's next `n` entries, then advance the
    //      reference read pointers past them. Also checks the new 4-byte
    //      carrier-phase readback field (inserted after the status byte)
    //      against the golden reference's own carrier, latched at the
    //      same start_fire edge the DUT latched its copy at. ----
    task expect_data_response(input [15:0] n, input [1023:0] label);
        reg [7:0] b;
        reg       to;
        reg [7:0] exp_cks;
        integer   i;
        integer   base0, base1, base_phase;
        reg       data_mismatch;
        reg [7:0] lo0, hi0, lo1, hi1;
        reg [7:0] pb0, pb1, pb2, pb3;
        reg [31:0] recv_phase, exp_phase;
        begin
            exp_cks = 8'h00;
            base0 = ref_cnt0 - n; // samples for THIS run are the most recent n captured
            base1 = ref_cnt1 - n;
            base_phase = ref_phase_cnt - 1; // exactly one start_fire per run

            receive_byte(b, to);
            check(!to && b === 8'h55, {label, ": data response sync byte == 0x55"});
            exp_cks = exp_cks ^ b;

            receive_byte(b, to);
            check(!to && b === 8'h00, {label, ": data response status byte == 0x00"});
            exp_cks = exp_cks ^ b;

            receive_byte(pb0, to); exp_cks = exp_cks ^ pb0;
            receive_byte(pb1, to); exp_cks = exp_cks ^ pb1;
            receive_byte(pb2, to); exp_cks = exp_cks ^ pb2;
            receive_byte(pb3, to); exp_cks = exp_cks ^ pb3;
            recv_phase = {pb3, pb2, pb1, pb0};
            exp_phase  = ref_phase_stream[base_phase];
            check(!to && recv_phase === exp_phase,
                {label, ": carrier phase readback matches the golden reference's own carrier at start_fire"});

            data_mismatch = 0;
            for (i = 0; i < n; i = i + 1) begin
                receive_byte(lo0, to); exp_cks = exp_cks ^ lo0; if (to) data_mismatch = 1;
                receive_byte(hi0, to); exp_cks = exp_cks ^ hi0; if (to) data_mismatch = 1;
                receive_byte(lo1, to); exp_cks = exp_cks ^ lo1; if (to) data_mismatch = 1;
                receive_byte(hi1, to); exp_cks = exp_cks ^ hi1; if (to) data_mismatch = 1;

                if ({hi0, lo0} !== ref_samples0[base0 + i]) data_mismatch = 1;
                if ({hi1, lo1} !== ref_samples1[base1 + i]) data_mismatch = 1;
            end
            check(!data_mismatch, {label, ": all received samples match the golden reference, byte-for-byte"});

            receive_byte(b, to);
            check(!to && b === exp_cks, {label, ": data response checksum byte matches independently-computed checksum"});
        end
    endtask

    // ---- Run one full valid transaction and check everything ----
    task run_valid_transaction(
        input [7:0]  waveform_sel,
        input [15:0] num_samples,
        input [15:0] w0_re, input [15:0] w0_im,
        input [15:0] w1_re, input [15:0] w1_im,
        input [1023:0] label
    );
        begin
            build_packet(8'h01, w0_re, w0_im, w1_re, w1_im,
                         waveform_sel, num_samples, 8'h01, 1'b0);
            send_packet;
            expect_ack(8'h00, label);
            expect_data_response(num_samples, label);
        end
    endtask

    initial begin
        clk = 0; resetn = 0;
        txd_in = 1'b1; // idle line is high
        errors = 0;

        repeat (20) @(negedge clk);
        resetn = 1;
        repeat (20) @(negedge clk);

        // ================= TEST 1 =================
        $display("\n=== TEST 1: valid command, full chain, 8 samples ===");
        run_valid_transaction(
            8'h00,              // waveform_sel: tone
            16'd8,               // num_samples
            16'h7FFF, 16'h0000,  // weight0 = 1.0 + 0j
            16'h5A82, 16'h5A82,  // weight1 = ~0.707 + 0.707j
            "TEST 1"
        );

        // ================= TEST 2 =================
        $display("\n=== TEST 2: bad-checksum command -> error ACK only, no data response ===");
        build_packet(8'h01, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                     8'h00, 16'd4, 8'h01, 1'b1 /* corrupt checksum */);
        send_packet;
        expect_ack(8'h01, "TEST 2");
        expect_silence("TEST 2: no data response follows an error ACK", 300.0 * BIT_PERIOD);

        // ================= TEST 3 =================
        $display("\n=== TEST 3: valid command again after an error (recovery), 4 samples ===");
        run_valid_transaction(
            8'h00,
            16'd4,
            16'h4000, 16'hC000,  // weight0 = 0.5 - 0.5j
            16'h7FFF, 16'h0000,  // weight1 = 1.0 + 0j
            "TEST 3"
        );

        // ================= TEST 4 =================
        $display("\n=== TEST 4: valid command with start bit CLEAR -> ACK only, no run, no response ===");
        build_packet(8'h01, 16'h1111, 16'h2222, 16'h3333, 16'h4444,
                     8'h00, 16'd10, 8'h00 /* control: start bit clear */, 1'b0);
        send_packet;
        expect_ack(8'h00, "TEST 4");
        expect_silence("TEST 4: no data response when start bit is clear", 300.0 * BIT_PERIOD);
        check(dut.u_arbiter.transaction_busy === 1'b0,
              "TEST 4: transaction_busy never asserted (no start requested)");

        // ================= TEST 5 =================
        $display("\n=== TEST 5: num_samples = 0 -> rejected as an error, no hang ===");
        build_packet(8'h01, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                     8'h00, 16'd0, 8'h01, 1'b0);
        send_packet;
        expect_ack(8'h01, "TEST 5");
        expect_silence("TEST 5: no data response for a rejected num_samples=0 request", 300.0 * BIT_PERIOD);
        check(dut.u_arbiter.transaction_busy === 1'b0,
              "TEST 5: transaction_busy never asserted (request rejected, not started)");

        // ================= TEST 6 =================
        $display("\n=== TEST 6: num_samples = 4097 (one past capture depth) -> rejected as an error ===");
        build_packet(8'h01, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                     8'h00, 16'd4097, 8'h01, 1'b0);
        send_packet;
        expect_ack(8'h01, "TEST 6");
        expect_silence("TEST 6: no data response for a rejected num_samples=4097 request", 300.0 * BIT_PERIOD);
        check(dut.u_arbiter.transaction_busy === 1'b0,
              "TEST 6: transaction_busy never asserted (request rejected, not started)");

        // ================= TEST 7 =================
        // Exact boundary: num_samples == CAP_DEPTH (4096) must be ACCEPTED
        // (not off-by-one rejected). Letting the full 4096-sample run and
        // its ~16KB UART response complete would make this simulation
        // impractically slow, so this test checks only that the request is
        // accepted and a real run begins (ACK status + start_fire + both
        // capture_buffers asserting "capturing"), then resets to return to
        // a clean state rather than waiting out the full transfer.
        $display("\n=== TEST 7: num_samples = 4096 (exact capture depth) -> accepted, run begins ===");
        build_packet(8'h01, 16'h0000, 16'h0000, 16'h0000, 16'h0000,
                     8'h00, 16'd4096, 8'h01, 1'b0);
        clear_start_fire_seen = 1'b1;
        clear_capture_done_seen = 1'b1;
        @(negedge clk);
        clear_start_fire_seen = 1'b0;
        clear_capture_done_seen = 1'b0;
        send_packet;
        expect_ack(8'h00, "TEST 7");
        // Both are plain always-on monitors (see declarations),
        // continuously watching since before the command was even sent -
        // no concurrency/race concerns, no forking, and no risk of
        // checking after a fast run has already finished and gone idle.
        check(start_fire_seen === 1'b1, "TEST 7: start_fire fires for the exact-boundary request (not rejected)");
        check(capture_done0_seen === 1'b1 && capture_done1_seen === 1'b1,
              "TEST 7: both capture buffers completed the full 4096-sample run cleanly");
        // Abort cleanly rather than waiting out the full 4096-sample transfer.
        resetn = 0;
        txd_in = 1'b1;
        repeat (20) @(negedge clk);
        resetn = 1;
        repeat (20) @(negedge clk);

        // ================= TEST 8 =================
        // Stress the parameter-latch fix directly: start a real transaction
        // over UART, then - partway through its run, well before it
        // completes - force cmd_parser's LIVE output registers to bogus
        // values (simulating a new command having been parsed early by a
        // protocol-violating host) and release them. If the fix is
        // correct, the transaction already in flight must be completely
        // unaffected: its captured/transmitted data must still reflect the
        // ORIGINAL weights and ORIGINAL num_samples, not the injected ones.
        $display("\n=== TEST 8: cmd_parser registers forced mid-run must not affect an in-flight transaction ===");
        build_packet(8'h01, 16'h2000, 16'h3000, 16'h1000, 16'hE000,
                     8'h00, 16'd6, 8'h01, 1'b0);
        clear_start_fire_seen = 1'b1;
        @(negedge clk);
        clear_start_fire_seen = 1'b0;
        send_packet;
        expect_ack(8'h00, "TEST 8");
        check(start_fire_seen === 1'b1, "TEST 8 setup: start_fire observed for the 6-sample run");
        repeat (3) @(negedge clk); // now mid-run: nco is "running", well before 6 samples drain out
        force dut.u_parser.reg_num_samples = 16'd3000;
        force dut.u_parser.reg_weight0_re  = 16'h7FFF;
        force dut.u_parser.reg_weight0_im  = 16'h7FFF;
        repeat (5) @(negedge clk);
        release dut.u_parser.reg_num_samples;
        release dut.u_parser.reg_weight0_re;
        release dut.u_parser.reg_weight0_im;
        // The in-flight transaction must still complete normally, using the
        // ORIGINAL parameters - the golden reference (latched the same way
        // the DUT latches, at start_fire) was never touched by the force,
        // so comparing against it here proves the DUT's own latch held.
        expect_data_response(16'd6, "TEST 8");
        // receive_byte deliberately returns mid-way through the last
        // byte's stop bit (it doesn't wait out the full bit, see its
        // comment) rather than after uart_tx has fully finished
        // transmitting it. transaction_busy only clears once tx_busy
        // truly deasserts and data_response_sender runs through
        // PHASE_DONE/send_done, a short moment later. transaction_busy is
        // a level signal (not a one-shot pulse) once cleared, so a small
        // settling delay here is sufficient and race-free.
        #(5 * BIT_PERIOD);
        check(dut.u_arbiter.transaction_busy === 1'b0,
              "TEST 8: transaction_busy cleared normally once the (uncorrupted) transfer finished");

        // ================= TEST 9 =================
        // Two valid, start-requesting commands sent back-to-back with no
        // gap (closer together than the arbiter's queuing was designed
        // for under the assumed single-request/response usage, i.e. a
        // deliberate stress of tx_arbiter.pending_start / pending_ack
        // through REAL top-level timing, not just tb_tx_arbiter's mocked
        // signals). Nothing should be dropped or corrupted: both ACKs and
        // both full data responses must arrive, each correct and each
        // reflecting ITS OWN command's parameters.
        $display("\n=== TEST 9: two valid commands sent back-to-back (queuing stress) ===");
        // send_packet blocks for the real transmission time, and a real
        // host doesn't stop listening for responses while it transmits -
        // command A's ACK (and quite possibly its whole data response)
        // will already be on the wire while command B is still being
        // sent. Sending and receiving must therefore run CONCURRENTLY
        // (two real, independent UART directions), or the receiver below
        // would start listening only after both sends finish and miss
        // everything that already happened on rxd_out in the meantime.
        begin : test9_body
            reg [7:0] pkt_a [0:15];
            reg [7:0] pkt_b [0:15];
            integer   pi;

            build_packet(8'h01, 16'h7FFF, 16'h0000, 16'h0000, 16'h7FFF,
                         8'h00, 16'd5, 8'h01, 1'b0);
            for (pi = 0; pi < 16; pi = pi + 1) pkt_a[pi] = pkt[pi];
            build_packet(8'h01, 16'hC000, 16'h4000, 16'h2000, 16'hD000,
                         8'h00, 16'd3, 8'h01, 1'b0);
            for (pi = 0; pi < 16; pi = pi + 1) pkt_b[pi] = pkt[pi];

            fork
                begin : tx_both_commands
                    integer i;
                    for (i = 0; i < 16; i = i + 1) send_byte(pkt_a[i]); // command A, no gap...
                    for (i = 0; i < 16; i = i + 1) send_byte(pkt_b[i]); // ...then command B
                end
                begin : rx_both_responses
                    expect_ack(8'h00, "TEST 9 (command A)");
                    expect_data_response(16'd5, "TEST 9 (command A)");
                    expect_ack(8'h00, "TEST 9 (command B)");
                    expect_data_response(16'd3, "TEST 9 (command B)");
                end
            join
        end

        $display("\n=========================================");
        if (errors == 0) $display("ALL TESTS PASSED");
        else $display("%0d TEST(S) FAILED", errors);
        $display("=========================================\n");

        $finish;
    end

    initial begin
        #80_000_000; // 80ms global timeout. 9 tests' worth of real
                      // 115200-baud UART traffic (several full 16-byte
                      // commands, ACKs, and multi-byte data responses,
                      // including TEST 7's 4096-sample boundary case and
                      // TEST 9's back-to-back pair) adds up to roughly
                      // 35-40ms of real transmission time on its own -
                      // 30ms was cutting it too close and could trip this
                      // safety net even when every test is passing.
        $display("GLOBAL TIMEOUT - simulation did not finish in time");
        $finish;
    end

endmodule