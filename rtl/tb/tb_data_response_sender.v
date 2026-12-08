`timescale 1ns/1ps

module tb_data_response_sender;

    localparam ADDR_WIDTH = 12;
    localparam NUM_SAMPLES_TEST = 4;

    reg clk, rst;
    reg start_send;
    reg [15:0] num_samples;
    reg [31:0] carrier_phase_acc;
    wire [ADDR_WIDTH-1:0] rd_addr0, rd_addr1;
    reg signed [15:0] rd_data0, rd_data1;
    wire [7:0] tx_byte;
    wire tx_start;
    reg  tx_busy;
    wire send_done;

    integer errors;
    integer i;

    data_response_sender #(.ADDR_WIDTH(ADDR_WIDTH)) dut (
        .clk(clk), .rst(rst),
        .start_send(start_send), .num_samples(num_samples),
        .carrier_phase_acc(carrier_phase_acc),
        .rd_addr0(rd_addr0), .rd_addr1(rd_addr1),
        .rd_data0(rd_data0), .rd_data1(rd_data1),
        .tx_byte(tx_byte), .tx_start(tx_start), .tx_busy(tx_busy),
        .send_done(send_done)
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

    // ---- Mock tx_busy: asserts a few cycles after tx_start, then drops ----
    reg [3:0] busy_cnt;
    always @(posedge clk) begin
        if (rst) begin
            tx_busy <= 0;
            busy_cnt <= 0;
        end else begin
            if (tx_start && !tx_busy) begin
                tx_busy  <= 1;
                busy_cnt <= 4;
            end else if (tx_busy) begin
                if (busy_cnt == 0) tx_busy <= 0;
                else busy_cnt <= busy_cnt - 1;
            end
        end
    end

    // ---- Mock registered-read memories (same 1-cycle latency as capture_buffer) ----
    reg signed [15:0] mock_mem0 [0:7];
    reg signed [15:0] mock_mem1 [0:7];

    always @(posedge clk) begin
        if (rst) begin
            rd_data0 <= 0;
            rd_data1 <= 0;
        end else begin
            rd_data0 <= mock_mem0[rd_addr0];
            rd_data1 <= mock_mem1[rd_addr1];
        end
    end

    // ---- Capture every transmitted byte ----
    reg [7:0] captured_bytes [0:63];
    integer cap_cnt;

    always @(posedge clk) begin
        if (!rst && tx_start) begin
            captured_bytes[cap_cnt] <= tx_byte;
            cap_cnt <= cap_cnt + 1;
        end
    end

    // ---- Expected sequence, computed independently ----
    reg [7:0] expected_bytes [0:63];
    integer exp_cnt;
    reg [7:0] exp_checksum;

    initial begin
        clk = 0; rst = 1;
        start_send = 0; num_samples = 0;
        errors = 0; cap_cnt = 0;

        // Known test data: elem0 = [100,200,300,400], elem1 = [-100,-200,-300,-400]
        mock_mem0[0] = 16'sd100;  mock_mem1[0] = -16'sd100;
        mock_mem0[1] = 16'sd200;  mock_mem1[1] = -16'sd200;
        mock_mem0[2] = 16'sd300;  mock_mem1[2] = -16'sd300;
        mock_mem0[3] = 16'sd400;  mock_mem1[3] = -16'sd400;

        // Distinct, non-palindromic value so a byte-order bug (e.g. the
        // phase field coming out big-endian, or two bytes transposed)
        // cannot pass by accident.
        carrier_phase_acc = 32'hDEADBEEF;

        repeat (5) @(negedge clk);
        rst = 0;
        repeat (5) @(negedge clk);

        $display("\n--- TEST: data_response_sender, 4 samples, 2 elements ---");

        // Build the expected byte sequence independently of the DUT
        exp_cnt = 0;
        exp_checksum = 8'h00;

        expected_bytes[exp_cnt] = 8'h55; exp_checksum = exp_checksum ^ expected_bytes[exp_cnt]; exp_cnt = exp_cnt + 1;
        expected_bytes[exp_cnt] = 8'h00; exp_checksum = exp_checksum ^ expected_bytes[exp_cnt]; exp_cnt = exp_cnt + 1;

        // carrier-phase readback field, little-endian (b0=LSB .. b3=MSB)
        expected_bytes[exp_cnt] = carrier_phase_acc[7:0];   exp_checksum = exp_checksum ^ expected_bytes[exp_cnt]; exp_cnt = exp_cnt + 1;
        expected_bytes[exp_cnt] = carrier_phase_acc[15:8];  exp_checksum = exp_checksum ^ expected_bytes[exp_cnt]; exp_cnt = exp_cnt + 1;
        expected_bytes[exp_cnt] = carrier_phase_acc[23:16]; exp_checksum = exp_checksum ^ expected_bytes[exp_cnt]; exp_cnt = exp_cnt + 1;
        expected_bytes[exp_cnt] = carrier_phase_acc[31:24]; exp_checksum = exp_checksum ^ expected_bytes[exp_cnt]; exp_cnt = exp_cnt + 1;

        for (i = 0; i < NUM_SAMPLES_TEST; i = i + 1) begin
            expected_bytes[exp_cnt] = mock_mem0[i][7:0];   exp_checksum = exp_checksum ^ expected_bytes[exp_cnt]; exp_cnt = exp_cnt + 1;
            expected_bytes[exp_cnt] = mock_mem0[i][15:8];  exp_checksum = exp_checksum ^ expected_bytes[exp_cnt]; exp_cnt = exp_cnt + 1;
            expected_bytes[exp_cnt] = mock_mem1[i][7:0];   exp_checksum = exp_checksum ^ expected_bytes[exp_cnt]; exp_cnt = exp_cnt + 1;
            expected_bytes[exp_cnt] = mock_mem1[i][15:8];  exp_checksum = exp_checksum ^ expected_bytes[exp_cnt]; exp_cnt = exp_cnt + 1;
        end

        expected_bytes[exp_cnt] = exp_checksum; exp_cnt = exp_cnt + 1; // checksum byte itself

        // Trigger the DUT
        @(negedge clk);
        start_send  = 1;
        num_samples = NUM_SAMPLES_TEST;
        @(negedge clk);
        start_send = 0;

        // Wait for send_done, with a safety timeout
        begin : wait_done
            integer timeout;
            timeout = 0;
            while (!send_done && timeout < 5000) begin
                @(negedge clk);
                timeout = timeout + 1;
            end
            check(send_done === 1'b1, "send_done pulsed before timeout");
        end

        check(cap_cnt === exp_cnt, "total transmitted byte count matches expected");

        if (cap_cnt === exp_cnt) begin
            begin : seq_check
                integer all_match;
                all_match = 1;
                for (i = 0; i < exp_cnt; i = i + 1) begin
                    if (captured_bytes[i] !== expected_bytes[i])
                        all_match = 0;
                end
                check(all_match === 1, "full transmitted byte sequence matches expected, byte-for-byte");
            end
        end

        $display("\n=========================================");
        if (errors == 0) $display("ALL TESTS PASSED");
        else $display("%0d TEST(S) FAILED", errors);
        $display("=========================================\n");

        $finish;
    end

    initial begin
        #500000;
        $display("GLOBAL TIMEOUT - simulation did not finish in time");
        $finish;
    end

endmodule