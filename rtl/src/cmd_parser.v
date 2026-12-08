// Collects a fixed 16-byte command packet byte-by-byte from uart rx,
// validates sync byte + checksum, and latches fields into registers.
module cmd_parser #(
    parameter TIMEOUT_CYCLES = 1_000_000 // ~10ms @ 100MHz
)(
    input       clk,
    input       rst,
    input [7:0] rx_data,
    input       rx_valid,     // pulses once per received byte

    output reg [7:0]  reg_opcode,
    output reg [15:0] reg_weight0_re,
    output reg [15:0] reg_weight0_im,
    output reg [15:0] reg_weight1_re,
    output reg [15:0] reg_weight1_im,
    output reg [7:0]  reg_waveform_sel,
    output reg [15:0] reg_num_samples,
    output reg [7:0]  reg_control,

    output reg cmd_valid,    // single-cycle pulse: full valid packet latched
    output reg cmd_error     // single-cycle pulse: checksum mismatch
);
    localparam PKT_LEN = 16;
    localparam SYNC_BYTE = 8'hAA;

    // Watchdog Timer Width
    localparam TIMEOUT_WIDTH = 32;

    reg [7:0] byte_buf [0:PKT_LEN-1];
    reg [4:0] byte_cnt;       // 0..16, counts received bytes since SYNC
    reg       collecting;
    reg [TIMEOUT_WIDTH-1:0] stuck_timer;

    integer i;
    reg [7:0] checksum_calc;

    always @(posedge clk) begin
        cmd_valid <= 0;
        cmd_error <= 0;

        if (rst) begin
            byte_cnt         <= 0;
            collecting       <= 0;
            stuck_timer      <= 0;
            reg_opcode       <= 0;
            reg_weight0_re   <= 0;
            reg_weight0_im   <= 0;
            reg_weight1_re   <= 0;
            reg_weight1_im   <= 0;
            reg_waveform_sel <= 0;
            reg_num_samples  <= 0;
            reg_control      <= 0;
        end else if (rx_valid) begin
            stuck_timer <= 0;
            if (!collecting) begin
                if (rx_data == SYNC_BYTE) begin
                    byte_buf[0] <= rx_data;
                    byte_cnt    <= 1;
                    collecting  <= 1;
                end
                // else: ignore stray bytes until SYNC seen
            end else begin
                byte_buf[byte_cnt] <= rx_data;
                if (byte_cnt == PKT_LEN - 1) begin
                    // last byte (checksum) just arrived -> validate
                    checksum_calc = 8'h00;
                    for (i = 0; i < PKT_LEN - 1; i = i + 1)
                        checksum_calc = checksum_calc ^ byte_buf[i];

                    if (checksum_calc == rx_data) begin
                        // latch fields (byte_buf[0] is SYNC, [1] is OPCODE, etc.)
                        reg_opcode       <= byte_buf[1];
                        reg_weight0_re   <= {byte_buf[3], byte_buf[2]};
                        reg_weight0_im   <= {byte_buf[5], byte_buf[4]};
                        reg_weight1_re   <= {byte_buf[7], byte_buf[6]};
                        reg_weight1_im   <= {byte_buf[9], byte_buf[8]};
                        reg_waveform_sel <= byte_buf[10];
                        reg_num_samples  <= {byte_buf[12], byte_buf[11]};
                        reg_control      <= byte_buf[13];
                        cmd_valid        <= 1;
                    end else begin
                        cmd_error <= 1;
                    end
                    collecting <= 0;
                    byte_cnt   <= 0;
                end else begin
                    byte_cnt <= byte_cnt + 1;
                end
            end
        end else if (collecting) begin
            if (stuck_timer == TIMEOUT_CYCLES - 1) begin
                collecting  <= 0;
                byte_cnt    <= 0;
                stuck_timer <= 0;
            end else begin
                stuck_timer <= stuck_timer + 1;
            end
        end
    end
endmodule
