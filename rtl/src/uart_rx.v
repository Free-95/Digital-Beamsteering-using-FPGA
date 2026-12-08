// 16x oversampled UART receiver, 8N1 (8 data bits, no parity, 1 stop bit)
module uart_rx (
    input            clk,
    input            rst,
    input            baud_tick_16x,
    input            rx_line,
    output reg [7:0] rx_data,
    output reg       rx_valid   // single-cycle pulse when a byte is ready
);

    localparam IDLE=0, START=1, DATA=2, STOP=3;
    reg [1:0] state;
    reg [3:0] sample_cnt;
    reg [2:0] bit_idx;
    reg [7:0] shift_reg;

    always @(posedge clk) begin
        if (rst) begin
            state      <= IDLE;
            rx_valid   <= 0;
            sample_cnt <= 0;
            bit_idx    <= 0;
            rx_data    <= 0;
            shift_reg  <= 0;
        end else begin
            rx_valid <= 0;
            if (baud_tick_16x) begin
                case (state)
                    IDLE: begin
                        if (rx_line == 0) begin // start bit detected
                            sample_cnt <= 0;
                            state <= START;
                        end
                    end
                    START: begin
                        if (sample_cnt == 7) begin // sample at mid-bit
                            if (rx_line == 0) begin
                                sample_cnt <= 0;
                                bit_idx <= 0;
                                state <= DATA;
                            end else begin
                                state <= IDLE; // false start
                            end
                        end else begin
                            sample_cnt <= sample_cnt + 1;
                        end
                    end
                    DATA: begin
                        if (sample_cnt == 15) begin
                            sample_cnt <= 0;
                            shift_reg <= {rx_line, shift_reg[7:1]};
                            if (bit_idx == 7) begin
                                state <= STOP;
                            end else begin
                                bit_idx <= bit_idx + 1;
                            end
                        end else begin
                            sample_cnt <= sample_cnt + 1;
                        end
                    end
                    STOP: begin
                        if (sample_cnt == 15) begin
                            rx_data  <= shift_reg;
                            rx_valid <= 1;
                            state <= IDLE;
                        end else begin
                            sample_cnt <= sample_cnt + 1;
                        end
                    end
                endcase
            end
        end
    end
endmodule
