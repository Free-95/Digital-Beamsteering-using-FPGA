// UART transmitter, 8N1
module uart_tx (
    input            clk,
    input            rst,
    input            baud_tick_16x,
    input      [7:0] tx_data,
    input            tx_start,
    output reg        tx_line,
    output reg        tx_busy
);
    localparam IDLE=0, START=1, DATA=2, STOP=3;
    reg [1:0] state;
    reg [3:0] sample_cnt;
    reg [2:0] bit_idx;
    reg [7:0] shift_reg;

    always @(posedge clk) begin
        if (rst) begin
            state      <= IDLE;
            tx_line    <= 1'b1;
            tx_busy    <= 0;
            sample_cnt <= 0;
            bit_idx    <= 0;
            shift_reg  <= 0;
        end else begin
            case (state)
                IDLE: begin
                    tx_line <= 1'b1;
                    if (tx_start) begin
                        shift_reg  <= tx_data;
                        tx_busy    <= 1;
                        state      <= START;
                        sample_cnt <= 0;
                        tx_line    <= 1'b0; // start bit asserted immediately
                    end
                end
                START: begin
                    if (baud_tick_16x) begin
                        if (sample_cnt == 15) begin
                            sample_cnt <= 0;
                            bit_idx    <= 0;
                            state      <= DATA;
                            tx_line    <= shift_reg[0]; // first data bit
                        end else begin
                            sample_cnt <= sample_cnt + 1;
                        end
                    end
                end
                DATA: begin
                    if (baud_tick_16x) begin
                        if (sample_cnt == 15) begin
                            sample_cnt <= 0;
                            if (bit_idx == 7) begin
                                state   <= STOP;
                                tx_line <= 1'b1; // stop bit
                            end else begin
                                shift_reg <= shift_reg >> 1;
                                bit_idx   <= bit_idx + 1;
                                tx_line   <= shift_reg[1]; // next bit
                            end
                        end else begin
                            sample_cnt <= sample_cnt + 1;
                        end
                    end
                end
                STOP: begin
                    if (baud_tick_16x) begin
                        if (sample_cnt == 15) begin
                            sample_cnt <= 0;
                            tx_busy    <= 0;
                            state      <= IDLE;
                        end else begin
                            sample_cnt <= sample_cnt + 1;
                        end
                    end
                end
            endcase
        end
    end
endmodule
