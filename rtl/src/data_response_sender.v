// Streams a captured 2-element sample set back over UART as:
//   [0x55][0x00][pa_b0][pa_b1][pa_b2][pa_b3][e0_s0_lo][e0_s0_hi][e1_s0_lo][e1_s0_hi][e0_s1_lo]...[checksum]
// where pa_b0..pa_b3 (little-endian) are the free-running carrier NCO's
// raw 32-bit phase accumulator, latched by top module at the exact
// cycle start_fire fired for this transaction.

module data_response_sender #(
    parameter ADDR_WIDTH = 12
)(
    input clk,
    input rst,

    input        start_send,        // pulse: begin sending a response
    input [15:0] num_samples,       // samples to send (matches what was captured)
    input [31:0] carrier_phase_acc, // latched carrier phase at this run's start_fire

    output reg [ADDR_WIDTH-1:0] rd_addr0,
    output reg [ADDR_WIDTH-1:0] rd_addr1,
    input  signed [15:0]        rd_data0,
    input  signed [15:0]        rd_data1,

    output reg [7:0] tx_byte,
    output reg       tx_start,
    input            tx_busy,

    output reg send_done       // pulses once, whole packet sent
);

    localparam PHASE_IDLE        = 3'd0;
    localparam PHASE_SYNC        = 3'd1;
    localparam PHASE_STATUS      = 3'd2;
    localparam PHASE_PHASE_ACC   = 3'd3;
    localparam PHASE_ADDR_SETTLE = 3'd4;
    localparam PHASE_DATA        = 3'd5;
    localparam PHASE_CHECKSUM    = 3'd6;
    localparam PHASE_DONE        = 3'd7;

    localparam BYTE_IDLE      = 2'd0;
    localparam BYTE_TRIGGER   = 2'd1;
    localparam BYTE_WAIT_BUSY = 2'd2;
    localparam BYTE_WAIT_DONE = 2'd3;

    reg [2:0]  phase;
    reg [1:0]  byte_state;
    reg [15:0] sample_idx;
    reg [1:0]  byte_sel;           // 0=elem0_lo, 1=elem0_hi, 2=elem1_lo, 3=elem1_hi
    reg [1:0]  phase_acc_byte_idx; // 0..3, which byte of carrier_phase_acc is being sent
    reg [7:0]  checksum;
    reg [15:0] num_samples_latched;
    reg [31:0] carrier_phase_acc_latched;

    wire [7:0] phase_acc_byte =
        (phase_acc_byte_idx == 2'd0) ? carrier_phase_acc_latched[7:0]   :
        (phase_acc_byte_idx == 2'd1) ? carrier_phase_acc_latched[15:8]  :
        (phase_acc_byte_idx == 2'd2) ? carrier_phase_acc_latched[23:16] :
                                        carrier_phase_acc_latched[31:24];

    wire [7:0] next_tx_byte =
        (phase == PHASE_SYNC)                     ? 8'h55 :
        (phase == PHASE_STATUS)                   ? 8'h00 :
        (phase == PHASE_PHASE_ACC)                ? phase_acc_byte :
        (phase == PHASE_DATA && byte_sel == 2'd0) ? rd_data0[7:0]  :
        (phase == PHASE_DATA && byte_sel == 2'd1) ? rd_data0[15:8] :
        (phase == PHASE_DATA && byte_sel == 2'd2) ? rd_data1[7:0]  :
        (phase == PHASE_DATA && byte_sel == 2'd3) ? rd_data1[15:8] :
        (phase == PHASE_CHECKSUM)                 ? checksum : 8'h00;

    always @(posedge clk) begin
        if (rst) begin
            phase                      <= PHASE_IDLE;
            byte_state                 <= BYTE_IDLE;
            rd_addr0                   <= 0;
            rd_addr1                   <= 0;
            sample_idx                 <= 0;
            byte_sel                   <= 0;
            phase_acc_byte_idx         <= 0;
            checksum                   <= 0;
            tx_byte                    <= 0;
            tx_start                   <= 0;
            send_done                  <= 0;
            num_samples_latched        <= 0;
            carrier_phase_acc_latched  <= 0;
        end else begin
            tx_start  <= 0;
            send_done <= 0;

            case (phase)
                PHASE_IDLE: begin
                    if (start_send) begin
                        num_samples_latched       <= num_samples;
                        carrier_phase_acc_latched <= carrier_phase_acc;
                        rd_addr0           <= 0;
                        rd_addr1           <= 0;
                        sample_idx         <= 0;
                        byte_sel           <= 0;
                        phase_acc_byte_idx <= 0;
                        checksum           <= 0;
                        phase              <= PHASE_SYNC;
                        byte_state         <= BYTE_TRIGGER;
                    end
                end

                PHASE_SYNC, PHASE_STATUS, PHASE_PHASE_ACC, PHASE_DATA, PHASE_CHECKSUM: begin
                    case (byte_state)
                        BYTE_TRIGGER: begin
                            tx_byte  <= next_tx_byte;
                            tx_start <= 1;
                            if (phase != PHASE_CHECKSUM)
                                checksum <= checksum ^ next_tx_byte;
                            byte_state <= BYTE_WAIT_BUSY;
                        end
                        BYTE_WAIT_BUSY: begin
                            if (tx_busy) byte_state <= BYTE_WAIT_DONE;
                        end
                        BYTE_WAIT_DONE: begin
                            if (!tx_busy) begin
                                case (phase)
                                    PHASE_SYNC: begin
                                        phase      <= PHASE_STATUS;
                                        byte_state <= BYTE_TRIGGER;
                                    end
                                    PHASE_STATUS: begin
                                        phase_acc_byte_idx <= 0;
                                        phase              <= PHASE_PHASE_ACC;
                                        byte_state         <= BYTE_TRIGGER;
                                    end
                                    PHASE_PHASE_ACC: begin
                                        if (phase_acc_byte_idx == 2'd3) begin
                                            // one cycle for rd_data at address 0
                                            // to be valid (registered read port)
                                            phase      <= PHASE_ADDR_SETTLE;
                                            byte_state <= BYTE_IDLE;
                                        end else begin
                                            phase_acc_byte_idx <= phase_acc_byte_idx + 1;
                                            byte_state         <= BYTE_TRIGGER;
                                        end
                                    end
                                    PHASE_DATA: begin
                                        if (byte_sel == 2'd3) begin
                                            if (sample_idx == num_samples_latched - 1) begin
                                                phase      <= PHASE_CHECKSUM;
                                                byte_state <= BYTE_TRIGGER;
                                            end else begin
                                                sample_idx <= sample_idx + 1;
                                                rd_addr0   <= rd_addr0 + 1;
                                                rd_addr1   <= rd_addr1 + 1;
                                                byte_sel   <= 0;
                                                phase      <= PHASE_ADDR_SETTLE;
                                                byte_state <= BYTE_IDLE;
                                            end
                                        end else begin
                                            byte_sel   <= byte_sel + 1;
                                            byte_state <= BYTE_TRIGGER;
                                        end
                                    end
                                    PHASE_CHECKSUM: begin
                                        phase      <= PHASE_DONE;
                                        byte_state <= BYTE_IDLE;
                                    end
                                    default: ;
                                endcase
                            end
                        end
                        default: ; // BYTE_IDLE: waiting on an external phase change
                    endcase
                end

                PHASE_ADDR_SETTLE: begin
                    phase      <= PHASE_DATA;
                    byte_state <= BYTE_TRIGGER;
                end

                PHASE_DONE: begin
                    send_done <= 1;
                    phase     <= PHASE_IDLE;
                end

                default: phase <= PHASE_IDLE;
            endcase
        end
    end
endmodule