// Top-level integration: UART command parsing -> beamformer+FIR+DUC
// (2 elements) -> per-element capture buffer -> UART data response

module tx_system_top (
    input  CLK100MHZ,
    input  CPU_RESETN,
    input  UART_TXD_IN,
    output UART_RXD_OUT
);
    // Reset synchronizer
    wire rst;
    reset_sync u_reset_sync (
        .clk(CLK100MHZ), .async_rst_n(CPU_RESETN), .rst(rst)
    );

    // UART_TXD_IN synchronizer
    reg [1:0] uart_rxd_sync;
    always @(posedge CLK100MHZ) begin
        if (rst) uart_rxd_sync <= 2'b11;
        else     uart_rxd_sync <= {uart_rxd_sync[0], UART_TXD_IN};
    end
    wire uart_rxd_synced = uart_rxd_sync[1];

    // ---- UART physical layer ----
    wire baud_tick;
    wire [7:0] rx_byte;
    wire rx_valid;

    baud_tick_gen #(.CLK_FREQ(100_000_000), .BAUD_RATE(115200), .OVERSAMPLE(16))
        u_baud (.clk(CLK100MHZ), .rst(rst), .tick(baud_tick));

    uart_rx u_rx (
        .clk(CLK100MHZ), .rst(rst), .baud_tick_16x(baud_tick),
        .rx_line(uart_rxd_synced), .rx_data(rx_byte), .rx_valid(rx_valid)
    );

    wire [7:0] shared_tx_byte;
    wire       shared_tx_start;
    wire       shared_tx_busy;

    uart_tx u_tx (
        .clk(CLK100MHZ), .rst(rst), .baud_tick_16x(baud_tick),
        .tx_data(shared_tx_byte), .tx_start(shared_tx_start),
        .tx_line(UART_RXD_OUT), .tx_busy(shared_tx_busy)
    );

    // ---- Command parser ----
    wire [7:0]  reg_opcode;
    wire [15:0] reg_weight0_re, reg_weight0_im, reg_weight1_re, reg_weight1_im;
    wire [7:0]  reg_waveform_sel;
    wire [15:0] reg_num_samples;
    wire [7:0]  reg_control;
    wire        cmd_valid, cmd_error;

    cmd_parser u_parser (
        .clk(CLK100MHZ), .rst(rst),
        .rx_data(rx_byte), .rx_valid(rx_valid),
        .reg_opcode(reg_opcode),
        .reg_weight0_re(reg_weight0_re), .reg_weight0_im(reg_weight0_im),
        .reg_weight1_re(reg_weight1_re), .reg_weight1_im(reg_weight1_im),
        .reg_waveform_sel(reg_waveform_sel),
        .reg_num_samples(reg_num_samples),
        .reg_control(reg_control),
        .cmd_valid(cmd_valid), .cmd_error(cmd_error)
    );

    // ---- Oversized/zero num_samples guard ----
    localparam CAP_DEPTH = 4096;
    wire num_samples_oversized = cmd_valid && (reg_num_samples == 16'd0 || reg_num_samples > CAP_DEPTH[15:0]);

    wire eff_cmd_valid = cmd_valid && !num_samples_oversized;
    wire eff_cmd_error = cmd_error || num_samples_oversized;

    wire want_start = eff_cmd_valid && reg_control[0];

    // ---- Arbiter: centralizes all cross-transaction gating ----
    wire start_fire, ack_fire, ack_fire_is_error, data_fire, tx_owner_is_data;
    wire capture_done0, capture_done1, data_send_done, ack_sender_idle;

    tx_arbiter u_arbiter (
        .clk(CLK100MHZ), .rst(rst),
        .cmd_valid(eff_cmd_valid), .cmd_error(eff_cmd_error), .want_start(want_start),
        .capture_done0(capture_done0), .capture_done1(capture_done1),
        .data_send_done(data_send_done), .ack_sender_idle(ack_sender_idle),
        .start_fire(start_fire), .ack_fire(ack_fire),
        .ack_fire_is_error(ack_fire_is_error), .data_fire(data_fire),
        .tx_owner_is_data(tx_owner_is_data)
    );

    // ---- Latch every per-transaction parameter at the moment start_fire fires ----
    reg [7:0]         lat_waveform_sel;
    reg [15:0]        lat_num_samples;
    reg signed [15:0] lat_weight0_re, lat_weight0_im, lat_weight1_re, lat_weight1_im;
    wire        [31:0] carrier_phase_acc;
    
    reg [31:0] lat_carrier_phase_at_start;
    
    always @(posedge CLK100MHZ) begin
        if (rst) begin
            lat_waveform_sel           <= 0;
            lat_num_samples            <= 0;
            lat_weight0_re             <= 0;
            lat_weight0_im             <= 0;
            lat_weight1_re             <= 0;
            lat_weight1_im             <= 0;
            lat_carrier_phase_at_start <= 0;
        end else if (start_fire) begin
            lat_waveform_sel           <= reg_waveform_sel;
            lat_num_samples            <= reg_num_samples;
            lat_weight0_re             <= reg_weight0_re;
            lat_weight0_im             <= reg_weight0_im;
            lat_weight1_re             <= reg_weight1_re;
            lat_weight1_im             <= reg_weight1_im;
            lat_carrier_phase_at_start <= carrier_phase_acc;
        end
    end

    wire [7:0]         active_waveform_sel = start_fire ? reg_waveform_sel : lat_waveform_sel;
    wire [15:0]        active_num_samples  = start_fire ? reg_num_samples  : lat_num_samples;
    wire signed [15:0] active_weight0_re   = start_fire ? reg_weight0_re   : lat_weight0_re;
    wire signed [15:0] active_weight0_im   = start_fire ? reg_weight0_im   : lat_weight0_im;
    wire signed [15:0] active_weight1_re   = start_fire ? reg_weight1_re   : lat_weight1_re;
    wire signed [15:0] active_weight1_im   = start_fire ? reg_weight1_im   : lat_weight1_im;

    // ---- Beamformer + FIR + DUC, 2 elements ----
    wire signed [15:0] real_out0, real_out1;
    wire               real_out0_valid, real_out1_valid;
    wire               nco_done;

    element_tx_chain u_tx_chain (
        .clk(CLK100MHZ), .rst(rst),
        .start(start_fire),
        .waveform_sel(active_waveform_sel[0]),  // nco's waveform_sel port is 1 bit; be explicit about the truncation
        .num_samples(active_num_samples),
        .weight0_re(active_weight0_re), .weight0_im(active_weight0_im),
        .weight1_re(active_weight1_re), .weight1_im(active_weight1_im),
        .real_out0(real_out0), .real_out0_valid(real_out0_valid),
        .real_out1(real_out1), .real_out1_valid(real_out1_valid),
        .nco_done(nco_done),
        .carrier_phase_acc(carrier_phase_acc)
    );

    // ---- Per-element capture buffers ----
    localparam CAP_ADDR_WIDTH = 12;

    wire capturing0, capturing1;
    wire [CAP_ADDR_WIDTH-1:0] rd_addr0, rd_addr1;
    wire signed [15:0] rd_data0, rd_data1;

    capture_buffer #(.DEPTH(CAP_DEPTH), .ADDR_WIDTH(CAP_ADDR_WIDTH)) u_cap0 (
        .clk(CLK100MHZ), .rst(rst),
        .start_capture(start_fire), .num_samples(active_num_samples),
        .data_in(real_out0), .data_valid(real_out0_valid),
        .capturing(capturing0), .capture_done(capture_done0),
        .rd_addr(rd_addr0), .rd_data(rd_data0)
    );

    capture_buffer #(.DEPTH(CAP_DEPTH), .ADDR_WIDTH(CAP_ADDR_WIDTH)) u_cap1 (
        .clk(CLK100MHZ), .rst(rst),
        .start_capture(start_fire), .num_samples(active_num_samples),
        .data_in(real_out1), .data_valid(real_out1_valid),
        .capturing(capturing1), .capture_done(capture_done1),
        .rd_addr(rd_addr1), .rd_data(rd_data1)
    );

    // ---- Data response sender ----
    wire [7:0] data_tx_byte;
    wire       data_tx_start;

    data_response_sender #(.ADDR_WIDTH(CAP_ADDR_WIDTH)) u_data_sender (
        .clk(CLK100MHZ), .rst(rst),
        .start_send(data_fire),
        .num_samples(active_num_samples),
        .carrier_phase_acc(lat_carrier_phase_at_start),
        .rd_addr0(rd_addr0), .rd_addr1(rd_addr1),
        .rd_data0(rd_data0), .rd_data1(rd_data1),
        .tx_byte(data_tx_byte), .tx_start(data_tx_start), .tx_busy(shared_tx_busy),
        .send_done(data_send_done)
    );

    // ---- ACK sender ----
    localparam ACK_IDLE      = 2'd0;
    localparam ACK_TRIGGER   = 2'd1;
    localparam ACK_WAIT_BUSY = 2'd2;
    localparam ACK_WAIT_DONE = 2'd3;

    reg [1:0]  ack_state;
    reg [1:0]  ack_byte_idx;
    reg [7:0]  ack_bytes [0:2];
    reg        ack_tx_start;
    reg [7:0]  ack_tx_byte;

    assign ack_sender_idle = (ack_state == ACK_IDLE);

    always @(posedge CLK100MHZ) begin
        if (rst) begin
            ack_state    <= ACK_IDLE;
            ack_byte_idx <= 0;
            ack_tx_start <= 0;
            ack_tx_byte  <= 0;
            ack_bytes[0] <= 0;
            ack_bytes[1] <= 0;
            ack_bytes[2] <= 0;
        end else begin
            ack_tx_start <= 0;

            case (ack_state)
                ACK_IDLE: begin
                    if (ack_fire) begin
                        ack_bytes[0] <= 8'h55;
                        ack_bytes[1] <= ack_fire_is_error ? 8'h01 : 8'h00;
                        ack_bytes[2] <= 8'h55 ^ (ack_fire_is_error ? 8'h01 : 8'h00);
                        ack_byte_idx <= 0;
                        ack_state    <= ACK_TRIGGER;
                    end
                end
                ACK_TRIGGER: begin
                    ack_tx_byte  <= ack_bytes[ack_byte_idx];
                    ack_tx_start <= 1;
                    ack_state    <= ACK_WAIT_BUSY;
                end
                ACK_WAIT_BUSY: begin
                    if (shared_tx_busy) ack_state <= ACK_WAIT_DONE;
                end
                ACK_WAIT_DONE: begin
                    if (!shared_tx_busy) begin
                        if (ack_byte_idx == 2) begin
                            ack_state <= ACK_IDLE;
                        end else begin
                            ack_byte_idx <= ack_byte_idx + 1;
                            ack_state    <= ACK_TRIGGER;
                        end
                    end
                end
                default: ack_state <= ACK_IDLE;
            endcase
        end
    end

    // ---- Shared uart_tx input mux (ownership decided by the arbiter) ----
    assign shared_tx_byte  = tx_owner_is_data ? data_tx_byte  : ack_tx_byte;
    assign shared_tx_start = tx_owner_is_data ? data_tx_start : ack_tx_start;

endmodule