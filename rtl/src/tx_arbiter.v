// Centralizes all cross-transaction gating for tx_system_top:
//   - a new start (new capture run) must wait if a previous transaction's
//     capture OR data transmission is still in progress (transaction_busy
//     spans start_fire ... data_send_done, with no gap)
//   - the 3-byte ACK must wait if uart_tx is currently owned by the data
//     sender (ack_ready = !tx_owner_is_data)
//   - the data response must wait for the ACK sender to go idle
//     (data_ready = ack_sender_idle)

module tx_arbiter (
    input clk,
    input rst,

    input cmd_valid,
    input cmd_error,
    input want_start, 

    input capture_done0,
    input capture_done1,
    input data_send_done,
    input ack_sender_idle,

    output reg start_fire,        // pulse: begin a new tx_chain + capture run
    output reg ack_fire,          // pulse: begin sending the 3-byte ACK
    output reg ack_fire_is_error, // valid during ack_fire
    output reg data_fire,         // pulse: begin sending the data response
    output reg tx_owner_is_data   // level: uart_tx currently owned by data sender
);

    reg transaction_busy;
    reg pending_start;

    reg cap0_done_sticky, cap1_done_sticky, both_done_prev;
    reg pending_data_send;

    reg pending_ack, pending_ack_is_error;

    wire both_capture_done = cap0_done_sticky && cap1_done_sticky;
    wire start_send_pulse  = both_capture_done && !both_done_prev;

    wire ack_event = cmd_valid || cmd_error;

    // Gate on both "data sender doesn't currently own uart_tx" AND "the ack FSM itself is idle"
    wire ack_ready              = !tx_owner_is_data && ack_sender_idle;
    wire ack_fire_comb          = ack_ready && (ack_event || pending_ack);
    wire ack_fire_is_error_comb = ack_event ? cmd_error : pending_ack_is_error;

    wire start_ready     = !transaction_busy;
    wire start_fire_comb = start_ready && (want_start || pending_start);

    wire data_ready     = ack_sender_idle;
    wire data_fire_comb = data_ready && pending_data_send;

    always @(posedge clk) begin
        if (rst) begin
            transaction_busy     <= 0;
            pending_start        <= 0;
            cap0_done_sticky     <= 0;
            cap1_done_sticky     <= 0;
            both_done_prev       <= 0;
            pending_data_send    <= 0;
            pending_ack          <= 0;
            pending_ack_is_error <= 0;
            tx_owner_is_data     <= 0;
            start_fire           <= 0;
            ack_fire             <= 0;
            ack_fire_is_error    <= 0;
            data_fire            <= 0;
        end else begin
            start_fire <= 0;
            ack_fire   <= 0;
            data_fire  <= 0;

            // ---- start queuing / transaction_busy span ----
            if (want_start && !start_ready)
                pending_start <= 1;
            else if (start_fire_comb)
                pending_start <= 0;

            if (start_fire_comb) begin
                start_fire       <= 1;
                transaction_busy <= 1;
            end

            if (data_send_done) begin
                transaction_busy <= 0;
                tx_owner_is_data <= 0;
            end

            // ---- both-capture-done synchronizer ----
            if (start_fire_comb) begin
                cap0_done_sticky <= 0;
                cap1_done_sticky <= 0;
            end else begin
                if (capture_done0) cap0_done_sticky <= 1;
                if (capture_done1) cap1_done_sticky <= 1;
            end
            both_done_prev <= cap0_done_sticky && cap1_done_sticky;

            if (start_send_pulse)
                pending_data_send <= 1;
            else if (data_fire_comb)
                pending_data_send <= 0;

            if (data_fire_comb) begin
                data_fire        <= 1;
                tx_owner_is_data <= 1;
            end

            // ---- ack queuing ----
            if (ack_event && !ack_ready) begin
                pending_ack          <= 1;
                pending_ack_is_error <= cmd_error;
            end else if (ack_fire_comb) begin
                pending_ack <= 0;
            end

            if (ack_fire_comb) begin
                ack_fire          <= 1;
                ack_fire_is_error <= ack_fire_is_error_comb;
            end
        end
    end
endmodule