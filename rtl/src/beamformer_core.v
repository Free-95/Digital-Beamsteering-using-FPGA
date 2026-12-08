// Shared NCO (baseband waveform, identical for every element) feeding N=2 
// parallel complex multipliers, each applying its own element's weight

module beamformer_core (
    input clk,
    input rst,

    // From cmd_parser
    input               start,
    input               waveform_sel,
    input        [15:0] num_samples,
    input signed [15:0] weight0_re, weight0_im,
    input signed [15:0] weight1_re, weight1_im,

    // Per-element outputs
    output signed [15:0] elem0_i, elem0_q,
    output               elem0_valid,
    output signed [15:0] elem1_i, elem1_q,
    output               elem1_valid,

    output nco_done
);

    wire signed [15:0] bb_i, bb_q;
    wire               bb_valid;

    nco_waveform_gen u_nco (
        .clk(clk), .rst(rst),
        .start(start), .waveform_sel(waveform_sel),
        .num_samples(num_samples),
        .i_out(bb_i), .q_out(bb_q),
        .sample_valid(bb_valid), .done(nco_done)
    );

    complex_multiplier u_elem0 (
        .clk(clk), .rst(rst),
        .i_in(bb_i), .q_in(bb_q),
        .w_re(weight0_re), .w_im(weight0_im),
        .in_valid(bb_valid),
        .i_out(elem0_i), .q_out(elem0_q), .out_valid(elem0_valid)
    );

    complex_multiplier u_elem1 (
        .clk(clk), .rst(rst),
        .i_in(bb_i), .q_in(bb_q),
        .w_re(weight1_re), .w_im(weight1_im),
        .in_valid(bb_valid),
        .i_out(elem1_i), .q_out(elem1_q), .out_valid(elem1_valid)
    );

endmodule
