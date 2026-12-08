// Tx chain for N=2 elements: shared NCO -> per-element complex multiply 
// (beamforming weight) -> per-element FIR (I and Q channels) -> 
// per-element DUC mixer against a shared carrier NCO
// -> real_out0, real_out1 

module element_tx_chain (
    input clk,
    input rst,

    // From cmd_parser
    input               start,
    input               waveform_sel,
    input        [15:0] num_samples,
    input signed [15:0] weight0_re, weight0_im,
    input signed [15:0] weight1_re, weight1_im,

    output signed [15:0] real_out0,
    output               real_out0_valid,
    output signed [15:0] real_out1,
    output               real_out1_valid,

    output nco_done,

    // Raw free-running carrier phase accumulator, passed straight through from nco_carrier
    output [31:0] carrier_phase_acc
);

    // ---- Beamformer core: shared NCO + 2 per-element complex multipliers ----
    wire signed [15:0] bf0_i, bf0_q;
    wire               bf0_valid;
    wire signed [15:0] bf1_i, bf1_q;
    wire               bf1_valid;

    beamformer_core u_beamformer (
        .clk(clk), .rst(rst),
        .start(start), .waveform_sel(waveform_sel), .num_samples(num_samples),
        .weight0_re(weight0_re), .weight0_im(weight0_im),
        .weight1_re(weight1_re), .weight1_im(weight1_im),
        .elem0_i(bf0_i), .elem0_q(bf0_q), .elem0_valid(bf0_valid),
        .elem1_i(bf1_i), .elem1_q(bf1_q), .elem1_valid(bf1_valid),
        .nco_done(nco_done)
    );

    // ---- Per-element pulse-shaping FIR (I and Q channels separately) ----
    wire signed [15:0] fir0_i, fir0_q;
    wire               fir0_i_valid, fir0_q_valid;
    wire signed [15:0] fir1_i, fir1_q;
    wire               fir1_i_valid, fir1_q_valid;

    fir_filter #(.NUM_TAPS(15), .COEFF_FILE("fir_coeffs.mem")) u_fir0_i (
        .clk(clk), .rst(rst),
        .sample_in(bf0_i), .in_valid(bf0_valid),
        .sample_out(fir0_i), .out_valid(fir0_i_valid)
    );
    fir_filter #(.NUM_TAPS(15), .COEFF_FILE("fir_coeffs.mem")) u_fir0_q (
        .clk(clk), .rst(rst),
        .sample_in(bf0_q), .in_valid(bf0_valid),
        .sample_out(fir0_q), .out_valid(fir0_q_valid)
    );
    fir_filter #(.NUM_TAPS(15), .COEFF_FILE("fir_coeffs.mem")) u_fir1_i (
        .clk(clk), .rst(rst),
        .sample_in(bf1_i), .in_valid(bf1_valid),
        .sample_out(fir1_i), .out_valid(fir1_i_valid)
    );
    fir_filter #(.NUM_TAPS(15), .COEFF_FILE("fir_coeffs.mem")) u_fir1_q (
        .clk(clk), .rst(rst),
        .sample_in(bf1_q), .in_valid(bf1_valid),
        .sample_out(fir1_q), .out_valid(fir1_q_valid)
    );

    // ---- Shared carrier NCO (phase-coherent across elements by construction) ----
    wire signed [15:0] carrier_cos, carrier_sin;
    wire               carrier_valid;

    nco_carrier u_carrier (
        .clk(clk), .rst(rst),
        .cos_out(carrier_cos), .sin_out(carrier_sin), .valid(carrier_valid),
        .phase_acc_out(carrier_phase_acc)
    );

    // ---- Per-element DUC mixer ----
    duc_mixer u_duc0 (
        .clk(clk), .rst(rst),
        .i_in(fir0_i), .q_in(fir0_q),
        .cos_in(carrier_cos), .sin_in(carrier_sin),
        .in_valid(fir0_i_valid),
        .real_out(real_out0), .out_valid(real_out0_valid)
    );
    duc_mixer u_duc1 (
        .clk(clk), .rst(rst),
        .i_in(fir1_i), .q_in(fir1_q),
        .cos_in(carrier_cos), .sin_in(carrier_sin),
        .in_valid(fir1_i_valid),
        .real_out(real_out1), .out_valid(real_out1_valid)
    );

endmodule