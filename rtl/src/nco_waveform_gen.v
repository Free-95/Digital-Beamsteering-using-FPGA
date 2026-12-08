// Phase-accumulator DDS: generates complex (I,Q) baseband samples, Q1.15
// fixed point for a commanded number of samples. One sample is produced 
// per clock cycle while running.
//
// Frequency formula (tone): phase_inc = round( (f_tone / f_sample) * 2^32 )
// Default TONE_PHASE_INC = 2^32 / 64 -> f_tone = f_sample/64 exactly,
// chosen so the output repeats bit-exactly every 64 samples.

module nco_waveform_gen #(
    parameter PHASE_WIDTH        = 32,
    parameter LUT_ADDR_WIDTH     = 10,
    parameter LUT_SIZE           = 1024,
    parameter [31:0] TONE_PHASE_INC        = 32'd67108864,  // 2^32/64 -> fs/64
    parameter [31:0] CHIRP_PHASE_INC_START = 32'd67108864,  // start freq = fs/64
    parameter [31:0] CHIRP_PHASE_STEP      = 32'd1048576    // tunable sweep rate
)(
    input        clk,
    input        rst,
    input        start,  
    input        waveform_sel,  // 0 = tone, 1 = chirp
    input [15:0] num_samples,   // samples to produce this run

    output reg signed [15:0] i_out,
    output reg signed [15:0] q_out,
    output reg               sample_valid,  // pulses once per output sample
    output reg               done           // pulses once, run complete
);

    reg [PHASE_WIDTH-1:0] phase_acc;
    reg [PHASE_WIDTH-1:0] phase_inc;
    reg [15:0]            sample_cnt;
    reg                   running;

    // Sine LUT, Q1.15, loaded from a precomputed .mem file
    reg [15:0] sine_lut [0:LUT_SIZE-1];
    initial $readmemh("sine_lut.mem", sine_lut);

    wire [LUT_ADDR_WIDTH-1:0] sin_addr = phase_acc[PHASE_WIDTH-1 -: LUT_ADDR_WIDTH];
    wire [LUT_ADDR_WIDTH:0]   cos_addr_ext = sin_addr + (LUT_SIZE/4);
    wire [LUT_ADDR_WIDTH-1:0] cos_addr = cos_addr_ext[LUT_ADDR_WIDTH-1:0]; // wraps mod LUT_SIZE

    always @(posedge clk) begin
        if (rst) begin
            phase_acc    <= 0;
            phase_inc    <= 0;
            sample_cnt   <= 0;
            running      <= 0;
            sample_valid <= 0;
            done         <= 0;
            i_out        <= 0;
            q_out        <= 0;
        end else begin
            sample_valid <= 0;
            done         <= 0;

            if (start && !running) begin
                phase_acc  <= 0;
                phase_inc  <= waveform_sel ? CHIRP_PHASE_INC_START : TONE_PHASE_INC;
                sample_cnt <= 0;
                running    <= 1;
            end else if (running) begin
                // Output the sample for the current phase_acc, then advance
                i_out        <= $signed(sine_lut[cos_addr]); // I = cosine
                q_out        <= $signed(sine_lut[sin_addr]); // Q = sine
                sample_valid <= 1;

                phase_acc <= phase_acc + phase_inc;
                if (waveform_sel)
                    phase_inc <= phase_inc + CHIRP_PHASE_STEP;

                if (sample_cnt == num_samples - 1) begin
                    running <= 0;
                    done    <= 1;
                end else begin
                    sample_cnt <= sample_cnt + 1;
                end
            end
        end
    end
endmodule
