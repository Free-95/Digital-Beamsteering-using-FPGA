// Q1.15 complex multiply: (i_in + j*q_in) * (w_re + j*w_im) -> (i_out + j*q_out)
// 2-cycle pipeline: stage1 computes the four partial products, stage2
// combines/shifts/saturates. out_valid lags in_valid by exactly 2 cycles.

module complex_multiplier (
    input               clk,
    input               rst,
    input signed [15:0] i_in,
    input signed [15:0] q_in,
    input signed [15:0] w_re,
    input signed [15:0] w_im,
    input               in_valid,

    output reg signed [15:0] i_out,
    output reg signed [15:0] q_out,
    output reg               out_valid
);

    // ---- Stage 1: four partial products (16x16 -> 32-bit signed) ----
    reg signed [31:0] p_ir, p_qi, p_ii, p_qr;
    reg               stage1_valid;

    always @(posedge clk) begin
        if (rst) begin
            p_ir         <= 0;
            p_qi         <= 0;
            p_ii         <= 0;
            p_qr         <= 0;
            stage1_valid <= 0;
        end else begin
            p_ir         <= i_in * w_re; // I * Wre
            p_qi         <= q_in * w_im; // Q * Wim
            p_ii         <= i_in * w_im; // I * Wim
            p_qr         <= q_in * w_re; // Q * Wre
            stage1_valid <= in_valid;
        end
    end

    // ---- Stage 2: combine (33-bit to avoid overflow), shift Q2.30->Q1.15, saturate ----
    wire signed [32:0] real_sum_w = p_ir - p_qi;
    wire signed [32:0] imag_sum_w = p_ii + p_qr;

    function automatic signed [15:0] saturate_q15(input signed [32:0] val_shifted);
        begin
            if (val_shifted > 33'sd32767)
                saturate_q15 = 16'sd32767;
            else if (val_shifted < -33'sd32768)
                saturate_q15 = -16'sd32768;
            else
                saturate_q15 = val_shifted[15:0];
        end
    endfunction

    always @(posedge clk) begin
        if (rst) begin
            i_out     <= 0;
            q_out     <= 0;
            out_valid <= 0;
        end else begin
            i_out     <= saturate_q15(real_sum_w >>> 15);
            q_out     <= saturate_q15(imag_sum_w >>> 15);
            out_valid <= stage1_valid;
        end
    end
endmodule
