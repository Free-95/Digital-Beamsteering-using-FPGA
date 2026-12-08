// Digital up-conversion mixer: real_out = I*cos - Q*sin, i.e. the real part
// of (I + j*Q) * (cos + j*sin)

module duc_mixer (
    input               clk,
    input               rst,
    input signed [15:0] i_in,
    input signed [15:0] q_in,
    input signed [15:0] cos_in,
    input signed [15:0] sin_in,
    input               in_valid,

    output reg signed [15:0] real_out,
    output reg               out_valid
);

    reg signed [31:0] p_icos, p_qsin;
    reg               stage1_valid;

    always @(posedge clk) begin
        if (rst) begin
            p_icos       <= 0;
            p_qsin       <= 0;
            stage1_valid <= 0;
        end else begin
            p_icos       <= i_in * cos_in;
            p_qsin       <= q_in * sin_in;
            stage1_valid <= in_valid;
        end
    end

    wire signed [32:0] diff_w = p_icos - p_qsin;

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
            real_out  <= 0;
            out_valid <= 0;
        end else begin
            real_out  <= saturate_q15(diff_w >>> 15);
            out_valid <= stage1_valid;
        end
    end
endmodule
