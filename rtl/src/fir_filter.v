// Generic parallel FIR filter, Q1.15 fixed point. Coefficients loaded from
// a .mem file via $readmemh 
//
// Direct form: y[n] = sum_k coeffs[k] * delay_line[k], where delay_line[0]
// is the newest sample and delay_line[NUM_TAPS-1] the oldest

module fir_filter #(
    parameter NUM_TAPS   = 15,
    parameter COEFF_FILE = "fir_coeffs.mem"
)(
    input                    clk,
    input                    rst,
    input      signed [15:0] sample_in,
    input                    in_valid,
    output reg signed [15:0] sample_out,
    output reg               out_valid
);

    reg signed [15:0] coeffs [0:NUM_TAPS-1];
    initial $readmemh(COEFF_FILE, coeffs);

    reg signed [15:0] delay_line [0:NUM_TAPS-1];
    integer i;

    always @(posedge clk) begin
        if (rst) begin
            for (i = 0; i < NUM_TAPS; i = i + 1)
                delay_line[i] <= 0;
        end else if (in_valid) begin
            delay_line[0] <= sample_in;
            for (i = 1; i < NUM_TAPS; i = i + 1)
                delay_line[i] <= delay_line[i-1];
        end
    end

    // ---- Stage A: per-tap products ----
    reg signed [31:0] products [0:NUM_TAPS-1];
    reg               stageA_valid;

    always @(posedge clk) begin
        if (rst) begin
            for (i = 0; i < NUM_TAPS; i = i + 1)
                products[i] <= 0;
            stageA_valid <= 0;
        end else begin
            for (i = 0; i < NUM_TAPS; i = i + 1)
                products[i] <= delay_line[i] * coeffs[i];
            stageA_valid <= in_valid;
        end
    end

    // ---- Stage B: pipelined pairwise-reduction sum tree ----
    // LEVELS = ceil(log2(NUM_TAPS)): number of registered reduction stages
    // needed to combine NUM_TAPS products down to a single sum, one pair
    // of adds deep per stage (e.g. NUM_TAPS=15 -> LEVELS=4: 15->8->4->2->1).
    function automatic integer clog2;
        input integer value;
        integer v;
        begin
            v = value - 1;
            for (clog2 = 0; v > 0; clog2 = clog2 + 1)
                v = v >> 1;
        end
    endfunction

    localparam LEVELS      = clog2(NUM_TAPS);
    localparam TREE_WIDTH  = 40; // 32-bit products + headroom for up to 16 levels of growth

    reg signed [TREE_WIDTH-1:0] level1 [0:7];
    reg signed [TREE_WIDTH-1:0] level2 [0:7];
    reg signed [TREE_WIDTH-1:0] level3 [0:7];
    reg signed [TREE_WIDTH-1:0] level4 [0:7];
    reg v1, v2, v3, v4;

    genvar gi;

    // ---- Level 1: NUM_TAPS products -> ceil(NUM_TAPS/2) partial sums ----
    generate
    if (LEVELS >= 1) begin : gen_level1
        localparam CNT0 = NUM_TAPS;
        localparam CNT1 = (CNT0 + 1) / 2;
        for (gi = 0; gi < CNT1; gi = gi + 1) begin : gen_cell
            if (2*gi + 1 < CNT0) begin : paired
                always @(posedge clk) begin
                    if (rst) level1[gi] <= 0;
                    else     level1[gi] <= products[2*gi] + products[2*gi+1];
                end
            end else begin : leftover
                always @(posedge clk) begin
                    if (rst) level1[gi] <= 0;
                    else     level1[gi] <= products[2*gi]; // sign-extends into the wider reg
                end
            end
        end
        always @(posedge clk) begin
            if (rst) v1 <= 0;
            else     v1 <= stageA_valid;
        end
    end
    endgenerate

    // ---- Level 2 ----
    generate
    if (LEVELS >= 2) begin : gen_level2
        localparam CNT1 = (NUM_TAPS + 1) / 2;
        localparam CNT2 = (CNT1 + 1) / 2;
        for (gi = 0; gi < CNT2; gi = gi + 1) begin : gen_cell
            if (2*gi + 1 < CNT1) begin : paired
                always @(posedge clk) begin
                    if (rst) level2[gi] <= 0;
                    else     level2[gi] <= level1[2*gi] + level1[2*gi+1];
                end
            end else begin : leftover
                always @(posedge clk) begin
                    if (rst) level2[gi] <= 0;
                    else     level2[gi] <= level1[2*gi];
                end
            end
        end
        always @(posedge clk) begin
            if (rst) v2 <= 0;
            else     v2 <= v1;
        end
    end
    endgenerate

    // ---- Level 3 ----
    generate
    if (LEVELS >= 3) begin : gen_level3
        localparam CNT2 = ((NUM_TAPS + 1) / 2 + 1) / 2;
        localparam CNT3 = (CNT2 + 1) / 2;
        for (gi = 0; gi < CNT3; gi = gi + 1) begin : gen_cell
            if (2*gi + 1 < CNT2) begin : paired
                always @(posedge clk) begin
                    if (rst) level3[gi] <= 0;
                    else     level3[gi] <= level2[2*gi] + level2[2*gi+1];
                end
            end else begin : leftover
                always @(posedge clk) begin
                    if (rst) level3[gi] <= 0;
                    else     level3[gi] <= level2[2*gi];
                end
            end
        end
        always @(posedge clk) begin
            if (rst) v3 <= 0;
            else     v3 <= v2;
        end
    end
    endgenerate

    // ---- Level 4 ----
    generate
    if (LEVELS >= 4) begin : gen_level4
        localparam CNT3 = (((NUM_TAPS + 1) / 2 + 1) / 2 + 1) / 2;
        localparam CNT4 = (CNT3 + 1) / 2;
        for (gi = 0; gi < CNT4; gi = gi + 1) begin : gen_cell
            if (2*gi + 1 < CNT3) begin : paired
                always @(posedge clk) begin
                    if (rst) level4[gi] <= 0;
                    else     level4[gi] <= level3[2*gi] + level3[2*gi+1];
                end
            end else begin : leftover
                always @(posedge clk) begin
                    if (rst) level4[gi] <= 0;
                    else     level4[gi] <= level3[2*gi];
                end
            end
        end
        always @(posedge clk) begin
            if (rst) v4 <= 0;
            else     v4 <= v3;
        end
    end
    endgenerate

    // Select the final level's single remaining entry as the full sum, based on LEVELS
    wire signed [TREE_WIDTH-1:0] tree_sum_w =
        (LEVELS == 0) ? {{(TREE_WIDTH-32){products[0][31]}}, products[0]} :
        (LEVELS == 1) ? level1[0] : (LEVELS == 2) ? level2[0] : (LEVELS == 3) ? level3[0] : level4[0];

    wire tree_valid_w =
        (LEVELS == 0) ? stageA_valid : (LEVELS == 1) ? v1 : (LEVELS == 2) ? v2 : (LEVELS == 3) ? v3 : v4;

    // ---- Stage C: shift Q-format down and saturate, then register ----
    function automatic signed [15:0] saturate_q15(input signed [TREE_WIDTH-1:0] val_shifted);
        begin
            if (val_shifted > 40'sd32767)
                saturate_q15 = 16'sd32767;
            else if (val_shifted < -40'sd32768)
                saturate_q15 = -16'sd32768;
            else
                saturate_q15 = val_shifted[15:0];
        end
    endfunction

    always @(posedge clk) begin
        if (rst) begin
            sample_out <= 0;
            out_valid  <= 0;
        end else begin
            sample_out <= saturate_q15(tree_sum_w >>> 15);
            out_valid  <= tree_valid_w;
        end
    end
endmodule
