% q15 - convert a real value in [-1, 1) to a Q1.15 fixed-point int16,
% matching the FPGA's fixed-point format (16-bit signed, 
% 1 sign + 15 fractional bits, scale = 2^15 = 32768).
%
% Accepts a scalar or an array; returns int16 the same size as x.

function v = q15(x)
    v = int16(round(x * 32768));
end
