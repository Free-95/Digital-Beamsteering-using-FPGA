% Designs a 15-tap low-pass FIR and exports it as fir_coeffs.mem 
% in Q1.15 hex, one value per line, for $readmemh in fir_filter

N  = 15;        % number of taps
fs = 100e6;     % sample rate 
fc = 10e6;      % low-pass cutoff

b = fir1(N-1, fc/(fs/2));   % normalized cutoff = fc/(fs/2)

q15 = round(b * 32767);
q15(q15 > 32767)  = 32767;
q15(q15 < -32768) = -32768;

q15_u16 = uint16(mod(q15, 65536));

fid = fopen('fir_coeffs.mem', 'w');
for i = 1:N
    fprintf(fid, '%04X\n', q15_u16(i));
end
fclose(fid);
