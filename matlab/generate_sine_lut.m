% Generates sine_lut.mem: a 1024-entry Q1.15 sine table in hex, one value
% per line, for $readmemh in nco_waveform_gen

N = 1024;
n = (0:N-1)';
theta = 2*pi*n/N;
amp = sin(theta);

q15 = round(amp * 32767);
q15(q15 > 32767)  = 32767;
q15(q15 < -32768) = -32768;

% two's complement 16-bit hex representation
q15_u16 = uint16(mod(q15, 65536));

fid = fopen('sine_lut.mem', 'w');
for i = 1:N
    fprintf(fid, '%04X\n', q15_u16(i));
end
fclose(fid);
