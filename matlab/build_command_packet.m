% Builds the fixed 16-byte command packet matching cmd_parser's layout:
%   [0]  0xAA (sync)
%   [1]  opcode
%   [2:3]  weight0_re, little-endian int16 (Q1.15)
%   [4:5]  weight0_im, little-endian int16 (Q1.15)
%   [6:7]  weight1_re, little-endian int16 (Q1.15)
%   [8:9]  weight1_im, little-endian int16 (Q1.15)
%   [10] waveform_sel (0 = tone, 1 = chirp - nco_waveform_gen's 
%                      waveform_sel port is 1 bit wide)
%   [11:12] num_samples, little-endian uint16
%            must be in [1, 4096] - tx_system_top rejects 0 (would hang
%            the NCO's termination compare) and anything > 4096 (capture
%            buffer depth) as a command error, exactly like a checksum
%            failure.
%   [13] control (start bit: 1 begins a capture/transmit run, 0 is a
%        parameter-only update with no run)
%   [14] reserved (always 0)
%   [15] checksum = XOR of bytes 0..14
%
% Inputs w0_re/w0_im/w1_re/w1_im are int16 (Q1.15) - build them with
% q15(x) for a real-valued weight in [-1, 1).
%
% Returns pkt as a 1x16 uint8 row vector, ready to write to the serial
% port as-is.

function pkt = build_command_packet(opcode, w0_re, w0_im, w1_re, w1_im, ...
                                     waveform_sel, num_samples, control)

    if num_samples < 1 || num_samples > 4096
        error('build_command_packet:num_samples', ...
            'num_samples must be in [1, 4096] (got %d) - FPGA will reject anything outside this range as a command error.', ...
            num_samples);
    end

    pkt = zeros(1, 16, 'uint8');
    pkt(1) = uint8(170);    % 0xAA sync
    pkt(2) = uint8(opcode);

    pkt(3:4)  = int16_to_bytes_le(w0_re);
    pkt(5:6)  = int16_to_bytes_le(w0_im);
    pkt(7:8)  = int16_to_bytes_le(w1_re);
    pkt(9:10) = int16_to_bytes_le(w1_im);

    pkt(11) = uint8(waveform_sel);

    ns = uint16(num_samples);
    pkt(12) = uint8(bitand(ns, uint16(255)));
    pkt(13) = uint8(bitshift(ns, -8));

    pkt(14) = uint8(control);
    pkt(15) = uint8(0); % reserved

    cks = uint8(0);
    for i = 1:15
        cks = bitxor(cks, pkt(i));
    end
    pkt(16) = cks;
end

function b = int16_to_bytes_le(v)
    u = typecast(int16(v), 'uint8');
    b = u; % [lo, hi]
end
