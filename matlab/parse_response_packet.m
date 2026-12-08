% Reads and validates the data response packet produced by 
% data_response_sender for `num_samples` captured samples per element, and 
% returns the two elements' real sample streams plus the free-running 
% carrier's phase (in degrees) at the moment this run's start_fire asserted.
%
% Data format:
%   [0] 0x55 (sync)
%   [1] 0x00 (status)
%   [2..5] carrier_phase_acc, little-endian (b0=LSB .. b3=MSB)
%   then, for i = 1..num_samples, 4 bytes per sample:
%     elem0_sample(i) low byte, elem0_sample(i) high byte,
%     elem1_sample(i) low byte, elem1_sample(i) high byte
%   (int16, Q1.15, little-endian)
%   [last] checksum = XOR of every byte above (sync, status, 4 phase bytes, 
%          and all 4*num_samples data bytes), not including the checksum 
%          byte itself
%
% num_samples must match exactly what was sent as num_samples in the
% command that triggered the run.
%
% Returns:
%   elem0, elem1       - num_samples-by-1 double column vectors, each
%                            sample converted from Q1.15 back to a real
%                            value in [-1, 1 - 2^-15]
%   carrier_phase_deg  - scalar double, 0-360 degrees

function [elem0, elem1, carrier_phase_deg] = parse_response_packet(s, num_samples)

    if num_samples < 1 || num_samples > 4096
        error('parse_response_packet:num_samples', ...
            'num_samples must be in [1, 4096] (got %d).', num_samples);
    end

    PHASE_FIELD_BYTES = 4;
    total_bytes = 2 + PHASE_FIELD_BYTES + 4 * num_samples + 1;
    raw = read(s, total_bytes, 'uint8');
    if numel(raw) < total_bytes
        error('parse_response_packet:timeout', ...
            'Timed out waiting for the data response (got %d of %d expected bytes).', ...
            numel(raw), total_bytes);
    end

    if raw(1) ~= 85 % 0x55
        error('parse_response_packet:badsync', ...
            'Data response sync byte mismatch: expected 0x55, got 0x%02X.', raw(1));
    end
    if raw(2) ~= 0
        error('parse_response_packet:badstatus', ...
            'Data response status byte mismatch: expected 0x00, got 0x%02X.', raw(2));
    end

    cks = uint8(0);
    for i = 1:(total_bytes - 1)
        cks = bitxor(cks, raw(i));
    end
    if raw(total_bytes) ~= cks
        error('parse_response_packet:badchecksum', ...
            'Data response checksum mismatch: expected 0x%02X, got 0x%02X. Data may be corrupted.', ...
            cks, raw(total_bytes));
    end

    % ---- carrier phase field (bytes 3..6, little-endian uint32) ----
    phase_raw = typecast(uint8([raw(3), raw(4), raw(5), raw(6)]), 'uint32');
    carrier_phase_deg = double(phase_raw) / 2^32 * 360;

    % ---- per-element sample data ----
    elem0_raw = zeros(num_samples, 1, 'int16');
    elem1_raw = zeros(num_samples, 1, 'int16');

    idx = 7; % raw(1:2) are sync/status, raw(3:6) are phase field
    for i = 1:num_samples
        elem0_raw(i) = typecast(uint8([raw(idx), raw(idx+1)]), 'int16');
        elem1_raw(i) = typecast(uint8([raw(idx+2), raw(idx+3)]), 'int16');
        idx = idx + 4;
    end

    elem0 = double(elem0_raw) / 32768;
    elem1 = double(elem1_raw) / 32768;
end