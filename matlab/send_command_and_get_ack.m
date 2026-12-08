% Writes a 16-byte command packet (from build_command_packet) to the serial port 
% and reads back the 3-byte ACK:
%   [0] 0x55
%   [1] status: 0x00 = valid command, 0x01 = error (checksum failure OR
%       num_samples outside [1,4096] - top module treats both the same)
%   [2] checksum = 0x55 XOR status
%
% Returns status as a double (0 or 1).

function status = send_command_and_get_ack(s, pkt)
    write(s, pkt, 'uint8');

    ack = read(s, 3, 'uint8');
    if numel(ack) < 3
        error('send_command_and_get_ack:timeout', ...
            'Timed out waiting for the 3-byte ACK (got %d of 3 bytes). Check the connection and baud rate.', ...
            numel(ack));
    end

    if ack(1) ~= 85 % 0x55
        error('send_command_and_get_ack:badsync', ...
            'ACK sync byte mismatch: expected 0x55, got 0x%02X.', ack(1));
    end

    status = double(ack(2));
    expected_cks = bitxor(uint8(85), uint8(status));
    if ack(3) ~= expected_cks
        error('send_command_and_get_ack:badchecksum', ...
            'ACK checksum mismatch: expected 0x%02X, got 0x%02X.', expected_cks, ack(3));
    end

    if status ~= 0
        warning('send_command_and_get_ack:cmderror', ...
            'FPGA reported a command error (bad checksum, or num_samples outside [1,4096]).');
    end
end
