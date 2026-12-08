% What it does:
%   1. Builds the 2x2 patch array 
%   2. Computes ideal steering weights for the base-case angle (az=45,
%      el=60 -> 30 deg off boresight) via phaseShift(), and plots the 
%      pattern.
%   3. Converts the 4 per-element (amplitude, phase) pairs into Q1.15
%      complex weights.
%   4. Sends 2 FPGA commands (run 1 = array elements 1&2, run 2 = 
%      array elements 3&4), captures each.

clear; clc;

port         = "COM13";
baud         = 115200;
freq         = 2400e6;      % carrier frequency
az_target    = 0;           % az steering angle (degrees)
el_target    = 30;          % el steering angle (degrees, 90 is boresight)
num_samples  = 256;
waveform_sel = 0;           % 0 = tone
capture_tag  = 'basecase';

%% Build the array
fprintf('\n--- Building array and computing base-case pattern ---\n');

[arrayObject, maxGain] = get_pattern_for_angle(az_target, el_target, freq);
fprintf('Base-case (az=%d, el=%d) max gain: %.4f dBi\n', az_target, el_target, maxGain);

ps = phaseShift(arrayObject, freq, [az_target el_target]);
amp = arrayObject.AmplitudeTaper(:); % column, matches ps's shape
fprintf('\nPer-element phase (deg) and amplitude used:\n');
disp(table((1:4)', amp, ps, 'VariableNames', {'Element','Amplitude','PhaseDeg'}));

%% Convert to Q1.15 complex weights
fprintf('\n--- Converting to Q1.15 complex weights ---\n');

w_re = zeros(4,1); w_im = zeros(4,1);
for k = 1:4
    w_re(k) = amp(k) * cosd(ps(k));
    w_im(k) = amp(k) * sind(ps(k));
end

q_re = zeros(4,1,'int16'); q_im = zeros(4,1,'int16');
for k = 1:4
    q_re(k) = q15(w_re(k));
    q_im(k) = q15(w_im(k));
end

fprintf('Element  re       im       q15(re)  q15(im)\n');
for k = 1:4
    fprintf('  %d     %7.4f  %7.4f   %6d   %6d\n', k, w_re(k), w_im(k), q_re(k), q_im(k));
end

%% Connect to FPGA
fprintf('\n--- Connecting to %s ---\n', port);
delete(instrfindall);
s = serialport(port, baud);
s.Timeout = 2;

%% Run 1 - array elements 1 & 2
fprintf('\n--- Run 1: array elements 1 & 2 ---\n');

pkt1 = build_command_packet(1, q_re(1), q_im(1), q_re(2), q_im(2), waveform_sel, num_samples, 1);
status1 = send_command_and_get_ack(s, pkt1);
if status1 == 0
    [cap1_elem1, cap1_elem2, phase_run1] = parse_response_packet(s, num_samples);
    fname1 = sprintf('capture_%s_elem1_elem2.mat', capture_tag);
    save(fname1, 'cap1_elem1', 'cap1_elem2', 'phase_run1', 'q_re', 'q_im', 'ps', 'amp', 'az_target', 'el_target', 'freq');
    fprintf('Run 1 OK, saved to %s (carrier phase at start_fire: %.2f deg)\n', fname1, phase_run1);

    figure('Name', 'Run 1: elements 1 & 2');
    plot(cap1_elem1); hold on; plot(cap1_elem2); grid on;
    legend('element 1', 'element 2');
    title('Run 1 captured waveforms');
else
    fprintf('Run 1 FAILED - FPGA returned an error ACK, check weight/num_samples values\n');
end

%% Run 2 - array elements 3 & 4
fprintf('\n--- Run 2: array elements 3 & 4 ---\n');

pkt2 = build_command_packet(1, q_re(3), q_im(3), q_re(4), q_im(4), waveform_sel, num_samples, 1);
status2 = send_command_and_get_ack(s, pkt2);
if status2 == 0
    [cap2_elem1, cap2_elem2, phase_run2] = parse_response_packet(s, num_samples);
    fname2 = sprintf('capture_%s_elem3_elem4.mat', capture_tag);
    save(fname2, 'cap2_elem1', 'cap2_elem2', 'phase_run2', 'q_re', 'q_im', 'ps', 'amp', 'az_target', 'el_target', 'freq');
    fprintf('Run 2 OK, saved to %s (carrier phase at start_fire: %.2f deg)\n', fname2, phase_run2);

    figure('Name', 'Run 2: elements 3 & 4');
    plot(cap2_elem1); hold on; plot(cap2_elem2); grid on;
    legend('element 3', 'element 4');
    title('Run 2 captured waveforms');
else
    fprintf('Run 2 FAILED - FPGA returned an error ACK, check weight/num_samples values\n');
end

clear s;

fprintf('Base-case capture complete.\n');
fprintf('Saved files: capture_%s_elem1_elem2.mat, capture_%s_elem3_elem4.mat\n', capture_tag, capture_tag);


%% Local functions
function arrayObject = build_array()
    obj = patchMicrostrip;
    obj.Substrate = dielectric('FR4');
    SubObject = design(obj, 2400e6);
    arrayObject = design(rectangularArray('Element', SubObject), 2400e6, SubObject);
    arrayObject.Element.Length = 0.026;
    arrayObject.Element.Width = 0.026;
    arrayObject.Element.Height = 0.0016;
    arrayObject.Element.Substrate.Thickness = 0.0016;
    arrayObject.Element.GroundPlaneLength = 0.04985;
    arrayObject.Element.GroundPlaneWidth = 0.04985;
    arrayObject.RowSpacing = 0.0625;
    arrayObject.ColumnSpacing = 0.0625;
end

function [arrayObject, maxGain] = get_pattern_for_angle(az, el, freq)
    arrayObject = build_array();
    show(arrayObject);
    layout(arrayObject);

    ps = phaseShift(arrayObject, freq, [az el]);
    arrayObject.PhaseShift = ps;
    arrayObject.AmplitudeTaper = ones(1,4);

    figure;
    pattern(arrayObject, freq);

    [pat, ~, ~] = pattern(arrayObject, freq); % outputs data
    maxGain = max(pat(:));
end