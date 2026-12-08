% Loads the base-case captures, extracts each element's achieved amplitude 
% and phase via FFT, and corrects for cross-run carrier drift using the 
% RTL phase-readback field.

clear; clc;

%% Load captures
d1 = load('capture_basecase_elem1_elem2.mat');  % cap1_elem1, cap1_elem2, phase_run1, ps, amp, az_target, el_target, freq
d2 = load('capture_basecase_elem3_elem4.mat');  % cap2_elem1, cap2_elem2, phase_run2, ...

ideal_phase_deg = d1.ps(:)';   % ideal reference from the capture
ideal_amp       = d1.amp(:)';
freq            = d1.freq;
az_target       = d1.az_target;
el_target       = d1.el_target;

%% FFT-based amplitude + phase extraction
[amp1, ph1] = fft_extract(d1.cap1_elem1);
[amp2, ph2] = fft_extract(d1.cap1_elem2);
[amp3, ph3] = fft_extract(d2.cap2_elem1);
[amp4, ph4] = fft_extract(d2.cap2_elem2);

%% Cross-run drift correction via RTL phase readback
run_drift_deg = d2.phase_run2 - d1.phase_run1;
fprintf('Carrier phase at run 1 start_fire: %.2f deg\n', d1.phase_run1);
fprintf('Carrier phase at run 2 start_fire: %.2f deg\n', d2.phase_run2);
fprintf('Run drift (run2 - run1): %.2f deg\n', run_drift_deg);

ph3_corrected = mod(ph3 - run_drift_deg, 360);
ph4_corrected = mod(ph4 - run_drift_deg, 360);

meas_amp       = [amp1, amp2, amp3, amp4];
meas_phase_deg = [ph1,  ph2,  ph3_corrected, ph4_corrected];

%% Compare relative phase
meas_phase_rel  = mod(meas_phase_deg - meas_phase_deg(1), 360);
ideal_phase_rel = mod(ideal_phase_deg - ideal_phase_deg(1), 360);

fprintf('\n--- Measured vs. ideal excitation (relative to element 1) ---\n');
disp(table((1:4)', ideal_amp', meas_amp', ideal_phase_rel', meas_phase_rel', ...
    'VariableNames', {'Element','IdealAmp','MeasuredAmp','IdealPhaseRelDeg','MeasuredPhaseRelDeg'}));

fprintf('Raw absolute phases (for reference - expect a constant offset from ideal due to FIR group delay):\n');
disp(table((1:4)', ideal_phase_deg', meas_phase_deg', ...
    'VariableNames', {'Element','IdealPhaseAbsDeg','MeasuredPhaseAbsDeg'}));

%% Rebuild array with measured excitation and plot
fprintf('\n--- Rebuilding array pattern from measured FPGA excitation ---\n');

arrayObject = build_array();
show(arrayObject);
layout(arrayObject);

arrayObject.PhaseShift = meas_phase_deg(:);   % column, matching phaseShift()'s output shape
arrayObject.AmplitudeTaper = meas_amp;

figure;
pattern(arrayObject, freq);
title(sprintf('Measured excitation pattern (az=%d, el=%d)', az_target, el_target));

[pat, ~, ~] = pattern(arrayObject, freq);
measuredMaxGain = max(pat(:));
fprintf('Measured-excitation max gain: %.4f dBi\n', measuredMaxGain);


%% Local functions
function [amp_val, phase_deg] = fft_extract(x)
    x = double(x);
    N = numel(x);
    X = fft(x);
    mag = abs(X(1:floor(N/2)+1));
    mag(1) = 0; % exclude DC
    [~, idx] = max(mag);
    amp_val   = 2 * abs(X(idx)) / N;
    phase_deg = mod(rad2deg(angle(X(idx))), 360);
end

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