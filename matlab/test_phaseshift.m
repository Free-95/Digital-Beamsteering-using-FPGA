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

ao = build_array();
show(ao);
layout(ao);
ao.PhaseShift = phaseShift(ao, 2400e6, [0, 60]);
ao.AmplitudeTaper = ones(1,4);
pattern(ao, 2400e6);

figure;
ao = build_array(); % Object creation for the second time
show(ao);
figure;
layout(ao);
ao.PhaseShift = phaseShift(ao, 2400e6, [0, 90]);
ao.AmplitudeTaper = ones(1,4);
pattern(ao, 2400e6);

% function [arrayObject, maxGain] = get_pattern_for_angle(az, el, freq)
%     arrayObject = build_array();      % fresh object, every single time
%     show(arrayObject);
%     layout(arrayObject);
% 
%     ps = phaseShift(arrayObject, freq, [az el]);
%     disp(ps);
%     arrayObject.PhaseShift = ps;
%     arrayObject.AmplitudeTaper = ones(1,4);
% 
%     figure;
%     pattern(arrayObject, freq);            % no outputs -> draws the plot
% 
%     [pat, ~, ~] = pattern(arrayObject, freq);  % with outputs -> returns data, no plot
%     maxGain = max(pat(:));
% end
% 
% [a1, g1] = get_pattern_for_angle(0, 60, 2400e6);
% ps1 = phaseShift(a1, 2400e6, [0 60]);
% disp([ps1])
% disp([g1])

% [a2, g2] = get_pattern_for_angle(0, 90, 2400e6);
% ps2 = phaseShift(a2, 2400e6, [0 90]);
% disp([ps2])
% disp([g2])