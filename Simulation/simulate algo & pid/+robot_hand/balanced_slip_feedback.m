function correction = balanced_slip_feedback(position,tilt,time,settings)
%#codegen
% Recover lateral grip drift using a palm-frame displacement sensor.
persistent filtered anchor
d = position(:)-settings(1:3).';
x = cos(tilt)*d(1)-sin(tilt)*d(3);
if isempty(filtered)
    filtered = 0;
    anchor = x;
end
previous = filtered;
filtered = filtered+0.22*(x-filtered);
if time < settings(4)
    anchor = filtered;
end
v = (filtered-previous)/settings(5);
correction = min(1.60,max(-1.60,settings(6)*(85*(filtered-anchor)+4.5*v)));
end
