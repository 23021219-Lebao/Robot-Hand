function [enabled,adc] = palm_weighing(forceN,time)
%#codegen
% PARAMETERS is substituted by the model builder.
settings = PARAMETERS;
expected = settings(9);
persistent count ready filtered
if isempty(count)
    count = 0;
    ready = false;
    filtered = 0;
end
filtered = filtered + 0.15*(max(0,forceN)-filtered);
resistance = settings(1)/max(filtered,1e-9)^settings(2);
adc = round(4095*settings(3)/(settings(3)+resistance));
if time >= 0.30 && abs(filtered-expected) <= 0.25*expected
    count = count+1;
else
    count = 0;
end
ready = ready || count >= ceil(0.20/settings(11));
enabled = ready && time >= settings(10);
end
