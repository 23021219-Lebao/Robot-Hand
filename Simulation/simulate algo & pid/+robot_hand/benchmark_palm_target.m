function [targetADC,targetN,massG] = benchmark_palm_target(enabled,palmADC,cal)
%#codegen
% Capture the weight before finger contact changes the palm load.
persistent captured adc force mass
if isempty(captured)
    captured = false;
    adc = 0;
    force = 0;
    mass = 0;
end
if enabled && ~captured && palmADC > 0 && palmADC < 4095
    scale = cal(1);
    exponent = cal(2);
    divider = cal(3);
    measuredN = (scale/(divider*(4095/palmADC-1)))^(1/exponent);
    nominalN = (scale/(divider*(4095/cal(4)-1)))^(1/exponent);
    mass = 1000*measuredN/9.81;
    force = nominalN;
    if cal(8) ~= 0
        force = min(cal(7),max(cal(6),nominalN*measuredN/cal(5)));
    end
    adc = round(4095*divider/(divider+scale/force^exponent));
    captured = true;
end
targetADC = adc;
targetN = force;
massG = mass;
end
