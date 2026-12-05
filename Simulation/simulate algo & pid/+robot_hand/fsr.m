function [adc, voltage, resist] = fsr(force, noise, settings)
%#codegen
% Divider response, load-dependent white ADC noise and 12-bit quantization.
scale = settings(1);
exponent = settings(2);
fixedR = settings(3);
vRef = settings(4);
fLow = settings(5);
fHigh = settings(6);
sigmaLow = settings(7);
sigmaHigh = settings(8);
adc = zeros(numel(force),1);
voltage = zeros(numel(force),1);
resist = zeros(numel(force),1);
for f = 1:numel(force)
    loadN = max(0,force(f));
    resist(f) = scale/max(loadN,1e-9)^exponent;
    voltage(f) = vRef*fixedR/(fixedR+resist(f));
    weight = min(1,max(0,(loadN-fLow)/(fHigh-fLow)));
    sigma = sigmaLow + weight*(sigmaHigh-sigmaLow);
    adc(f) = min(4095,max(0,round(4095*voltage(f)/vRef + sigma*noise(f))));
end
end
