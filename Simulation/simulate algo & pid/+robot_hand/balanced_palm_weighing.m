function [enabled,adc] = balanced_palm_weighing(forceN,time)
%#codegen
% The weighing gate uses ADC level and stability, with no known-mass input.
cal = CALIBRATION;
persistent filtered smoothADC stableSeconds ready
if isempty(filtered)
    filtered = 0;
    smoothADC = 0;
    stableSeconds = 0;
    ready = false;
end
filtered = filtered+0.15*(max(0,forceN)-filtered);
adc = round(4095*cal(3)/(cal(3)+cal(1)/max(filtered,1e-9)^cal(2)));
smoothADC = smoothADC+0.13*(adc-smoothADC);
stable = time>=0.30 && adc>=300 && abs(adc-smoothADC)<=max(12,0.018*adc);
if stable
    stableSeconds = stableSeconds+cal(4);
else
    stableSeconds = 0;
end
ready = ready || (time>=cal(5) && stableSeconds>=0.20);
enabled = ready;
end
