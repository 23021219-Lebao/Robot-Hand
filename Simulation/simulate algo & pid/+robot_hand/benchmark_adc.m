function adc = benchmark_adc(force,cfg)
% Invert the same static divider curve used by FSR402 Sensor.
adc = round(4095*cfg.fsrFixedR ./ ...
    (cfg.fsrFixedR + cfg.fsrScale ./ max(force,1e-9).^cfg.fsrExponent));
adc(force<=0) = 0;
end
