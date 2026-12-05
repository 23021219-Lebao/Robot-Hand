function variables = benchmark_variables(b,cfg,g,scenario,variant,gains)
cfg.manualMode = 0;
cfg.controllerMode = scenario.mode;
cfg.stopTime = scenario.stopTime;
offset = [0 0 0];
if scenario.mode == 0
    angle = scenario.targets(:)*ones(1,5);
    force = zeros(size(scenario.targets));
    g.unlockTime = scenario.stopTime + b.ts;
    offset = [-1 0 0];
else
    angle = g.closeDeg;
    force = scenario.targets;
end
angleTimes = [0 scenario.times(1:size(angle,1))];
if g.weighOnPalm
    g.mass = scenario.mass;
    angle = [angle;zeros(1,5)];
    angleTimes = [0 g.closeTime g.openTime];
    variables.BenchmarkPalmCalibration = [cfg.fsrScale cfg.fsrExponent cfg.fsrFixedR ...
        cfg.threshold(1) b.palm.mass*9.81 cfg.fsrForceN double(variant~=4)];
end
variables.RH = cfg;
variables.Grasp = g;
variables.RH_trajectory = timeseries([zeros(1,5);angle],angleTimes);
variables.BenchmarkForceADC = timeseries([0 robot_hand.benchmark_adc(force,cfg)].', ...
    [0 scenario.times]);
variables.BenchmarkLoadTime = scenario.loadTime;
variables.BenchmarkLoadN = scenario.loadN;
variables.BenchmarkObjectOffset = offset;
variables.BenchmarkControl = [variant b.ts min(180,cfg.travelDeg) cfg.noLoadDegPerSec ...
    cfg.kpSpeed robot_hand.benchmark_adc(b.contactN,cfg) b.alphaADC b.alphaD ...
    b.forceDeadbandADC b.angleDeadband b.approachDegPerSec b.nearContactDegPerSec ...
    gains b.positionGains cfg.kpSpeed cfg.angleDeadband cfg.forceFilter cfg.noLoadDegPerSec ...
    cfg.approachADCFrac cfg.approachSpeed cfg.nearLimitSpeed g.reliefBandADC g.reliefSpeed];
end
