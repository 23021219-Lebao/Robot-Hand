function run = benchmark_run(model,b,cfg,g,scenario,variant,gains)
variables = robot_hand.benchmark_variables(b,cfg,g,scenario,variant,gains);
in = Simulink.SimulationInput(model);
for name = string(fieldnames(variables))'
    in = in.setVariable(name,variables.(name),'Workspace',model);
end
simOut = sim(in);
logs = simOut.logsout;
signals = {'Force','contact_N';'ADC','adc_counts';'FilteredADC','filtered_adc'; ...
    'Command','command_deg';'Angle','shaft_deg';'AngleReference','reference_deg'; ...
    'ApproachReference','approach_ref_deg';'State','controller_state'; ...
    'PWM','pwm_us';'Object','object_m';'Load','added_load_N'};
for k = 1:size(signals,1)
    run.(signals{k,1}) = robot_hand.trace(logs,signals{k,2});
end
run.Scenario = scenario;
run.Variant = variant;
run.Gains = gains;
run.Fingers = string(cfg.fingers);
run.Joints = struct;
if scenario.name ~= "Tuning"
    for f = 1:5
        for joint = 1:numel(cfg.joints{f})
            name = sprintf('%s_D%d_rad',cfg.fingers{f},joint);
            run.Joints.(name) = robot_hand.trace(logs,name);
        end
    end
end
run.Retained = NaN;
run.Slip_mm = NaN;
run.Drop_mm = NaN;
if scenario.mode == 1
    startTime = g.unlockTime;
    endTime = scenario.stopTime;
    if g.weighOnPalm
        startTime = g.holdTime;
        endTime = g.openTime;
    end
    take = run.Object.Time >= startTime & run.Object.Time <= endTime;
    start = interp1(run.Object.Time,run.Object.Values,startTime);
    delta = run.Object.Values(take,:)-start;
    run.Slip_mm = 1000*max(vecnorm(delta,2,2));
    run.Drop_mm = 1000*max(0,max(-delta*g.up(:)));
    run.Retained = double(run.Slip_mm <= 1000*g.escapeLimit && run.Drop_mm <= 1000*g.dropLimit);
end
if g.weighOnPalm
    run.PalmForce = robot_hand.trace(logs,'Palm_Pad_1_N');
    run.PalmADC = robot_hand.trace(logs,'palm_adc');
    run.PalmEnabled = robot_hand.trace(logs,'palm_grasp_enabled');
    run.PalmTarget = robot_hand.trace(logs,'palm_target_N');
    run.PalmTargetADC = robot_hand.trace(logs,'palm_target_ADC');
    run.PalmMass = robot_hand.trace(logs,'palm_mass_g');
end
end
