function samples = grasp_timeseries(logs,g,cfg)
% Sample the native logs on the FSR clock. MAT outputs retain solver samples.
t = (0:cfg.fsrPeriod:g.stopTime).';
q = atTime(logs,'shaft_deg',t,'linear');
fn = atTime(logs,'contact_N',t,'linear');
adc = atTime(logs,'adc_counts',t,'previous');
state = atTime(logs,'controller_state',t,'previous');
pos = atTime(logs,'object_m',t,'linear');
support = atTime(logs,'support_locked',t,'previous');
atUnlock = atTime(logs,'object_m',g.unlockTime,'linear');
d = pos-atUnlock;
move = t >= g.unlockTime;
samples = table(t,logical(support),1000*pos(:,1),1000*pos(:,2),1000*pos(:,3), ...
    1000*vecnorm(d,2,2).*move,-1000*(d*g.up(:)).*move, ...
    'VariableNames',{'Time_s','SupportLocked','ObjectX_mm','ObjectY_mm','ObjectZ_mm', ...
    'TotalDisplacement_mm','AxialDrop_mm'});
for f = 1:5
    name = cfg.fingers{f};
    samples.([name '_shaft_deg']) = q(:,f);
    samples.([name '_normal_N']) = fn(:,f);
    samples.([name '_normal_gf']) = fn(:,f)*1000/9.81;
    samples.([name '_ADC']) = adc(:,f);
    samples.([name '_state']) = state(:,f);
end
end

function data = atTime(logs,name,t,method)
trace = robot_hand.trace(logs,name);
data = interp1(trace.Time,trace.Values,min(trace.Time(end),max(trace.Time(1),t)),method);
end
