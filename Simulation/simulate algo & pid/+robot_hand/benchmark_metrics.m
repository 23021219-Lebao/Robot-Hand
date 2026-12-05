function metrics = benchmark_metrics(run)
% Evaluate each finger and step on solver timestamps. Report time relative to each event.
s = run.Scenario;
events = s.times;
target = s.targets;
if s.loadN > 0
    events(end+1) = s.loadTime;
    target(end+1) = target(end);
end
signal = run.Force;
quantity = "Force_N";
if s.mode == 0
    signal = run.Angle;
    quantity = "Angle_deg";
end
metrics = table;
for step = 1:numel(events)
    t0 = events(step);
    t1 = s.stopTime;
    if step < numel(events)
        t1 = events(step+1);
    end
    disturbance = s.loadN > 0 && t0 == s.loadTime;
    [t,y] = segment(signal,t0,t1,'linear');
    [cmdTime,cmd] = segment(run.Command,t0,t1,'previous');
    [pwmTime,pwm] = segment(run.PWM,t0,t1,'previous');
    active = run.State.Time >= t0 & run.State.Time < t1;
    for f = 1:5
        ref = target(step);
        response = y(:,f);
        error = ref-response;
        change = ref-response(1);
        minimumBand = 0.05;
        if s.mode == 0
            minimumBand = 0.5;
        end
        tolerance = max(minimumBand,0.05*abs(ref));
        rise = NaN;
        overshoot = NaN;
        if ~disturbance && abs(change) > tolerance
            progress = (response-response(1))/change;
            crossing10 = crossing(t,progress,0.10);
            crossing90 = crossing(t,progress,0.90);
            rise = crossing90-crossing10;
            overshoot = 100*max(0,max(sign(change)*(response-ref)))/abs(change);
        end
        settled = NaN;
        lastOutside = find(abs(error) > tolerance,1,'last');
        index = 1;
        if ~isempty(lastOutside)
            index = lastOutside+1;
        end
        if index <= numel(t) && t(end)-t(index) >= 0.25-1e-8
            settled = t(index)-t0;
        end
        [tailTime,tail] = segment(signal,t1-0.25,t1,'linear');
        ess = ref-trapz(tailTime,tail(:,f))/(tailTime(end)-tailTime(1));
        peakAbove = max(0,max(response-ref));
        tv = sum(abs(diff(cmd(:,f))));
        % Include jumps at the event start and exclude jumps at the next event.
        tv = tv + abs(cmd(1,f)-prior(run.Command,t0,f));
        pwmTV = sum(abs(diff(pwm(:,f)))) + abs(pwm(1,f)-prior(run.PWM,t0,f));
        assert(all(diff(cmdTime)>0) && all(diff(pwmTime)>0),'Invalid control sample order.');
        atContact = find(active & run.State.Values(:,f)==3,1);
        reachedForceMode = ~isempty(atContact);
        approachError = NaN;
        if s.mode == 1 && step == 1
            free = run.ApproachReference.Time >= t0 & run.ApproachReference.Time < t1;
            if reachedForceMode
                free = free & run.ApproachReference.Time < run.State.Time(atContact);
            end
            q = interp1(run.Angle.Time,run.Angle.Values(:,f),run.ApproachReference.Time(free));
            approachError = sqrt(mean((run.ApproachReference.Values(free,f)-q).^2));
        end
        metrics = [metrics;table(s.name,run.Fingers(f),quantity,step,t0,t1,ref,rise,settled, ...
            overshoot,peakAbove,100*peakAbove/abs(ref),ess,trapz(t,abs(error)), ...
            trapz(t,(t-t0).*abs(error)),tv,pwmTV,response(1),max(abs(response-response(1))), ...
            reachedForceMode,approachError,run.Retained,run.Slip_mm,run.Drop_mm, ...
            'VariableNames',{'Scenario','Finger','Quantity','Step','Start_s','End_s','Reference', ...
            'Rise_s','Settle_s','Overshoot_pct','PeakAboveRef','PeakAboveRef_pct','SteadyError', ...
            'IAE','ITAE','CommandTV_deg','PWM_TV_us','InitialValue','PeakChange', ...
            'ForceModeReached','ApproachRMSE_deg','Retained','Slip_mm','AxialDrop_mm'})]; %#ok<AGROW>
    end
end
end

function [t,y] = segment(trace,a,b,method)
% A command jump on the next step belongs to that step alone.
inside = trace.Time > a & trace.Time < b;
t = [a;trace.Time(inside);b];
query = [a;b];
if strcmp(method,'previous')
    query(2) = b-8*eps(b);
end
edge = interp1(trace.Time,trace.Values,min(trace.Time(end),max(trace.Time(1),query)),method);
y = [edge(1,:);trace.Values(inside,:);edge(2,:)];
end

function before = prior(trace,time,finger)
idx = find(trace.Time < time,1,'last');
if isempty(idx)
    idx = 1;
end
before = trace.Values(idx,finger);
end

function time = crossing(t,y,value)
idx = find(y>=value,1);
if isempty(idx)
    time = NaN;
elseif idx == 1
    time = t(1);
else
    time = interp1(y(idx-1:idx),t(idx-1:idx),value);
end
end
