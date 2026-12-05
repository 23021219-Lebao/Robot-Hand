function [metrics, fig] = report(logs,cfg)
shaft = robot_hand.trace(logs,'shaft_deg');
ref = robot_hand.trace(logs,'reference_deg');
speed = robot_hand.trace(logs,'shaft_deg_s');
force = robot_hand.trace(logs,'contact_N');
adc = robot_hand.trace(logs,'adc_counts');
filtered = robot_hand.trace(logs,'filtered_adc');
state = robot_hand.trace(logs,'controller_state');

% Resample uniformly so solver refinement near contact cannot bias RMSE.
t = (0:cfg.fsrPeriod:cfg.stopTime).';
actual = onGrid(shaft,t,'linear');
target = onGrid(ref,t,'previous');
rmse = sqrt(mean((target-actual).^2,1)).';
closeDelay = nan(5,1);
closeTo90 = nan(5,1);
openDelay = nan(5,1);
openTo90 = nan(5,1);
for f = 1:5
    if cfg.manualMode == 0 && cfg.closeDeg(f) >= 1
        [closeDelay(f),closeTo90(f)] = response(t,actual(:,f),cfg.closeTime,cfg.releaseTime,cfg.closeDeg(f));
        [openDelay(f),openTo90(f)] = response(t,actual(:,f),cfg.releaseTime,cfg.stopTime,0);
    end
end
peak = max(force.Values,[],1).';
hits = any(state.Values == 3,1).';
limitN = (cfg.fsrScale ./ (cfg.fsrFixedR.*(4095./cfg.threshold(:)-1))).^(1/cfg.fsrExponent);
overshootN = max(0,peak-limitN);
forceHoldDelay = nan(5,1);
for f = 1:5
    firstHold = find(state.Values(:,f)==3,1);
    if ~isempty(firstHold) && cfg.manualMode == 0
        forceHoldDelay(f) = state.Time(firstHold)-cfg.closeTime;
    end
end
metrics = table(cfg.fingers(:),rmse,closeDelay,closeTo90,openDelay,openTo90,peak, ...
    peak*1000/9.81,limitN,overshootN,forceHoldDelay,hits, ...
    'VariableNames',{'Finger','RMSE_deg','CloseDelay05_s','CloseTo90_s', ...
    'OpenDelay05_s','OpenTo90_s','PeakForce_N','PeakForce_gf','IdealForceLimit_N', ...
    'ForceOvershoot_N','ForceHoldDelay_s','ForceLimitHit'});

fig = figure('Name','Robot Hand | Grasp and Release','Color','w','Position',[70 60 1400 920]);
tiles = tiledlayout(fig,4,5,'TileSpacing','compact','Padding','compact');
for f = 1:5
    ax = nexttile(tiles,f);
    stairs(ax,t,target(:,f),'--','LineWidth',1); hold(ax,'on');
    plot(ax,t,actual(:,f),'LineWidth',1.2);
    title(ax,cfg.fingers{f}); grid(ax,'on');
    if f == 1
        ylabel(ax,'Angle (deg)');
        legend(ax,{'Requested','Actual'},'Location','best');
    end

    ax = nexttile(tiles,5+f);
    plot(ax,speed.Time,speed.Values(:,f),'LineWidth',1.1); grid(ax,'on');
    if f == 1
        ylabel(ax,'Speed (deg/s)');
    end

    ax = nexttile(tiles,10+f);
    plot(ax,force.Time,force.Values(:,f),'LineWidth',1.1); grid(ax,'on');
    if f == 1
        ylabel(ax,'Contact (N)');
    end

    ax = nexttile(tiles,15+f);
    stairs(ax,adc.Time,adc.Values(:,f),'Color',[0.65 0.65 0.65]); hold(ax,'on');
    stairs(ax,filtered.Time,filtered.Values(:,f),'LineWidth',1.1);
    yline(ax,cfg.threshold(f),'--'); grid(ax,'on');
    xlabel(ax,'Time (s)');
    if f == 1
        ylabel(ax,'ADC (counts)');
        legend(ax,{'Raw','Filtered','Threshold'},'Location','best');
    end
end
title(tiles,'Robot-Hand grasp and release');
end

function values = onGrid(trace,t,method)
query = min(trace.Time(end),max(trace.Time(1),t));
values = interp1(trace.Time,trace.Values,query,method);
end

function [delay,to90] = response(t,angle,startTime,endTime,target)
delay = NaN;
to90 = NaN;
baseline = interp1(t,angle,startTime,'linear');
stroke = target-baseline;
if abs(stroke) < 1
    return
end
window = t >= startTime & t <= endTime;
time = t(window)-startTime;
travel = (angle(window)-baseline)/stroke;
i05 = find(travel >= 0.05,1);
i90 = find(travel >= 0.90,1);
if ~isempty(i05)
    delay = time(i05);
end
if ~isempty(i90)
    to90 = time(i90);
end
end
