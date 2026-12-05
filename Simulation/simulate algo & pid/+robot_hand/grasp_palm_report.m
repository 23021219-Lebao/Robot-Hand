function [distribution,summary] = grasp_palm_report(results,g,cfg,outDir)
% Estimate one palm FSR under a common pad, using all three palm reactions.
channels = [string(cfg.fingers(:)); "Palm"];
weigh = isfield(g,'weighOnPalm') && g.weighOnPalm;
cal = [cfg.fsrScale cfg.fsrExponent cfg.fsrFixedR cfg.fsrV cfg.fsrForceN cfg.fsrWhiteADC];
fig = figure('Name','Fingertip and palm forces','Color','w','Position',[100 80 1320 870]);
tiles = tiledlayout(fig,numel(results),2,'TileSpacing','compact','Padding','compact');
distribution = table;
summary = table;
for k = 1:numel(results)
    logs = results{k}.logsout;
    shape = string(g.cases{k});
    tip = robot_hand.trace(logs,'contact_N');
    lock = robot_hand.trace(logs,'support_locked');
    unlock = lock.Time(find(lock.Values(:,1)==0,1));
    if weigh
        unlock = g.holdTime;
    end
    t = unique([tip.Time;unlock;g.openTime]);
    tipN = max(0,atTime(tip,t));
    palmPads = zeros(numel(t),numel(g.palmRadii));
    for j = 1:size(palmPads,2)
        trace = robot_hand.trace(logs,sprintf('Palm_Pad_%d_N',j));
        palmPads(:,j) = max(0,atTime(trace,t));
    end
    force = [tipN sum(palmPads,2)];
    grab = t>=g.closeTime & t<g.openTime;
    holdMask = t>=unlock & t<=g.openTime;
    atUnlock = force(t==unlock,:).';
    average = trapz(t(holdMask),force(holdMask,:),1).'/(g.openTime-unlock);
    peak = max(force(grab,:),[],1).';
    percentAtUnlock = 100*atUnlock/max(eps,sum(atUnlock));
    percentDuringHold = 100*average/max(eps,sum(average));
    distribution = [distribution;table(repmat(shape,6,1),channels,atUnlock,average,peak, ...
        percentAtUnlock,percentDuringHold,'VariableNames',{'Testcase','Sensor', ...
        'ForceAtUnlock_N','MeanHoldForce_N','PeakGraspForce_N', ...
        'ShareAtUnlock_pct','ShareDuringHold_pct'})]; %#ok<AGROW>

    adcTime = (0:cfg.fsrPeriod:g.stopTime).';
    palmForADC = interp1(t,force(:,6),adcTime,'linear');
    stream = RandStream('mt19937ar','Seed',4700+k);
    if weigh
        sensor = robot_hand.trace(logs,'palm_adc');
        palmADC = interp1(sensor.Time,sensor.Values,adcTime,'previous');
    else
        palmADC = robot_hand.fsr(palmForADC,randn(stream,size(adcTime)),cal);
    end
    adcAtUnlock = interp1(adcTime,palmADC,unlock,'previous');
    maxADC = max(palmADC(adcTime>=g.closeTime & adcTime<g.openTime));
    summary = [summary;table(shape,unlock,atUnlock(6),average(6),peak(6), ...
        adcAtUnlock,maxADC,sum(atUnlock(1:5)),sum(average(1:5)), ...
        'VariableNames',{'Testcase','UnlockTime_s','PalmAtUnlock_N','PalmMeanHold_N', ...
        'PalmPeakGrasp_N','PalmADCAtUnlock','PalmPeakADC','FiveTipsAtUnlock_N','FiveTipsMeanHold_N'})]; %#ok<AGROW>

    label = ["Time_s","Thumb_N","Index_N","Middle_N","Ring_N","Little_N","Palm_N"];
    timeline = array2table([adcTime interp1(t,force,adcTime,'linear')],'VariableNames',cellstr(label));
    timeline.Palm_ADC = palmADC;
    for j = 1:size(palmPads,2)
        timeline.(sprintf('PalmPad%d_N',j)) = interp1(t,palmPads(:,j),adcTime,'linear');
    end
    writetable(timeline,fullfile(outDir,lower(shape)+"_six_sensor_timeseries.csv"));

    ax = nexttile(tiles);
    plot(ax,t,force(:,1:5),'LineWidth',1.2);
    hold(ax,'on');
    plot(ax,t,force(:,6),':','Color',[0.1 0.1 0.1],'LineWidth',2);
    mark(ax,unlock,g.openTime,g.closeTime,weigh);
    ylabel(ax,'Normal force (N)'); xlabel(ax,'Time (s)');
    title(ax,shape+" | fingertip and palm loads");
    if k == 1
        legend(ax,channels,'Location','northoutside','NumColumns',3);
    end

    ax = nexttile(tiles);
    yyaxis(ax,'left');
    plot(ax,t,force(:,6),'LineWidth',1.5);
    ylabel(ax,'Palm normal force (N)');
    yyaxis(ax,'right');
    stairs(ax,adcTime,palmADC,'LineWidth',1.1);
    hold(ax,'on');
    yline(ax,300,'--','Test-script wake threshold');
    ylabel(ax,'Estimated palm FSR (ADC)');
    mark(ax,unlock,g.openTime,g.closeTime,weigh);
    xlabel(ax,'Time (s)');
    title(ax,shape+" | one palm FSR");
end
if weigh
    distribution.Properties.VariableNames{3} = 'ForceAtHoldStart_N';
    distribution.Properties.VariableNames{6} = 'ShareAtHoldStart_pct';
    keys = {'HoldStartTime_s','PalmAtHoldStart_N','PalmADCAtHoldStart','FiveTipsAtHoldStart_N'};
    summary.Properties.VariableNames([2 3 6 8]) = keys;
    title(tiles,'Weigh on palm first | then grasp');
else
    title(tiles,'Grasp force distribution | unlock and hold');
end
writetable(distribution,fullfile(outDir,'grasp_force_distribution.csv'));
writetable(summary,fullfile(outDir,'grasp_palm_summary.csv'));
exportgraphics(fig,fullfile(outDir,'grasp_force_with_palm.png'),'Resolution',150);
end

function v = atTime(trace,t)
v = interp1(trace.Time,trace.Values,min(trace.Time(end),max(trace.Time(1),t)),'linear');
end

function mark(ax,unlock,open,close,weigh)
if weigh
    xline(ax,close,':','Close','HandleVisibility','off');
    xline(ax,unlock,':','Hold','HandleVisibility','off');
else
    xline(ax,unlock,':','Unlock','HandleVisibility','off');
end
xline(ax,open,':','Open','HandleVisibility','off');
grid(ax,'on');
end
