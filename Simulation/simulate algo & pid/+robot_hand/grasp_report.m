function [fingerTable,summary,fig] = grasp_report(results,g,cfg)
% Score object motion between support removal and the commanded opening.
caseCount = numel(results);
fingerTable = table;
summary = table;
fig = figure('Name','Grasp testcase comparison','Color','w','Position',[40 40 1480 960]);
panels = tiledlayout(fig,5,5,'TileSpacing','compact','Padding','compact');
ax = gobjects(3,5);
for f = 1:5
    for row = 1:3
        ax(row,f) = nexttile(panels,5*(row-1)+f);
        hold(ax(row,f),'on'); grid(ax(row,f),'on');
    end
    title(ax(1,f),cfg.fingers{f});
end
ylabel(ax(1,1),'Shaft (deg)');
ylabel(ax(2,1),'Normal force (N)');
ylabel(ax(3,1),'FSR (counts)');
slipAx = nexttile(panels,16,[2 3]);
hold(slipAx,'on'); grid(slipAx,'on');
ylabel(slipAx,'Displacement (mm)'); xlabel(slipAx,'Time (s)');
barAx = nexttile(panels,19,[2 2]);
stopAngles = nan(5,caseCount);
pal = lines(caseCount);

for k = 1:caseCount
    shape = g.cases{k};
    logs = results{k}.logsout;
    q = robot_hand.trace(logs,'shaft_deg');
    speed = robot_hand.trace(logs,'shaft_deg_s');
    fn = robot_hand.trace(logs,'contact_N');
    adc = robot_hand.trace(logs,'adc_counts');
    states = robot_hand.trace(logs,'controller_state');
    object = robot_hand.trace(logs,'object_m');
    rotation = robot_hand.trace(logs,'object_quaternion');
    support = robot_hand.trace(logs,'support_locked');
    releaseIndex = find(support.Values(:,1)==0,1);
    assert(~isempty(releaseIndex),'Support did not unlock in %s.',shape);
    unlock = support.Time(releaseIndex);
    before = object.Time <= unlock;
    initial = interp1(object.Time,object.Values,unlock,'linear');
    expectedCenter = g.center + strcmp(shape,'Cylinder')*g.cylinderOffset;
    assert(norm(initial-expectedCenter)<1e-4 && max(vecnorm(object.Values(before,:)-initial,2,2))<1e-4, ...
        'The %s fixture did not retain the expected initial pose.',shape);
    checkWindow = object.Time >= unlock & object.Time < g.openTime;
    delta = object.Values-initial;
    fall = -delta*g.up(:);
    displacement = vecnorm(delta,2,2);
    slip = max(0,max(fall(checkWindow)));
    escape = max(displacement(checkWindow));
    q0 = interp1(rotation.Time,rotation.Values,unlock,'linear');
    q0 = q0/norm(q0);
    mask = rotation.Time >= unlock & rotation.Time < g.openTime;
    qMobile = rotation.Values(mask,:);
    rotationDeg = 2*acosd(min(1,abs(qMobile*q0.')./vecnorm(qMobile,2,2)));
    held = slip <= g.dropLimit && escape <= g.escapeLimit;

    grab = fn.Time >= g.closeTime & fn.Time < g.openTime;
    peak = max(fn.Values(grab,:),[],1).';
    releaseForce = interp1(fn.Time,fn.Values,unlock,'linear').';
    finalAngle = interp1(q.Time,q.Values,unlock,'linear').';
    stopped = false(5,1);
    tStop = nan(5,1);
    latchAngle = nan(5,1);
    maxDepth = 0;
    initialDepth = 0;
    for f = 1:5
        entry = find(states.Values(:,f)==3 & states.Time < g.openTime,1);
        if ~isempty(entry)
            stopped(f) = true;
            tStop(f) = states.Time(entry);
            latchAngle(f) = interp1(q.Time,q.Values(:,f),tStop(f),'linear');
            sample = (tStop(f)+cfg.pwmPeriod:cfg.fsrPeriod:g.openTime-cfg.fsrPeriod).';
            if numel(sample) >= 5
                w = interp1(speed.Time,speed.Values(:,f),sample,'linear');
                still = find(conv(double(abs(w)<1),ones(5,1),'valid')==5,1);
                if ~isempty(still)
                    stopAngles(f,k) = interp1(q.Time,q.Values(:,f),sample(still+4),'linear');
                end
            end
        end
        for segment = ["Distal","Middle"]
            depth = robot_hand.trace(logs,cfg.fingers{f}+"_"+segment+"_depth_m");
            maxDepth = max(maxDepth,max(depth.Values(depth.Time<g.openTime)));
            initialDepth = max(initialDepth,depth.Values(1));
        end
        plot(ax(1,f),q.Time,q.Values(:,f),'Color',pal(k,:),'LineWidth',1.2,'DisplayName',shape);
        plot(ax(2,f),fn.Time,fn.Values(:,f),'Color',pal(k,:),'LineWidth',1.1);
        stairs(ax(3,f),adc.Time,adc.Values(:,f),'Color',pal(k,:));
    end
    for pad = 1:numel(g.palmRadii)
        depth = robot_hand.trace(logs,sprintf('Palm_Pad_%d_depth_m',pad));
        maxDepth = max(maxDepth,max(depth.Values(depth.Time<g.openTime)));
        initialDepth = max(initialDepth,depth.Values(1));
    end
    assert(initialDepth<g.blend,'The %s starts in excessive contact penetration.',shape);

    finger = string(cfg.fingers(:));
    testcase = repmat(string(shape),5,1);
    fingerTable = [fingerTable;table(testcase,finger,stopped,tStop,latchAngle,stopAngles(:,k),finalAngle, ...
        releaseForce,peak,peak*1000/9.81, ...
        'VariableNames',{'Testcase','Finger','ForceLimitHit','LatchTime_s','LatchAngle_deg','StopAngle_deg', ...
        'AngleAtUnlock_deg','ForceAtUnlock_N','PeakForce_N','PeakForce_gf'})]; %#ok<AGROW>
    summary = [summary;table(string(shape),unlock,nnz(stopped & tStop <= unlock),nnz(releaseForce>0.3), ...
        1000*slip,1000*escape,max(rotationDeg),1000*maxDepth,held, ...
        'VariableNames',{'Testcase','UnlockTime_s','StopsByUnlock','TipsInContactAtUnlock', ...
        'MaxAxialDrop_mm','MaxTotalSlip_mm','MaxRotation_deg','MaxProxyPenetration_mm','Retained'})]; %#ok<AGROW>

    plot(slipAx,object.Time(checkWindow),1000*fall(checkWindow),'LineWidth',1.5, ...
        'Color',pal(k,:),'DisplayName',[shape ' axial']);
    plot(slipAx,object.Time(checkWindow),1000*displacement(checkWindow),'--','LineWidth',1.1, ...
        'Color',pal(k,:),'DisplayName',[shape ' total']);
end

for f = 1:5
    for row = 1:3
        xlim(ax(row,f),[0 g.stopTime]);
        xline(ax(row,f),g.unlockTime,':','HandleVisibility','off');
        xline(ax(row,f),g.openTime,':','HandleVisibility','off');
    end
    yline(ax(3,f),g.threshold(f),'--');
    xlabel(ax(3,f),'Time (s)');
end
legend(ax(1,1),'Location','best');
legend(slipAx,'Location','best');
title(slipAx,'Object motion after support unlock');
bar(barAx,categorical(cfg.fingers,cfg.fingers),stopAngles);
ylabel(barAx,'Angle at force stop (deg)');
legend(barAx,g.cases,'Location','best');
grid(barAx,'on');
title(panels,'Robot-Hand | Box vs. cylinder');
end
