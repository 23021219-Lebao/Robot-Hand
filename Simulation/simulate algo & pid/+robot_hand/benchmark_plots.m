function benchmark_plots(b,data,shape)
% PNG figures for the report and editable MATLAB FIG siblings.
colors = [0.30 0.34 0.41; 0.04 0.35 0.70; 0.76 0.25 0.12];
if nargin == 2
    [fig,layout] = layoutFor(2,2,[100 100 1200 840]);
    cleanup = onCleanup(@() close(fig));
    properties = {'WorstPeakAboveRef_pct','PenalizedMeanSettle_s'};
    subtitles = {'Worst force above reference (%)','Mean settling time with timeout (s)'};
    for metric = 1:2
        for variant = 2:3
            m = data(data.VariantID==variant,:);
            ax = nexttile(layout);
            scatter3(ax,m.Kp,m.Ki,m.Kd,95,m.(properties{metric}),'filled', ...
                'MarkerEdgeColor',[0.15 0.15 0.15]);
            hold(ax,'on');
            best = m.Rank==1;
            plot3(ax,m.Kp(best),m.Ki(best),m.Kd(best),'kp','MarkerSize',17,'LineWidth',1.2);
            xlabel(ax,'K_p'); ylabel(ax,'K_i'); zlabel(ax,'K_d');
            title(ax,b.variants(variant) + " | " + subtitles{metric});
            pair = data.(properties{metric});
            if min(pair)<max(pair)
                clim(ax,[min(pair) max(pair)]);
            end
            grid(ax,'on'); colorbar(ax); view(ax,32,24);
        end
    end
    title(layout,'Force PID sweep | box and cylinder, 1.5 N per fingertip');
    savePlot(fig,b.outputDir,'pid_gain_sweep');
    return
end

s = data{1}.Scenario;
if s.mode == 1
    suffix = "tracking";
    if s.loadN > 0
        suffix = "disturbance";
    end
    name = lower(b.shapes(shape))+"_"+suffix;
    [fig,layout] = layoutFor(5,2,[100 100 1340 1120]);
    cleanup = onCleanup(@() close(fig));
    for finger = 1:5
        ax = nexttile(layout);
        hold(ax,'on');
        ref = stairs(ax,[0 s.times s.stopTime],[0 s.targets s.targets(end)],'k--','LineWidth',1.1);
        traces = plotTraces(ax,data,'Force',finger,colors,false);
        markEvents(ax,s);
        labelAxes(ax,data{1}.Fingers(finger), 'Force (N)',s);
        if finger == 1
            lgd = legend(ax,[ref traces],["Reference" b.variants],'Orientation','horizontal');
            lgd.Layout.Tile = 'south';
        end
        ax = nexttile(layout);
        hold(ax,'on');
        plotTraces(ax,data,'ADC',finger,colors,true);
        markEvents(ax,s);
        labelAxes(ax,data{1}.Fingers(finger),'FSR402 ADC counts',s);
    end
    title(layout,b.shapes(shape)+" | "+s.name+" | fingertip force and raw ADC");
    savePlot(fig,b.outputDir,name+"_force_adc");
    clear cleanup
else
    name = lower(b.shapes(shape))+"_position";
end

[fig,layout] = layoutFor(3,2,[100 100 1300 810]);
cleanup = onCleanup(@() close(fig));
for finger = 1:5
    ax = nexttile(layout);
    hold(ax,'on');
    if s.mode == 1
        traces = plotTraces(ax,data,'Command',finger,colors,true);
        names = b.variants;
        y = 'Commanded shaft angle (deg)';
    else
        ref = stairs(ax,[0 s.times s.stopTime],[0 s.targets s.targets(end)],'k--','LineWidth',1.1);
        traces = [ref plotTraces(ax,data,'Angle',finger,colors,false)];
        names = ["Reference" b.variants];
        y = 'Shaft angle (deg)';
    end
    markEvents(ax,s);
    labelAxes(ax,data{1}.Fingers(finger),y,s);
    if finger == 1
        lgd = legend(ax,traces,names,'Orientation','horizontal');
        lgd.Layout.Tile = 'south';
    end
end
title(layout,b.shapes(shape)+" | "+s.name+" | MG996R shaft angles");
savePlot(fig,b.outputDir,name+"_servo_angles");
end

function lines = plotTraces(ax,data,signal,finger,colors,discrete)
lines = gobjects(1,numel(data));
for k = 1:numel(data)
    trace = data{k}.(signal);
    if discrete
        lines(k) = stairs(ax,trace.Time,trace.Values(:,finger),'Color',colors(k,:),'LineWidth',1.1);
    else
        lines(k) = plot(ax,trace.Time,trace.Values(:,finger),'Color',colors(k,:),'LineWidth',1.1);
    end
end
end

function markEvents(ax,s)
if s.loadN > 0
    xline(ax,s.loadTime,':',sprintf('+%.2f N',s.loadN),'HandleVisibility','off', ...
        'Color',[0.25 0.25 0.25],'LabelVerticalAlignment','middle');
end
end

function labelAxes(ax,name,y,s)
title(ax,name);
xlabel(ax,'Time (s)'); ylabel(ax,y);
xlim(ax,[0 s.stopTime]); grid(ax,'on'); box(ax,'on');
end

function [fig,layout] = layoutFor(rows,columns,position)
fig = figure('Visible','off','Color','white','Position',position);
layout = tiledlayout(fig,rows,columns,'TileSpacing','compact','Padding','compact');
end

function savePlot(fig,out,name)
exportgraphics(fig,fullfile(out,name+".png"),'Resolution',300);
savefig(fig,fullfile(out,name+".fig"));
end
