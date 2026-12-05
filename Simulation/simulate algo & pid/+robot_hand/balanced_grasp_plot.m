function balanced_grasp_plot(data,cad,cfg,shape,outDir)
fig = figure('Visible','off','Color','w','Position',[100 100 1280 900]);
cleanup = onCleanup(@() close(fig));
layout = tiledlayout(fig,4,2,'TileSpacing','compact','Padding','compact');
blue = [0.04 0.35 0.70];
brick = [0.72 0.22 0.08];
t = data.Time_s;
for f = 1:5
    ax = nexttile(layout);
    name = string(cfg.fingers{f});
    plot(ax,t,data.(name+"_N"),'Color',blue,'LineWidth',1.3);
    hold(ax,'on');
    stairs(ax,t,data.(name+"_target_N"),'--','Color',brick,'LineWidth',1.1);
    title(ax,name); ylabel(ax,'Force (N)');
    if f == 1
        legend(ax,{'Measured','Reference'},'Orientation','horizontal','Location','northwest');
    end
    label(ax,t);
end
ax = nexttile(layout);
plot(ax,t,data.Palm_N,'Color',blue,'LineWidth',1.2);
hold(ax,'on');
plot(ax,t,data.GripBudget_N,'--','Color',brick,'LineWidth',1.2);
title(ax,'Palm signal and grip budget'); ylabel(ax,'Force (N)');
legend(ax,{'Palm force','Grip budget'},'Location','northeast');
label(ax,t);

ax = nexttile(layout);
yyaxis(ax,'left');
plot(ax,t,data.Wrist_deg,'LineWidth',1.4); ylabel(ax,'Wrist angle (deg)');
yyaxis(ax,'right');
plot(ax,t,data.RelativeSlip_mm,'LineWidth',1.4); ylabel(ax,'Relative movement (mm)');
title(ax,'Wrist motion and object slip'); label(ax,t);

ax = nexttile(layout);
plot(ax,t,data.ProxyPenetration_mm,'Color',blue,'LineWidth',1.25);
hold(ax,'on');
plot(ax,cad.Time_s,cad.CADOverlap_mm,'.','Color',brick,'MarkerSize',9);
ylabel(ax,'Depth (mm)'); title(ax,'Contact depth and CAD overlap');
legend(ax,{'Contact geometry','CAD surface audit'},'Location','northeast');
label(ax,t);
title(layout,shape+" | palm weighing and balancing during wrist rotation");
path = fullfile(outDir,lower(shape)+"_balanced_grasp");
exportgraphics(fig,path+".png",'Resolution',240);
savefig(fig,path+".fig");
end

function label(ax,t)
xlabel(ax,'Time (s)'); xlim(ax,[t(1) t(end)]); grid(ax,'on'); box(ax,'on');
end
