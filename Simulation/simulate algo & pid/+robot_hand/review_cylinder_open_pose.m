function [meshes,clearance] = review_cylinder_open_pose(baseFile,g,outDir)
% Audit the visible hand geometry independently of contact proxies.
[~,model] = fileparts(baseFile);
load_system(baseFile);
thumbFlex = str2double(get_param([model '/Revolute_Cai'],'PositionTargetValue'));
angles = [-60 thumbFlex; g.cylinderThumbDeg thumbFlex];
[pose,pivot,tips] = robot_hand.grasp_cad_poses(model,angles);
centers = [-0.018 0.195 0.206; g.center+g.cylinderOffset];
before = robot_hand.grasp_cad_meshes(pose(1,:));
old = g;
old.cylinderRadius = 0.062;
meshes = robot_hand.grasp_cad_meshes(pose(2,:));
previous = robot_hand.cylinder_mesh_clearance(before,centers(1,:),g.up,old.cylinderRadius,g.size(3));
clearance = robot_hand.cylinder_mesh_clearance(meshes,centers(2,:),g.up,g.cylinderRadius,g.size(3));
parts = string({meshes.part}).';
writetable(table(parts,1000*previous,1000*clearance, ...
    'VariableNames',{'CADPart','PreviousGap_mm','NewGap_mm'}),fullfile(outDir,'cylinder_cad_clearance.csv'));
assert(all(clearance >= g.minCylinderCadClearance), ...
    'Open-position CAD clearance is %.2f mm. Required at least %.2f mm.', ...
    1000*min(clearance),1000*g.minCylinderCadClearance);

fig = figure('Name','Open-hand geometry comparison','Color','w','Position',[60 80 1320 930]);
tiles = tiledlayout(fig,3,2,'Padding','compact','TileSpacing','compact');
draw(nexttile(tiles,1,[2 1]),before,centers(1,:),pivot(1,:),tips(1,:),old,-60,min(previous));
draw(nexttile(tiles,2,[2 1]),meshes,centers(2,:),pivot(2,:),tips(2,:),g,g.cylinderThumbDeg,min(clearance));
section(nexttile(tiles,5),before,centers(1,:),old.cylinderRadius);
section(nexttile(tiles,6),meshes,centers(2,:),g.cylinderRadius);
title(tiles,'Open hand | thumb direction and cylinder clearance');
exportgraphics(fig,fullfile(outDir,'cylinder_open_pose_comparison.png'),'Resolution',160);
end

function draw(ax,meshes,center,pivot,tip,g,angle,gap)
hold(ax,'on');
thumbParts = ["ui_ngn_tay_10_RIGID","Part1_8_RIGID","Part3_6_RIGID","Part4_9_RIGID"];
for i = 1:numel(meshes)
    color = [0.63 0.66 0.71];
    if ismember(string(meshes(i).part),thumbParts)
        color = [0.97 0.55 0.16];
    end
    patch(ax,'Faces',meshes(i).faces,'Vertices',1000*meshes(i).p, ...
        'FaceColor',color,'EdgeColor','none','FaceLighting','gouraud');
end
[u,v,z] = cylinder(1000*g.cylinderRadius,64);
surf(ax,u+1000*center(1),1000*(center(2)+g.size(3)*(z-.5)),v+1000*center(3), ...
    'FaceColor',[0.06 0.47 0.57],'FaceAlpha',0.40,'FaceLighting','none','EdgeColor','none');
line(ax,1000*[pivot(1) tip(1)],1000*[pivot(2) tip(2)],1000*[pivot(3) tip(3)], ...
    'Color',[0.55 0.22 0.01],'LineWidth',2.0);
axis(ax,'equal');
xlim(ax,[-90 200]); ylim(ax,[35 340]); zlim(ax,[78 325]);
camtarget(ax,[31 182 202]);
campos(ax,[940 182 202]);
camup(ax,[0 0 -1]);
camproj(ax,'orthographic');
camlight(ax,'headlight');
set(ax,'Visible','off');
t = title(ax,sprintf('Thumb %g deg | minimum CAD gap %.1f mm',angle,1000*gap), ...
    'Units','normalized','Position',[0.5 0.99 0]);
t.Visible = 'on';
end

function section(ax,meshes,center,radius)
hold(ax,'on');
v = linspace(0,2*pi,130);
patch(ax,1000*(center(1)+radius*cos(v)),1000*(center(3)+radius*sin(v)), ...
    [0.05 0.55 0.65],'FaceAlpha',0.22,'EdgeColor',[0.05 0.43 0.51]);
for k = 1:numel(meshes)
    points = meshes(k).p;
    face = meshes(k).faces;
    y = reshape(points(:,2),[],1);
    y = y(face);
    face = face(min(y,[],2)<center(2) & max(y,[],2)>=center(2),:);
    N = size(face,1);
    crossed = nan(N,3,2);
    for edge = 1:3
        a = points(face(:,edge),:);
        b = points(face(:,mod(edge,3)+1),:);
        cross = (a(:,2)<center(2)) ~= (b(:,2)<center(2));
        f = (center(2)-a(cross,2))./(b(cross,2)-a(cross,2));
        crossed(cross,edge,:) = reshape(a(cross,[1 3])+f.*(b(cross,[1 3])-a(cross,[1 3])),[],1,2);
    end
    lines = nan(3,N,2);
    for j = 1:N
        endPoints = crossed(j,~isnan(crossed(j,:,1)),:);
        if size(endPoints,2)==2
            lines(1:2,j,:) = reshape(endPoints,2,1,2);
        end
    end
    line(ax,1000*reshape(lines(:,:,1),[],1),1000*reshape(lines(:,:,2),[],1), ...
        'Color',[0.3 0.33 0.37],'LineWidth',0.8);
end
axis(ax,'equal');
xlim(ax,[-95 100]); ylim(ax,[118 286]); grid(ax,'on');
set(ax,'YDir','reverse','FontSize',9);
xlabel(ax,'World X (mm)'); ylabel(ax,'World Z (mm)');
title(ax,sprintf('CAD section at Y = %.0f mm',1000*center(2)),'FontSize',10);
end
