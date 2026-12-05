function review_box_open_pose(baseFile,g,outDir)
% Bound the gap to the axis-aligned box using each CAD triangle's bounds.
[~,model] = fileparts(baseFile);
load_system(baseFile);
flex = str2double(get_param([model '/Revolute_Cai'],'PositionTargetValue'));
parts = robot_hand.grasp_cad_meshes(robot_hand.grasp_cad_poses(model,[g.thumbOppositionDeg flex]));
halfWorld = g.size([1 3 2])/2;
lo = g.center-halfWorld;
hi = g.center+halfWorld;
gap = zeros(numel(parts),1);
for k = 1:numel(parts)
    face = parts(k).faces;
    p = parts(k).p;
    a = p(face(:,1),:);
    b = p(face(:,2),:);
    c = p(face(:,3),:);
    lower = min(min(a,b),c);
    upper = max(max(a,b),c);
    separation = max(0,max(lo-upper,lower-hi));
    gap(k) = min(vecnorm(separation,2,2));
end
writetable(table(string({parts.part}).',1000*gap, ...
    'VariableNames',{'CADPart','MinimumGapBound_mm'}),fullfile(outDir,'box_cad_clearance.csv'));
assert(min(gap) >= g.minCylinderCadClearance,'Open-position box CAD clearance is %.2f mm.',1000*min(gap));
fprintf('Minimum open-position box CAD clearance: %.2f mm.\n',1000*min(gap));
end
