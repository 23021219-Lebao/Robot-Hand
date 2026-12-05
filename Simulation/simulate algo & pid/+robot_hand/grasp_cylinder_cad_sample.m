function report = grasp_cylinder_cad_sample(baseFile,logs,g,cfg)
% Compare rigid CAD surfaces at representative frames from the real run.
[~,model] = fileparts(baseFile);
load_system(baseFile);
times = [0;g.closeTime;g.unlockTime-0.01;g.unlockTime+0.1;g.openTime-0.01];
splay = ["Revolute","Revolute"+(1:4)];
names = splay;
signals = splay+"_Splay_rad";
for f = 1:numel(cfg.fingers)
    for j = 1:numel(cfg.joints{f})
        names(end+1) = string(cfg.joints{f}{j}); %#ok<AGROW>
        signals(end+1) = string(cfg.fingers{f})+"_D"+j+"_rad"; %#ok<AGROW>
    end
end
samples.Name = names;
samples.Values = zeros(numel(times),numel(names));
for j = 1:numel(names)
    q = robot_hand.trace(logs,signals(j));
    samples.Values(:,j) = rad2deg(interp1(q.Time,q.Values,times,'linear'));
end
poses = robot_hand.grasp_cad_poses(model,zeros(numel(times),2),samples);
p = robot_hand.trace(logs,'object_m');
q = robot_hand.trace(logs,'object_quaternion');
pos = interp1(p.Time,p.Values,times,'linear');
quat = interp1(q.Time,q.Values,times,'linear');
report = table;
for k = 1:numel(times)
    mesh = robot_hand.grasp_cad_meshes(poses(k,:));
    axis = robot_hand.cylinder_axis_from_quaternion(quat(k,:));
    gap = robot_hand.cylinder_mesh_clearance(mesh,pos(k,:),axis,g.cylinderRadius,g.size(3));
    [minimum,index] = min(gap);
    report = [report;table(times(k),string(mesh(index).part),1000*minimum,1000*gap(1), ...
        'VariableNames',{'Time_s','ClosestCADPart','MinimumCADGap_mm','PalmCADGap_mm'})]; %#ok<AGROW>
end
end
