function t = check_cylinder_palm_motion(logs,palm,g)
% Use the measured position and orientation to audit the fixed palm during hold.
p = robot_hand.trace(logs,'object_m');
q = robot_hand.trace(logs,'object_quaternion');
time = (0:0.01:g.openTime-0.01).';
pos = interp1(p.Time,p.Values,time,'linear');
quat = interp1(q.Time,q.Values,time,'linear');
gap = zeros(size(time));
for k = 1:numel(time)
    axis = robot_hand.cylinder_axis_from_quaternion(quat(k,:));
    gap(k) = 1000*robot_hand.cylinder_mesh_clearance(palm,pos(k,:),axis,g.cylinderRadius,g.size(3));
end
t = table(time,gap,'VariableNames',{'Time_s','PalmCadGap_mm'});
end
