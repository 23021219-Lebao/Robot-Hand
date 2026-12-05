function audit = balanced_geometry_audit(baseFile,logs,cfg,g,profile,shape)
% Test triangular CAD surface contact against the moving solid in its local frame.
[~,base] = fileparts(baseFile);
owned = ~bdIsLoaded(base);
load_system(baseFile);
if owned
    closeBase = onCleanup(@() close_system(base,0));
end
times = (0:0.05:profile(1,end)).';
signals = string(logs.getElementNames());
for name = signals(endsWith(signals,'_depth_m')).'
    depth = robot_hand.trace(logs,char(name));
    [~,index] = max(depth.Values);
    times(end+1) = depth.Time(index); %#ok<AGROW>
end
times = unique([times;profile(1,:).']);
names = ["Revolute","Revolute"+(1:4)];
jointSignals = names+"_Splay_rad";
for f = 1:5
    for j = 1:numel(cfg.joints{f})
        names(end+1) = string(cfg.joints{f}{j}); %#ok<AGROW>
        jointSignals(end+1) = string(cfg.fingers{f})+"_D"+j+"_rad"; %#ok<AGROW>
    end
end
samples.Name = names;
samples.Values = zeros(numel(times),numel(names));
for j = 1:numel(names)
    samples.Values(:,j) = rad2deg(at(logs,jointSignals(j),times));
end
poses = robot_hand.grasp_cad_poses(base,zeros(numel(times),2),samples);
meshes = robot_hand.grasp_cad_meshes(poses(1,:));
for j = 1:numel(meshes)
    meshes(j).p = (meshes(j).p-poses(1,j).p)*poses(1,j).R;
end
position = at(logs,'object_m',times);
quaternions = at(logs,'object_quaternion',times);
tilt = at(logs,'wrist_angle_rad',times);
halfSize = g.size/2;
if shape == "Cylinder"
    halfSize(1:2) = g.cylinderRadius;
end
depth = zeros(numel(times),1);
part = strings(numel(times),1);
for i = 1:numel(times)
    c = cos(tilt(i)); s = sin(tilt(i));
    wrist = [c 0 s;0 1 0;-s 0 c];
    center = g.palmOrigin+(position(i,:)-g.palmOrigin)*wrist;
    orientation = wrist.'*quaternionMatrix(quaternions(i,:));
    for j = 1:numel(meshes)
        p = meshes(j).p*poses(i,j).R.'+poses(i,j).p;
        local = (p-center)*orientation;
        d = surfaceOverlap(local,meshes(j).faces,halfSize,shape);
        if d > depth(i)
            depth(i) = d;
            part(i) = string(meshes(j).part);
        end
    end
end
audit = table(times,rad2deg(tilt),part,1000*depth, ...
    'VariableNames',{'Time_s','Wrist_deg','IntersectingCADPart','CADOverlap_mm'});
end

function depth = surfaceOverlap(p,faces,h,shape)
depth = 0;
if any(min(p,[],1)>=h | max(p,[],1)<=-h)
    return
end
a = p(faces(:,1),:); b = p(faces(:,2),:); c = p(faces(:,3),:);
candidate = find(all(min(min(a,b),c)<h & max(max(a,b),c)>-h,2));
for k = candidate.'
    triangle = [a(k,:);b(k,:);c(k,:)];
    if ~intersects(triangle,h-depth,shape)
        continue
    end
    lo = depth;
    hi = min(h);
    while hi-lo>0.00005
        middle = (lo+hi)/2;
        if intersects(triangle,h-middle,shape)
            lo = middle;
        else
            hi = middle;
        end
    end
    depth = lo;
end
end

function hit = intersects(poly,h,shape)
axes = 1:3;
if shape == "Cylinder"
    axes = 3;
end
for axis = axes
    poly = clip(poly,axis,h(axis),1);
    poly = clip(poly,axis,h(axis),-1);
    if isempty(poly)
        hit = false;
        return
    end
end
hit = true;
if shape == "Cylinder"
    a = poly(:,1:2);
    edge = circshift(a,-1,1)-a;
    u = min(1,max(0,-sum(a.*edge,2)./max(eps,sum(edge.^2,2))));
    edgeDistance = min(vecnorm(a+edge.*u,2,2));
    crossToCenter = edge(:,2).*a(:,1)-edge(:,1).*a(:,2);
    area = abs(sum(a(:,1).*edge(:,2)-a(:,2).*edge(:,1)));
    containsCenter = area>eps && (all(crossToCenter>=0) || all(crossToCenter<=0));
    hit = containsCenter || edgeDistance<h(1);
end
end

function out = clip(in,axis,bound,sgn)
out = zeros(0,3);
if isempty(in), return, end
d = sgn*in(:,axis)-bound;
for i = 1:size(in,1)
    j = mod(i,size(in,1))+1;
    if d(i)<=0
        out(end+1,:) = in(i,:); %#ok<AGROW>
    end
    if (d(i)<0 && d(j)>0) || (d(i)>0 && d(j)<0)
        out(end+1,:) = in(i,:)+d(i)/(d(i)-d(j))*(in(j,:)-in(i,:)); %#ok<AGROW>
    end
end
end

function R = quaternionMatrix(q)
q = q/norm(q);
w = q(1);
v = q(2:4).';
S = [0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];
R = eye(3)+2*(w*S+S*S);
end

function y = at(logs,name,t)
x = robot_hand.trace(logs,char(name));
y = interp1(x.Time,x.Values,min(x.Time(end),max(x.Time(1),t)),'linear');
end
