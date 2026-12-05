function [poses,pivot,tips] = grasp_cad_poses(model,angles,jointSamples)
% Assemble the open hand at the specified thumb root and basal-flexion angles.
ks = simscape.multibody.KinematicsSolver(model);
joints = jointPositionVariables(ks);
q = zeros(height(joints),1);
for j = 1:height(joints)
    q(j) = str2double(get_param(joints.BlockPath(j),'PositionTargetValue'));
end
assert(all(isfinite(q)),'Expected numeric CAD joint position targets.');
addTargetVariables(ks,joints.ID);
parts = find_system(model,'SearchDepth',1,'RegExp','on','Name','_RIGID$');
parts = sort(string(parts));
palm = endsWith(parts,'/Bantay_1_RIGID');
parts = [parts(palm); parts(~palm)];
base = model+"/World/W";
for k = 2:numel(parts)
    group = "body"+k;
    addFrameVariables(ks,group,'Translation',base,parts(k)+"/Solid/R");
    addFrameVariables(ks,group,'Rotation',base,parts(k)+"/Solid/R",'AngleUnit','rad');
end
addFrameVariables(ks,'knuckle','Translation',base,model+"/Revolute_Cai/B");
addFrameVariables(ks,'fingertip','Translation',base,model+"/Thumb FSR Frame/F");
variables = frameVariables(ks);
addOutputVariables(ks,variables.ID);
rootIndex = endsWith(joints.BlockPath,'/Revolute3');
flexIndex = endsWith(joints.BlockPath,'/Revolute_Cai');
pivot = zeros(size(angles,1),3);
tips = pivot;
for k = 1:size(angles,1)
    q(rootIndex) = angles(k,1);
    q(flexIndex) = angles(k,2);
    if nargin >= 3
        [found,rows] = ismember(model+"/"+string(jointSamples.Name),joints.BlockPath);
        assert(all(found),'Unknown CAD joint in the supplied sample.');
        q(rows) = jointSamples.Values(k,:).';
    end
    [v,status] = solve(ks,q);
    assert(status == 1,'Open-pose kinematics could not be solved.');
    for j = 1:numel(parts)
        poses(k,j).part = char(extractAfter(parts(j),strlength(model)+1)); %#ok<AGROW>
        poses(k,j).step = get_param(parts(j)+"/Solid",'ExtGeomFileName');
        if j == 1
            poses(k,j).p = [0.08477879844086344 0.18638262196647483 0.23034048415433099];
            poses(k,j).R = eye(3);
            continue
        end
        offset = 6*(j-2);
        poses(k,j).p = v(offset+(1:3)).';
        poses(k,j).R = rotationXYZ(v(offset+(4:6)));
    end
    pivot(k,:) = v(end-5:end-3).';
    tips(k,:) = v(end-2:end).';
end
end

function R = rotationXYZ(r)
x = r(1); y = r(2); z = r(3);
R = [1 0 0;0 cos(x) -sin(x);0 sin(x) cos(x)] * ...
    [cos(y) 0 sin(y);0 1 0;-sin(y) 0 cos(y)] * ...
    [cos(z) -sin(z) 0;sin(z) cos(z) 0;0 0 1];
end
