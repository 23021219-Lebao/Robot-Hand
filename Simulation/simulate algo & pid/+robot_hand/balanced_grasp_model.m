function [model,cfg,g] = balanced_grasp_model(b,shape,profile,mass)
% Add a driven wrist and load allocation to a copy of the palm-weighing model.
[model,cfg,g] = robot_hand.benchmark_model(b,shape);
w = get_param(model,'ModelWorkspace');
g.openTime = profile(1,end)+1;
g.approachAngle = [18 65 65 65 65];
s = b.palm;
s.stopTime = profile(1,end);
s.mass = mass;
vars = robot_hand.benchmark_variables(b,cfg,g,s,5,b.palmGains);
% A physical spacer leaves the sensing face clear of the palm collision hull.
plateOffset = [0 0 -0.006];
plate = [model '/Palm FSR Plate Frame'];
startPose = get_param(plate,'TranslationCartesianOffset');
set_param(plate,'TranslationCartesianOffset',[startPose ' + ' mat2str(plateOffset,14)]);
% The independently supported object starts 0.1 mm off the sensing face.
vars.BenchmarkObjectOffset = plateOffset+[0 0 0.0009];
set_param([model '/Unlock Support'],'Before','0');
fields = fieldnames(vars);
for i = 1:numel(fields)
    assignin(w,fields{i},vars.(fields{i}));
end
assignin(w,'WristProfile',profile);
assignin(w,'GripAllocation',[cfg.fsrScale cfg.fsrExponent cfg.fsrFixedR 0.72 ...
    3.45 1.8 4.10 0.075]);
gate = find(get_param(model,'Object'),'-isa','Stateflow.EMChart','Path',[model '/Palm Weighing']);
gateCode = fileread(fullfile(b.root,'+robot_hand','balanced_palm_weighing.m'));
gate.Script = strrep(gateCode,'CALIBRATION', ...
    mat2str([cfg.fsrScale cfg.fsrExponent cfg.fsrFixedR cfg.fsrPeriod g.closeTime],16));
set_param(model,'SolverType','Variable-step','Solver','daessc','DaesscMode','Balanced', ...
    'MaxStep','0.002','RelTol','1e-4','SaveOutput','off','SaveTime','off');
wrist(model,b,g);
guardHandGeometry(model,cfg,b.shapes(shape),b.collisionMargin, ...
    isfield(b,'extendedPads') && b.extendedPads);

alloc = 'Balance fingertip forces';
chart(model,alloc,fullfile(b.root,'+robot_hand','balanced_force_targets.m'), ...
    [1675 3320 1895 3430],'RH.pwmPeriod');
constant(model,'Grip allocation settings','GripAllocation',[1390 3480 1605 3510]);
to = port(model,'Controller','Inport',6);
delete_line(get_param(to,'Line'));
wire(model,'Palm Weight to Force Target/3',alloc+"/1");
wire(model,'FSR402 Sensor/1',alloc+"/2");
wire(model,'Tilt actual angle/1',alloc+"/3");
wire(model,'Palm Weighing/1',alloc+"/4");
wire(model,'Grip allocation settings/1',alloc+"/5");
assignin(w,'SlipFeedbackSettings',[g.palmOrigin profile(1,2) b.ts double(b.slipRecovery)]);
chart(model,'Grip slip feedback',fullfile(b.root,'+robot_hand','balanced_slip_feedback.m'), ...
    [1400 3565 1590 3645],'RH.pwmPeriod');
constant(model,'Slip feedback settings','SlipFeedbackSettings',[1170 3640 1325 3665]);
wire(model,'Object Position/1','Grip slip feedback/1');
wire(model,'Tilt actual angle/1','Grip slip feedback/2');
wire(model,'Simulation Time/1','Grip slip feedback/3');
wire(model,'Slip feedback settings/1','Grip slip feedback/4');
wire(model,'Grip slip feedback/1',alloc+"/6");
wire(model,alloc+"/1",'Controller/6');
terminator(model,'Log allocated forces',alloc+"/2",[1965 3350 1985 3366]);
terminator(model,'Log required grip',alloc+"/3",[1965 3390 1985 3406]);
terminator(model,'Log friction margin',alloc+"/4",[1965 3430 1985 3446]);
logSignal(model,alloc,1,'balanced_target_adc');
logSignal(model,alloc,2,'balanced_target_N');
logSignal(model,alloc,3,'balanced_required_N');
logSignal(model,alloc,4,'balanced_friction_margin_N');
save_system(model);
end

function guardHandGeometry(model,cfg,shape,margin,extendedPads)
% Place the contact surfaces on the existing imported solids.
parts = find_system(model,'SearchDepth',1,'RegExp','on','Name','_RIGID$');
middle = {'Part3_6_RIGID','Part2_2_RIGID','Part2_1_RIGID','Part2_3_RIGID','Part2_4_RIGID'};
object = [model '/Test Object'];
ports = get_param(object,'PortHandles');
assert(isscalar(ports.LConn),'Expected a single object geometry port.');
objectGeometry = ports.LConn;
if margin > 0 && ~extendedPads
    % The visible object keeps its nominal geometry and inertia. A thin collision
    % margin absorbs penalty-model deformation before the CAD surfaces meet.
    removeFrameLine(objectGeometry);
    objectGeometry = collisionEnvelope(model,shape,margin);
end
if extendedPads
    for f = 1:5
        distal = [model '/' cfg.fingers{f} ' Distal Proxy'];
        middlePad = [model '/' cfg.fingers{f} ' Middle Proxy'];
        set_param(distal,'SphereRadius',num2str(str2double(get_param(distal,'SphereRadius'))+0.004));
        set_param(middlePad,'SphereRadius',num2str(str2double(get_param(middlePad,'SphereRadius'))+0.006));
    end
end
for i = 1:numel(parts)
    part = extractAfter(string(parts{i}),strlength(model)+1);
    proxy = strcmp(cfg.tips,part);
    link = strcmp(middle,part);
    fps = [parts{i} '/Solid'];
    geometry = addPhysicalPort(fps,'ExportConvexHullGeometry');
    before = physicalPorts(parts{i});
    inside = [parts{i} '/Contact geometry'];
    add_block('nesl_utility/Connection Port',inside,'Side','Right', ...
        'Port',num2str(numel(before)+1),'Position',[225 240 255 260]);
    add_line(parts{i},geometry,physicalPorts(inside),'autorouting','on');
    boundary = setdiff(physicalPorts(parts{i}),before);
    assert(isscalar(boundary),'Expected one CAD geometry port on %s.',parts{i});
    if ~extendedPads && (any(proxy) || any(link))
        f = find(proxy | link,1);
        suffix = ' Middle Contact';
        if any(proxy), suffix = ' Distal Contact'; end
        contact = [model '/' cfg.fingers{f} suffix];
        next = get_param(contact,'PortHandles');
        if margin > 0
            removeFrameLine(next.LConn(1));
            add_line(model,objectGeometry,next.LConn(1),'autorouting','on');
        end
        removeFrameLine(next.RConn(1));
        add_line(model,boundary,next.RConn(1),'autorouting','on');
    else
        y = 4230+75*i;
        contact = [model '/' char(part) ' shell contact'];
        add_block('sm_lib/Forces and Torques/Spatial Contact Force',contact,'Position',[200 y 270 y+48]);
        next = get_param(contact,'PortHandles');
        add_line(model,objectGeometry,next.LConn(1),'autorouting','on');
        add_line(model,boundary,next.RConn(1),'autorouting','on');
        signal = [char(part) '_CAD_depth_m'];
        observed(model,contact,'SensePenetrationDepth',[char(part) ' penetration'], ...
            'm',signal,[340 y 410 y+23]);
    end
    set_param(contact,'NormalStiffness','26000','NormalDamping','24', ...
        'NormalTransitionRegionWidth','0.00035','CoefficientOfStaticFriction','Grasp.staticFriction', ...
        'CoefficientOfDynamicFriction','Grasp.dynamicFriction','FrictionalCriticalVelocity','0.005', ...
        'ZeroCrossDetectContactStartAndEnd','off');
    if any(proxy) && ~extendedPads
        set_param(contact,'CoefficientOfStaticFriction','0.85','CoefficientOfDynamicFriction','0.72');
    elseif extendedPads || ~any(link)
        % The grip pads provide friction; the housing only resists penetration.
        set_param(contact,'FrictionType','None');
    end
end
end

function geometry = collisionEnvelope(model,shape,margin)
block = [model '/Object collision margin'];
extra = num2str(margin,16);
if shape == "Box"
    library = 'Brick Solid';
    sizeOptions = {'BrickDimensions',['Grasp.size+2*' extra]};
else
    library = 'Cylindrical Solid';
    sizeOptions = {'CylinderRadius',['Grasp.cylinderRadius+' extra], ...
        'CylinderLength',['Grasp.size(3)+2*' extra]};
end
add_block(['sm_lib/Body Elements/' library],block,'Position',[99 4100 170 4145], ...
    'GraphicType','None','Density','0.0001',sizeOptions{:});
frame = physicalPorts(block);
geometry = addPhysicalPort(block,'ExportEntireGeometry');
add_line(model,port(model,'Object 6-DOF','RConn',1),frame,'autorouting','on');
end

function wrist(model,b,g)
origin = port(model,'Transform','RConn',1);
palm = port(model,'Bantay_1_RIGID','LConn',1);
plate = port(model,'Palm FSR Plate Frame','LConn',1);
removeFrameLine(origin);
removeFrameLine(palm);
removeFrameLine(plate);

rigid(model,'Tilt axis base',-90,[100 3700 162 3740]);
rigid(model,'Tilt axis follower',90,[360 3700 425 3740]);
block = [model '/Driven wrist'];
add_block('sm_lib/Joints/Revolute Joint',block,'Position',[245 3695 306 3745], ...
    'TorqueActuationMode','ComputedTorque','MotionActuationMode','InputMotion', ...
    'PositionTargetSpecify','on','PositionTargetValue','0');
motion = inputPort(block,'Tilt axis base','Tilt axis follower',model,origin,palm,plate);
meas = addPhysicalPort(block,'SensePosition');

chart(model,'Smooth wrist motion',fullfile(b.root,'+robot_hand','balanced_wrist_trajectory.m'), ...
    [170 3780 325 3850],'');
constant(model,'Tilt motion profile','WristProfile',[25 3830 128 3860]);
wire(model,'Simulation Time/1','Smooth wrist motion/1');
wire(model,'Tilt motion profile/1','Smooth wrist motion/2');
conv = [model '/Tilt motion PS'];
add_block('nesl_utility/Simulink-PS Converter',conv, ...
    'Unit','rad','FilteringAndDerivatives','provide','UdotUserProvided','2', ...
    'Position',[390 3790 462 3850]);
for j = 1:3
    wire(model,"Smooth wrist motion/"+j,"Tilt motion PS/"+j);
end
add_line(model,physicalPorts(conv),motion,'autorouting','on');
out = [model '/Tilt actual angle'];
add_block('nesl_utility/PS-Simulink Converter',out,'Unit','rad','Position',[487 3695 565 3730]);
add_line(model,meas,physicalPorts(out),'autorouting','on');
logSignal(model,'Tilt actual angle',1,'wrist_angle_rad');

% A sensor on the real hand frame measures object motion relative to the wrist.
name = [model '/Object Relative to Palm'];
add_block('sm_lib/Frames and Transforms/Transform Sensor',name,'Position',[635 3700 705 3745]);
pair = get_param(name,'PortHandles');
add_line(model,port(model,'Tilt axis follower','RConn',1),pair.LConn,'autorouting','on');
add_line(model,port(model,'Object 6-DOF','RConn',1),pair.RConn,'autorouting','on');
observed(model,name,'SenseQ','Relative object orientation','1','balanced_object_q',[790 3740 890 3768]);
observed(model,name,'SenseXYZ','Relative object position','m','balanced_object_m',[790 3690 890 3718]);
assignin(get_param(model,'ModelWorkspace'),'BalancePalmOrigin',g.palmOrigin);
end

function motion = inputPort(block,base,follower,model,origin,palm,plate)
joint = get_param(block,'PortHandles');
add_line(model,origin,port(model,base,'LConn',1),'autorouting','on');
add_line(model,port(model,base,'RConn',1),joint.LConn(1),'autorouting','on');
add_line(model,joint.RConn(1),port(model,follower,'LConn',1),'autorouting','on');
add_line(model,port(model,follower,'RConn',1),palm,'autorouting','on');
add_line(model,port(model,follower,'RConn',1),plate,'autorouting','on');
motion = [joint.LConn(2:end);joint.RConn(2:end)];
assert(isscalar(motion),'The driven wrist needs one prescribed-motion port.');
end

function observed(model,source,field,name,units,signal,pos)
p = addPhysicalPort(source,field);
out = [model '/' name];
add_block('nesl_utility/PS-Simulink Converter',out,'Unit',units,'Position',pos);
add_line(model,p,physicalPorts(out),'autorouting','on');
terminator(model,['Log ' name],[name '/1'],[pos(3)+32 pos(2)+4 pos(3)+52 pos(2)+20]);
logSignal(model,name,1,signal);
end

function rigid(model,name,angle,pos)
add_block('sm_lib/Frames and Transforms/Rigid Transform',[model '/' name], ...
    'Position',pos,'RotationMethod','StandardAxis','RotationStandardAxis','+X', ...
    'RotationAngle',num2str(angle),'RotationAngleUnits','deg');
end

function removeFrameLine(p)
line = get_param(p,'Line');
if line ~= -1
    delete_line(line);
end
end

function q = addPhysicalPort(block,name)
old = physicalPorts(block);
set_param(block,name,'on');
q = setdiff(physicalPorts(block),old);
assert(isscalar(q),'Expected one new physical port on %s.',block);
end

function p = physicalPorts(block)
h = get_param(block,'PortHandles');
p = [h.LConn(:);h.RConn(:)];
end

function p = port(model,block,kind,k)
h = get_param([model '/' block],'PortHandles');
p = h.(kind)(k);
end

function chart(model,name,file,pos,period)
path = [model '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function',path,'Position',pos);
c = find(get_param(model,'Object'),'-isa','Stateflow.EMChart','Path',path);
c.Script = fileread(file);
if ~isempty(period)
    c.ChartUpdate = 'DISCRETE';
    c.SampleTime = period;
end
end

function constant(model,name,value,pos)
add_block('simulink/Sources/Constant',[model '/' name],'Value',value,'Position',pos, ...
    'VectorParams1D','off');
end

function terminator(model,name,source,pos)
add_block('simulink/Sinks/Terminator',[model '/' name],'Position',pos);
wire(model,source,[name '/1']);
end

function wire(model,src,dst)
add_line(model,char(src),char(dst),'autorouting','on');
end

function logSignal(model,block,index,name)
p = port(model,block,'Outport',index);
set_param(p,'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',name);
end
