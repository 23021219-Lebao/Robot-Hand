function [model,cfg,g] = benchmark_model(b,k)
% Extend a copy of the saved physical scene. Rebind CAD files after relocation.
model = char(b.models(k));
source = fullfile(b.sourceDir,b.sources(k)+".slx");
target = fullfile(b.outputDir,[model '.slx']);
assert(isfile(source),'Missing saved grasp plant: %s.',source);
if bdIsLoaded(model)
    assert(strcmp(get_param(model,'Dirty'),'off'),'Save or close the edited %s.',model);
    close_system(model,0);
end
stage = tempname;
mkdir(stage);
scratch = fullfile(stage,[model '.slx']);
cleanup = onCleanup(@() closeStage(model,scratch,stage));
copyfile(source,scratch);
load_system(scratch);
load_system('simulink');
load_system('sm_lib');
load_system('nesl_utility');
w = get_param(model,'ModelWorkspace');
cfg = evalin(w,'RH');
g = evalin(w,'Grasp');
g.weighOnPalm = isfield(g,'weighOnPalm') && g.weighOnPalm;
assert(abs(cfg.pwmPeriod-b.ts)<1e-9,'Benchmark sample time must match the PWM frame.');
assets = dir(fullfile(b.root,'*','robohand.slx'));
assert(isscalar(assets),'Expected one source CAD model.');
solids = find_system(model,'LookUnderMasks','all','FollowLinks','off','MaskType','File Solid');
if isempty(solids)
    solids = find_system(model,'LookUnderMasks','all','FollowLinks','off', ...
        'RegExp','on','ReferenceBlock','/File Solid$');
end
assert(~isempty(solids),'No STEP File Solid blocks found in %s.',source);
for n = 1:numel(solids)
    [~,stem,ext] = fileparts(get_param(solids{n},'ExtGeomFileName'));
    path = fullfile(assets.folder,[stem ext]);
    assert(isfile(path),'Missing STEP geometry: %s.',path);
    set_param(solids{n},'ExtGeomFileName',path);
end

controller = [model '/Controller'];
block = [controller '/State Machine'];
c = find(get_param(model,'Object'),'-isa','Stateflow.EMChart','Path',block);
code = fileread(fullfile(b.root,'+robot_hand','benchmark_controller.m'));
legacy = fileread(fullfile(b.root,'+robot_hand','controller.m'));
legacy = strrep(legacy,'= controller(', '= legacyController(');
c.Script = [strrep(code,'robot_hand.controller(','legacyController(') newline legacy];
threshold = [controller '/State Machine Configuration 3'];
p = get_param(threshold,'PortHandles');
delete_line(get_param(p.Outport,'Line'));
delete_block(threshold);
if g.weighOnPalm
    palmReference(model,controller,b);
else
    add_block('simulink/Sources/From Workspace',[controller '/Force Reference ADC'], ...
        'VariableName','BenchmarkForceADC','SampleTime','RH.pwmPeriod','Interpolate','off', ...
        'OutputAfterFinalValue','Holding final value','Position',[45 370 185 393]);
end
add_line(controller,'Force Reference ADC/1','State Machine/8','autorouting','on');
set_param([controller '/State Machine Configuration 4'],'Value','BenchmarkControl', ...
    'Name','Benchmark Parameters');
addOut(controller,'Command_deg',4);
addOut(controller,'Approach_ref_deg',5);
connectToTerminator(model,'Controller/4','Log angle command',commandPosition(model,0));
connectToTerminator(model,'Controller/5','Log approach reference',commandPosition(model,36));
logPort(model,'Controller',4,'command_deg');
logPort(model,'Controller',5,'approach_ref_deg');

% Equivalent added weight acts through the object's moving frame.
add_block('simulink/Sources/Step',[model '/Added Weight'], ...
    'Time','BenchmarkLoadTime','Before','0','After','BenchmarkLoadN', ...
    'SampleTime','RH.pwmPeriod','Position',[45 3990 85 4020]);
add_block('simulink/Math Operations/Gain',[model '/Downward Load Vector'], ...
    'Gain','-Grasp.up(:)','Position',[132 3990 195 4020]);
add_block('nesl_utility/Simulink-PS Converter',[model '/Added Weight PS'], ...
    'Unit','N','Position',[240 3990 310 4020]);
force = [model '/Load on Object'];
add_block('sm_lib/Forces and Torques/External Force and Torque',force, ...
    'ForceResolutionFrame','World','Position',[378 3980 455 4030]);
before = get_param(force,'PortHandles');
set_param(force,'EnableForce','on');
reaction = get_param(force,'PortHandles');
forcePort = setdiff([reaction.LConn(:);reaction.RConn(:)],[before.LConn(:);before.RConn(:)]);
assert(isscalar(forcePort) && isscalar(before.RConn),'Unexpected external force ports.');
body = get_param([model '/Object 6-DOF'],'PortHandles');
converter = get_param([model '/Added Weight PS'],'PortHandles');
add_line(model,body.RConn,before.RConn,'autorouting','on');
add_line(model,[converter.LConn(:);converter.RConn(:)],forcePort,'autorouting','on');
add_line(model,'Added Weight/1','Downward Load Vector/1','autorouting','on');
add_line(model,'Downward Load Vector/1','Added Weight PS/1','autorouting','on');
logPort(model,'Added Weight',1,'added_load_N');

% The free-position testcase uses the same model with the object parked away.
objectPose = [model '/Object Pose'];
nominalCenter = get_param(objectPose,'TranslationCartesianOffset');
set_param(objectPose,'TranslationCartesianOffset',[nominalCenter ' + BenchmarkObjectOffset']);

% Save usable defaults so each generated model can also run from the editor.
if g.weighOnPalm
    variables = robot_hand.benchmark_variables(b,cfg,g,b.palm,3,b.palmGains);
else
    variables = robot_hand.benchmark_variables(b,cfg,g,b.tuning,1,[0 0 0]);
end
for name = string(fieldnames(variables))'
    assignin(w,char(name),variables.(name));
end
set_param(model,'StopTime','RH.stopTime');
save_system(model,scratch);
close_system(model,0);
copyfile(scratch,target,'f');
clear cleanup
load_system(target);
end

function palmReference(model,controller,b)
add_block('simulink/Ports & Subsystems/In1',[controller '/Force Reference ADC'], ...
    'Port','6','Position',[100 372 130 390]);
name = 'Palm Weight to Force Target';
path = [model '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function',path, ...
    'Position',[1410 3300 1600 3380]);
c = find(get_param(model,'Object'),'-isa','Stateflow.EMChart','Path',path);
c.Script = fileread(fullfile(b.root,'+robot_hand','benchmark_palm_target.m'));
c.ChartUpdate = 'DISCRETE';
c.SampleTime = 'RH.fsrPeriod';
add_block('simulink/Sources/Constant',[model '/Palm Target Calibration'], ...
    'Value','BenchmarkPalmCalibration','Position',[1200 3420 1325 3450]);
add_line(model,'Palm Weighing/1',[name '/1'],'autorouting','on');
add_line(model,'Palm Weighing/2',[name '/2'],'autorouting','on');
add_line(model,'Palm Target Calibration/1',[name '/3'],'autorouting','on');
add_line(model,[name '/1'],'Controller/6','autorouting','on');
connectToTerminator(model,[name '/2'],'Log palm force target',[1650 3340 1670 3356]);
connectToTerminator(model,[name '/3'],'Log palm mass estimate',[1650 3370 1670 3386]);
logPort(model,name,1,'palm_target_ADC');
logPort(model,name,2,'palm_target_N');
logPort(model,name,3,'palm_mass_g');
end

function addOut(controller,name,number)
add_block('simulink/Ports & Subsystems/Out1',[controller '/' name], ...
    'Port',num2str(number),'Position',[685 170+35*(number-4) 715 188+35*(number-4)]);
add_line(controller,sprintf('State Machine/%d',number),[name '/1'],'autorouting','on');
end

function p = commandPosition(model,dy)
box = get_param([model '/Controller'],'Position');
p = [box(3)+40 box(4)+dy box(3)+60 box(4)+dy+16];
end

function connectToTerminator(model,source,name,position)
add_block('simulink/Sinks/Terminator',[model '/' name],'Position',position);
add_line(model,source,[name '/1'],'autorouting','on');
end

function logPort(system,block,out,name)
p = get_param([system '/' block],'PortHandles');
set_param(p.Outport(out),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',name);
end

function closeStage(model,scratch,stage)
if bdIsLoaded(model)
    close_system(model,0);
end
if isfile(scratch)
    delete(scratch);
end
if numel(dir(stage)) == 2
    rmdir(stage);
end
end
