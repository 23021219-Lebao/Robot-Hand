function result = check_palm_support(folder,g)
% Sensitivity test: move the three palm pad spheres out of the grasp region.
result = table;
for k = 1:numel(g.cases)
    shape = string(g.cases{k});
    source = dir(fullfile(folder,"robohand_"+localName(shape)+"_*.slx"));
    assert(isscalar(source),'Expected one %s model in %s.',shape,folder);
    [~,model] = fileparts(source.name);
    load_system(fullfile(source.folder,source.name));
    run = load(fullfile(folder,lower(shape)+"_run.mat"),'graspRun');
    noPalm = Simulink.SimulationInput(model);
    for pad = 1:numel(g.palmRadii)
        frame = sprintf('%s/Palm Pad %d Frame',model,pad);
        noPalm = setBlockParameter(noPalm,frame,'TranslationCartesianOffset','[2 0 0]');
    end
    without = sim(noPalm);
    modes = ["Original";"PalmProxiesDisabled"];
    logs = {run.graspRun.logsout;without.logsout};
    for j = 1:numel(logs)
        object = robot_hand.trace(logs{j},'object_m');
        release = robot_hand.trace(logs{j},'support_locked');
        unlock = release.Time(find(release.Values(:,1)==0,1));
        start = interp1(object.Time,object.Values,unlock);
        mask = object.Time >= unlock & object.Time < g.openTime;
        delta = object.Values(mask,:)-start;
        drop = max(0,max(-delta*g.up(:)));
        slip = max(vecnorm(delta,2,2));
        retained = drop <= g.dropLimit && slip <= g.escapeLimit;
        result = [result;table(shape,modes(j),1000*drop,1000*slip,retained, ...
            'VariableNames',{'Testcase','Mode','MaxAxialDrop_mm','MaxTotalSlip_mm','Retained'})]; %#ok<AGROW>
    end
end
writetable(result,fullfile(folder,'grasp_palm_support_check.csv'));
end

function name = localName(shape)
if shape == "Box"
    name = "hop";
else
    name = "tru";
end
end
