function [quality,data] = balanced_grasp_report(logs,cfg,g,profile,mass,shape)
% Resample the physical signals; retain the native solver points for peak tests.
shape = string(shape);
t = (0:cfg.fsrPeriod:profile(1,end)).';
holdStart = profile(1,2);
f = robot_hand.trace(logs,'contact_N');
q = robot_hand.trace(logs,'wrist_angle_rad');
target = robot_hand.trace(logs,'balanced_target_N');
alloc = robot_hand.trace(logs,'balanced_required_N');
margin = robot_hand.trace(logs,'balanced_friction_margin_N');
palm = robot_hand.trace(logs,'Palm_Pad_1_N');
massG = robot_hand.trace(logs,'palm_mass_g');
permit = robot_hand.trace(logs,'palm_grasp_enabled');
first = find(permit.Values,1);
enter = NaN;
beforeClose = f.Time < holdStart;
grasp = true(size(f.Time));
if ~isempty(first)
    enter = permit.Time(first);
    beforeClose = f.Time<enter;
    grasp = ~beforeClose;
end
pre = max(f.Values(beforeClose,:),[],'all');
theta = sample(q,t,'linear');
timeHold = f.Time >= holdStart;
maxForce = max(f.Values(grasp,:),[],'all');
holdForce = max(f.Values(timeHold,:),[],'all');
position = robot_hand.trace(logs,'object_m');
relative = robot_hand.trace(logs,'balanced_object_m');
p = sample(position,t,'linear');
local = rotateIntoHand(p,g.palmOrigin,theta);
initial = interp1(t,local,holdStart,'linear');
slipMm = 1000*vecnorm(local-initial,2,2);
worldQ = sample(robot_hand.trace(logs,'object_quaternion'),t,'linear');
poseQ = relativeQuaternion(worldQ,theta);
poseQ = poseQ./vecnorm(poseQ,2,2);
q0 = poseQ(find(t>=holdStart,1),:);
twist = rad2deg(2*acos(min(1,abs(poseQ*q0.'))));
hold = t>=holdStart;
peakPen = zeros(size(t));
maxNative = 0;
names = string(logs.getElementNames());
for name = names(endsWith(names,'_depth_m')).'
    penetr = robot_hand.trace(logs,char(name));
    peakPen = max(peakPen,1000*sample(penetr,t,'linear'));
    maxNative = max(maxNative,1000*max(penetr.Values(penetr.Time>=holdStart,:),[],'all'));
end
ref = sample(target,t,'previous');
h = sample(f,t,'linear');
desired = zeros(size(t));
for i = 1:numel(t)
    desired(i) = robot_hand.balanced_wrist_trajectory(t(i),profile);
end
trackingError = rad2deg(max(abs(theta-desired)));
assert(all(isfinite([h ref local poseQ]),'all'),'Nonfinite output in the grip simulation.');
forceContact = h>0.30;
thumbAndOther = forceContact(:,1) & sum(forceContact(:,2:5),2)>=1;
estimated = massG.Values(end);
maxSlip = max(slipMm(hold));
maxTwist = max(twist(hold));
maxTargetStep = max(abs(diff(target.Values,1,1)),[],'all');
forceRMSE = sqrt(mean((ref(hold,:)-h(hold,:)).^2,'all'));
retained = ~isempty(first) && maxSlip <= 15 && maxTwist <= 20;
quality = table(shape,1000*mass,estimated,enter,pre,rad2deg(min(theta)),rad2deg(max(theta)), ...
    trackingError,maxForce,holdForce,maxSlip,maxTwist,maxNative,mean(thumbAndOther(hold)),retained, ...
    maxTargetStep,forceRMSE, ...
    'VariableNames',{'Shape','Mass_g','EstimatedMass_g','ClosePermission_s','MaxTipBeforeClose_N', ...
    'MinWrist_deg','MaxWrist_deg','MaxWristTrackingError_deg','PeakTip_N','PeakHoldTip_N', ...
    'MaxRelativeSlip_mm','MaxRelativeRotation_deg','MaxHoldProxyPenetration_mm', ...
    'OpposedContactFraction','Retained','MaxForceReferenceStep_N','HoldForceRMSE_N'});
quality.MassError_g = estimated-1000*mass;
quality.HoldMaxForceStep_N = max(abs(diff(h(hold,:),1,1)),[],'all');
data = table(t,rad2deg(theta),sample(palm,t,'linear'),sample(massG,t,'previous'), ...
    sample(alloc,t,'previous'),sample(margin,t,'previous'),sum(h,2),slipMm,twist,peakPen, ...
    local(:,1),local(:,2),local(:,3),poseQ(:,1),poseQ(:,2),poseQ(:,3),poseQ(:,4), ...
    'VariableNames',{'Time_s','Wrist_deg','Palm_N','EstimatedMass_g','GripBudget_N','FrictionMarginEstimate_N', ...
    'TotalTip_N','RelativeSlip_mm','RelativeRotation_deg','ProxyPenetration_mm', ...
    'ObjectLocalX_m','ObjectLocalY_m','ObjectLocalZ_m','ObjectQw','ObjectQx','ObjectQy','ObjectQz'});
for i = 1:5
    data.([cfg.fingers{i} '_N']) = h(:,i);
    data.([cfg.fingers{i} '_target_N']) = ref(:,i);
end
assert(size(relative.Values,2)==3 && all(isfinite(relative.Values),'all'), ...
    'The relative pose sensor has invalid output.');
end

function y = sample(trace,t,method)
y = interp1(trace.Time,double(trace.Values),min(trace.Time(end),max(trace.Time(1),t)),method);
end

function p = rotateIntoHand(world,origin,angle)
d = world-origin;
p = origin+[cos(angle).*d(:,1)-sin(angle).*d(:,3),d(:,2), ...
    sin(angle).*d(:,1)+cos(angle).*d(:,3)];
end

function q = relativeQuaternion(world,angle)
c = cos(angle/2);
s = -sin(angle/2);
q = [c.*world(:,1)-s.*world(:,3),c.*world(:,2)+s.*world(:,4), ...
    c.*world(:,3)+s.*world(:,1),c.*world(:,4)-s.*world(:,2)];
end
