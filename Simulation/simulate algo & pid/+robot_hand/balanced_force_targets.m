function [targetADC,targetN,requiredN,frictionMarginN] = balanced_force_targets(massG,rawADC,tilt,closing,p,slipTrim)
%#codegen
% Use the palm mass once, then distribute a grip budget using fingertip feedback.
persistent filtered targets
if nargin < 6, slipTrim = 0; end
if isempty(filtered)
    filtered = zeros(5,1);
    targets = zeros(5,1);
end
filtered = filtered + 0.16*(reshape(rawADC,5,1)-filtered);
weight = max(0,massG)*0.00981;
sideLoad = sin(tilt);
escapeLoad = weight*hypot(sideLoad,max(0,-cos(tilt)));
% Keep an upright preload and add grip as the palm stops supporting gravity.
requiredN = max(p(5)*weight,p(6)*escapeLoad/p(4)) + 0.55*escapeLoad;
measured = zeros(5,1);
for f = 1:5
    n = min(4094,max(1,filtered(f)));
    measured(f) = (p(1)/(p(3)*(4095/n-1)))^(1/p(2));
end
frictionMarginN = p(4)*sum(measured)-escapeLoad;
targetADC = zeros(5,1);
if closing && massG > 0
    longWeights = [0.33;0.29;0.24;0.14];
    confidence = min(1,max(0,(measured(2:5)-0.18)/0.55));
    longWeights = longWeights.*(0.36+0.64*confidence);
    longWeights = longWeights/sum(longWeights);
    % Long fingers push towards the thumb. Account for the lateral gravity load.
    projection = 0.55;
    desiredDifference = weight*sideLoad;
    differential = projection*sum(measured(2:5))-measured(1);
    trim = min(0.32,max(-0.32,0.22*(desiredDifference-differential)));
    thumb = (projection*requiredN-desiredDifference)/(1+projection)-trim+slipTrim;
    thumb = min(p(7),max(0.65,thumb));
    demand = [thumb;max(0.43,(requiredN-thumb)*longWeights)];
    demand = min(p(7),demand);
    targets = targets + min(p(8),max(-p(8),0.24*(demand-targets)));
    for f = 1:5
        targetADC(f) = round(4095*p(3)/(p(3)+p(1)/max(targets(f),1e-9)^p(2)));
    end
else
    targets = zeros(5,1);
end
targetN = targets;
end
