function [force, normalN] = contact(p, v, point, normal, settings)
%#codegen
% The pad normal points into the fixture. The reaction pushes outward.
penetration = dot(p(:)-point(:),normal(:));
normalN = 0;
if settings(1) ~= 0 && penetration > 0
    x = min(1,penetration/settings(4));
    activation = x*x*(3-2*x);
    normalN = activation*max(0,settings(2)*penetration + settings(3)*dot(v(:),normal(:)));
end
force = -normal(:)*normalN;
end
