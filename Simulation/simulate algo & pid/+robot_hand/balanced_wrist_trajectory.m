function [position,velocity,acceleration] = balanced_wrist_trajectory(time,profile)
%#codegen
% Quintic interpolation with zero velocity and acceleration at each stop.
position = profile(2,end);
velocity = 0;
acceleration = 0;
for i = 2:size(profile,2)
    if time < profile(1,i)
        span = profile(1,i)-profile(1,i-1);
        u = min(1,max(0,(time-profile(1,i-1))/span));
        delta = profile(2,i)-profile(2,i-1);
        position = profile(2,i-1)+delta*u^3*(10+u*(-15+6*u));
        velocity = delta*30*u^2*(1-u)^2/span;
        acceleration = delta*60*u*(1-u)*(1-2*u)/span^2;
        break
    end
end
end
