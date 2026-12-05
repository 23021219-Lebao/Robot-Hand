function acceleration = motor(pwm, shaft, speed, tension, pulses, settings)
%#codegen
% First-order reduction of rotor dynamics with a linear torque-speed curve.
speedMax = settings(1);
tau = settings(2);
brakeTau = settings(3);
radius = settings(4);
stall = settings(5);
travel = settings(6);
acceleration = zeros(5,1);
for f = 1:5
    neutral = pulses(f,3);
    delta = pwm(f)-neutral;
    if abs(delta) < 2
        acceleration(f) = -speed(f)/brakeTau;
        continue
    end
    if delta > 0
        demand = min(1,delta/(pulses(f,1)-neutral));
        loadFraction = tension(f)*radius/stall;
        % The speed drive compensates for cable load within its stall torque.
        fraction = max(0,min(demand,1-loadFraction));
    else
        demand = min(1,delta/(pulses(f,2)-neutral));
        fraction = -demand;
    end
    if (shaft(f) >= travel && fraction > 0) || (shaft(f) <= 0 && fraction < 0)
        fraction = 0;
    end
    demandSpeed = speedMax*fraction;
    responseTime = tau;
    if demandSpeed*speed(f) <= 0 || abs(demandSpeed) < abs(speed(f))
        responseTime = brakeTau;
    end
    acceleration(f) = (demandSpeed-speed(f))/responseTime;
end
end
