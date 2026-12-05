function [pwm, state, filtered, command, approachRef] = benchmark_controller( ...
    ref, shaft, adc, time, mode, pulses, timeout, forceRefADC, settings, approachAngle)
%#codegen
% 0 idle, 1 closing, 2 opening, 3 force control/hold, 4 timeout.
assert(isscalar(forceRefADC) || numel(forceRefADC)==5, ...
    'Force reference must be scalar or contain one value per fingertip.');
forceTargets = zeros(5,1);
for f = 1:5
    forceTargets(f) = forceRefADC(min(f,numel(forceRefADC)));
end
if settings(1) == 4
    % Saved palm controller with its original force latch and relief behavior.
    [pwm,state,filtered] = robot_hand.controller(ref,shaft,adc,time,mode,pulses, ...
        timeout,max(1,forceTargets),settings(19:27),approachAngle);
    command = reshape(ref,5,1);
    approachRef = command;
    return
end
persistent phase started wasGrasping ramp bias forceIntegral angleIntegral lastError lastAngleError
persistent lastFeedback lastShaft forceD angleD filteredADC latchedCommand
if isempty(phase)
    phase = zeros(5,1);
    started = zeros(5,1);
    wasGrasping = false(5,1);
    ramp = zeros(5,1);
    bias = zeros(5,1);
    forceIntegral = zeros(5,1);
    angleIntegral = zeros(5,1);
    lastError = zeros(5,1);
    lastAngleError = zeros(5,1);
    lastFeedback = zeros(5,1);
    lastShaft = zeros(5,1);
    forceD = zeros(5,1);
    angleD = zeros(5,1);
    filteredADC = reshape(adc,5,1);
    latchedCommand = zeros(5,1);
end
variant = settings(1);
ts = settings(2);
travel = settings(3);
motorSpeed = settings(4);
angleToSpeed = settings(5);
contactADC = settings(6);
filterADC = settings(7);
filterD = settings(8);
forceDeadband = settings(9)/1000;
angleDeadband = settings(10);
approachSpeed = settings(11);
nearSpeed = settings(12);
forceGains = settings(13:15);
angleGains = settings(16:18);
improved = variant == 3 || variant == 5;
pwm = zeros(5,1);
command = zeros(5,1);

for f = 1:5
    neutral = pulses(f,3);
    position = shaft(f);
    target = min(travel,max(0,ref(f)));
    forceTarget = forceTargets(f);
    grasp = mode == 1 && target > 0 && forceTarget > 0;
    if grasp && ~wasGrasping(f)
        started(f) = time;
    end
    wasGrasping(f) = grasp;
    filteredADC(f) = adc(f);
    if improved
        filteredADC(f) = lastFeedback(f) + filterADC*(adc(f)-lastFeedback(f));
    end
    speedLimit = approachSpeed;
    if grasp && position >= approachAngle(f)
        speedLimit = nearSpeed;
    end
    move = positionStep(target-ramp(f),speedLimit*ts);
    ramp(f) = ramp(f) + move;
    if variant ~= 1 && ~grasp
        ramp(f) = target;
    end

    oldPhase = phase(f);
    speed = 0;
    command(f) = position;
    if grasp && variant == 1 && oldPhase == 4
        % An unsuccessful close remains stopped until the next open command.
        command(f) = latchedCommand(f);
    elseif grasp && (oldPhase == 3 || (variant == 1 && adc(f) >= forceTarget) || ...
            (variant ~= 1 && adc(f) >= contactADC))
        if oldPhase ~= 3
            bias(f) = position;
            latchedCommand(f) = position;
            forceIntegral(f) = 0;
            forceD(f) = 0;
        end
        phase(f) = 3;
        if variant == 1
            command(f) = latchedCommand(f);
        else
            errorForce = (forceTarget-filteredADC(f))/1000;
            slope = (errorForce-lastError(f))/ts;
            if improved
                slope = -(filteredADC(f)-lastFeedback(f))/(1000*ts);
                slope = forceD(f) + filterD*(slope-forceD(f));
            end
            if oldPhase ~= 3
                slope = 0;
            end
            forceD(f) = slope;
            lastError(f) = errorForce;
            if improved && abs(errorForce) <= forceDeadband
                % Keep the preceding angle target. Continue updating filter memory.
                command(f) = latchedCommand(f);
            else
                lower = 0;
                upper = target;
                if variant == 5
                    angleStep = nearSpeed*ts;
                    lower = min(target,max(0,latchedCommand(f)-angleStep));
                    upper = min(target,latchedCommand(f)+angleStep);
                end
                [command(f), forceIntegral(f)] = pidOutput(errorForce,slope, ...
                    forceIntegral(f),forceGains,ts,bias(f),lower,upper,improved);
            end
            latchedCommand(f) = command(f);
            speed = min(nearSpeed,max(-nearSpeed,angleToSpeed*(command(f)-position)));
        end
        angleIntegral(f) = 0;
    else
        if oldPhase == 3 || oldPhase == 4
            ramp(f) = target;
            angleIntegral(f) = 0;
            angleD(f) = 0;
        end
        errorDeg = ramp(f)-position;
        if variant == 1
            command(f) = ramp(f);
            speed = min(speedLimit,max(-speedLimit,angleToSpeed*errorDeg));
        else
            slope = (errorDeg-lastAngleError(f))/ts;
            if improved
                slope = -(position-lastShaft(f))/ts;
                slope = angleD(f) + filterD*(slope-angleD(f));
            end
            if oldPhase == 3 || oldPhase == 4
                slope = 0;
            end
            lastAngleError(f) = errorDeg;
            angleD(f) = slope;
            lowerSpeed = max(-speedLimit,-angleToSpeed*position);
            upperSpeed = min(speedLimit,angleToSpeed*(travel-position));
            if ~improved || abs(errorDeg) > angleDeadband
                [speed,angleIntegral(f)] = pidOutput(errorDeg,slope,angleIntegral(f), ...
                    angleGains,ts,0,lowerSpeed,upperSpeed,improved);
            end
        end
        % The position PID acts through a virtual angle request and the existing PWM drive.
        if variant ~= 1
            command(f) = min(travel,max(0,position + speed/angleToSpeed));
        end
        phase(f) = double(speed > 0) + 2*double(speed < 0);
        if variant == 1 && grasp && time-started(f) >= timeout(f,1)
            phase(f) = 4;
            speed = 0;
            latchedCommand(f) = position;
            command(f) = position;
        end
    end
    lastFeedback(f) = filteredADC(f);
    lastShaft(f) = position;
    pulse = neutral;
    if speed > 0
        pulse = neutral + speed/motorSpeed*(pulses(f,1)-neutral);
    elseif speed < 0
        pulse = neutral - speed/motorSpeed*(pulses(f,2)-neutral);
    end
    pwm(f) = neutral + round((pulse-neutral)*4096/20000)*20000/4096;
end
state = phase;
filtered = filteredADC;
approachRef = ramp;
end

function step = positionStep(error,limit)
step = min(limit,max(-limit,error));
end

function [output,integral] = pidOutput(error,slope,integral,gains,ts,bias,lower,upper,clamp)
increment = gains(2)*ts*error;
base = bias + gains(1)*error + gains(3)*slope;
unsaturated = base + integral + increment;
if ~clamp || ~((unsaturated > upper && increment > 0) || ...
        (unsaturated < lower && increment < 0))
    integral = integral + increment;
end
output = min(upper,max(lower,base+integral));
end
