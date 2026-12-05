function [pwm, state, filtered] = controller(ref, shaft, adc, time, mode, pulses, timeout, threshold, settings, approachAngle)
%#codegen
% States are IDLE=0, CLOSING=1, OPENING=2, FORCE_HOLD=3, TIMEOUT=4.
persistent phase started forceADC stoppedReference
if isempty(phase)
    phase = zeros(5,1);
    started = zeros(5,1);
    forceADC = zeros(5,1);
    stoppedReference = zeros(5,1);
end

responseGain = settings(1);
deadband = settings(2);
alpha = settings(3);
speedMax = settings(4);
approachFraction = settings(5);
approachSpeed = settings(6);
nearLimitSpeed = settings(7);
relieveDuringHold = numel(settings) >= 9;
pwm = zeros(5,1);
for f = 1:5
    forceADC(f) = forceADC(f) + alpha*(adc(f) - forceADC(f));
    forceForBrake = max(adc(f),forceADC(f));
    target = ref(f);
    errorDeg = target - shaft(f);
    direction = 0;
    if errorDeg > deadband
        direction = 1;
    elseif errorDeg < -deadband
        direction = 2;
    end

    wasStopped = phase(f) >= 3;
    if phase(f) == 3
        % Keep the latch while holding the same close request. A lower
        % request or switching to angle control clears it.
        wasStopped = mode == 1 && target >= stoppedReference(f) - 2*deadband;
    elseif phase(f) == 4
        wasStopped = abs(target - stoppedReference(f)) <= 2*deadband;
    end
    if ~wasStopped
        if direction ~= phase(f)
            started(f) = time;
        end
        phase(f) = direction;
        canLatch = direction == 1 || (relieveDuringHold && direction == 0 && target > deadband);
        if canLatch && mode == 1 && forceForBrake >= threshold(f)
            phase(f) = 3;
            stoppedReference(f) = target;
        elseif direction ~= 0 && time-started(f) >= timeout(f,direction)
            phase(f) = 4;
            stoppedReference(f) = target;
        end
    end

    neutral = pulses(f,3);
    pulse = neutral;
    if phase(f) == 3 && relieveDuringHold
        excess = max(0,forceADC(f)-threshold(f)-settings(end-1));
        relief = min(settings(end),0.08*excess)/speedMax;
        pulse = neutral + relief*(pulses(f,2)-neutral);
    elseif phase(f) == 1 || phase(f) == 2
        demandedSpeed = min(speedMax,responseGain*abs(errorDeg));
        if phase(f) == 1 && mode == 1
            if shaft(f) >= approachAngle(f) || forceForBrake >= approachFraction*threshold(f)
                contactProgress = max(0,(forceForBrake/threshold(f)-approachFraction)/(1-approachFraction));
                contactSpeed = approachSpeed + contactProgress*(nearLimitSpeed-approachSpeed);
                demandedSpeed = min(demandedSpeed,contactSpeed);
            end
        end
        pulse = neutral + (demandedSpeed/speedMax)*(pulses(f,phase(f))-neutral);
    end
    % Quantize the offset relative to each calibrated neutral to emulate PCA9685.
    pwm(f) = neutral + round((pulse-neutral)*4096/20000)*20000/4096;
end
state = phase;
filtered = forceADC;
end
