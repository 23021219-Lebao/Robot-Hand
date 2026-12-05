function tension = tendon(shaft, speed, q, w, lever, q0, settings)
%#codegen
% The same signed moment arms govern cable payout and joint torque.
radius = settings(1);
stiffness = settings(2);
damping = settings(3);
stall = settings(4);
stretch = radius*shaft(:)*(pi/180) - lever*(q(:)-q0(:));
stretchRate = radius*speed(:)*(pi/180) - lever*w(:);
tension = zeros(5,1);
for f = 1:5
    if stretch(f) > 0
        force = stiffness*stretch(f) + damping*min(1,stretch(f)/0.001)*stretchRate(f);
        tension(f) = min(stall/radius,max(0,force));
    end
end
end
