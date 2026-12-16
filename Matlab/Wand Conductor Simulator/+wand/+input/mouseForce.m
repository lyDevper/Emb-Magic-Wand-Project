function [motion,dt] = mouseForce(xy,time,previous)
%MOUSEFORCE Emulate a joystick. Centre means zero input on both channels.
% The two signals are independent mock inputs, not derivatives of each other.
offset = (xy-[2 2])/2;
% Rotate local +Z toward the pointer. The edge represents 45 degrees.
r = norm(offset);
axisXY = [-offset(2) offset(1)]/max(r,eps);
halfAngle = 22.5*min(1,r);
motion.homePose = [cosd(halfAngle) sind(halfAngle)*axisXY 0];
motion.time_s = time;
motion.linAccel_mps2 = [3*offset 0];
motion.velocity_mps = [.8*offset 0];
dt = 0;
if ~isempty(previous) && time-previous.time_s <= .25
    dt = max(0,time-previous.time_s);
end
end
