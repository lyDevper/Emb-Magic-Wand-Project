function [motion,dt] = mouseMotion(xy, time, previous, scale)
%MOUSEMOTION Map a grid point to metres and smooth the finite differences.
motion.time_s = time;
motion.position_m = [(xy - [2 2])/scale 0];
motion.velocity_mps = [0 0 0];
motion.linAccel_mps2 = [0 0 0];
dt = 0;
if isempty(previous)
    return
end
interval = time - previous.time_s;
if interval <= 0 || interval > 0.25
    return
end
dt = interval;
alpha = 1 - exp(-dt / 0.08);
rawVelocity = (motion.position_m - previous.position_m) / dt;
motion.velocity_mps = previous.velocity_mps + alpha * (rawVelocity - previous.velocity_mps);
rawAccel = (motion.velocity_mps - previous.velocity_mps) / dt;
motion.linAccel_mps2 = previous.linAccel_mps2 + alpha * (rawAccel - previous.linAccel_mps2);
end
