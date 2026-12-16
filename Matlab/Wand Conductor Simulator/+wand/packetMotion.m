function [motion,dt] = packetMotion(sample, previous, stale)
%PACKETMOTION Integrate Home velocity only across contiguous valid samples.
motion.time_s = sample.time_s;
motion.linAccel_mps2 = sample.signals(4,:);
motion.velocity_mps = sample.signals(5,:);
motion.position_m = [0 0 0];
dt = 0;
if isempty(previous) || sample.homeChanged || sample.newTimeline
    return
end
motion.position_m = previous.position_m;
interval = sample.time_s - previous.time_s;
if stale || sample.gap || interval <= 0 || interval > 0.25 || ...
        any(~isfinite([previous.velocity_mps motion.velocity_mps]))
    return
end
dt = interval;
% A rest acknowledgement resets the velocity estimate, preserving displacement.
if ~sample.stopUpdate
    motion.position_m = previous.position_m + ...
        0.5 * dt * (previous.velocity_mps + motion.velocity_mps);
end
end
