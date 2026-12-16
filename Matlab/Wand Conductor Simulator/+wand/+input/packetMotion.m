function [motion,dt] = packetMotion(sample,previous,stale)
%PACKETMOTION Extract Home measurements without estimating wand position.
motion.time_s = sample.time_s;
motion.homePose = sample.homePose;
motion.linAccel_mps2 = sample.signals(4,:);
motion.velocity_mps = sample.signals(5,:);

% Never apply the new force over missing time or a reference change.
dt = 0;
if isempty(previous) || stale || sample.gap || sample.newTimeline || sample.homeChanged
    return
end
interval = sample.time_s - previous.time_s;
if interval > 0 && interval <= .25
    dt = interval;
end
end
