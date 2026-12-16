function [H, state, info] = valley(motion, state, p, dt)
%VALLEY Convert planar motion into a normalized 4-by-4 command surface.
% Position is relative to Home in metres. Dynamics use cells and seconds.
centre = [2 2];
if isempty(state)
    state.position = centre;
    state.velocity = [0 0];
end
target = centre + motion.position_m(1:2) * p.scale;
target = min(4, max(0, target));
velocity = motion.velocity_mps(1:2) * p.scale;
damping = 2 * p.ratio * sqrt(p.mass * p.spring);

% Split irregular packet intervals into steps of at most 10 ms.
steps = max(1, ceil(dt / 0.01));
step = dt / steps;
for k = 1:steps
    if p.velocityDrive
        % Push with the wand velocity. A spring returns the mass to centre.
        drive = p.gain * velocity + p.spring * (centre - state.position);
    else
        drive = p.spring * (target - state.position);
    end
    force = drive - damping * state.velocity;
    state.velocity = state.velocity + step * force / p.mass;
    state.position = state.position + step * state.velocity;
    outside = state.position < 0 | state.position > 4;
    state.position = min(4, max(0, state.position));
    state.velocity(outside) = 0;
end

% Row one is the high-Y edge, matching the top of the interaction plot.
[X,Y] = meshgrid(0.5:3.5, 3.5:-1:0.5);
d2 = (X-state.position(1)).^2 + (Y-state.position(2)).^2;
H = 1 - p.depth * exp(-d2 / (2*p.radius^2));
info = struct('target',target,'mass',state.position,'drive',drive);
end
