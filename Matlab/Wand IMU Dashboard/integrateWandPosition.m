function [position_m, state] = integrateWandPosition(state, time_s, velocity_mps, gap)
%INTEGRATEWANDPOSITION Trapezoidal integration of one Home velocity sample.
% Pass [] as state at startup or after setting Home. A gap or missing
% velocity holds the accumulated displacement without guessing lost motion.
if isempty(state)
    state = struct('position', zeros(1, 3), 'velocity', nan(1, 3), 'time', NaN);
end
velocity_mps = reshape(velocity_mps, 1, 3);
dt = time_s - state.time;
if ~gap && dt > 0 && isfinite(dt) && all(isfinite([state.velocity velocity_mps]))
    state.position = state.position + 0.5 * dt * (state.velocity + velocity_mps);
end
state.time = time_s;
state.velocity = velocity_mps;
position_m = state.position;
if any(~isfinite(velocity_mps))
    position_m(:) = NaN;
end
end
