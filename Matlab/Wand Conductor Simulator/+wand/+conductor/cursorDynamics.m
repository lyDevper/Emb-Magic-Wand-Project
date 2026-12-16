function state = cursorDynamics(state,force,p,dt)
%CURSORDYNAMICS Advance a planar mass in cells and seconds.
% m dv/dt = F - b v. Each sample holds F constant. There is no spring.
% Short steps limit the time spent beyond a wall before resolving contact.
steps = max(1,ceil(dt/.01));
step = dt/steps;
rate = p.viscosity / p.mass;

% Integrate velocity and displacement analytically for constant input.
% expm1 avoids subtracting two nearly equal exponentials for small steps.
if rate == 0
    velocityWeight = step;
    positionWeight = step^2/2;
else
    velocityWeight = -expm1(-rate*step)/rate;
    positionWeight = (step-velocityWeight)/rate;
end
for k = 1:steps
    acceleration = force/p.mass - rate*state.velocity;
    state.position = state.position + step*state.velocity + positionWeight*acceleration;
    state.velocity = state.velocity + velocityWeight*acceleration;

    % Inelastic walls cancel only the outward normal velocity.
    outward = (state.position <= 0 & state.velocity < 0) | ...
              (state.position >= 4 & state.velocity > 0);
    state.position = min(4,max(0,state.position));
    state.velocity(outward) = 0;
end
end
