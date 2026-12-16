function [H,state,info] = valley(motion,state,p,dt)
%VALLEY Convert Home motion or tilt into normalized block heights.
% Empty state starts at rest. A missing input holds the last cursor state.
if isempty(state)
    state.position = [2 2];
    state.velocity = [0 0];
end

%% External force and viscous drag
tilt = [];
if p.tiltDrive
    if ~isfield(state,'tilt')
        state.tilt = [];
    end
    [force,available,tilt] = wand.conductor.tiltGravityForce(motion.homePose,p,dt,state.tilt);
else
    [force,available] = wand.conductor.inputForce(motion,p);
end
state.tilt = tilt;
if available
    state = wand.conductor.cursorDynamics(state,force,p,dt);
end

%% Sample the landscape with high Y in matrix row one
[X,Y] = meshgrid(.5:3.5,3.5:-1:.5);
H = wand.conductor.valleyHeight(X,Y,state.position,p);

%% Cursor diagnostics in virtual stage units
info.position = state.position;
info.velocity = state.velocity;
info.force = force;
info.tilt = tilt;
info.drag = -p.viscosity*state.velocity;
info.available = available;
end
