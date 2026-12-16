function [force,available,tilt] = tiltGravityForce(q,p,dt,previousTilt)
%TILTGRAVITYFORCE Map a Home-from-wand WXYZ rotation to planar gravity.
% Tilt is a two-component angle in degrees pointing downhill in Home XY.
force = [0 0];
tilt = [];
scale = norm(q);
available = numel(q)==4 && isfinite(scale) && scale > eps;
if ~available
    return
end
q = q/scale;
w = q(1); x = q(2); y = q(3); z = q(4);
% Third column of the rotation matrix, the tilted plane's upward normal.
xy = 2*[x*z+w*y y*z-w*x];
vertical = 1-2*(x*x+y*y);
r = norm(xy);
tilt = [0 0];
if r > 1e-10
    tilt = min(p.tiltLimit,atan2d(r,vertical))*(xy/r);
end
% Filter the vector so the direction can cross the +/-180 degree seam.
if ~isempty(previousTilt) && dt > 0 && p.smoothingMs > 0
    weight = -expm1(-1000*dt/p.smoothingMs);
    tilt = previousTilt + weight*(tilt-previousTilt);
end
angle = norm(tilt);
if angle > p.tiltBand
    % Remove the deadband continuously while retaining full-scale gravity.
    effective = (min(angle,p.tiltLimit)-p.tiltBand)*p.tiltLimit/(p.tiltLimit-p.tiltBand);
    force = p.mass*p.gravity*sind(effective)*(tilt/angle);
end
end
