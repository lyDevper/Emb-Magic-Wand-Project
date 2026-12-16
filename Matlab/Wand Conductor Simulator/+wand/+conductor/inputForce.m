function [force,available] = inputForce(motion,p)
%INPUTFORCE Use only the selected Home XY signal, ignoring Z and position.
if p.velocityDrive
    signal = motion.velocity_mps(1:2);
    gain = p.velocityGain;
    deadband = p.velocityBand;
else
    signal = motion.linAccel_mps2(1:2);
    gain = p.accelGain;
    deadband = p.accelBand;
end

% Subtract the radial deadband without changing the force direction.
available = all(isfinite(signal));
force = [0 0];
magnitude = norm(signal);
if available && magnitude > deadband
    force = gain * (magnitude-deadband) * (signal/magnitude);
end
end
