function config = defaultConfig()
%DEFAULTCONFIG Set the source, display cadence and initial Valley parameters.
config.source = "Mouse";
config.port = "COM9";
config.baud = 115200;
config.renderHz = 30;
config.conductor = @wand.conductor.valley;

% Gains convert Home measurements into force in the virtual stage units.
config.params = struct('mass',1,'viscosity',5,'accelGain',5,'velocityGain',10, ...
    'accelBand',.08,'velocityBand',.02,'depth',1,'radius',.8,'velocityDrive',false, ...
    'tiltDrive',false,'gravity',20,'tiltBand',3,'tiltLimit',35,'smoothingMs',60);
end
