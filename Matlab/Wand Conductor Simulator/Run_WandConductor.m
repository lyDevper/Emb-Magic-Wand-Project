%% Launch from this folder. Serial uses the same firmware as Wand IMU Dashboard.
config.source = "Mouse";    % Mouse, Demo or Serial
config.port = "COM9";
config.baud = 115200;
config.renderHz = 30;
config.conductor = @wand.valley;
simulatorFigure = wand.simulator(config);
