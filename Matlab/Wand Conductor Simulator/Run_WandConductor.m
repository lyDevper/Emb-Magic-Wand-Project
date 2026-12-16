%% Wand Conductor V2
% Start in Mouse mode. Select Serial for the Estimate_LinVelo_Proto firmware.
% The latest 4-by-4 normalized command matrix is in simulatorFigure.UserData.
config = wand.defaultConfig();
config.source = "Mouse";
config.port = "COM9";
config.baud = 115200;

%% Launch the dashboard
simulatorFigure = wand.simulator(config);
