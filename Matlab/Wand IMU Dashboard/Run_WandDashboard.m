%% Data source
% Run this section and the sections below. The demo needs no serial device.
% For a live run, upload Estimate_LinVelo_Proto, then close Arduino Serial Monitor.
config.source = "serial";       % Change to "serial" for the tagged JSON stream.
config.port = "COM9";
config.baud = 115200;

%% Display settings
config.history_s = 10;
config.render_Hz = 15;
config.stale_s = 1;

%% Open dashboard
% After attitude settles, set Home and confirm rest with the wand still.
dashboardFigure = WandDashboard(config);
