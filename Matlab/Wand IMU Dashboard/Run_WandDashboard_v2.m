%% Data source
% Run this section and the sections below. The demo needs no serial device.
% For a live run, upload Estimate_LinVelo_Proto, then close Arduino Serial Monitor.
config.source = "serial";       % Change to "demo" to preview without hardware.
config.port = "COM9";
config.baud = 115200;

%% Display settings
config.history_s = 10;
config.trail_s = 2;  % Fading tip trails. Position also shows the full history window.
config.render_Hz = 15;
config.stale_s = 1;

%% Open dashboard
% Set Home to zero position, then confirm rest with the wand still.
dashboardFigure = WandDashboard(config, @WandDashboardView_v2);
