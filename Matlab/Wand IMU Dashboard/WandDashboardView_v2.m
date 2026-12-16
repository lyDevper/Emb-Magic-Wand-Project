function view = WandDashboardView_v2(config, serialMode, sendCommand)
%WANDDASHBOARDVIEW_V2 Show motion histories and enlarged 3D views.

%% Window and controls
fig = figure('Name', 'Wand IMU Dashboard v2', 'NumberTitle', 'off', ...
    'Color', 'w', 'Units', 'normalized', 'Position', [0.05 0.07 0.88 0.82]);
view.figure = fig;
view.update = @update;
view.acknowledge = @acknowledge;
view.deviceMessage = @deviceMessage;
view.motionSample = @motionSample;
integration = [];
homeStart = 0;
resetPositionScale = true;
trailSeconds = 2;
if isfield(config, 'trail_s')
    trailSeconds = config.trail_s;
end
control(fig, 'text', [0.025 0.957 0.123 0.028], 'Orientation frame');
poseFrame = control(fig, 'popupmenu', [0.151 0.957 0.094 0.035], {'World', 'Home'});
control(fig, 'text', [0.26 0.957 0.13 0.028], 'Acceleration frame');
accelFrame = control(fig, 'popupmenu', [0.40 0.957 0.12 0.035], {'Sensor', 'Home'});
calButton = control(fig, 'pushbutton', [0.535 0.957 0.115 0.035], 'Calibrate IMU');
calButton.TooltipString = 'Place the wand level and still, then click to send c. Follow the prompts below.';
homeButton = control(fig, 'pushbutton', [0.66 0.957 0.09 0.035], 'Set Home');
restButton = control(fig, 'pushbutton', [0.76 0.957 0.105 0.035], 'Confirm Rest');
pauseButton = control(fig, 'togglebutton', [0.875 0.957 0.105 0.035], 'Pause View');
calSent = [];
calMessage = '';
calFinished = [];
homeSent = [];
restSent = [];
notice = '';
noticeTime = [];
pauseButton.Callback = @togglePause;
if serialMode
    calButton.Callback = @(~, ~) request('c');
    homeButton.Callback = @(~, ~) request('h');
    restButton.Callback = @(~, ~) request('v');
else
    set([calButton homeButton restButton], 'Enable', 'off');
end
status = control(fig, 'text', [0.035 0.009 0.93 0.029], 'Waiting for packets');
status.HorizontalAlignment = 'left';

%% Synchronized histories
colors = [0.82 0.17 0.18; 0.08 0.54 0.30; 0.13 0.36 0.79];
historyTitles = {'Gyroscope in Sensor', ...
    'Compensated acceleration in Sensor', 'Estimated acceleration in Home', ...
    'Estimated velocity in Home'};
units = {'deg/s', 'g', 'm/s^2', 'cm/s'};
cmPerMeter = 100;
signalRows = [1 3 4 5]; % Skip raw accelerometer data in packet row 2.
left = 0.025;
right = 0.51;
width = 0.465;
height = 0.213;
rowBottom = [0.724 0.501 0.278 0.055];
historyAxes = gobjects(1, numel(signalRows));
traces = gobjects(numel(signalRows), 3);
for k = 1:numel(signalRows)
    panel = plotPanel(fig, [left rowBottom(k) width height]);
    ax = axes('Parent', panel, 'Units', 'normalized', 'Position', [0.13 0.24 0.84 0.62]);
    historyAxes(k) = ax;
    hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
    for dim = 1:3
        traces(k, dim) = plot(ax, NaN, NaN, 'Color', colors(dim, :), 'LineWidth', 1.2);
    end
    title(ax, historyTitles{k});
    ylabel(ax, units{k});
    if k < 4
        ax.XTickLabel = [];
    end
end
legend(historyAxes(1), traces(1, :), {'X', 'Y', 'Z'}, 'Location', 'northeast');
xlabel(historyAxes(end), 'ESP32 sample time (s)');
linkaxes(historyAxes, 'x');
xlim(historyAxes(1), [0 config.history_s]);

%% 3D pose and vectors
% Each 3D panel spans two history rows.
halfWidth = (width - 0.01) / 2;
sceneHeight = 2*height + 0.01;
poseView = referenceView(fig, [right rowBottom(2) halfWidth sceneHeight], colors);
positionView = referenceView(fig, [right+halfWidth+0.01 rowBottom(2) halfWidth sceneHeight], colors);
accelView = referenceView(fig, [right rowBottom(4) halfWidth sceneHeight], colors);
velocityView = referenceView(fig, [right+halfWidth+0.01 rowBottom(4) halfWidth sceneHeight], colors);
poseAxes = poseView.axes;
% The down-positive camera places the X and Y labels above the box.
poseAxes.Position = [0.10 0.08 0.80 0.62];
setPoseCamera();

% The box, tip marker and body axes share one wand-to-display transform.
body = hgtransform('Parent', poseAxes, 'Visible', 'off');
vertices = [-0.65 -0.17 -0.12; 0.65 -0.17 -0.12; 0.65 0.17 -0.12; -0.65 0.17 -0.12;
            -0.65 -0.17 0.12; 0.65 -0.17 0.12; 0.65 0.17 0.12; -0.65 0.17 0.12];
faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch('Parent', body, 'Vertices', vertices, 'Faces', faces, ...
    'FaceColor', [0.30 0.49 0.73], 'FaceAlpha', 0.48, 'EdgeColor', [0.16 0.24 0.36]);
line('Parent', body, 'XData', 0.65, 'YData', 0, 'ZData', 0, ...
    'LineStyle', 'none', 'Marker', 'o', 'MarkerSize', 7, ...
    'MarkerFaceColor', colors(1, :), 'MarkerEdgeColor', colors(1, :));
for dim = 1:3
    endpoint = zeros(1, 3);
    endpoint(dim) = 0.88;
    line('Parent', body, 'XData', [0 endpoint(1)], 'YData', [0 endpoint(2)], ...
        'ZData', [0 endpoint(3)], 'Color', colors(dim, :), 'LineWidth', 2.4);
end

accelArrow = vectorArrow(accelView.axes, [0.57 0.22 0.66]);
velocityArrow = vectorArrow(velocityView.axes, [0.05 0.50 0.56]);
positionArrow = vectorArrow(positionView.axes, [0.89 0.36 0.06]);
poseView.trail.EdgeColor = [0.12 0.40 0.85];
accelView.trail.EdgeColor = [0.00 0.52 0.43];
velocityView.trail.EdgeColor = [0.82 0.30 0.05];
positionView.trail.EdgeColor = [0.18 0.30 0.76];
positionPath = makeTrail(positionView.axes);
set(positionPath, 'EdgeColor', positionView.trail.EdgeColor, ...
    'EdgeAlpha', 0.20, 'LineWidth', 0.75, 'Tag', 'PositionPath');
trailAge = [];
trailValues = nan(0, 24);
currentPosition = nan(1, 3);
displayedSample = [];
poseFrame.Callback = @(~, ~) changePoseFrame();
accelFrame.Callback = @(~, ~) changeAccelerationFrame();
drawScenes();

%% Controls
    function togglePause(button, ~)
        if button.Value
            button.String = 'Resume View';
            if isempty(calSent)
                status.String = 'View paused. Acquisition continues.';
            end
        else
            button.String = 'Pause View';
        end
        drawnow nocallbacks
    end

    function request(command)
        % A successful serial write is not proof the firmware accepted the request.
        try
            sendCommand(command);
        catch err
            errordlg(err.message, 'Wand command failed', 'non-modal');
            return;
        end
        if command == 'c'
            calSent = tic;
            calFinished = [];
            calMessage = 'Calibration requested. Keep the IMU level and still.';
            status.String = calMessage;
            calButton.String = 'Calibrating...';
            set([calButton homeButton restButton], 'Enable', 'off');
        elseif command == 'h'
            homeSent = tic;
            homeButton.String = 'Home sent...';
        else
            restSent = tic;
            restButton.String = 'Rest sent...';
        end
    end

    function deviceMessage(line)
        if isempty(calSent)
            return;
        end
        if startsWith(line, {'1/2 ', '2/2 ', 'Movement complete'})
            calMessage = line;
        elseif startsWith(line, 'Calibration saved.')
            finishCalibration('Calibration saved. Wait 3 seconds, then set Home and confirm rest.');
        elseif startsWith(line, {'IMU unavailable', 'Accel/gyro calibration failed', ...
                'Magnetometer calibration failed', 'Calibration active but not saved', ...
                '# Setup or calibration failed'})
            finishCalibration(line);
        end
    end

    function finishCalibration(message)
        calSent = [];
        calFinished = tic;
        calMessage = message;
        calButton.String = 'Calibrate IMU';
        set([calButton homeButton restButton], 'Enable', 'on');
    end

    function acknowledge(command)
        % Only the device's home_id change or stop event confirms the action.
        if command == 'h' && ~isempty(homeSent)
            homeSent = [];
            homeButton.String = 'Set Home';
            notice = 'Home captured';
            noticeTime = tic;
        elseif command == 'v' && ~isempty(restSent)
            restSent = [];
            restButton.String = 'Confirm Rest';
            notice = 'Rest confirmed';
            noticeTime = tic;
        end
    end

    function extra = motionSample(sample, gap)
        if sample.newTimeline || sample.homeChanged
            integration = [];
            homeStart = sample.time_s;
            resetPositionScale = true;
        end
        [position, integration] = integrateWandPosition(integration, sample.time_s, ...
            sample.signals(5, :), gap);
        extra = [position wandTip(sample.worldPose) wandTip(sample.homePose)];
    end

%% Render current history and last valid sample
    function update(times, values, sample, age, rate, counts)
        if ~isempty(homeSent) && toc(homeSent) > 2
            homeSent = [];
            homeButton.String = 'Retry Home';
        end
        if ~isempty(restSent) && toc(restSent) > 2
            restSent = [];
            restButton.String = 'Retry Rest';
        end
        % Keep device prompts visible while samples stop or the view is paused.
        if ~isempty(calSent) && toc(calSent) > 90
            finishCalibration('Calibration result unknown. Check the serial connection.');
        end
        showCalibration = ~isempty(calSent) || (~isempty(calFinished) && toc(calFinished) < 6);
        if showCalibration
            status.String = calMessage;
        elseif pauseButton.Value
            status.String = 'View paused. Acquisition continues.';
        end
        if pauseButton.Value
            return;
        end
        if ~isempty(times)
            % Convert only the display copy. Integration uses the original m/s.
            values(:,13:15) = cmPerMeter * values(:,13:15);
            timeRight = max(config.history_s, times(end));
            visible = times >= timeRight - config.history_s;
            for signal = 1:numel(signalRows)
                for component = 1:3
                    column = 3*(signalRows(signal)-1) + component;
                    set(traces(signal, component), 'XData', times(visible), ...
                        'YData', values(visible, column));
                end
            end
            xlim(historyAxes(1), [timeRight-config.history_s timeRight]);
            if resetPositionScale
                setVectorLimits(positionView.axes, 0.05);
                positionView.axes.CameraViewAngleMode = 'auto';
                resetPositionScale = false;
            end
            % Freeze this snapshot for frame changes while the view is paused.
            elapsed = times(end) - times;
            currentHome = times >= homeStart;
            path = values(currentHome & visible, 16:18);
            currentPosition = values(end, 16:18);
            drawTrail(positionPath, path);
            recent = currentHome & elapsed + age <= trailSeconds;
            trailAge = elapsed(recent) + age;
            trailValues = values(recent, :);
        end

        stale = age >= config.stale_s;
        mode = 'Waiting for packets';
        displayedSample = [];
        if ~isempty(sample) && ~stale
            displayedSample = sample;
            mode = estimatorStatus(sample);
        elseif ~isempty(sample)
            mode = sprintf('Stream stale (%.1f s)', age);
        end
        drawScenes();
        if showCalibration
            return;
        end
        if ~isempty(noticeTime) && toc(noticeTime) < 1.5
            mode = [notice '  |  ' mode];
        end
        status.String = sprintf('%s  |  %.1f packets/s  |  %d missing  |  %d malformed  |  %s', ...
            char(config.source), rate, counts(1), counts(2), mode);
    end

    function drawScenes()
        % Frame selectors also redraw the last displayed sample during Pause View.
        pose = nan(1, 4);
        accel = nan(1, 3);
        velocity = nan(1, 3);
        position = nan(1, 3);
        tipColumns = 19:21;
        poseName = 'World (+Z down)';
        if poseFrame.Value == 2
            poseName = 'Home';
            tipColumns = 22:24;
        end
        accelName = 'Sensor';
        accelUnit = 'g';
        accelRow = 3;
        if accelFrame.Value == 2
            accelName = 'Home';
            accelUnit = 'm/s^2';
            accelRow = 4;
        end

        if ~isempty(displayedSample)
            pose = displayedSample.worldPose;
            if poseFrame.Value == 2
                pose = displayedSample.homePose;
            end
            accel = displayedSample.signals(accelRow, :);
            velocity = cmPerMeter * displayedSample.signals(5, :);
            position = currentPosition;
        end
        showPose(pose, poseName);
        showVector(accelView, accelArrow, accel, ['Compensated accel in ' accelName], accelUnit);
        showVector(velocityView, velocityArrow, velocity, 'Estimated velocity in Home', 'cm/s');
        showVector(positionView, positionArrow, position, 'Integrated position in Home', 'm');
        accelColumns = 3*(accelRow-1) + (1:3);
        fadeTip(poseView.trail, trailValues(:,tipColumns));
        fadeTip(accelView.trail, trailValues(:,accelColumns));
        fadeTip(velocityView.trail, trailValues(:,13:15));
        fadeTip(positionView.trail, trailValues(:,16:18));
    end

    function fadeTip(trail, points)
        if numel(trailAge) < 2 || trailSeconds <= 0
            trail.Visible = 'off';
            return;
        end
        opacity = 0.50 * (1 - trailAge(:).' / trailSeconds);
        trail.AlphaData = [opacity; opacity];
        drawTrail(trail, points);
    end

    function changePoseFrame()
        setPoseCamera();
        drawScenes();
        drawnow nocallbacks
    end

    function changeAccelerationFrame()
        % Sensor and Home use different units, so fit the new vector afresh.
        setVectorLimits(accelView.axes, 1);
        accelView.axes.CameraViewAngleMode = 'auto';
        drawScenes();
        drawnow nocallbacks
    end

    function showPose(q, frame)
        % Hamilton quaternion in WXYZ order. The result maps wand to frame.
        poseView.heading.String = ['Wand orientation in ' frame];
        if any(~isfinite(q)) || norm(q) < eps
            body.Visible = 'off';
            poseView.detail.String = 'Pose unavailable';
            if poseFrame.Value == 2 && ~isempty(displayedSample)
                poseView.detail.String = 'Set Home to show Home orientation';
            end
            return;
        end
        rotation = wandRotation(q);
        body.Matrix = [rotation, zeros(3, 1); 0 0 0 1];
        body.Visible = 'on';
        poseView.detail.String = 'Red tip points along body +X';
    end

    function setPoseCamera()
        % World uses a down-positive Z. Change the camera, not the rotation.
        if poseFrame.Value == 1
            viewAngle = -25;
            up = [0 0 -1];
        else
            viewAngle = 25;
            up = [0 0 1];
        end
        poseAxes.View = [35 viewAngle];
        camup(poseAxes, up);
    end
end

function tip = wandTip(q)
% Same body-space point as the red marker on the wand.
tip = nan(1, 3);
if all(isfinite(q)) && norm(q) >= eps
    rotation = wandRotation(q);
    tip = 0.65 * rotation(:,1).';
end
end

function rotation = wandRotation(q)
q = q / norm(q);
w = q(1); x = q(2); y = q(3); z = q(4);
rotation = [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y);
            2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x);
            2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)];
end

function widget = control(parent, style, position, label)
% Use normalized positions for the compact control and status bars.
widget = uicontrol(parent, 'Style', style, 'Units', 'normalized', ...
    'Position', position, 'String', label, 'BackgroundColor', 'w');
end

function panel = plotPanel(fig, position)
% Give each plot a normalized cell that resizes with the dashboard.
panel = uipanel(fig, 'Units', 'normalized', 'Position', position, ...
    'BorderType', 'none', 'BackgroundColor', 'w');
end

function scene = referenceView(fig, position, colors)
% Keep the caption independent of the camera and its rotating tick labels.
panel = plotPanel(fig, position);
scene.heading = control(panel, 'text', [0 0.89 1 0.11], '');
scene.heading.FontWeight = 'bold';
scene.detail = control(panel, 'text', [0 0.83 1 0.08], '');
ax = axes('Parent', panel, 'Units', 'normalized', 'Position', [0.10 0.13 0.80 0.65]);
scene.axes = ax;
hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
% Keep equal data scales and let MATLAB refit the camera as the window resizes.
scene.trail = makeTrail(ax);
daspect(ax, [1 1 1]);
view(ax, 35, 25);
setVectorLimits(ax, 1);
ax.Interactions = [rotateInteraction zoomInteraction];
axtoolbar(ax, {'rotate', 'zoomin', 'zoomout', 'restoreview'});
labels = {'X', 'Y', 'Z'};
for dim = 1:3
    endpoint = zeros(3, 2);
    endpoint(dim, :) = [-1 1];
    plot3(ax, endpoint(1, :), endpoint(2, :), endpoint(3, :), ...
        ':', 'Color', colors(dim, :), 'LineWidth', 1);
end
xlabel(ax, labels{1}); ylabel(ax, labels{2}); zlabel(ax, labels{3});
end

function trail = makeTrail(ax)
trail = surface(ax, nan(2), nan(2), nan(2), 'FaceColor', 'none', ...
    'EdgeAlpha', 'interp', 'AlphaDataMapping', 'none', 'MeshStyle', 'row', ...
    'LineWidth', 1, 'HitTest', 'off', 'Tag', 'TipTrail');
end

function drawTrail(trail, points)
if size(points,1) < 2
    trail.Visible = 'off';
    return;
end
% Hide the second mesh row so overlapping edges do not compound opacity.
xyz = points.';
blank = nan(1, size(points,1));
set(trail, 'XData', [xyz(1,:); blank], 'YData', [xyz(2,:); blank], ...
    'ZData', [xyz(3,:); blank], 'Visible', 'on');
end

function arrow = vectorArrow(ax, color)
% Disable quiver autoscaling so arrow length is the physical magnitude.
arrow = quiver3(ax, 0, 0, 0, 0, 0, 0, 0, 'Color', color, ...
    'LineWidth', 2.6, 'MaxHeadSize', 0.5, 'Visible', 'off');
end

function showVector(scene, arrow, vector, name, unit)
% Grow untouched views to fit outliers. Leave a manually zoomed view alone.
scene.heading.String = name;
if any(~isfinite(vector))
    arrow.Visible = 'off';
    scene.detail.String = 'Vector unavailable';
    return;
end
ax = scene.axes;
limit = max(1, ceil(1.15 * max(abs(vector))));
if strcmp(unit, 'm')
    % Give centimetre-scale movements room before expanding to metres.
    limit = 0.05 * 2^max(0, ceil(log2(1.15 * max(abs(vector)) / 0.05)));
end
fitted = ax.UserData;
if limit > fitted && strcmp(ax.CameraViewAngleMode, 'auto') && ...
        isequal([ax.XLim; ax.YLim; ax.ZLim], repmat([-fitted fitted], 3, 1))
    setVectorLimits(ax, limit);
end
set(arrow, 'UData', vector(1), 'VData', vector(2), 'WData', vector(3), 'Visible', 'on');
scene.detail.String = sprintf('Magnitude %.3f %s', norm(vector), unit);
end

function setVectorLimits(ax, limit)
% Remember the automatic fit to distinguish it from a user zoom.
bounds = [-limit limit];
ticks = [-limit 0 limit];
set(ax, 'XLim', bounds, 'YLim', bounds, 'ZLim', bounds, ...
    'XTick', ticks, 'YTick', ticks, 'ZTick', ticks, 'UserData', limit);
end

function label = estimatorStatus(sample)
% Help the operator distinguish a missing reference from an invalid estimate.
if any(~isfinite(sample.worldPose))
    label = 'Waiting for valid attitude';
elseif any(~isfinite(sample.homePose))
    label = 'Set Home to enable Home plots';
elseif any(~isfinite(sample.signals(5, :)))
    label = 'Confirm rest to initialize velocity';
elseif sample.stopUpdate
    label = 'Stop update';
else
    label = sample.velocityMode;
end
end
