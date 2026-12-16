function view = WandDashboardView(config, serialMode, sendCommand)
%WANDDASHBOARDVIEW Create the plots once and update their data in place.

%% Window and controls
fig = figure('Name', 'Wand IMU Dashboard', 'NumberTitle', 'off', ...
    'Color', 'w', 'Units', 'normalized', 'Position', [0.05 0.07 0.88 0.82]);
view.figure = fig;
view.update = @update;
view.acknowledge = @acknowledge;
control(fig, 'text', [0.025 0.957 0.123 0.028], 'Orientation frame');
poseFrame = control(fig, 'popupmenu', [0.151 0.957 0.094 0.035], {'World', 'Home'});
control(fig, 'text', [0.26 0.957 0.13 0.028], 'Acceleration frame');
accelFrame = control(fig, 'popupmenu', [0.40 0.957 0.12 0.035], {'Sensor', 'Home'});
homeButton = control(fig, 'pushbutton', [0.54 0.957 0.12 0.035], 'Set Home');
restButton = control(fig, 'pushbutton', [0.67 0.957 0.13 0.035], 'Confirm Rest');
pauseButton = control(fig, 'togglebutton', [0.82 0.957 0.15 0.035], 'Pause View');
homeSent = [];
restSent = [];
notice = '';
noticeTime = [];
pauseButton.Callback = @togglePause;
if serialMode
    homeButton.Callback = @(~, ~) request('h');
    restButton.Callback = @(~, ~) request('v');
else
    set([homeButton restButton], 'Enable', 'off');
end
status = control(fig, 'text', [0.035 0.009 0.93 0.029], 'Waiting for packets');
status.HorizontalAlignment = 'left';

%% Synchronized histories
colors = [0.82 0.17 0.18; 0.08 0.54 0.30; 0.13 0.36 0.79];
historyTitles = {'Gyroscope in Sensor', 'Accelerometer in Sensor', ...
    'Compensated acceleration in Sensor', 'Estimated acceleration in Home', ...
    'Estimated velocity in Home'};
units = {'deg/s', 'g', 'g', 'm/s^2', 'm/s'};
% Keep packet order in traces. The positions place accelerometer first visually.
left = 0.025;
right = 0.51;
width = 0.465;
height = 0.213;
rowBottom = [0.724 0.501 0.278 0.055];
historyPositions = [left  rowBottom(2) width height;
                    left  rowBottom(1) width height;
                    left  rowBottom(3) width height;
                    right rowBottom(3) width height;
                    left  rowBottom(4) width height];
historyAxes = gobjects(1, 5);
traces = gobjects(5, 3);
for k = 1:5
    panel = plotPanel(fig, historyPositions(k, :));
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
legend(historyAxes(2), traces(2, :), {'X', 'Y', 'Z'}, 'Location', 'northeast');
xlabel(historyAxes(end), 'ESP32 sample time (s)');
linkaxes(historyAxes, 'x');
xlim(historyAxes(1), [0 config.history_s]);

%% 3D pose and vectors
% Pose spans two rows. Keep both vector cameras beside the velocity history.
halfWidth = (width - 0.01) / 2;
poseView = referenceView(fig, [right rowBottom(2) width (2*height + 0.01)], colors);
accelView = referenceView(fig, [right rowBottom(4) halfWidth height], colors);
velocityView = referenceView(fig, [right+halfWidth+0.01 rowBottom(4) halfWidth height], colors);
poseAxes = poseView.axes;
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
displayedSample = [];
poseFrame.Callback = @(~, ~) changePoseFrame();
accelFrame.Callback = @(~, ~) changeAccelerationFrame();
drawScenes();

%% Controls
    function togglePause(button, ~)
        if button.Value
            button.String = 'Resume View';
            status.String = 'View paused. Acquisition continues.';
        else
            button.String = 'Pause View';
            status.String = 'Resuming live view...';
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
        if command == 'h'
            homeSent = tic;
            homeButton.String = 'Home sent...';
        else
            restSent = tic;
            restButton.String = 'Rest sent...';
        end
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
        if pauseButton.Value
            return;
        end
        if ~isempty(times)
            timeRight = max(config.history_s, times(end));
            visible = times >= timeRight - config.history_s;
            for signal = 1:5
                for component = 1:3
                    column = 3*(signal-1) + component;
                    set(traces(signal, component), 'XData', times(visible), ...
                        'YData', values(visible, column));
                end
            end
            xlim(historyAxes(1), [timeRight-config.history_s timeRight]);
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
        poseName = 'World (+Z down)';
        if poseFrame.Value == 2
            poseName = 'Home';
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
            velocity = displayedSample.signals(5, :);
        end
        showPose(pose, poseName);
        showVector(accelView, accelArrow, accel, ['Compensated accel in ' accelName], accelUnit);
        showVector(velocityView, velocityArrow, velocity, 'Estimated velocity in Home', 'm/s');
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
        q = q / norm(q);
        w = q(1); x = q(2); y = q(3); z = q(4);
        rotation = [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y);
                    2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x);
                    2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)];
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
scene.detail = control(panel, 'text', [0 0.78 1 0.11], '');
ax = axes('Parent', panel, 'Units', 'normalized', 'Position', [0.12 0.15 0.76 0.54]);
scene.axes = ax;
hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
% Keep equal data scales and let MATLAB refit the camera as the window resizes.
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
