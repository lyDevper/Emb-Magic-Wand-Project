%% ESP32 live vector dashboard
% Receives newline-terminated CSV: time (s), x, y, z.
% Close Arduino Serial Monitor before running this file.

liveVectorDashboard("COM9");  % Change to your ESP32 port

function liveVectorDashboard(port)
    % Local function scope releases the serial object when acquisition ends.
    baud = 115200;
    window = 10;       % Visible time history (seconds)
    maxPoints = 2000;  % Bounded graphics history
    limit = 1.5;       % Fixed component and 3D axis limits

    %% Serial connection
    s = serialport(port, baud);
    configureTerminator(s, "LF");
    s.Timeout = 1;
    flush(s, "input");

    %% Dashboard layout
    fig = figure('Name', 'ESP32 Live Vector Dashboard', ...
        'NumberTitle', 'off', 'Position', [100 100 1100 550]);
    setappdata(fig, 'Running', true);
    layout = tiledlayout(fig, 1, 2, 'Padding', 'compact');

    % Create graphics objects once; update their data instead of redrawing.
    ax = nexttile(layout);
    hold(ax, 'on'); grid(ax, 'on');
    colors = [0.85 0.2 0.2; 0.2 0.65 0.3; 0.2 0.4 0.9];
    lines = gobjects(1, 3);
    for k = 1:3
        lines(k) = animatedline(ax, 'Color', colors(k,:), ...
            'LineWidth', 1.5, 'MaximumNumPoints', maxPoints);
    end
    xlabel(ax, 'Time (s)'); ylabel(ax, 'Vector component');
    title(ax, 'Vector components');
    legend(ax, lines, {'X','Y','Z'});
    xlim(ax, [0 window]); ylim(ax, [-limit limit]);

    %% 3D vector, anchored at the origin
    ax3 = nexttile(layout);
    grid(ax3, 'on'); hold(ax3, 'on');
    % Scale = 0 disables automatic scaling, preserving vector magnitude.
    arrow = quiver3(ax3, 0, 0, 0, 0, 0, 0, 0, ...
        'Color', [0.5 0.1 0.8], 'LineWidth', 3, 'MaxHeadSize', 0.4);
    xlabel(ax3, 'X'); ylabel(ax3, 'Y'); zlabel(ax3, 'Z');
    axis(ax3, 'equal');
    xlim(ax3, [-limit limit]); ylim(ax3, [-limit limit]);
    zlim(ax3, [-limit limit]); axis(ax3, 'vis3d');
    view(ax3, 35, 25);
    info = title(ax3, 'Waiting for data...');

    uicontrol(fig, 'Style', 'pushbutton', 'String', 'Stop', ...
        'Units', 'normalized', 'Position', [0.90 0.95 0.08 0.04], ...
        'Callback', @(~,~) setappdata(fig, 'Running', false));

    %% Acquisition and visualization
    lastTime = -Inf;
    while isgraphics(fig) && getappdata(fig, 'Running')
        % Avoid blocking when no bytes are waiting; keep UI responsive.
        if s.NumBytesAvailable == 0
            pause(0.005);
            continue;
        end

        raw = readline(s);  % Read through the LF terminator
        if ~isgraphics(fig) || ~getappdata(fig, 'Running'), break; end
        if isempty(raw) || ~isstring(raw) || ismissing(raw), continue; end

        % Reject malformed messages rather than plotting invalid samples.
        fields = split(strtrim(raw), ',');
        data = str2double(fields);
        if numel(data) ~= 4 || any(~isfinite(data)), continue; end
        t = data(1);
        v = data(2:4);

        % Clear history if the ESP32 restarts and its timestamp resets.
        if t < lastTime
            for k = 1:3, clearpoints(lines(k)); end
        end
        lastTime = t;

        for k = 1:3
            addpoints(lines(k), t, v(k));
        end
        right = max(window, t);
        xlim(ax, [right-window right]);

        set(arrow, 'UData', v(1), 'VData', v(2), 'WData', v(3));
        info.String = sprintf('X: %+.3f  Y: %+.3f  Z: %+.3f\nMagnitude: %.3f', ...
            v(1), v(2), v(3), norm(v));

        % Graphics refresh is throttled; incoming samples are still plotted.
        drawnow limitrate;
    end
    disp('Serial acquisition stopped.');
end
