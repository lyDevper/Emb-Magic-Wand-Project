%% ESP32 live vector dashboard
% Receives newline-terminated CSV: time (s), x, y, z.
% Close Arduino Serial Monitor before running this script.

liveVectorDashboard("COM9");  % Change to your ESP32 port

function liveVectorDashboard(port)
    %% Configuration
    baud = 115200;
    window = 10;       % Visible time history (s)
    maxPoints = 2000;  % Bounded graphics history
    limit = 1.5;       % Component and 3D coordinate limits
    colors = [0.85 0.2 0.2; 0.2 0.65 0.3; 0.2 0.4 0.9];
    purple = [0.5 0.1 0.8];

    %% Serial connection (released when this function exits)
    s = serialport(port, baud);
    configureTerminator(s, "LF");
    s.Timeout = 1;
    flush(s, "input");

    %% Dashboard layout
    % Normalized positions resize with the figure. The slider adjusts the
    % relative width of the plots; the bottom row is reserved for values.
    fig = figure('Name', 'ESP32 Live Vector Dashboard', ...
        'NumberTitle', 'off', 'Color', 'w', 'Resize', 'on', ...
        'Position', [100 100 1000 530]);
    setappdata(fig, 'Running', true);

    ax = axes('Parent', fig, 'Units', 'normalized', ...
        'Position', [0.09 0.29 0.43 0.54]);
    ax3 = axes('Parent', fig, 'Units', 'normalized', ...
        'Position', [0.60 0.29 0.35 0.54]);

    %% Time-series plot
    hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
    lines = gobjects(1, 3);
    for k = 1:3
        lines(k) = animatedline(ax, 'Color', colors(k,:), ...
            'LineWidth', 1.5, 'MaximumNumPoints', maxPoints);
    end
    xlabel(ax, 'Time (s)'); ylabel(ax, 'Vector component');
    title(ax, 'Vector components vs time');
    legend(ax, lines, {'X','Y','Z'}, 'Location', 'northeast');
    xlim(ax, [0 window]); ylim(ax, [-limit limit]);

    %% 3D vector and XY-plane projection
    hold(ax3, 'on');
    % Draw a stationary reference grid at Z = 0, not on the box floor.
    for a = linspace(-limit, limit, 7)
        plot3(ax3, [-limit limit], [a a], [0 0], 'Color', [0.87 0.87 0.87]);
        plot3(ax3, [a a], [-limit limit], [0 0], 'Color', [0.87 0.87 0.87]);
    end
    for k = 1:3
        p = zeros(3, 2); p(k,:) = [-limit limit];
        plot3(ax3, p(1,:), p(2,:), p(3,:), 'Color', colors(k,:), 'LineWidth', 1.1);
    end
    % Create the vector and projection objects once; update only their data.
    arrow = quiver3(ax3, 0, 0, 0, 0, 0, 0, 0, ...
        'Color', purple, 'LineWidth', 2.5, 'MaxHeadSize', 0.5);
    shadow = plot3(ax3, [0 0], [0 0], [0 0], '--', ...
        'Color', [0.55 0.55 0.55], 'LineWidth', 1.3);
    heightLine = plot3(ax3, [0 0], [0 0], [0 0], ':', ...
        'Color', [0.45 0.45 0.45], 'LineWidth', 1.5);
    foot = plot3(ax3, 0, 0, 0, 'o', 'MarkerSize', 5, ...
        'MarkerFaceColor', [0.55 0.55 0.55], 'MarkerEdgeColor', 'none');

    % Equal spatial scale preserves vector direction and magnitude.
    axis(ax3, 'equal');
    xlim(ax3, [-limit limit]); ylim(ax3, [-limit limit]);
    zlim(ax3, [-limit limit]);
    axis(ax3, 'vis3d'); view(ax3, 35, 25);
    axis(ax3, 'off');
    % Label the positive ends of the colored coordinate axes.
    names = {'X','Y','Z'};
    for k = 1:3
        p = zeros(1,3); p(k) = limit;
        text(ax3, p(1), p(2), p(3), [' ' names{k}], ...
            'Color', colors(k,:), 'FontWeight', 'bold', 'Clipping', 'off');
    end
    % An annotation stays visible even when the 3D axes are hidden.
    heading = annotation(fig, 'textbox', [0.60 0.85 0.35 0.05], ...
        'String', '3D vector', 'EdgeColor', 'none', ...
        'HorizontalAlignment', 'center', 'FontWeight', 'bold');

    %% Controls and live numerical readouts
    uicontrol(fig, 'Style', 'text', 'String', 'Plot balance', ...
        'Units', 'normalized', 'Position', [0.06 0.94 0.15 0.04], ...
        'BackgroundColor', 'w');
    uicontrol(fig, 'Style', 'slider', 'Min', 0.30, 'Max', 0.67, ...
        'Value', 0.53, 'Units', 'normalized', ...
        'Position', [0.22 0.94 0.27 0.035], ...
        'Callback', @(src,~) resizePlots(src.Value, ax, ax3, heading));
    uicontrol(fig, 'Style', 'pushbutton', 'String', 'Stop', ...
        'Units', 'normalized', 'Position', [0.86 0.93 0.10 0.05], ...
        'Callback', @(~,~) setappdata(fig, 'Running', false));

    labels = {'X', 'Y', 'Z', 'Magnitude'};
    readouts = gobjects(1,4);
    for k = 1:4
        left = 0.06 + (k-1)*0.24;
        c = [0.25 0.25 0.25];
        if k <= 3, c = colors(k,:); end
        uicontrol(fig, 'Style', 'text', 'String', labels{k}, ...
            'Units', 'normalized', 'Position', [left 0.14 0.20 0.045], ...
            'BackgroundColor', 'w', 'ForegroundColor', c, 'FontSize', 11);
        readouts(k) = uicontrol(fig, 'Style', 'text', 'String', '--', ...
            'Units', 'normalized', 'Position', [left 0.055 0.20 0.075], ...
            'BackgroundColor', 'w', 'FontSize', 16);
    end
    annotation(fig, 'line', [0.05 0.95], [0.205 0.205], ...
        'Color', [0.82 0.82 0.82]);
    resizePlots(0.53, ax, ax3, heading);

    %% Acquisition and visualization
    lastTime = -Inf;
    while isgraphics(fig) && getappdata(fig, 'Running')
        if s.NumBytesAvailable == 0
            pause(0.005);  % Yield to UI events while waiting for data
            continue;
        end
        raw = readline(s);
        if ~isgraphics(fig) || ~getappdata(fig, 'Running'), break; end
        if isempty(raw) || ~isstring(raw) || ismissing(raw), continue; end

        data = str2double(split(strtrim(raw), ','));
        if numel(data) ~= 4 || any(~isfinite(data)) || ~isreal(data), continue; end
        t = data(1); v = data(2:4);
        x = v(1); y = v(2); z = v(3);

        % Clear old history if the ESP32 timestamp resets.
        if t < lastTime
            for k = 1:3, clearpoints(lines(k)); end
        end
        lastTime = t;
        for k = 1:3, addpoints(lines(k), t, v(k)); end
        right = max(window, t);
        xlim(ax, [right-window right]);

        % P = (x,y,z), Q = (x,y,0): O->Q is the planar projection,
        % and Q->P shows the signed vertical component.
        set(arrow, 'UData', x, 'VData', y, 'WData', z);
        set(shadow, 'XData', [0 x], 'YData', [0 y], 'ZData', [0 0]);
        set(heightLine, 'XData', [x x], 'YData', [y y], 'ZData', [0 z]);
        set(foot, 'XData', x, 'YData', y);

        values = [v(:); norm(v)];
        for k = 1:4
            readouts(k).String = sprintf('%.3f', values(k));
        end
        drawnow limitrate;  % Render up to 20 Hz without discarding samples
    end
    disp('Serial acquisition stopped.');
end

function resizePlots(split, ax, ax3, heading)
    % Allocate horizontal space with a fixed gap between plots.
    ax.Position = [0.09 0.31 split-0.13 0.50];
    ax3.Position = [split+0.06 0.28 0.90-split 0.56];
    heading.Position = [split+0.06 0.85 0.90-split 0.05];
end
