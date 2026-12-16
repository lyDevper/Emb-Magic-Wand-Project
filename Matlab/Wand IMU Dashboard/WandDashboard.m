function fig = WandDashboard(config, createView)
%WANDDASHBOARD Acquire samples and update the live dashboard.
if nargin < 2
    createView = @WandDashboardView;
end

%% Source and display
demo = config.source == "demo";
port = [];
if ~demo
    port = serialport(config.port, config.baud);
end
view = createView(config, ~demo, @sendCommand);
fig = view.figure;

%% Bounded history and stream counters
capacity = 4096;
times = nan(capacity, 1);
trackMotion = isfield(view, 'motionSample');
signalCount = 15 + 9 * trackMotion; % Optional position and two wand tip frames.
signals = nan(capacity, signalCount);
written = 0;
parser = [];
latest = [];
lastArrival = -Inf;
lastRender = -Inf;
lastStopUpdate = -Inf;
streamClock = tic;
rateSince = 0;
rateCount = 0;
receivedRate = 0;
nextDemoSeq = 0;

%% Return control to MATLAB between reads so clicks never depend on pause().
reader = timer('Name', 'WandDashboardReader', 'ExecutionMode', 'fixedRate', ...
    'Period', 0.02, 'BusyMode', 'drop', 'TimerFcn', @readStream);
fig.DeleteFcn = @releaseResources;
start(reader);

    function readStream(~, ~)
        if ~isgraphics(fig)
            return;
        end
        now_s = toc(streamClock);
        if demo
            [chunk, nextDemoSeq] = WandDashboardDemo(now_s, nextDemoSeq);
        else
            available = min(port.NumBytesAvailable, 8192);
            chunk = '';
            if available > 0
                chunk = char(read(port, available, "uint8"));
            end
        end

        if ~isempty(chunk)
            [parser, packets, messages] = readWandDashboardPackets(parser, chunk);
            if isfield(view, 'deviceMessage')
                for j = 1:numel(messages)
                    view.deviceMessage(messages{j});
                end
            end
            for k = 1:numel(packets)
                sample = packets{k};
                if sample.newTimeline
                    written = 0;
                    lastStopUpdate = -Inf;
                end
                gap = sample.gap || now_s - lastArrival >= config.stale_s || ...
                    (~isempty(latest) && sample.time_s - latest.time_s >= config.stale_s);
                if written > 0 && gap
                    appendRow(sample.time_s, nan(1, signalCount));
                elseif written > 0 && sample.homeChanged
                    % Preserve sensor history across a change to the Home axes.
                    appendRow(sample.time_s, [reshape(sample.signals(1:3, :).', 1, 9), nan(1, signalCount-9)]);
                end
                rowValues = reshape(sample.signals.', 1, 15);
                if trackMotion
                    % Integrate every packet even when rendering is paused or slower.
                    rowValues = [rowValues view.motionSample(sample, gap)];
                end
                appendRow(sample.time_s, rowValues);
                latest = sample;
                if sample.homeChanged
                    view.acknowledge('h');
                end
                if sample.stopUpdate
                    view.acknowledge('v');
                    lastStopUpdate = now_s;
                end
                lastArrival = now_s;
                rateCount = rateCount + 1;
            end
        end

        if now_s - rateSince >= 1
            receivedRate = rateCount / (now_s - rateSince);
            rateSince = now_s;
            rateCount = 0;
        end
        if now_s - lastRender >= 1 / config.render_Hz
            rows = mod((max(0, written - capacity):written - 1), capacity) + 1;
            age = now_s - lastArrival;
            if ~isempty(parser)
                counts = [parser.missed, parser.malformed];
            else
                counts = [0, 0];
            end
            if ~isempty(latest)
                % Hold the event long enough to see it at the graphics cadence.
                latest.stopUpdate = now_s - lastStopUpdate < 1;
            end
            view.update(times(rows), signals(rows, :), latest, age, receivedRate, counts);
            lastRender = now_s;
        end
    end

    function releaseResources(~, ~)
        % Closing the figure releases the port even while the view is paused.
        stop(reader);
        delete(reader);
        port = [];
    end

    function appendRow(time_s, values)
        row = mod(written, capacity) + 1;
        times(row) = time_s;
        signals(row, :) = values;
        written = written + 1;
    end

    function sendCommand(command)
        % The prototype reads single ASCII commands from Serial.
        write(port, uint8(command), "uint8");
    end
end
