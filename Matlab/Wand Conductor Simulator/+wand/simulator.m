function fig = simulator(config)
%SIMULATOR Run acquisition independently of the dashboard paint rate.
dashboard = fullfile(fileparts(fileparts(mfilename('fullpath'))),'..','Wand IMU Dashboard');
addpath(dashboard);
ui = wand.buildView(config);
fig = ui.figure;
fields = fieldnames(ui.sliders);
port = [];
source = '';
mouse = [2 2];
params = struct;
parser = [];
sequence = 0;
clockStart = tic;
lastArrival = -inf;
lastRender = -inf;
rateStart = 0;
received = 0;
previous = [];
motion = [];
state = [];
info = [];
H = [];
trail = zeros(0,2);
notice = '';
noticeTime = -inf;

%% Transport and user controls
ui.source.Callback = @switchSource;
ui.connect.Callback = @connect;
ui.home.Callback = @(~,~) request('h');
ui.rest.Callback = @(~,~) request('v');
ui.reset.Callback = @resetPosition;
ui.defaults.Callback = @defaults;
ui.pause.Callback = @pauseView;
fig.WindowButtonMotionFcn = @moveMouse;
reader = timer('Name','WandConductorReader','ExecutionMode','fixedRate', ...
    'Period',.02,'BusyMode','drop','TimerFcn',@tick);
fig.DeleteFcn = @cleanup;
switchSource();
fig.Visible = 'on';
start(reader);

    function switchSource(~,~)
        % Close the previous connection before starting another timeline.
        port = [];
        source = ui.source.String{ui.source.Value};
        ui.display.Value = 1;
        ui.display.Enable = 'on';
        ui.pause.Value = 0;
        pauseView();
        if strcmp(source,'Mouse')
            ui.display.Enable = 'off';
        end
        restart();
        if strcmp(source,'Serial')
            connect();
        end
    end

    function restart()
        parser = [];
        sequence = 0;
        clockStart = tic;
        lastArrival = -inf;
        lastRender = -inf;
        rateStart = 0;
        received = 0;
        noticeTime = -inf;
        ui.rate.String = source;
        set([ui.home ui.rest ui.port ui.connect],'Enable','off');
        ui.connect.String = 'Connect';
        if strcmp(source,'Serial')
            ui.connect.Enable = 'on';
            if isempty(port)
                ui.port.Enable = 'on';
            else
                set([ui.home ui.rest],'Enable','on');
                ui.connect.String = 'Disconnect';
            end
        end
        resetPosition();
    end

    function connect(~,~)
        if ~isempty(port)
            port = [];
            restart();
            return
        end
        try
            port = serialport(strtrim(ui.port.String),config.baud);
            restart();
        catch err
            port = [];
            restart();
            notifyUser(err.message);
        end
    end

    function request(command)
        % Firmware acknowledges h and v in subsequent packets.
        try
            write(port,uint8(command),'uint8');
            notifyUser('Request sent. Waiting for wand acknowledgement.');
        catch err
            notifyUser(err.message);
        end
    end

    function notifyUser(message)
        notice = message;
        noticeTime = toc(clockStart);
        ui.status.String = message;
    end

    function resetPosition(~,~)
        previous = [];
        state = [];
        trail = zeros(0,2);
        mouse = [2 2];
        readSettings();
        motion = wand.mouseMotion(mouse,0,[],params.scale);
        [H,state,info] = config.conductor(motion,state,params,0);
        if ~strcmp(source,'Mouse')
            motion.velocity_mps(:) = nan;
            motion.linAccel_mps2(:) = nan;
        end
        fig.UserData = H;
    end

    function defaults(~,~)
        for j = 1:numel(fields)
            item = ui.sliders.(fields{j});
            item.Value = item.UserData;
        end
        ui.mode.Value = 1;
        readSettings();
    end

    function readSettings()
        % Avoid a synthetic velocity spike when the mouse scale changes.
        if isfield(params,'scale') && params.scale ~= ui.sliders.scale.Value && strcmp(source,'Mouse')
            previous = [];
        end
        for j = 1:numel(fields)
            key = fields{j};
            value = ui.sliders.(key).Value;
            if ~isfield(params,key) || params.(key) ~= value
                params.(key) = value;
                ui.values.(key).String = sprintf('%.2f',value);
            end
        end
        params.velocityDrive = ui.mode.Value == 2;
        ui.sliders.gain.Enable = 'off';
        if params.velocityDrive
            ui.sliders.gain.Enable = 'on';
        end
    end

    function pauseView(~,~)
        ui.pause.String = 'Pause View';
        if ui.pause.Value
            ui.pause.String = 'Resume';
        end
    end

    function moveMouse(~,~)
        if ~strcmp(source,'Mouse')
            return
        end
        xy = ui.xy.CurrentPoint(1,1:2);
        if all(xy >= 0 & xy <= 4)
            mouse = xy;
        end
    end

    function tick(~,~)
        now = toc(clockStart);
        readSettings();
        if strcmp(source,'Mouse')
            [motion,dt] = wand.mouseMotion(mouse,now,previous,params.scale);
            advance(dt,now);
        elseif strcmp(source,'Demo')
            [bytes,sequence] = WandDashboardDemo(now,sequence);
            consume(bytes,now);
        elseif ~isempty(port)
            try
                count = min(8192,port.NumBytesAvailable);
                if count > 0
                    bytes = read(port,count,'uint8');
                end
            catch err
                port = [];
                restart();
                notifyUser(err.message);
                return
            end
            if count > 0
                consume(bytes,now);
            end
        end
        if now-rateStart >= 1
            ui.rate.String = sprintf('%s   /   %.1f Hz',source,received/(now-rateStart));
            rateStart = now;
            received = 0;
        end
        if now-lastRender >= 1/config.renderHz
            lastRender = now;
            updateStatus(now);
            if ~ui.pause.Value
                wand.render(ui,H,info,motion,trail);
            end
        end
    end

    function consume(bytes,now)
        % Process every decoded sample in timestamp order.
        [parser,packets] = readWandDashboardPackets(parser,bytes);
        for j = 1:numel(packets)
            sample = packets{j};
            if strcmp(source,'Demo')
                % Keep the dashboard startup sequence and packet timing.
                % Use the derivatives of a bounded figure eight for this stage.
                t = max(0,sample.time_s-2);
                if all(isfinite(sample.signals(4,:)))
                    sample.signals(4,:) = [-.15*sin(t) -.56*sin(2*t) -.04*sin(t)];
                end
                if all(isfinite(sample.signals(5,:)))
                    sample.signals(5,:) = [.15*cos(t) .28*cos(2*t) .04*cos(t)];
                end
            end
            if sample.newTimeline || sample.homeChanged
                resetPosition();
            end
            if strcmp(source,'Serial')
                if sample.homeChanged
                    notifyUser('Home captured.');
                elseif sample.stopUpdate
                    notifyUser('Rest confirmed.');
                end
            end
            [motion,dt] = wand.packetMotion(sample,previous,now-lastArrival >= 1);
            advance(dt,now);
        end
    end

    function advance(dt,now)
        previous = motion;
        lastArrival = now;
        received = received + 1;
        if any(~isfinite(motion.velocity_mps))
            return
        end
        [H,state,info] = config.conductor(motion,state,params,dt);
        fig.UserData = H;
        trail = [trail; info.target];
        trail = trail(max(1,end-59):end,:);
    end

    function updateStatus(now)
        if ui.pause.Value
            message = 'View paused. Acquisition and simulation continue.';
        elseif now-noticeTime < 3
            message = notice;
        elseif strcmp(source,'Mouse')
            message = 'Move inside the XY grid to guide the blue point. The purple point tracks the valley.';
        elseif strcmp(source,'Serial') && isempty(port)
            message = 'Disconnected. Enter a port and select Connect.';
        elseif now-lastArrival >= 1
            message = 'No recent packets. Holding the last frame.';
        elseif any(~isfinite(motion.linAccel_mps2))
            message = 'Waiting for Home. Allow the wand to settle, then select Set Home.';
        elseif any(~isfinite(motion.velocity_mps))
            message = 'Waiting for velocity. Hold the wand still and select Confirm Rest.';
        else
            message = sprintf('Home frame    /    Estimated displacement X %+.3f m    Y %+.3f m    /    Missed %d    Malformed %d', ...
                motion.position_m(1:2),parser.missed,parser.malformed);
        end
        ui.status.String = message;
    end

    function cleanup(~,~)
        stop(reader);
        delete(reader);
        port = [];
    end
end
