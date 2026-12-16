function fig = simulator(config)
%SIMULATOR Run acquisition independently of the dashboard paint rate.
dashboard = fullfile(fileparts(fileparts(mfilename('fullpath'))),'..','Wand IMU Dashboard');
addpath(dashboard);
ui = wand.view.buildView(config);
fig = ui.figure;
fields = fieldnames(ui.sliders);
port = [];
source = '';
pressed = false;
calibration = struct('active',false,'failed',false,'tail','','message','');
calibrationStart = 0;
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
ui.calibrate.Callback = @calibrate;
ui.mock.Callback = @resetMouse;
ui.display.Callback = @resetMouse;
ui.home.Callback = @(~,~) request('h');
ui.rest.Callback = @(~,~) request('v');
ui.reset.Callback = @resetPosition;
ui.defaults.Callback = @defaults;
ui.pause.Callback = @pauseView;
fig.WindowButtonMotionFcn = @moveMouse;
fig.WindowButtonDownFcn = @pressMouse;
fig.WindowButtonUpFcn = @releaseMouse;
fig.WindowScrollWheelFcn = @wheel;
bindScale(ui.accel);
bindScale(ui.velocity);
reader = timer('Name','WandConductorReader','ExecutionMode','fixedRate', ...
    'Period',.02,'BusyMode','drop','TimerFcn',@tick);
fig.DeleteFcn = @cleanup;
fig.Visible = 'on';
drawnow;
switchSource();
start(reader);

    function switchSource(~,~)
        % Close the previous connection before starting another timeline.
        port = [];
        source = ui.source.String{ui.source.Value};
        ui.display.Value = 1;
        ui.pause.Value = 0;
        pauseView();
        ui.mock.Enable = 'off';
        if strcmp(source,'Mouse')
            ui.mock.Enable = 'on';
        end
        restart();
        if strcmp(source,'Serial')
            connect();
        end
    end

    function restart()
        % A fresh connection has no outstanding calibration request.
        calibration.active = false;
        calibration.failed = false;
        parser = [];
        sequence = 0;
        clockStart = tic;
        lastArrival = -inf;
        lastRender = -inf;
        rateStart = 0;
        received = 0;
        noticeTime = -inf;
        ui.rate.String = source;
        ui.reset.Enable = 'on';
        set([ui.calibrate ui.home ui.rest ui.port ui.connect],'Enable','off');
        ui.connect.String = 'Connect';
        if strcmp(source,'Serial')
            ui.connect.Enable = 'on';
            if isempty(port)
                ui.port.Enable = 'on';
            else
                set([ui.calibrate ui.home ui.rest],'Enable','on');
                ui.connect.String = 'Disconnect';
            end
        end
        resetPosition();
    end

    function connect(~,~)
        % Toggle port ownership without changing the selected source.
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

    function calibrate(~,~)
        % The driver saves calibration to flash and restarts its session.
        try
            write(port,uint8('c'),'uint8');
        catch err
            notifyUser(err.message);
            return
        end
        calibrationStart = toc(clockStart);
        calibration = struct('active',true,'failed',false,'tail','', ...
            'message','Calibration requested. Place the IMU level and keep it still.');
        set([ui.calibrate ui.home ui.rest ui.reset],'Enable','off');
        ui.status.String = calibration.message;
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
        % Keep command feedback visible across several display frames.
        notice = message;
        noticeTime = toc(clockStart);
        ui.status.String = message;
    end

    function resetPosition(~,~)
        % Centre only the virtual mass. No device command is sent.
        pressed = false;
        previous = [];
        state = [];
        trail = zeros(0,2);
        mouse = [2 2];
        readSettings();
        motion = wand.input.mouseForce(mouse,0,[]);
        if ~strcmp(source,'Mouse')
            motion.homePose(:) = nan;
            motion.velocity_mps(:) = nan;
            motion.linAccel_mps2(:) = nan;
        end
        [H,state,info] = config.conductor(motion,state,params,0);
        fig.UserData = H;
    end

    function defaults(~,~)
        % Restore the parameter values captured at launch.
        for j = 1:numel(fields)
            item = ui.sliders.(fields{j});
            item.Value = item.UserData;
        end
        ui.mode.Value = ui.mode.UserData;
        readSettings();
    end

    function readSettings()
        % Synchronize slider readouts with the active force model.
        for j = 1:numel(fields)
            key = fields{j};
            value = ui.sliders.(key).Value;
            if ~isfield(params,key) || params.(key) ~= value
                params.(key) = value;
                ui.values.(key).String = sprintf('%.2f',value);
            end
        end
        tilt = ui.mode.Value == 3;
        if isfield(params,'tiltDrive') && params.tiltDrive == tilt && ...
                params.velocityDrive == (ui.mode.Value == 2)
            return
        end
        if isfield(params,'tiltDrive') && params.tiltDrive ~= tilt
            resetMouse();
        end
        params.tiltDrive = tilt;
        params.velocityDrive = ui.mode.Value == 2;
        modes = {'on','off'};
        rows = ui.rows;
        set([rows.accelGain rows.accelBand rows.velocityGain rows.velocityBand],'Visible',modes{1+tilt});
        set([rows.gravity rows.tiltBand rows.tiltLimit rows.smoothingMs],'Visible',modes{2-tilt});
        ui.mock.Visible = modes{1+tilt};
        set([ui.sliders.accelGain ui.sliders.accelBand],'Enable',modes{1+params.velocityDrive});
        set([ui.sliders.velocityGain ui.sliders.velocityBand],'Enable',modes{2-params.velocityDrive});
    end

    function pauseView(~,~)
        % Freeze plots while continuing to consume data.
        ui.pause.String = 'Pause View';
        if ui.pause.Value
            ui.pause.String = 'Resume';
        end
    end

    %% Mouse input and independent vector scaling
    function resetMouse(~,~)
        % Do not differentiate across a mouse input mode change.
        pressed = false;
        mouse = [2 2];
        if strcmp(source,'Mouse')
            previous = [];
        end
    end

    function pressMouse(~,~)
        % Only a click within the cursor square starts joystick force.
        xy = ui.xy.CurrentPoint(1,1:2);
        pressed = ui.display.Value == 1 && all(xy >= 0 & xy <= 4);
        moveMouse();
    end

    function releaseMouse(~,~)
        pressed = false;
        if params.tiltDrive || ui.mock.Value == 1
            mouse = [2 2];
        end
    end

    function moveMouse(~,~)
        if ~strcmp(source,'Mouse') || ui.display.Value ~= 1
            return
        end
        xy = ui.xy.CurrentPoint(1,1:2);
        if params.tiltDrive || ui.mock.Value == 1
            if pressed
                mouse = max(0,min(4,xy));
            end
        elseif ui.mock.Value == 2 && all(xy >= 0 & xy <= 4)
            mouse = xy;
        end
    end

    function bindScale(scene)
        % A manual zoom switches only the affected vector to fixed limits.
        scene.in.Callback = @(~,~) zoomVector(scene,.5);
        scene.out.Callback = @(~,~) zoomVector(scene,2);
        scene.reset.Callback = @(~,~) zoomVector(scene,0);
    end

    function zoomVector(scene,factor)
        if factor == 0
            scene.mode.Value = 1;
            scene.axes.UserData = 1;
        else
            scene.mode.Value = 2;
            scene.axes.UserData = min(100,max(.01,scene.axes.UserData*factor));
        end
    end

    function wheel(~,event)
        % Use figure pixel coordinates to identify the hovered vector panel.
        point = fig.CurrentPoint;
        for scene = {ui.accel,ui.velocity}
            bounds = getpixelposition(scene{1}.axes.Parent,true);
            offset = point-bounds(1:2);
            if all(offset>=0 & offset<=bounds(3:4))
                zoomVector(scene{1},2^event.VerticalScrollCount);
            end
        end
    end

    %% Acquisition and frame scheduling
    function tick(~,~)
        now = toc(clockStart);
        readSettings();
        if strcmp(source,'Mouse')
            if params.tiltDrive || ui.mock.Value == 1
                [motion,dt] = wand.input.mouseForce(mouse,now,previous);
            else
                [motion,dt] = wand.input.mouseMotion(mouse,now,previous,10);
            end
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
            ui.rate.String = sprintf('%.1f Hz',received/(now-rateStart));
            rateStart = now;
            received = 0;
        end
        if now-lastRender >= 1/config.renderHz
            lastRender = now;
            updateStatus(now);
            if ~ui.pause.Value
                wand.view.render(ui,H,info,motion,trail,params);
                if strcmp(source,'Mouse') && ui.display.Value == 1
                    set(ui.point,'XData',mouse(1),'YData',mouse(2));
                else
                    set(ui.point,'XData',nan,'YData',nan);
                end
            end
        end
    end

    function consume(bytes,now)
        % While calibration blocks telemetry, show the plain-text prompts.
        if calibration.active
            [calibration,bytes] = wand.input.calibrationStatus(calibration,bytes);
            if calibration.active
                return
            end
            parser = [];
            resetPosition();
            set([ui.calibrate ui.home ui.rest ui.reset],'Enable','on');
            notifyUser(calibration.message);
            if isempty(bytes)
                return
            end
        end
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
            [motion,dt] = wand.input.packetMotion(sample,previous,now-lastArrival >= 1);
            advance(dt,now);
        end
    end

    function advance(dt,now)
        % Publish all sixteen commands together, then retain the recent path.
        previous = motion;
        lastArrival = now;
        received = received + 1;
        % The conductor checks only the signal selected by the user.
        [H,state,info] = config.conductor(motion,state,params,dt);
        fig.UserData = H;
        trail = [trail; info.position];
        trail = trail(max(1,end-59):end,:);
    end

    function updateStatus(now)
        if calibration.active || calibration.failed
            message = calibration.message;
            if calibration.active && now-calibrationStart > 120
                message = 'Calibration response overdue. Check the device and reconnect.';
            end
        elseif ui.pause.Value
            message = 'View paused. Acquisition and simulation continue.';
        elseif now-noticeTime < 3
            message = notice;
        elseif strcmp(source,'Mouse')
            message = 'Hold and drag in Cursor view to push. Release to coast. Blue = input force, green = velocity, orange = drag.';
            if params.tiltDrive
                message = 'Drag from the centre to tilt the plane. Release to coast. Blue = gravity, green = velocity, orange = drag.';
            elseif ui.mock.Value == 2
                message = 'Move inside Cursor view to simulate wand motion. Purple tracks the valley.';
            end
        elseif strcmp(source,'Serial') && isempty(port)
            message = 'Disconnected. Enter a port and select Connect.';
        elseif now-lastArrival >= 1
            message = 'No recent packets. Holding the last frame.';
        elseif ~info.available && params.tiltDrive
            message = 'Waiting for Home orientation. Hold the wand in its neutral pose and select Set Home.';
        elseif ~info.available && any(~isfinite(motion.linAccel_mps2))
            message = 'Waiting for Home. Allow the wand to settle, then select Set Home.';
        elseif ~info.available
            message = 'Waiting for velocity. Hold the wand still and select Confirm Rest.';
        else
            message = sprintf('Home frame    /    Blue = force    Green = velocity    Orange = drag    /    Missed %d    Malformed %d', ...
                parser.missed,parser.malformed);
        end
        ui.status.String = message;
    end

    function cleanup(~,~)
        % Release the serial handle after the last timer callback.
        stop(reader);
        delete(reader);
        port = [];
    end
end
