function fig = Run_Theater_Stage_Proto(port)
% Start disconnected, with a COM port, or in interactive synthetic demo mode.
if nargin==0, port = ""; end
port = string(port);
wand = WandSimulator();
link = StageSerial();
demo = false; streaming = false; dragging = false;
epoch = 0; startPattern = 0; lastStats = 0; counts = [0 0];
rates = [0 0]; lastDraw = -inf; lastUnits = "";
synthetic = zeros(4); target = zeros(4);
[X,Y] = meshgrid(.5:3.5,3.5:-1:.5);
navy = [.06 .14 .26]; blue = [.08 .34 .73];
screen = get(groot,'ScreenSize');
sz = min([1320 830],screen(3:4)-[60 100]);
fig = uifigure('Name','Theater Stage   /   Motion Lab','Visible','off',...
    'Position',[30 50 sz],'Color','white');
root = uigridlayout(fig,[3 2],'ColumnWidth',{300,'1x'},...
    'RowHeight',{52,'1x',38},'BackgroundColor',[.94 .96 .98]);
header = uigridlayout(root,[1 6],'ColumnWidth',{'1x',130,80,115,95,90},...
    'BackgroundColor',navy,'Padding',[15 9 12 9]);
header.Layout.Column = [1 2];
uilabel(header,'Text','THEATER   /   STAGE LAB','FontColor','white',...
    'FontWeight','bold','FontSize',18);
ports = uidropdown(header,'Items',{'Demo'},'Editable','on');
uibutton(header,'Text','Refresh','ButtonPushedFcn',@refresh);
connect = uibutton(header,'Text','Connect','ButtonPushedFcn',@toggleLink);
go = uibutton(header,'Text','Start','BackgroundColor',blue,'FontColor','w',...
    'Enable','off','ButtonPushedFcn',@toggleStream);
uilabel(header,'Text','460800','FontColor',[.7 .8 .95],'HorizontalAlignment','center');
left = uigridlayout(root,[13 2],'RowHeight',{24,200,28,39,28,39,30,30,28,28,24,24,24},...
    'RowSpacing',5,'BackgroundColor','white','Scrollable','on','ColumnWidth',{'1x','1x'});
left.Layout.Row = 2; left.Layout.Column = 1;
caption = uilabel(left,'Text','VIRTUAL WAND','FontWeight','bold','FontColor',navy);
span(caption,1);
pad = uiaxes(left); span(pad,2);
pad.Toolbar.Visible = 'off'; disableDefaultInteractivity(pad);
hold(pad,'on'); axis(pad,'equal'); axis(pad,[-55 55 -55 55]); axis(pad,'off');
phi = linspace(0,2*pi,121);
fill(pad,50*cos(phi),50*sin(phi),[.93 .97 1],'EdgeColor',[.6 .75 .9]);
plot(pad,[-50 50 nan 0 0],[0 0 nan -50 50],'Color',[.7 .8 .9]);
fill(pad,3*cos(phi),3*sin(phi),[.7 .8 .9],'EdgeColor','none');
dotHandle = plot(pad,0,0,'o','MarkerSize',12,'MarkerFaceColor',blue,'Color','w');
set(pad.Children,'HitTest','off');
pad.PickableParts = 'all'; pad.ButtonDownFcn = @press;
fig.WindowButtonMotionFcn = @drag;
fig.WindowButtonUpFcn = @release;
[roll,rs] = control('Roll (deg)',3);
[pitch,ps] = control('Pitch (deg)',5);
uibutton(left,'Text','Center','ButtonPushedFcn',@center);
uibutton(left,'Text','Set Home','ButtonPushedFcn',@home);
uilabel(left,'Text','Input pattern');
mode = uidropdown(left,'Items',{'Manual','Step','Sine','Circle'},...
    'ValueChangedFcn',@patternChanged);
uilabel(left,'Text','Amplitude (deg)');
amp = uieditfield(left,'numeric','Limits',[0 50],'Value',20);
uilabel(left,'Text','Period (s)');
period = uieditfield(left,'numeric','Limits',[.2 120],'Value',4);
spring = uicheckbox(left,'Text','Spring return');
valid = uicheckbox(left,'Text','Valid pose','Value',true);
loss = uicheckbox(left,'Text','Drop every fifth wand sample'); span(loss,12);
info = uilabel(left,'Text','Home 1','FontColor',blue); span(info,13);
viewer = StageViewer(root);
status = uilabel(root,'Text','Disconnected','FontColor',navy,'FontWeight','bold');
span(status,3);
tx = timer('ExecutionMode','fixedRate','BusyMode','drop','Period',.02,'TimerFcn',@tick);
render = timer('ExecutionMode','fixedRate','BusyMode','drop','Period',.05,'TimerFcn',@paint);
fig.DeleteFcn = @cleanup;
fig.UserData = struct('Viewer',viewer,'Wand',wand,'Link',link,'Timers',{{tx,render}});
refresh();
fig.Visible = 'on';
if strlength(port)>0
    if strcmpi(port,'demo'), port = "Demo"; end
    ports.Value = char(port);
    toggleLink();
end
start(render);

    function span(obj,row)
        obj.Layout.Row = row; obj.Layout.Column = [1 2];
    end

    function [field,slider] = control(name,row)
        % Pair a precise numeric input with a live slider.
        label = uilabel(left,'Text',name); label.Layout.Row = row; label.Layout.Column = 1;
        field = uieditfield(left,'numeric','Limits',[-50 50],'ValueDisplayFormat','%.1f');
        field.Layout.Row = row; field.Layout.Column = 2;
        slider = uislider(left,'Limits',[-50 50],'MajorTicks',[-50 0 50]);
        span(slider,row+1);
        field.ValueChangedFcn = @(s,~)manual(row,s.Value);
        slider.ValueChangingFcn = @(~,e)manual(row,e.Value);
        slider.ValueChangedFcn = @(s,~)manual(row,s.Value);
    end

    function manual(row,value)
        mode.Value = 'Manual';
        if row==3, wand.tilt(value,wand.Pitch);
        else, wand.tilt(wand.Roll,value); end
        sync();
    end

    function sync()
        roll.Value = wand.Roll; pitch.Value = wand.Pitch;
        rs.Value = wand.Roll; ps.Value = wand.Pitch;
        dotHandle.XData = wand.Pitch; dotHandle.YData = -wand.Roll;
        info.Text = sprintf('Home %u    /    3 deg deadband',wand.HomeId);
    end

    function press(~,~)
        dragging = true; mode.Value = 'Manual'; drag();
    end

    function drag(varargin)
        if ~dragging, return; end
        pt = pad.CurrentPoint;
        wand.tilt(-pt(1,2),pt(1,1)); sync();
    end

    function release(~,~)
        if dragging && spring.Value, center(); end
        dragging = false;
    end

    function center(varargin)
        mode.Value = 'Manual'; wand.tilt(0,0); sync();
    end

    function home(~,~)
        mode.Value = 'Manual'; wand.setHome(); sync();
    end

    function patternChanged(~,~)
        startPattern = toc(link.Clock);
    end

    function refresh(varargin)
        if demo || ~isempty(link.Device), return; end
        ports.Items = cellstr(["Demo",reshape(serialportlist("available"),1,[])]);
    end

    function toggleLink(varargin)
        if demo || ~isempty(link.Device)
            stop(tx); streaming = false; demo = false;
            link.disconnect(); ports.Enable = 'on';
            connect.Text = 'Connect'; go.Text = 'Start'; go.Enable = 'off';
            status.Text = 'Disconnected   /   last view frozen';
            return
        end
        demo = strcmpi(ports.Value,'Demo');
        if ~demo
            try
                link.connect(ports.Value);
            catch err
                link.disconnect(); uialert(fig,err.message,'Connection failed'); return
            end
        end
        ports.Enable = 'off'; connect.Text = 'Disconnect'; go.Enable = 'on';
        epoch = toc(link.Clock); lastStats = epoch; lastDraw = -inf;
        counts = [link.Tx link.Rx]; rates = [0 0];
        if demo
            mode.Value = 'Circle'; toggleStream();
        end
    end

    function toggleStream(varargin)
        streaming = ~streaming;
        if streaming
            startPattern = toc(link.Clock);
            go.Text = 'Stop'; start(tx);
        else
            stop(tx); go.Text = 'Start';
        end
    end

    function tick(~,~)
        % Use elapsed time, so skipped callbacks do not slow the pattern.
        if ~streaming, return; end
        t = toc(link.Clock);
        wand.pattern(mode.Value,t-startPattern,amp.Value,period.Value);
        if demo
            link.Sequence = link.Sequence+1;
            if loss.Value && mod(link.Sequence,5)==0, return; end
            link.Tx = link.Tx+1;
            if valid.Value
                dx = X-2-wand.Pitch/32; dy = Y-2+wand.Roll/32;
                target = 96-92*exp(-(dx.^2+dy.^2)/1.3);
            end
        else
            try
                link.send(wand,valid.Value,loss.Value);
            catch err
                link.Fault = string(err.message);
            end
        end
    end

    function paint(~,~)
        % Consume the latest complete frame, keeping serial work off the graphics path.
        if ~demo && isempty(link.Device), return; end
        if ~demo && link.Fault~=""
            reason = link.Fault; toggleLink(); status.Text = "Serial error: "+reason; return
        end
        t = toc(link.Clock);
        if streaming && ~strcmp(mode.Value,'Manual'), sync(); end
        if demo
            synthetic = synthetic+.23*(target-synthetic);
            link.Latest = struct('target_pct',target,'current_pct',synthetic,...
                'target_deg',157-.77*target,'current_deg',157-.77*synthetic);
            link.LastRx = t; link.Rx = link.Rx+1;
        end
        if t-lastStats>=1
            nowCounts = [link.Tx link.Rx];
            rates = (nowCounts-counts)/(t-lastStats);
            counts = nowCounts; lastStats = t;
        end
        tag = "SERIAL";
        if demo, tag = "DEMO / SYNTHETIC"; end
        if ~streaming, tag = tag+" / TX STOPPED"; end
        if isempty(link.Latest)
            status.Text = tag+"   Waiting for S records"; return
        end
        if t-link.LastRx>.5, tag = tag+" / STALE"; end
        s = link.Latest;
        if lastDraw~=link.LastRx || lastUnits~=string(viewer.Units.Value)
            viewer.draw(s); lastDraw = link.LastRx; lastUnits = string(viewer.Units.Value);
        end
        e = s.target_pct(:)-s.current_pct(:);
        status.Text = sprintf('%s    TX %.1f Hz    RX %.1f Hz    Max %.1f pp    RMS %.1f pp    Bad S %d',...
            tag,rates(1),rates(2),max(abs(e)),sqrt(mean(e.^2)),link.Bad);
    end

    function cleanup(~,~)
        streaming = false;
        stop(tx); stop(render); delete(tx); delete(render);
        link.disconnect();
    end
end
