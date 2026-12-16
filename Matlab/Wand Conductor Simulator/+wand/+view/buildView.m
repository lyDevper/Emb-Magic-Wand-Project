function ui = buildView(config)
%BUILDVIEW Wide dashboard with a shared stage orientation and Home axes.
bg = [0.045 0.085 0.13];
card = [0.085 0.145 0.19];
ink = [0.84 0.92 0.98];
blue = [0.36 0.72 1];
purple = [0.90 0.61 1];
teal = [0.29 0.89 0.77];
screen = get(groot,'ScreenSize');
w = min(1560,screen(3)*0.96);
h = min(w*0.56,screen(4)*0.87);
fig = figure('Name','Wand Conductor  /  Kinetic stage','NumberTitle','off', ...
    'MenuBar','none','ToolBar','none','Color',bg,'Visible','off', ...
    'Position',[(screen(3)-w)/2 (screen(4)-h)/2 w h], ...
    'DefaultUicontrolFontName','Segoe UI','DefaultAxesFontName','Segoe UI');
ui.figure = fig;

%% Source and transport
label(fig,[.012 .934 .165 .048],'WAND  /  CONDUCTOR',teal,12);
sources = {'Mouse','Demo','Serial'};
ui.source = control(fig,'popupmenu',[.18 .942 .083 .04],sources);
ui.source.Value = find(strcmpi(config.source,sources),1);
ui.port = control(fig,'edit',[.269 .942 .07 .04],char(config.port));
ui.connect = control(fig,'pushbutton',[.345 .942 .085 .04],'Connect');
ui.home = control(fig,'pushbutton',[.436 .942 .08 .04],'Set Home');
ui.rest = control(fig,'pushbutton',[.522 .942 .095 .04],'Confirm Rest');
ui.reset = control(fig,'pushbutton',[.623 .942 .105 .04],'Reset Position');
ui.pause = control(fig,'togglebutton',[.734 .942 .088 .04],'Pause View');
ui.calibrate = control(fig,'pushbutton',[.828 .942 .075 .04],'Calibrate');
ui.rate = label(fig,[.91 .934 .088 .048],'',blue,10);
ui.status = label(fig,[.014 .89 .97 .04],'',ink,9);

%% Stage, input and numerical output
stage = panel([.01 .385 .39 .5],'01    KINETIC SURFACE');
ui.style = control(stage,'popupmenu',[.56 .885 .40 .09], ...
    {'Blocks + curve','Blocks','Smooth surface'});
ui.surface = wand.view.surface(stage,purple);
ui.metrics = label(stage,[.035 .018 .95 .067],'',purple,9);

area = panel([.41 .385 .285 .5],'02    XY');
ui.display = control(area,'popupmenu',[.22 .885 .39 .09], ...
    {'Cursor','Acceleration','Velocity'});
ui.mock = control(area,'popupmenu',[.63 .885 .33 .09],{'Mouse force','Motion'});
ax = plotAxes(area,[.14 .18 .76 .65]);
axis(ax,[0 4 0 4]); axis(ax,'square');
ui.xy = ax;
ui.trail = plot(ax,nan,nan,'Color',purple*.65,'LineWidth',1.4);
ui.mass = plot(ax,nan,nan,'o','MarkerFaceColor',purple,'Color',purple,'MarkerSize',10);
ui.point = plot(ax,nan,nan,'o','MarkerFaceColor',blue,'Color',blue,'MarkerSize',6);
ui.arrow = quiver(ax,0,0,0,0,0,'Color',blue,'LineWidth',2.3,'MaxHeadSize',0.5);
ui.drag = quiver(ax,0,0,0,0,0,'Color',[1 .61 .23],'LineWidth',1.5);
ui.speed = quiver(ax,0,0,0,0,0,'Color',teal,'LineWidth',1.8);
ui.xyText = label(area,[.05 .01 .93 .075],'',blue,9);
ui.xyText.Tag = 'XYReadout';

matrix = panel([.705 .385 .285 .5],'03    MOTOR COMMANDS   H(t)');
ui.cells = gobjects(4);
for row = 1:4
    for col = 1:4
        pos = [.045+(col-1)*.23 .135+(4-row)*.18 .214 .162];
        tile = uipanel(matrix,'Position',pos,'BorderType','none','BackgroundColor',card);
        ui.cells(row,col) = control(tile,'text',[0 .17 1 .56],'');
        ui.cells(row,col).FontSize = 12;
        ui.cells(row,col).FontWeight = 'bold';
    end
end
label(matrix,[.05 .015 .9 .075],'0.00   Lowered                         1.00   Raised',teal,9);

%% Valley controls
settings = panel([.01 .015 .39 .355],'04    VALLEY   /   V2');
ui.mode = control(settings,'popupmenu',[.49 .825 .47 .125], ...
    {'Acceleration driven','Velocity driven','Tilt Gravity'});
% Name, label, minimum, maximum and initial value
spec = {'mass','Mass',.1,4; 'viscosity','Viscosity',0,20; ...
    'accelGain','Accel gain',0,30; 'accelBand','Deadband (m/s²)',0,.5; ...
    'radius','Radius',.15,2; 'depth','Depth',0,1; ...
    'velocityGain','Velocity gain',0,40; 'velocityBand','Deadband (m/s)',0,.2; ...
    'gravity','Gravity (cells/s²)',0,60; 'tiltBand','Deadband (deg)',0,10; ...
    'tiltLimit','Max tilt (deg)',12,80; 'smoothingMs','Smoothing (ms)',0,300};
ui.mode.Value = 1 + config.params.velocityDrive;
if config.params.tiltDrive
    ui.mode.Value = 3;
end
ui.mode.UserData = ui.mode.Value;
% Tilt controls share the four slots used by acceleration and velocity.
slots = [1:8 3 4 7 8];
for k = 1:size(spec,1)
    x = .04 + .48 * floor((slots(k)-1)/4);
    y = .64 - .19 * mod(slots(k)-1,4);
    name = spec{k,1};
    caption = label(settings,[x y .31 .12],spec{k,2},ink,9);
    ui.values.(name) = label(settings,[x+.31 y .13 .12],'',teal,9);
    slider = control(settings,'slider',[x y-.055 .42 .065],'');
    set(slider,'Min',spec{k,3},'Max',spec{k,4},'Value',config.params.(name), ...
        'UserData',config.params.(name));
    ui.sliders.(name) = slider;
    ui.rows.(name) = [caption ui.values.(name) slider];
end
ui.defaults = control(settings,'pushbutton',[.316 .833 .16 .127],'Defaults');

%% Home vectors
ui.accel = vectorPanel([.41 .015 .285 .355],'05    ACCEL  (m/s²)',purple);
ui.velocity = vectorPanel([.705 .015 .285 .355],'06    VELOCITY  (m/s)',teal);

    function box = panel(position,title)
        % Place panel headings on the same baseline.
        box = uipanel(fig,'Position',position,'BackgroundColor',card, ...
            'BorderType','line','HighlightColor',[.17 .26 .33]);
        label(box,[.04 .86 .91 .115],title,blue,10);
    end

    function item = control(parent,style,position,caption)
        item = uicontrol(parent,'Style',style,'Units','normalized','Position',position, ...
            'String',caption,'FontSize',9,'ForegroundColor',ink,'BackgroundColor',[.13 .23 .29]);
    end

    function item = label(parent,position,caption,color,sizePt)
        item = control(parent,'text',position,caption);
        set(item,'BackgroundColor',parentColor(parent),'ForegroundColor',color, ...
            'HorizontalAlignment','left','FontSize',sizePt,'FontWeight','bold');
    end

    function color = parentColor(parent)
        if isequal(parent,fig)
            color = bg;
        else
            color = card;
        end
    end

    function a = plotAxes(parent,position)
        a = axes('Parent',parent,'Position',position,'Color',card,'FontSize',8, ...
            'XColor',ink,'YColor',ink,'ZColor',ink,'GridAlpha',.22);
        hold(a,'on'); grid(a,'on');
        a.Toolbar.Visible = 'off';
        disableDefaultInteractivity(a);
    end

    function scene = vectorPanel(position,title,color)
        box = panel(position,title);
        % Store the current half-range on the axes for independent zoom.
        scene.mode = control(box,'popupmenu',[.51 .84 .20 .125],{'Auto','Fixed'});
        scene.out = control(box,'pushbutton',[.72 .84 .07 .125],'-');
        scene.in = control(box,'pushbutton',[.8 .84 .07 .125],'+');
        scene.reset = control(box,'pushbutton',[.88 .84 .10 .125],'1:1');
        scene.reset.TooltipString = 'Reset automatic scale';
        a = plotAxes(box,[.10 .22 .8 .55]);
        a.UserData = 1;
        view(a,[-38 24]); axis(a,'vis3d');
        xlabel(a,'X'); ylabel(a,'Y'); zlabel(a,'Z');
        scene.axes = a;
        scene.arrow = quiver3(a,0,0,0,0,0,0,0,'Color',color,'LineWidth',2.6,'MaxHeadSize',.65);
        scene.detail = label(box,[.035 .012 .955 .105],'',ink,9);
    end
end
