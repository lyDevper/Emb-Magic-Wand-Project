function Run_Tilt_Gravity_Consuctor_Proto(port)
% Run without arguments for a single available port, or pass "COM9" or "demo".
if nargin == 0
    ports = serialportlist("available");
    assert(isscalar(ports), "Specify one port. Available ports: %s", join(["" ports(:).'], " "));
    port = ports(1);
end
demo = strcmpi(port, "demo");
if ~demo
    device = serialport(port, 115200, "Timeout", 0.3);
    configureTerminator(device, "LF");
end

fig = figure("Name","Tilt Gravity  |  " + string(port), "NumberTitle","off", ...
    "Color","white","MenuBar","none","ToolBar","none","Position",[100 100 920 510]);
cleanup = onCleanup(@() delete(fig));
map = axes(fig,"Position",[.07 .27 .38 .61]);
tiles = imagesc(map, nan(4), [0 1]);
axis(map,"image");
set(map,"XTick",1:4,"YTick",1:4,"YDir","reverse");
xlabel(map,"Column"); ylabel(map,"Row"); title(map,"Motor heights");
labels = gobjects(4);
for r = 1:4
    for c = 1:4
        labels(r,c) = text(map,c,r,"", "HorizontalAlignment","center", ...
            "FontSize",13,"FontWeight","bold");
    end
end
stage = axes(fig,"Position",[.55 .27 .35 .61]);
surface = surf(stage,1:4,1:4,nan(4),"FaceColor","interp","Marker","o");
set(stage,"YDir","reverse","XTick",1:4,"YTick",1:4);
axis(stage,[1 4 1 4 0 1]); clim(stage,[0 1]); view(stage,-28,33);
xlabel(stage,"Column"); ylabel(stage,"Row"); zlabel(stage,"Height");
title(stage,"Stage profile"); colorbar(stage);
colormap(fig,parula);
status = uicontrol(fig,"Style","text","Units","normalized","Position",[.02 .13 .96 .06], ...
    "BackgroundColor","white","FontSize",11,"String","Hold still for 3 seconds, then press Set Home.");
home = uicontrol(fig,"String","Set Home","Units","normalized","Position",[.29 .035 .2 .08]);
cal = uicontrol(fig,"String","Calibrate","Units","normalized","Position",[.51 .035 .2 .08]);
if demo
    set([home cal],"Enable","off");
    status.String = "Demo frame   |   Row 1 at the top";
    renderFrame("H," + join(compose("%.4f",(0:15)/15),","));
    waitfor(fig);
    return
end
home.Callback = @(~,~) writeline(device,"h");
cal.Callback = @(~,~) writeline(device,"c");

% Keep partial lines across reads and draw only the freshest complete frame.
pending = "";
lastFrame = [];
while isgraphics(fig)
    count = device.NumBytesAvailable;
    if count > 0
        lines = split(pending + string(char(read(device,count,"uint8"))),newline);
        pending = lines(end);
        for k = numel(lines)-1:-1:1
            line = strip(lines(k));
            if startsWith(line,"H,")
                if ~renderFrame(line), continue; end
                lastFrame = tic;
                status.String = "Live   |   Heights from 0 (low) to 1 (high)";
            elseif strlength(line) > 0
                lastFrame = [];
                status.String = line;
            else
                continue
            end
            break
        end
        if strlength(pending) > 512, pending = ""; end
    end
    if ~isempty(lastFrame) && toc(lastFrame) > 1
        status.String = "No new heights for 1 second. Showing last frame.";
        lastFrame = [];
    end
    pause(.015);
end

    function valid = renderFrame(line)
        values = str2double(split(extractAfter(line,2),","));
        valid = numel(values)==16 && isreal(values) && all(isfinite(values) & values>=0 & values<=1);
        if ~valid, return; end
        H = reshape(values,4,4).';
        tiles.CData = H;
        surface.ZData = H;
        surface.CData = H;
        for i = 1:16
            labels(i).String = sprintf('%.3f',H(i));
            labels(i).Color = (H(i)<.4)*[1 1 1];
        end
    end
end
