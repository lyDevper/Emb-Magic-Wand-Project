function Run_Conductor2Stage_Proto(port)
% Compare synchronized targets and servo commands. Use "demo", "test" or a COM port.
if nargin == 0
    ports = serialportlist("available");
    assert(isscalar(ports), "Specify a port. Available ports: %s", join(["" ports(:).'], " "));
    port = ports(1);
end
port = string(port);
testing = strcmpi(port,"test");
demo = strcmpi(port,"demo") || testing;
if ~demo
    device = serialport(port,230400);
end

visibility = "on";
if testing, visibility = "off"; end
fig = figure("Name","Conductor to Stage  |  " + port,"NumberTitle","off", ...
    "Color","white","Position",[100 100 1000 720],"Visible",visibility);
cleanup = onCleanup(@() closeViewer(fig));
layout = tiledlayout(fig,2,2,"TileSpacing","compact","Padding","compact");
headline = title(layout,"Waiting for stage data");
details = xlabel(layout,"Channel 0 at top left  |  Heights in percent");
names = ["Requested","Commanded"];
maps = gobjects(2,1);
profiles = gobjects(2,1);
labels = gobjects(4,4,2);
for k = 1:2
    ax = nexttile(layout,k);
    maps(k) = imagesc(ax,nan(4),[0 100]);
    axis(ax,"image");
    set(ax,"XTick",1:4,"YTick",1:4,"YDir","reverse");
    title(ax,names(k) + " height (%)");
    colorbar(ax);
    for row = 1:4
        for col = 1:4
            labels(row,col,k) = text(ax,col,row,"","HorizontalAlignment","center","FontWeight","bold");
        end
    end
    ax = nexttile(layout,k+2);
    profiles(k) = surf(ax,1:4,1:4,nan(4),"FaceColor","interp","Marker","o");
    axis(ax,[1 4 1 4 0 100]);
    set(ax,"YDir","reverse","XTick",1:4,"YTick",1:4,"CLim",[0 100]);
    view(ax,-30,35);
    zlabel(ax,"Height (%)");
    title(ax,names(k) + " profile");
end
colormap(fig,parula);
states = ["Active","Web timeout","Released","PCA9685 fault"];
sources = ["Web","Conductor"];
pending = "";
clock = tic;
lastReceipt = NaN;
previous = NaN;
missing = 0;
count = 0;
rateStart = 0;
rate = 0;
lastDraw = -1;
latest = [];
dirty = false;

while isgraphics(fig)
    now = toc(clock);
    if testing
        % Split one frame across reads, skip sequence 2 and include a boot log.
        first = demoLine(0.01);
        pending = extractBefore(first,12);
        raw = extractAfter(first,11) + "boot" + newline + demoLine(0.03);
    elseif demo
        raw = demoLine(now);
    else
        n = device.NumBytesAvailable;
        raw = "";
        if n > 0, raw = string(char(read(device,n,"uint8"))); end
    end

    % Keep partial records between reads and count every valid pair before drawing.
    if strlength(raw) > 0
        lines = split(pending + raw,newline);
        pending = lines(end);
        if strlength(pending) > 256, pending = ""; end
        for i = 1:numel(lines)-1
            data = decode(lines(i));
            if isempty(data), continue; end
            gap = mod(data(1) - previous,2^32);
            if gap > 1 && gap < 2^31, missing = missing + gap - 1; end
            previous = data(1);
            latest = data;
            count = count + 1;
            lastReceipt = now;
            dirty = true;
        end
    end
    if now - rateStart >= 1
        rate = count / (now - rateStart);
        count = 0;
        rateStart = now;
    end

    if dirty && now - lastDraw >= 0.05
        % The wire format is row-major in hundredths of a percent.
        heights = permute(reshape(latest(6:end),4,4,2),[2 1 3]) / 100;
        for k = 1:2
            h = heights(:,:,k);
            maps(k).CData = h;
            profiles(k).ZData = h;
            profiles(k).CData = h;
            for row = 1:4
                for col = 1:4
                    label = labels(row,col,k);
                    label.String = sprintf("%.1f",h(row,col));
                    label.Color = double(h(row,col) < 42) * [1 1 1];
                end
            end
        end
        delta = max(abs(heights(:,:,1)-heights(:,:,2)),[],"all");
        headline.String = sprintf("%s  |  %s  |  Max difference %.2f percentage points", ...
            sources(latest(5)+1),states(latest(4)+1),delta);
        details.String = sprintf("%.1f Hz received   |   Frame %.0f   |   Missing %.0f   |   Board drops %.0f", ...
            rate,latest(1),missing,latest(3));
        dirty = false;
        lastDraw = now;
    elseif now - lastReceipt > 1
        headline.String = "No data for over one second. Showing last commands.";
    end
    if testing
        assert(count == 2 && missing == 1 && latest(1) == 3);
        assert(isempty(decode("S,1,2")) && isempty(decode("boot")));
        assert(isempty(decode(replace(strip(first),"S,1,","S,-1,"))));
        assert(isempty(decode(replace(strip(first),"S,1,","S,100.5,"))));
        assert(isequal(maps(1).CData,reshape(latest(6:21),4,4).' / 100));
        assert(isequal(profiles(2).ZData,reshape(latest(22:37),4,4).' / 100));
        drawnow;
        disp("Stage viewer tests passed");
        return
    end
    pause(0.01);
end
end

function data = decode(line)
% Ignore boot logs, truncated lines and invalid grid values.
data = [];
fields = split(strip(line),",");
if numel(fields) ~= 38 || fields(1) ~= "S", return; end
v = str2double(fields(2:end));
if ~isreal(v) || any(~isfinite(v) | v < 0 | v ~= fix(v)), return; end
if any(v(1:3) >= 2^32) || v(4) > 3 || v(5) > 1 || any(v(6:end) > 10000), return; end
data = v;
end

function line = demoLine(t)
% Synthetic column wave with a delayed command for checking both panels.
offset = (0:15) / 16;
target = round(4500 * (1 + sin(2*pi*(t/3-offset))));
command = round(4000 * (1 + sin(2*pi*((t-0.15)/3-offset))));
values = [floor(t*100) floor(t*1000) 0 0 1 target command];
line = "S," + join(string(values),",") + newline;
end

function closeViewer(fig)
if isgraphics(fig), delete(fig); end
end
