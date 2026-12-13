% s = serialport("COM9", 115200);  % Replace COM5 with your port
% configureTerminator(s, "LF");
% flush(s);
% 
% while true
%     data = readline(s);


s = serialport("COM9", 115200);  % Change port and baud rate
configureTerminator(s, "LF");
flush(s);

t = [];
accel = [];  % Columns: X, Y, Z

while true
    line = readline(s);

    % Timestamp line
    tok = regexp(line, ...
        'Sample time \(us since startup\):\s*(\d+)', 'tokens', 'once');
    if ~isempty(tok)
        timeUs = str2double(tok{1});
    end

    % Acceleration line
    tok = regexp(line, ...
        'Acceleration \(g\): X=([+-]?[\d.]+)\s+Y=([+-]?[\d.]+)\s+Z=([+-]?[\d.]+)', ...
        'tokens', 'once');

    if ~isempty(tok) && exist("timeUs", "var")
        t(end+1) = (timeUs - t0) / 1e6;  % seconds
        accel(end+1,:) = str2double(tok);

        if numel(t) == 1
            t0 = timeUs;
            t(1) = 0;
        end

        plot(t, accel, "LineWidth", 1);
        xlabel("Time (s)");
        ylabel("Acceleration (g)");
        legend("X", "Y", "Z");
        grid on;
        drawnow limitrate;
    end
end
    disp(data)
