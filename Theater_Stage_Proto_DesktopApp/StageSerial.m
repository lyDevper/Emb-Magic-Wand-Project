classdef StageSerial < handle
    % One bidirectional UART. Only the latest complete snapshot is rendered.
    properties
        Device = []
        Latest = []
        Tx = 0
        Rx = 0
        Bad = 0
        Sequence = 0
        Clock
        LastRx = -inf
        Fault = ""
    end
    methods
        function s = StageSerial()
            s.Clock = tic;
        end

        function connect(s,port)
            s.disconnect();
            d = serialport(port,460800,"Timeout",0.2);
            configureTerminator(d,"LF");
            flush(d);
            s.Device = d;
            s.Fault = "";
            configureCallback(d,"terminator",@(~,~)s.receive());
        end

        function disconnect(s)
            % Retain sequence and time across stops and port reopens.
            if ~isempty(s.Device) && isvalid(s.Device)
                configureCallback(s.Device,"off");
                delete(s.Device);
            end
            s.Device = [];
            s.Latest = [];
            s.LastRx = -inf;
        end

        function send(s,wand,valid,loss)
            s.Sequence = mod(s.Sequence+1,2^32);
            if loss && mod(s.Sequence,5)==0
                return
            end
            t = mod(floor(toc(s.Clock)*1e6),2^32);
            writeline(s.Device,StageSerial.encode(s.Sequence,t,wand,valid));
            s.Tx = s.Tx+1;
        end

        function receive(s)
            % Ignore boot diagnostics. Render independently of packet arrival.
            try
                line = readline(s.Device);
                if ~startsWith(line,"S,"), return; end
                state = StageSerial.decode(line);
                if isempty(state)
                    s.Bad = s.Bad+1;
                    return
                end
                s.Latest = state;
                s.LastRx = toc(s.Clock);
                s.Rx = s.Rx+1;
            catch err
                s.Fault = string(err.message);
            end
        end
    end
    methods (Static)
        function line = encode(seq,t,w,valid)
            line = sprintf('W,%u,%u,%u,%u,%.7f,%.7f,%.7f,%.7f',...
                seq,t,w.HomeId,valid,w.orientation());
        end

        function state = decode(line)
            % Transpose each grid to preserve channel 0 at upper left.
            state = [];
            line = strtrim(char(line));
            if ~startsWith(line,'S,') || nnz(line==',')~=65, return; end
            [v,count,~,next] = sscanf(line(3:end),'%f,');
            if count~=65 || next<=numel(line)-2 || any(~isfinite(v)), return; end
            if v(1)<0 || v(1)>=2^32 || fix(v(1))~=v(1), return; end
            state = struct('t_ms',v(1),'target_deg',reshape(v(2:17),4,4).',...
                'current_deg',reshape(v(18:33),4,4).',...
                'target_pct',reshape(v(34:49),4,4).',...
                'current_pct',reshape(v(50:65),4,4).');
        end
    end
end
