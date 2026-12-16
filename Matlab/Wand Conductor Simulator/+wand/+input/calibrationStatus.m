function [state,bytes] = calibrationStatus(state,bytes)
%CALIBRATIONSTATUS Read untagged firmware prompts across serial chunks.
% Release only bytes following the session restart to the packet parser.
buffer = [state.tail reshape(char(bytes),1,[])];
bytes = '';
first = 1;
for last = find(buffer==newline)
    line = strtrim(buffer(first:last-1));
    first = last+1;
    if startsWith(line,'1/2') || startsWith(line,'2/2') || ...
            startsWith(line,'Movement complete') || startsWith(line,'Calibration saved')
        state.message = line;
    elseif startsWith(line,'# Settling')
        state.active = false;
        state.message = 'Calibration finished. Wait 3 s, set Home, then confirm rest.';
    elseif contains(line,'failed','IgnoreCase',true) || contains(line,'not saved') || ...
            startsWith(line,'IMU unavailable')
        state.active = false;
        state.failed = true;
        state.message = line;
    end
    if ~state.active
        bytes = buffer(first:end);
        break
    end
end
state.tail = buffer(first:end);
end
