function [state, packets, messages] = readWandDashboardPackets(state, bytes)
%READWANDDASHBOARDPACKETS Assemble tagged JSON frames from arbitrary chunks.
% Serial reads can end anywhere, including in the middle of a begin tag.
if isempty(state)
    state = struct('tail', '', 'inside', false, 'json', '', 'missed', 0, ...
        'malformed', 0, 'seq', NaN, 'timestamp', NaN, 'elapsed_us', 0, 'homeId', NaN);
end
packets = {};
messages = {};
maxLineBytes = 2048;
bytes = [state.tail, reshape(char(bytes), 1, [])];
lineEnds = find(bytes == newline);
first = 1;

%% Framing
for last = lineEnds
    line = strtrim(bytes(first:last-1));
    first = last + 1;
    if strcmp(line, '<begin_data_packet>')
        state.malformed = state.malformed + state.inside;
        state.inside = true;
        state.json = '';
    elseif state.inside && strcmp(line, '<end_data_packet>')
        [state, sample] = decodePacket(state);
        state.inside = false;
        if ~isempty(sample)
            packets{end+1} = sample; %#ok<AGROW>
        end
    elseif state.inside && startsWith(line, '{') && isempty(state.json) && numel(line) <= maxLineBytes
        state.json = line;
    elseif state.inside && ~isempty(line) && ~startsWith(line, '#')
        state.inside = false;
        state.malformed = state.malformed + 1;
    elseif ~state.inside && ~isempty(line) && numel(line) <= maxLineBytes
        % Calibration prompts arrive between frames, sometimes split across reads.
        messages{end+1} = line; %#ok<AGROW>
    end
end
state.tail = bytes(first:end);
if numel(state.tail) > maxLineBytes
    state.tail = '';
    state.malformed = state.malformed + state.inside;
    state.inside = false;
end
end

function [state, sample] = decodePacket(state)
% Validate the envelope, then map nullable values to fixed-width plot data.
sample = [];
try
    raw = jsondecode(state.json);
catch
    state.malformed = state.malformed + 1;
    return;
end
if ~isstruct(raw) || ~isscalar(raw) || ~isequal(getField(raw, 'v'), 1) ...
        || ~isequal(getField(raw, 'type'), 'imu')
    state.malformed = state.malformed + 1;
    return;
end

clockRange = 2^32;
seq = getField(raw, 'seq');
stamp = getField(raw, 't_us');
if ~isCounter(seq, clockRange) || ~isCounter(stamp, clockRange)
    state.malformed = state.malformed + 1;
    return;
end

%% Time and reference continuity
% Unsigned deltas handle the ESP32 clock and sequence counters wrapping.
seqStep = mod(seq - state.seq, clockRange);
timeStep = mod(stamp - state.timestamp, clockRange);
sample.newTimeline = isnan(seqStep) || seqStep >= clockRange / 2 || timeStep >= clockRange / 2;
sample.gap = false;
if sample.newTimeline
    state.elapsed_us = 0;
elseif seqStep == 0 && timeStep == 0
    sample = [];
    return;
else
    state.elapsed_us = state.elapsed_us + timeStep;
    state.missed = state.missed + max(0, seqStep - 1);
    sample.gap = seqStep > 1;
end
state.seq = seq;
state.timestamp = stamp;
sample.time_s = state.elapsed_us / 1e6;

homeId = getField(raw, 'home_id');
sample.homeChanged = isCounter(homeId, clockRange) && isfinite(state.homeId) && homeId ~= state.homeId;
if isCounter(homeId, clockRange)
    state.homeId = homeId;
end

%% Signal payload
sample.signals = [numericRow(raw, 'gyro_sensor_dps', 3);
                  numericRow(raw, 'accel_sensor_g', 3);
                  numericRow(raw, 'linacc_sensor_g', 3);
                  numericRow(raw, 'linacc_home_mps2', 3);
                  numericRow(raw, 'vel_home_mps', 3)];
sample.worldPose = numericRow(raw, 'q_world_from_wand_wxyz', 4);
sample.homePose = numericRow(raw, 'q_home_from_wand_wxyz', 4);
sample.velocityMode = getField(raw, 'velocity_mode');
if ~ischar(sample.velocityMode)
    sample.velocityMode = 'unknown';
end
sample.stopUpdate = isequal(getField(raw, 'stop_update'), true);
end

function value = getField(raw, name)
% Older packets can omit optional status fields.
value = [];
if isfield(raw, name)
    value = raw.(name);
end
end

function valid = isCounter(value, limit)
% JSON numbers decode as doubles, which represent every uint32 exactly.
valid = isnumeric(value) && isscalar(value) && isfinite(value) && ...
    value >= 0 && value < limit && value == fix(value);
end

function row = numericRow(raw, field, width)
% NaN breaks plot lines and hides unavailable arrows and poses.
value = getField(raw, field);
row = nan(1, width);
if isnumeric(value) && isvector(value) && numel(value) == width && all(isfinite(value))
    row = reshape(value, 1, []);
end
end
