function [chunk, nextSequence] = WandDashboardDemo(now_s, nextSequence)
%WANDDASHBOARDDEMO Generate tagged packets for a 20 Hz synthetic motion.
% The demo goes through the real parser and briefly shows startup validity.

chunk = '';
period_s = 0.05;
lastSequence = floor(now_s / period_s);
% If MATLAB was paused, resume with recent data and a visible sequence gap.
nextSequence = max(nextSequence, lastSequence - 19);
while nextSequence <= lastSequence
    t = nextSequence * period_s;
    angle = max(0, t - 2);
    yaw = 0.75 * sin(angle);
    roll = 0.5 * sin(0.65 * angle);
    % Compose a Z rotation with a local X rotation, in WXYZ order.
    pose = [cos(yaw/2)*cos(roll/2), cos(yaw/2)*sin(roll/2), ...
            sin(yaw/2)*sin(roll/2), sin(yaw/2)*cos(roll/2)];

    packet = struct('v', 1, 'type', 'imu', 'seq', nextSequence, ...
        't_us', mod(round(t * 1e6), 2^32), 'home_id', 0, 'stop_update', false, ...
        'velocity_mode', 'uninitialized', 'q_world_from_wand_wxyz', NaN, ...
        'q_home_from_wand_wxyz', NaN, 'linacc_home_mps2', NaN, 'vel_home_mps', NaN);
    packet.gyro_sensor_dps = [19*cos(0.65*angle), 10*sin(angle), 43*cos(angle)] * (t >= 2);
    packet.linacc_sensor_g = [0.22*sin(angle), 0.12*sin(1.6*angle), 0.10*sin(2*angle)];
    packet.accel_sensor_g = packet.linacc_sensor_g + [0 sin(roll) cos(roll)];
    if t >= 0.5
        packet.q_world_from_wand_wxyz = pose;
    end
    if t >= 1
        packet.home_id = 1;
        packet.q_home_from_wand_wxyz = pose;
        packet.linacc_home_mps2 = [2.0*sin(angle), 1.3*sin(1.2*angle), 0.9*sin(2*angle)];
    end
    if t >= 2
        packet.vel_home_mps = [2*(1-cos(angle)), 1.3/1.2*(1-cos(1.2*angle)), 0.45*(1-cos(2*angle))];
        packet.velocity_mode = 'dead reckoning';
        packet.stop_update = nextSequence == 40;
    end
    chunk = [chunk, sprintf('<begin_data_packet>\n%s\n<end_data_packet>\n', jsonencode(packet))]; %#ok<AGROW>
    nextSequence = nextSequence + 1;
end
end
