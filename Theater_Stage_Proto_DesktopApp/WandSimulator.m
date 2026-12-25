classdef WandSimulator < handle
    % Pad angles are relative to the most recently captured Home.
    properties
        Roll = 0
        Pitch = 0
        HomeId = 1
        Home = [1 0 0 0]
    end
    methods
        function tilt(w,r,p)
            % Limit the pad radius, preserving the chosen direction.
            scale = max(1,hypot(r,p)/50);
            w.Roll = r/scale;
            w.Pitch = p/scale;
        end

        function q = orientation(w)
            % Y pitch followed in the product by X roll, WXYZ order.
            cr = cosd(w.Roll/2); sr = sind(w.Roll/2);
            cp = cosd(w.Pitch/2); sp = sind(w.Pitch/2);
            q = [cr*cp sr*cp cr*sp -sr*sp];
        end

        function setHome(w)
            % Compose absolute Home, then express subsequent inputs locally.
            a = w.Home; b = w.orientation();
            u = a(2:4); v = b(2:4);
            q = [a(1)*b(1)-dot(u,v), a(1)*v+b(1)*u+cross(u,v)];
            w.Home = q/norm(q);
            w.HomeId = mod(w.HomeId+1,2^32);
            w.tilt(0,0);
        end

        function pattern(w,mode,t,amplitude,period)
            % Step alternates between level and positive pitch.
            phase = 2*pi*t/period;
            switch mode
                case 'Step'
                    w.tilt(0,amplitude*(mod(t,period)<period/2));
                case 'Sine'
                    w.tilt(0,amplitude*sin(phase));
                case 'Circle'
                    w.tilt(-amplitude*sin(phase),amplitude*cos(phase));
            end
        end
    end
end
