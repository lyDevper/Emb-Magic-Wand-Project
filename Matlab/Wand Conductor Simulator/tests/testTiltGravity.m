function testTiltGravity()
%TESTTILTGRAVITY Home axes, force limits, missing orientation and coasting.
config = wand.defaultConfig();
p = config.params;
p.tiltDrive = true;
p.mass = 2;
sample = struct('signals',nan(5,3),'time_s',0,'homePose',[1 0 0 0]);
m = wand.input.packetMotion(sample,[],false);
for q = [1 0 0 0; .5 0 0 .5; cosd(1) sind(1) 0 0]'
    m.homePose = q';
    [~,~,info] = wand.conductor.valley(m,[],p,.1);
    assert(info.available && all(info.force==0));
end
% Positive pitch pushes right. Yaw through 90 degrees rotates that to +Y.
c = cosd(20);
s = sind(20);
peak = p.mass*p.gravity*sind(p.tiltLimit);
m.homePose = [c 0 s 0];
[~,moving,info] = wand.conductor.valley(m,[],p,.1);
assert(norm(info.force-[peak 0])<1e-10 && moving.position(1)>2);
force = wand.conductor.tiltGravityForce(-[c -s s c],p,.1,[]);
assert(norm(force-[0 peak])<1e-10);
force = wand.conductor.tiltGravityForce([c s 0 0],p,.1,[]);
assert(norm(force-[0 -peak])<1e-10);
mock = wand.input.mouseForce([4 4],0,[]);
[~,~,info] = wand.conductor.valley(mock,[],p,.1);
assert(norm(info.force-peak*[1 1]/sqrt(2))<1e-10);
% One filter time constant leaves 1/e of the previous tilt.
m.homePose = [1 0 0 0];
[~,~,info] = wand.conductor.valley(m,moving,p,.06);
assert(abs(norm(info.tilt)-p.tiltLimit/exp(1))<1e-10);
p.smoothingMs = 0;
[~,coast,info] = wand.conductor.valley(m,moving,p,.1);
assert(all(info.force==0) && coast.velocity(1)>0 && coast.velocity(1)<moving.velocity(1));
for q = [zeros(1,4); nan(1,4)]'
    m.homePose = q';
    [~,held,info] = wand.conductor.valley(m,moving,p,.1);
    assert(~info.available && isequal(held.position,moving.position));
    assert(isequal(held.velocity,moving.velocity) && isempty(held.tilt));
end
end
