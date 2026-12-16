function testCursorDynamics()
%TESTCURSORDYNAMICS Check selected signal, analytical motion and wall contact.
config = wand.defaultConfig();
p = config.params;
m.linAccel_mps2 = [.6 .8 77];
m.velocity_mps = [nan nan nan];
m.position_m = [100 100 100];
[~,s,info] = wand.conductor.valley(m,[],p,.1);
assert(norm(info.force-4.6*[.6 .8])<1e-10);
assert(s.position(1)>2 && s.position(2)>2);
m.linAccel_mps2 = [0 .05 9];
[~,coast,info] = wand.conductor.valley(m,s,p,.2);
assert(all(info.force==0));
assert(norm(coast.velocity-s.velocity*exp(-1))<1e-10);
assert(norm(coast.position-s.position-s.velocity*(1-exp(-1))/5)<1e-10);

%% Independent velocity channel with no spring
p.velocityDrive = true;
m.linAccel_mps2(:) = nan;
m.velocity_mps = [-.52 0 0];
[~,~,info] = wand.conductor.valley(m,[],p,.1);
assert(isequal(info.force,[-5 0]));
s.position = [.4 3];
s.velocity = [0 0];
held = wand.conductor.cursorDynamics(s,[0 0],p,1);
assert(isequal(held,s));

%% Zero viscosity and tangential motion along a wall
p.viscosity = 0;
s.position = [3.99 2];
s.velocity = [1 1];
s = wand.conductor.cursorDynamics(s,[0 2],p,.1);
assert(norm(s.position-[4 2.11])<1e-10 && norm(s.velocity-[0 1.2])<1e-10);
s = wand.conductor.cursorDynamics(s,[-1 0],p,.1);
assert(s.position(1)<4);
end
