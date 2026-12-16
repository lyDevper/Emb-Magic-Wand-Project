function testSimulator
%TESTSIMULATOR Run from the simulator root with addpath tests; testSimulator
p = struct('mass',1,'ratio',.9,'spring',16,'gain',6,'radius',.8, ...
    'depth',1,'scale',10,'velocityDrive',false);
m = wand.mouseMotion([2 2],0,[],p.scale);
[H,s] = wand.valley(m,[],p,0);
assert(isequal(H,flipud(H),fliplr(H)));
[m,dt] = wand.mouseMotion([.5 3.5],.05,m,p.scale);
assert(dt == .05 && m.velocity_mps(1)<0 && m.linAccel_mps2(2)>0);
for k = 1:80
    [H,s] = wand.valley(m,s,p,dt);
end
assert(H(1,1)<1e-5 && all(H(:)>=0 & H(:)<=1));
p.velocityDrive = true;
[~,s] = wand.valley(m,[],p,dt);
assert(s.position(1)<2 && s.position(2)>2);

% Rest, packet loss and reference changes have different position semantics.
sample = struct('signals',ones(5,3),'time_s',0,'newTimeline',false, ...
    'homeChanged',false,'gap',false,'stopUpdate',false);
prev = wand.packetMotion(sample,[],false);
sample.time_s = .1;
sample.signals(5,:) = 3;
prev = wand.packetMotion(sample,prev,false);
assert(all(abs(prev.position_m-.2)<1e-9));
sample.time_s = .2;
for flag = ["gap","stopUpdate"]
    sample.(flag) = true;
    held = wand.packetMotion(sample,prev,false);
    assert(isequal(held.position_m,prev.position_m));
    sample.(flag) = false;
end
sample.homeChanged = true;
reset = wand.packetMotion(sample,prev,false);
assert(all(reset.position_m==0));

% Exercise the real timer, demo parser and graphics callbacks.
Run_WandConductor;
fig = simulatorFigure;
guard = onCleanup(@() delete(fig));
pause(.6);
initial = fig.UserData;
assert(isequal(size(initial),[4 4]));
source = findobj(fig,'Style','popupmenu','Value',1);
for k = 1:numel(source)
    item = source(k);
    if strcmp(item.String{1},'Mouse')
        item.Value = 2;
        item.Callback(item,[]);
    end
end
pause(4);
assert(norm(fig.UserData-initial)>.01 && all(isfinite(fig.UserData(:))));
for k = 1:numel(source)
    if ~strcmp(source(k).String{1},'Mouse')
        source(k).Value = 2;
    end
end
pause(.6);
assert(any(strcmp(get(timerfindall('Name','WandConductorReader'),'Running'),'on')));
clear guard
disp('Conductor tests passed')
end
