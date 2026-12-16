function testSimulator()
%TESTSIMULATOR Run from the simulator root with addpath tests; testSimulator
testCursorDynamics();
testTiltGravity();
testValleyHeight();

%% Packet timing and both mock inputs
sample = struct('signals',ones(5,3),'time_s',0,'newTimeline',false, ...
    'homeChanged',false,'gap',false,'homePose',[1 0 0 0]);
prev = wand.input.packetMotion(sample,[],false);
sample.time_s = .1;
[~,dt] = wand.input.packetMotion(sample,prev,false);
assert(dt==.1);
sample.gap = true;
[~,dt] = wand.input.packetMotion(sample,prev,false);
assert(dt==0);
mock = wand.input.mouseForce([4 2],0,[]);
assert(isequal(mock.linAccel_mps2,[3 0 0]));
prev = wand.input.mouseMotion([2 2],0,[],10);
mock = wand.input.mouseMotion([1 3],.05,prev,10);
assert(mock.velocity_mps(1)<0 && mock.linAccel_mps2(2)>0);

%% Fragmented firmware calibration instructions and first telemetry bytes
status = struct('active',true,'failed',false,'tail','','message','');
status = wand.input.calibrationStatus(status,'1/2 Acceler');
status = wand.input.calibrationStatus(status,sprintf('ometer\n2/2 Magnetometer\n'));
assert(status.active && startsWith(status.message,'2/2'));
failed = wand.input.calibrationStatus(status,sprintf('# Setup or calibration failed.\n'));
assert(failed.failed && ~failed.active);
[status,tail] = wand.input.calibrationStatus(status,sprintf('Calibration saved.\n# Settling for 3 s.\n<begin'));
assert(~status.active && strcmp(tail,'<begin'));

%% Exercise live figure, display modes, scaling and timer cleanup
Run_WandConductor;
fig = simulatorFigure;
guard = onCleanup(@() delete(fig));
pause(.7);
assert(isequal(size(fig.UserData),[4 4]));
source = dropdown(fig,'Mouse');
source.Value = 2;
source.Callback(source,[]);
startTime = tic;
while norm(fig.UserData-flipud(fig.UserData)) <= .01 && toc(startTime)<25
    pause(.2);
end
assert(norm(fig.UserData-flipud(fig.UserData))>.01);
style = dropdown(fig,'Blocks + curve');
displayMode = dropdown(fig,'Cursor');
drive = dropdown(fig,'Acceleration driven');
drive.Value = 2;
for k = [2 3 1]
    style.Value = k;
    displayMode.Value = k;
    pause(.5);
end
buttons = findobj(fig,'Style','pushbutton','String','+');
drive.Value = 3;
pause(.7);
assert(~isempty(findobj(fig,'Style','text','String','Gravity (cells/s²)','Visible','on')));
readout = findobj(fig,'Tag','XYReadout');
assert(startsWith(readout.String,'Tilt '));
source.Value = 1;
source.Callback(source,[]);
pause(.4);
assert(strcmp(dropdown(fig,'Mouse force').Visible,'off'));
defaults = findobj(fig,'Style','pushbutton','String','Defaults');
defaults.Callback(defaults,[]);
assert(drive.Value==1 && strcmp(dropdown(fig,'Mouse force').Visible,'on'));
for k = 1:2
    buttons(k).Callback(buttons(k),[]);
end
pause(.5);
assert(strcmp(get(timerfindall('Name','WandConductorReader'),'Running'),'on'));
clear guard
disp('Conductor V2 tests passed')
end

function control = dropdown(fig,first)
% Identify a menu by its first option.
menus = findobj(fig,'Style','popupmenu');
for k = 1:numel(menus)
    if strcmp(menus(k).String{1},first)
        control = menus(k);
        return
    end
end
error('Missing dropdown %s',first);
end
