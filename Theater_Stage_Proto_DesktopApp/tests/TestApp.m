function TestApp()
% Exercise the wire format, coordinate mapping and running UI without a board.
w = WandSimulator();
assert(startsWith(StageSerial.encode(1,20000,w,true),'W,1,20000,1,1,1.0000000,'));
w.tilt(15,0);
assert(norm(w.orientation()-[cosd(7.5) sind(7.5) 0 0])<1e-8);
w.setHome(); assert(w.HomeId==2 && isequal(w.orientation(),[1 0 0 0]));
line = ['S,123' sprintf(',%.2f',0:63)];
s = StageSerial.decode(line);
assert(s.target_pct(1,4)==35 && s.current_pct(4,1)==60);
assert(isempty(StageSerial.decode([line ',3'])));
assert(isempty(StageSerial.decode('S,NaN')));
fig = Run_Theater_Stage_Proto("demo");
guard = onCleanup(@()delete(fig));
fig.Position = [20 20 1220 810];
pause(2);
app = fig.UserData;
assert(app.Link.Tx>0 && app.Link.Rx>0);
assert(max(app.Viewer.Target.Vertices(:,3))>0);
exportapp(fig,'Preview.png');
app.Viewer.draw(s);
assert(app.Viewer.Target.Vertices(5,3)==32);
assert(app.Viewer.Current.Vertices(13,3)==52);
clear guard
assert(~isvalid(app.Timers{1}) && ~isvalid(app.Timers{2}));
disp('Desktop checks passed');
end
