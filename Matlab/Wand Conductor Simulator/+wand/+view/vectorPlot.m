function vectorPlot(scene,v,unit)
%VECTORPLOT Apply uniform XYZ scaling without altering the measurements.
if any(~isfinite(v))
    scene.arrow.Visible = 'off';
    scene.detail.String = 'Waiting for Home data';
    return
end
r = scene.axes.UserData;
if scene.mode.Value == 1
    % Expand immediately and shrink gradually to avoid rapid zoom changes.
    target = max(.05,ceil(22*max(abs(v)))/20);
    r = max(target,.94*r);
    scene.axes.UserData = r;
end
% Keep tick labels readable as automatic limits contract.
r = round(r,2,'significant');
set(scene.axes,'XLim',[-r r],'YLim',[-r r],'ZLim',[-r r], ...
    'XTick',[-r 0 r],'YTick',[-r 0 r],'ZTick',[-r 0 r]);
set(scene.arrow,'UData',v(1),'VData',v(2),'WData',v(3),'Visible','on');
scene.detail.String = sprintf('X %+.2f   Y %+.2f   Z %+.2f    |  %.2f %s',v,norm(v),unit);
end
