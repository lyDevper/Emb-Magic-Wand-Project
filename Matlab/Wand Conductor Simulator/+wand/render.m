function render(ui,H,info,motion,trail)
%RENDER Use the same frame for all five plots.
ui.surface(H,info.mass);
ui.metrics.String = sprintf('Valley  %.2f, %.2f     /     Drive  %+.2f, %+.2f',info.mass,info.drive);
for k = 1:16
    tile = ui.cells(k);
    tile.String = sprintf('%.2f',H(k));
    tile.BackgroundColor = [.045 .20 .21] + H(k)*[.16 .55 .45];
    tile.Parent.BackgroundColor = tile.BackgroundColor;
    if H(k) > .58
        tile.ForegroundColor = [.02 .13 .16];
    else
        tile.ForegroundColor = [1 1 1];
    end
end
velocity = motion.velocity_mps;
if ui.display.Value == 1
    set(ui.xy,'XLim',[0 4],'YLim',[0 4],'XTick',0:4,'YTick',0:4);
    set(ui.trail,'XData',trail(:,1),'YData',trail(:,2));
    set(ui.point,'XData',info.target(1),'YData',info.target(2));
    set(ui.mass,'XData',info.mass(1),'YData',info.mass(2));
    ui.arrow.Visible = 'off';
    ui.xyText.String = sprintf('Input  %.2f, %.2f    /    Purple = valley',info.target);
else
    limit = max(0.5,ceil(2.2*max(abs(velocity(1:2))))/2);
    set(ui.xy,'XLim',[-limit limit],'YLim',[-limit limit], ...
        'XTick',linspace(-limit,limit,5),'YTick',linspace(-limit,limit,5));
    set([ui.trail ui.point ui.mass],'XData',nan,'YData',nan);
    set(ui.arrow,'UData',velocity(1),'VData',velocity(2),'Visible','on');
    ui.xyText.String = sprintf('Vx  %+.2f     Vy  %+.2f   m/s',velocity(1:2));
    if any(~isfinite(velocity))
        ui.arrow.Visible = 'off';
        ui.xyText.String = 'Waiting for velocity';
    end
end
showVector(ui.accel,motion.linAccel_mps2,'m/s²');
showVector(ui.velocity,velocity,'m/s');
end

function showVector(scene,v,unit)
% Symmetric limits keep the origin fixed when the range changes.
if any(~isfinite(v))
    scene.arrow.Visible = 'off';
    scene.detail.String = 'Waiting for Home data';
    return
end
r = max(.1,ceil(11*max(abs(v)))/10);
set(scene.axes,'XLim',[-r r],'YLim',[-r r],'ZLim',[-r r], ...
    'XTick',[-r 0 r],'YTick',[-r 0 r],'ZTick',[-r 0 r]);
set(scene.arrow,'UData',v(1),'VData',v(2),'WData',v(3),'Visible','on');
scene.detail.String = sprintf('X %+.2f   Y %+.2f   Z %+.2f    |  %.2f %s',v,norm(v),unit);
end
