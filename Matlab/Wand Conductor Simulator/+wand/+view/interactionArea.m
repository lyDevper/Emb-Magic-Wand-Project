function interactionArea(ui,info,motion,trail)
%INTERACTIONAREA Draw cursor dynamics or an origin-centred Home measurement.
if ui.display.Value == 1
    set(ui.xy,'XLim',[0 4],'YLim',[0 4],'XTick',0:4,'YTick',0:4);
    set(ui.trail,'XData',trail(:,1),'YData',trail(:,2));
    set(ui.mass,'XData',info.position(1),'YData',info.position(2));
    % Scale both forces equally. Speed has units of cells per second.
    factor = .95/max([5 norm(info.force) norm(info.drag)]);
    arrow(ui.arrow,info.position,factor*info.force);
    arrow(ui.drag,info.position,factor*info.drag);
    arrow(ui.speed,info.position,.35*info.velocity);
    ui.xyText.String = sprintf('Force %+.2f, %+.2f    Drag %+.2f, %+.2f',info.force,info.drag);
    if ~isempty(info.tilt)
        ui.xyText.String = sprintf('Tilt %.1f°    Gravity %+.2f, %+.2f',norm(info.tilt),info.force);
    end
    return
end

%% Raw XY input with equal scales on both axes
set([ui.trail ui.mass ui.point],'XData',nan,'YData',nan);
set([ui.drag ui.speed],'Visible','off');
if ui.display.Value == 2
    signal = motion.linAccel_mps2(1:2);
    unit = 'm/s²';
else
    signal = motion.velocity_mps(1:2);
    unit = 'm/s';
end
if any(~isfinite(signal))
    ui.arrow.Visible = 'off';
    ui.xyText.String = 'Waiting for Home measurement';
    return
end
r = max(.1,ceil(11*max(abs(signal)))/10);
set(ui.xy,'XLim',[-r r],'YLim',[-r r], ...
    'XTick',linspace(-r,r,5),'YTick',linspace(-r,r,5));
arrow(ui.arrow,[0 0],signal);
ui.xyText.String = sprintf('X %+.2f   Y %+.2f   %s',signal,unit);
end

function arrow(handle,origin,vector)
% Set both arrow components without MATLAB automatic rescaling.
set(handle,'XData',origin(1),'YData',origin(2),'UData',vector(1), ...
    'VData',vector(2),'Visible','on');
end
