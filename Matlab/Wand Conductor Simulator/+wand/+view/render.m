function render(ui,H,info,motion,trail,p)
%RENDER Use the same frame for all five plots.
ui.surface(H,info.position,p,ui.style.Value);
ui.metrics.String = sprintf('Cursor  %.2f, %.2f     Speed  %+.2f, %+.2f     τ  %.2f s', ...
    info.position,info.velocity,p.mass/p.viscosity);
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
wand.view.interactionArea(ui,info,motion,trail);
wand.view.vectorPlot(ui.accel,motion.linAccel_mps2,'m/s²');
wand.view.vectorPlot(ui.velocity,motion.velocity_mps,'m/s');
end
