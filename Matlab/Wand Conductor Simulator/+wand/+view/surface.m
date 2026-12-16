function render = surface(parent,accent)
%SURFACE Build fixed footprints once. Only the top vertices change each frame.
ax = axes('Parent',parent,'Position',[.035 .10 .93 .765]);
hold(ax,'on'); axis(ax,'off');
axis(ax,[0 4 0 4 0 1.15]);
daspect(ax,[1 1 .68]); view(ax,[-40 38]);
ax.Toolbar.Visible = 'off';
disableDefaultInteractivity(ax);
faces = [1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8; 5 6 7 8];
colors = [.12 .46 .44; .13 .56 .53; .11 .52 .49; .19 .65 .60; .32 .82 .72];
blocks = gobjects(4);
labels = gobjects(4);
vertices = cell(4);
for row = 1:4
    for col = 1:4
        x = col-.5;
        y = 4.5-row;
        base = [x y] + .47*[-1 -1; 1 -1; 1 1; -1 1];
        vertices{row,col} = [base zeros(4,1); base ones(4,1)];
        blocks(row,col) = patch(ax,'Vertices',vertices{row,col},'Faces',faces, ...
            'FaceVertexCData',colors,'FaceColor','flat','EdgeColor',[.08 .29 .3]);
        labels(row,col) = text(ax,x,y,1,'','HorizontalAlignment','center', ...
            'Color',[.035 .18 .2],'FontWeight','bold','FontSize',9);
    end
end
% Reuse the continuous mesh when switching between display styles.
[X,Y] = meshgrid(linspace(0,4,41));
curve = surf(ax,X,Y,ones(size(X)),'EdgeColor',[.55 1 .93]);
colormap(ax,parula(128)); clim(ax,[0 1]);
guide = plot3(ax,[2 2],[2 2],[0 1.1],'--','Color',accent,'LineWidth',1.5);
marker = plot3(ax,2,2,1.1,'o','MarkerSize',8,'MarkerFaceColor',accent,'Color','white');
text(ax,4.1,0,0,'X','Color','white');
text(ax,0,4.1,0,'Y','Color','white');
render = @update;

    function update(H,mass,p,style)
        % Overlay uses a sparse wire mesh. Smooth view uses the full grid.
        visibility = {'on','off'};
        set([blocks(:);labels(:)],'Visible',visibility{1+(style==3)});
        curve.Visible = visibility{1+(style==2)};
        if style ~= 2
            Z = wand.conductor.valleyHeight(X,Y,mass,p);
            if style == 1
                idx = 1:2:size(X,1);
                set(curve,'XData',X(idx,idx),'YData',Y(idx,idx),'ZData',Z(idx,idx), ...
                    'CData',Z(idx,idx),'FaceColor','none','EdgeAlpha',.36);
            else
                set(curve,'XData',X,'YData',Y,'ZData',Z,'CData',Z, ...
                    'FaceColor','interp','EdgeAlpha',.18);
            end
        end
        for n = 1:16
            vertices{n}(5:8,3) = H(n);
            blocks(n).Vertices = vertices{n};
            labels(n).Position(3) = H(n)+.012;
            labels(n).String = sprintf('%.2f',H(n));
        end
        set(guide,'XData',[mass(1) mass(1)],'YData',[mass(2) mass(2)], ...
            'ZData',[1-p.depth 1.1]);
        set(marker,'XData',mass(1),'YData',mass(2));
    end
end
