classdef StageViewer < handle
    % Two meshes share one camera. Only the upper vertices move.
    properties
        Ax
        Target
        Current
        Floor
        Maps
        Labels
        Units
    end
    methods
        function v = StageViewer(parent)
            g = uigridlayout(parent,[3 2],'RowHeight',{32,'2x','1x'},...
                'Padding',[0 0 0 0],'BackgroundColor',[1 1 1]);
            bar = uigridlayout(g,[1 7],'ColumnWidth',{90,90,64,60,60,60,'1x'},...
                'Padding',[6 0 6 0],'ColumnSpacing',4);
            bar.Layout.Column = [1 2];
            t = uicheckbox(bar,'Text','Target','Value',true,'FontColor',[0 .46 .54]);
            c = uicheckbox(bar,'Text','Current','Value',true,'FontColor',[.06 .26 .71]);
            f = uicheckbox(bar,'Text','Grid','Value',true);
            uibutton(bar,'Text','Top','ButtonPushedFcn',@(~,~)view(v.Ax,2));
            uibutton(bar,'Text','3D','ButtonPushedFcn',@(~,~)view(v.Ax,-34,28));
            uibutton(bar,'Text','Reset','ButtonPushedFcn',@(~,~)v.reset());
            v.Units = uidropdown(bar,'Items',{'Height (%)','Angle (deg)'});
            a = uiaxes(g); v.Ax = a;
            a.Layout.Row = 2; a.Layout.Column = [1 2];
            hold(a,'on');
            [x,y] = meshgrid(0:4);
            v.Floor = mesh(a,x,y,zeros(5),'FaceColor','none','EdgeColor',[.48 .58 .68]);
            v.Current = v.blocks(.76,[.10 .38 .75],.95,.9,.6);
            v.Target = v.blocks(.94,[.15 .75 .90],.20,.60,1.2);
            t.ValueChangedFcn = @(src,~)set(v.Target,'Visible',src.Value);
            c.ValueChangedFcn = @(src,~)set(v.Current,'Visible',src.Value);
            f.ValueChangedFcn = @(src,~)set(v.Floor,'Visible',src.Value);
            xlabel(a,'X'); ylabel(a,'Y'); zlabel(a,'Height (%)');
            a.XTick = 0:4; a.YTick = 0:4;
            a.Interactions = rotateInteraction;
            v.reset();
            names = ["TARGET","CURRENT"];
            for k = 1:2
                ax = uiaxes(g);
                ax.Layout.Row = 3; ax.Layout.Column = k;
                v.Maps{k} = imagesc(ax,nan(4),[0 100]);
                ax.YDir = 'reverse'; ax.XTick = []; ax.YTick = [];
                ax.Toolbar.Visible = 'off';
                colormap(ax,parula(256));
                title(ax,names(k));
                for j = 1:16
                    [r,col] = ind2sub([4 4],j);
                    v.Labels{k,j} = text(ax,col,r,'-','HorizontalAlignment','center',...
                        'FontWeight','bold','FontSize',13,'Color','w');
                end
            end
        end

        function reset(v)
            axis(v.Ax,[0 4 0 4 0 105]);
            pbaspect(v.Ax,[1 1 .62]);
            view(v.Ax,-34,28);
            camtarget(v.Ax,[2 2 52.5]);
            camva(v.Ax,'auto');
        end

        function obj = blocks(v,width,color,alpha,edgeAlpha,weight)
            % Eight vertices per cell, ordered by MATLAB linear matrix index.
            [x,y] = meshgrid(.5:3.5,3.5:-1:.5);
            corners = [-1 -1;1 -1;1 1;-1 1]*width/2;
            xy = repelem([x(:) y(:)],8,1)+repmat(corners,32,1);
            faces = [1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8;5 6 7 8];
            faces = repmat(faces,16,1)+repelem((0:8:120)',5);
            obj = patch(v.Ax,'Vertices',[xy zeros(128,1)],'Faces',faces,...
                'FaceColor',color,'FaceAlpha',alpha,'EdgeColor',color*.7,...
                'EdgeAlpha',edgeAlpha,'LineWidth',weight,'Visible','on');
        end

        function draw(v,state)
            % Heatmap colors always represent height, even in degree mode.
            h = {state.target_pct,state.current_pct};
            angles = {state.target_deg,state.current_deg};
            patches = {v.Target,v.Current};
            for k = 1:2
                z = h{k};
                vertices = patches{k}.Vertices;
                vertices(mod(0:127,8)>=4,3) = repelem(z(:),4);
                patches{k}.Vertices = vertices;
                v.Maps{k}.CData = z;
                values = z;
                if strcmp(v.Units.Value,'Angle (deg)'), values = angles{k}; end
                for j = 1:16
                    color = [1 1 1];
                    if z(j)>45, color = [.04 .09 .16]; end
                    v.Labels{k,j}.String = sprintf('%.1f',values(j));
                    v.Labels{k,j}.Color = color;
                end
            end
        end
    end
end
