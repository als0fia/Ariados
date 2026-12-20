function h=hexapod_drive_visual(action,varargin)
% HEXAPOD_DRIVE_VISUAL - vertical input shaft and right-angle bevel schematic.
% The thin-rod view includes equivalent few-line drawing internally,
% so no other main script depends on this file.
% h=hexapod_drive_visual('init',axesHandle,M);
% hexapod_drive_visual('update',h,crankPhase);
switch lower(char(action))
    case 'init'
        ax=varargin{1};M=varargin{2};
        r=M.drive.pitchRadius;z=M.zAtB;
        h.r=r;h.zB=z;
        plot3(ax,[0 0],[0 0],[z z+M.drive.inputShaftLength], ...
            'Color',[.93 .43 .13],'LineWidth',4.7);
        plot3(ax,[0 M.x.R7],[0 0],[z z], ...
            'Color',[.61 .27 .78],'LineWidth',3.8);
        [gr,ga]=ndgrid(linspace(.002,r,10),linspace(0,2*pi,40));
        surf(ax,gr.*cos(ga),gr.*sin(ga),z+gr, ...
            'FaceColor',[.86 .64 .14],'FaceAlpha',.35,'EdgeColor','none');
        surf(ax,gr,gr.*cos(ga),z+gr.*sin(ga), ...
            'FaceColor',[.61 .27 .78],'FaceAlpha',.35,'EdgeColor','none');
        ring=linspace(0,2*pi,55);
        for bearingZ=M.drive.inputBearingZ
            plot3(ax,.012*cos(ring),.012*sin(ring), ...
                (z+bearingZ)*ones(size(ring)),'Color',[.42 .48 .56],'LineWidth',1.8);
        end
        for x=M.x.R7*M.drive.outputBearingFractions
            plot3(ax,x*ones(size(ring)),.012*cos(ring), ...
                z+.012*sin(ring),'Color',[.42 .48 .56],'LineWidth',1.8);
        end
        h.in=plot3(ax,nan,nan,nan,'-','LineWidth',3,'Color',[.87 .64 .14]);
        h.out=plot3(ax,nan,nan,nan,'-','LineWidth',3,'Color',[.61 .27 .78]);
    case 'update'
        h=varargin{1};phi=varargin{2};r=h.r;z=h.zB;
        alpha=-phi;beta=pi+phi;
        p1=[r*cos(alpha),r*sin(alpha),z+r;0,0,z+r];
        p2=[r,r*cos(beta),z+r*sin(beta);r,0,z];
        set(h.in,'XData',p1(:,1),'YData',p1(:,2),'ZData',p1(:,3));
        set(h.out,'XData',p2(:,1),'YData',p2(:,2),'ZData',p2(:,3));
    otherwise
        error('Action must be init or update.');
end
end