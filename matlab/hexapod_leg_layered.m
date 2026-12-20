function stats = hexapod_leg_layered(mode,gifFile)
% HEXAPOD_LEG_LAYERED - REALISTIC FLAT WOODEN LINKAGE + AXIAL DOWEL PINS.
%   hexapod_leg_layered           animated 3D and YZ capsule views + XZ side
%   hexapod_leg_layered('still')  still 3D and YZ capsule views
%   stats=hexapod_leg_layered('test')  numerical validations only
%
% Shared geometry and units: hexapod_leg_geometry.m
% Shared capsule extrusion:    hexapod_capsule_mesh.m
% Shared input/bevel drawing:   hexapod_drive_visual.m
% User controls in hexapod_leg_geometry.m (near the top of that file).
%
% The BLUE R2+R3 is ONE RIGID DEPTH-STEPPED LEG (J1 -> J2 -> TOE).
% The GREEN R4+R5 is ONE FLAT rigid coupler, with no J4 hinge.
% At J2 the BLUE and GREEN parts rotate about one 5 mm X-axis pin.
%
% Physical thickness: 5 mm in X. At every pivot, the two wooden faces
% have 10 mm of air, except J2 which is face-to-face by default.
% Only BLUE R2/R3 bend outboard in X, with straight
% diagonal transition and flat tabs. The YZ outlines remain capsules.
%
% Controls: D reverse, Space pause, R reset orbit camera, 
% Kinematics only: no FEA, interference or manufactured fit guarantee.
if nargin<1 || isempty(mode),mode='animate';end
mode=lower(char(mode));
assert(any(strcmp(mode,{'animate','still','test','gif'})), ...
       'Use animate, still, test or gif.');
if strcmp(mode,'gif'),assert(nargin>=2 && ~isempty(gifFile), ...
    'Provide a GIF filename using hexapod_export_gif');end
M=hexapod_leg_geometry();c=M.cfg;g=M.g;x=M.x;

% Important physical constraints, independent of animation pose.
assert(M.lengthError<1e-8,'2D rod closure error');
pitch=c.plateThickness+c.clearAirGap;
assert(abs(x.blueJ1-x.R1-pitch)<1e-10);
assert(abs(1000*(x.green-x.blueJ2)-M.j2CentreSpanMm)<1e-10);
assert(abs(x.green-x.R6-pitch)<1e-10);
assert(abs(x.green-x.R7-pitch)<1e-10);
assert(x.toe>x.green,'The toe must be furthest out in X.');

stats=struct('strokeMm',M.strokeMm,'liftMm',M.liftMm, ...
    'plateThicknessMm',1000*c.plateThickness, ...
    'clearAirMm',1000*M.cfg.clearAirGap, ...
    'blueLayerMm',1000*x.blueJ1,'greenLayerMm',1000*x.green, ...
    'blueJ2Mm',1000*x.blueJ2,'toeXmm',1000*x.toe, ...
    'r2Xmm',M.blueR2OffsetMm,'r3Xmm',M.blueR3OffsetMm, ...
    'maxXmm',M.maxXmm,'pinSpanMm',M.pinCentreSpanMm, ...
    'j2GapMm',M.j2GapMm,'j2CentreSpanMm',M.j2CentreSpanMm, ...
    'maxLinkError',M.lengthError);
fprintf('\nLAYERED FLAT WOODEN KLANN LEG\n');
fprintf('Rigid blue J1-J2-J3 (ONE piece); green J2-J4-J5 (ONE piece).\n');
fprintf('Stroke %.2f mm; vertical travel %.2f mm.\n',M.strokeMm,M.liftMm);
fprintf('Plate: %.1f mm in X, %.1f mm wide capsule in YZ.\n', ...
    1000*c.plateThickness,1000*c.linkWidth);
fprintf('Other joint air: %.1f mm; J2 BLUE/GREEN air: %.1f mm.\n', ...
    M.clearAirMm,M.j2GapMm);
fprintf('RED %.1f | BLUE J1 %.1f | BLUE J2 %.1f | GREEN %.1f | TOE %.1f mm\n', ...
    1000*x.R1,1000*x.blueJ1,1000*x.blueJ2,1000*x.green,1000*x.toe);
if strcmp(mode,'test'),return;end
% Deliberately the ONLY leg renderer that REQUIRES hexapod_drive_visual.
if exist('hexapod_drive_visual','file')~=2
    error('Missing hexapod_drive_visual.m: place all ZIP .m files together.');
end
assert(isfield(M,'drive'),'Update hexapod_leg_geometry.m to ZIP version.');

% Figure 1: 3D capsules + YZ view of same true outlines
f=figure('Name','Klann: 3D wooden links, selectable J2 face contact', ...
    'Color','w','Position',[55 70 1450 760]);
T=tiledlayout(f,1,2,'TileSpacing','compact','Padding','compact');
a3=nexttile(T,1);aYZ=nexttile(T,2);
for a=[a3,aYZ],hold(a,'on');axis(a,'equal');grid(a,'on');end
xlabel(a3,'X outward (m)');ylabel(a3,'Y forward (m)');zlabel(a3,'Z up (m)');
xlabel(aYZ,'Y forward (m)');ylabel(aYZ,'Z up (m)');
view(a3,35,22);try,camproj(a3,'perspective');catch,end

% Figure 2: forward-view XZ layer stack (thickness shown to scale)
fside=figure('Name','Depth packaging | looking along robot travel (X-Z)', ...
    'Color','w','Position',[175 110 760 560]);
aXZ=axes('Parent',fside);hold(aXZ,'on');grid(aXZ,'on');axis(aXZ,'equal');
xlabel(aXZ,'X outboard (m)');ylabel(aXZ,'Z up (m)');
title(aXZ,'BLUE stepped outboard; J2 BLUE/GREEN faces touch in face mode');

allY=[g.A(1);g.B(1);g.C(1);reshape(M.P(:,:,1),[],1)];
allZ=[g.A(2);g.B(2);g.C(2);reshape(M.P(:,:,2),[],1)];
yLimits=c.scale*([min(allY),max(allY)]-g.B(1))+[-.026 .030];
zLimits=M.zAtB+c.scale*([min(allZ),max(allZ)]-g.B(2))+[-.025 .032];
xLimits=[-.015, x.toe+.018];
zLimits3D=[zLimits(1),max(zLimits(2),M.zAtB+M.drive.inputShaftLength+.025)];
xlim(a3,xLimits);ylim(a3,yLimits);zlim(a3,zLimits3D);
xlim(aYZ,yLimits);ylim(aYZ,zLimits);
xlim(aXZ,xLimits);ylim(aXZ,zLimits);
set([a3,aYZ,aXZ],'XLimMode','manual','YLimMode','manual');
set(a3,'ZLimMode','manual');

% Stationary triangle in the chassis reference plane plus rigid fixed
% extensions to A/B/C: THESE are frame brackets, not rotating hinge pins.
fixed=[g.A;g.B;g.C];
frame=yzWorld([fixed;fixed(1,:)],M);
plot3(a3,zeros(4,1),frame(:,1),frame(:,2),'-', ...
    'LineWidth',2.5,'Color',[.42 .45 .49]);
plot(aYZ,frame(:,1),frame(:,2),':','Color',[.59 .61 .63]);
fixedBearingX=[x.A;x.Bsupport;x.Csupport];
for j=1:3
    w=yzWorld(fixed(j,:),M);
    plot3(a3,[0 fixedBearingX(j)],[w(1) w(1)],[w(2) w(2)], ...
        'LineWidth',4,'Color',[.43 .47 .54]);
    plot(aYZ,w(1),w(2),'ks','MarkerSize',6,'MarkerFaceColor',[.48 .52 .56]);
    text(aYZ,w(1)+.003,w(2)+.005,char('A'+j-1),'FontWeight','bold');
end
plot(aYZ,M.footYZ(:,1),M.footYZ(:,2),':', ...
    'Color',[.35 .38 .39],'LineWidth',1.2);
% Same simple drive geometry as the no-thickness view.
drive=hexapod_drive_visual('init',a3,M);

% Constant-sized mesh arrays generated once; update only vertices each pose
for r=1:7
    [v,faces,outline,poly]=meshAt(r,1);
    h3(r)=patch(a3,'Faces',faces,'Vertices',v, ...
        'FaceColor',M.linkColors(r,:),'FaceAlpha',.84, ...
        'EdgeColor','none','AmbientStrength',.5);
    hOutline(r)=plot3(a3,outline(:,1),outline(:,2),outline(:,3), ...
        '-','Color',M.linkColors(r,:)*.56,'LineWidth',.8);
    h2(r)=patch(aYZ,poly(:,1),poly(:,2),M.linkColors(r,:), ...
        'FaceAlpha',.72,'EdgeColor',M.linkColors(r,:)*.64,'LineWidth',.8);
    hSide(r)=patch(aXZ,nan(1,4),nan(1,4),M.linkColors(r,:), ...
        'FaceAlpha',.65,'EdgeColor',M.linkColors(r,:)*.75);
end

% Render seven pins passing through the two plate bodies at each hinge.
% Pin centre-line spans use M.pinX: 5 mm at face J2, 15 mm elsewhere. The cap
% flanges are separate, free of plate faces; they do not glue to the plates.
for j=1:7
    hPin(j)=surf(a3,nan(2,18),nan(2,18),nan(2,18), ...
        'FaceColor',[.28 .32 .37],'EdgeColor','none');
    hCap1(j)=surf(a3,nan(2,18),nan(2,18),nan(2,18), ...
        'FaceColor',[.74 .76 .80],'EdgeColor','none');
    hCap2(j)=surf(a3,nan(2,18),nan(2,18),nan(2,18), ...
        'FaceColor',[.74 .76 .80],'EdgeColor','none');
    % A genuine 5 mm-diameter circle in physical YZ coordinates, rather
    % than a screen-size MATLAB marker (which is not dimensionally true).
    hPinYZ(j)=plot(aYZ,nan,nan,'-','Color',[.1 .12 .15], ...
        'LineWidth',1.5);
    hPinSide(j)=plot(aXZ,nan,nan,'-','Color',[.20 .24 .27],'LineWidth',1.5);
end
hFoot=plot(aYZ,nan,nan,'o','MarkerFaceColor',[.12 .66 .40], ...
    'MarkerEdgeColor','k','MarkerSize',8);
lighting(a3,'gouraud');camlight(a3,'headlight');

state.phase=0;
state.dir=directionSign(c.direction);
state.paused=false;
set(f,'WindowKeyPressFcn',@keyDown);
set(fside,'WindowKeyPressFcn',@keyDown);
a3.Interactions=[rotateInteraction zoomInteraction];
render();drawnow;
if strcmp(mode,'still'),return;end
step=2*pi*c.rpm/(60*c.fps);
frameTime=1/c.fps;
if strcmp(mode,'gif'),nFrames=ceil(c.gifCycles*60/c.rpm*c.fps);
else,nFrames=ceil(c.revolutions*60/c.rpm*c.fps);end
for k=1:nFrames
    if ~isgraphics(f)||~isgraphics(fside),return;end
    while state.paused && isgraphics(f) && isgraphics(fside)
        drawnow;pause(.03);
    end
    if ~isgraphics(f)||~isgraphics(fside),return;end
    ticFrame=tic;
    state.phase=mod(state.phase+step*state.dir,2*pi);
    render();
    if strcmp(mode,'gif')
        drawnow;hexapod_export_gif('frame',f,gifFile,k,c.fps);
    else
        drawnow limitrate;pause(max(0,frameTime-toc(ticFrame)));
    end
end

    function keyDown(~,event)
        switch lower(event.Key)
            case 'space',state.paused=~state.paused;
            case 'd',state.dir=-state.dir;
            case 'r',view(a3,35,22);
        end
        if isgraphics(f),render();drawnow;end
    end

    function [v,faces,outline,poly]=meshAt(rod,index)
        q=squeeze(M.P(index,:,:));
        nodes=[g.A;g.B;g.C;q];
        w=yzWorld(nodes(M.edges(rod,:),:),M);
        [v,faces,outline,poly]=hexapod_capsule_mesh( ...
            w(1,:),w(2,:),x.routeX(rod,:),c.linkWidth, ...
            c.plateThickness,x.routeT(rod,:));
    end

    function render()
        index=1+mod(round(state.phase*M.N/(2*pi)),M.N);
        q=squeeze(M.P(index,:,:));
        for rod=1:7
            [v,~,outline,poly]=meshAt(rod,index);
            set(h3(rod),'Vertices',v);
            set(hOutline(rod),'XData',outline(:,1),'YData',outline(:,2), ...
                'ZData',outline(:,3));
            set(h2(rod),'XData',poly(:,1),'YData',poly(:,2));
            % In the XZ view, show both sharp depth transitions of each
            % stepped segment using its real 4-point centreline.
            nodes=[g.A;g.B;g.C;q];
            e=yzWorld(nodes(M.edges(rod,:),:),M);
            tLine=x.routeT(rod,:)';
            zLine=e(1,2)+tLine*(e(2,2)-e(1,2));
            thick=c.plateThickness/2;
            set(hSide(rod),'XData',[x.routeX(rod,:)+thick, ...
                fliplr(x.routeX(rod,:)-thick)], ...
                'YData',[zLine',fliplr(zLine')]);
        end
        % Nodes A B C J1 J2 J4 J5
        pinPoints=[g.A;g.B;g.C;q(1,:);q(2,:);q(4,:);q(5,:)];
        pointsW=yzWorld(pinPoints,M);
        for j=1:7
            xa=min(M.pinX(j,:));xb=max(M.pinX(j,:));
            yy=pointsW(j,1);zz=pointsW(j,2);
            half=c.plateThickness/2;
            start=xa-half-c.axialPlay-c.collarThickness;
            stop=xb+half+c.axialPlay+c.collarThickness;
            updateAxial(hPin(j),start,stop,yy,zz,c.pinDiameter/2);
            updateAxial(hCap1(j),start,start+c.collarThickness, ...
                yy,zz,c.collarDiameter/2);
            updateAxial(hCap2(j),stop-c.collarThickness,stop, ...
                yy,zz,c.collarDiameter/2);
            theta=linspace(0,2*pi,45);
            set(hPinYZ(j),'XData',yy+c.pinDiameter/2*cos(theta), ...
                'YData',zz+c.pinDiameter/2*sin(theta));
            set(hPinSide(j),'XData',[start stop],'YData',[zz zz]);
        end
        set(hFoot,'XData',M.footYZ(index,1),'YData',M.footYZ(index,2));
        hexapod_drive_visual('update',drive,state.phase);
        if state.dir==1,rotationName='anticlockwise';
        else,rotationName='clockwise';end
        title(a3,sprintf('CAPSULE WOOD LINKS | %s | D reverse / Space pause',rotationName));
        title(aYZ,'YZ: same foot trajectory; BLUE R2/R3 rigid, stepped in X');
    end
end

function w=yzWorld(planePoints,M)
w=[M.cfg.scale*(planePoints(:,1)-M.g.B(1)), ...
   M.zAtB+M.cfg.scale*(planePoints(:,2)-M.g.B(2))];
end

function s=directionSign(dir)
if strcmpi(dir,'anticlockwise'),s=1;
elseif strcmpi(dir,'clockwise'),s=-1;
else,error('Direction must be clockwise or anticlockwise');end
end

function updateAxial(h,x1,x2,y,z,r)
a=linspace(0,2*pi,18);
xx=[x1*ones(1,numel(a));x2*ones(1,numel(a))];
yy=[y+r*cos(a);y+r*cos(a)];
zz=[z+r*sin(a);z+r*sin(a)];
set(h,'XData',xx,'YData',yy,'ZData',zz);
end