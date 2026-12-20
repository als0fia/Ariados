function stats=hexapod_leg_rods(mode,gifFile)
% HEXAPOD_LEG_RODS - thin-line view of the SAME linkage as capsule view.
% No dependency on hexapod_drive_visual.m or hexapod_capsule_mesh.m.
% All kinematics, X layers, RPM, gearbox parameters, and colours from
% hexapod_leg_geometry.m. R2/R3 and R4/R5 are each rigid single members.
% D reverse, Space pause, R reset 3D camera.
% hexapod_leg_rods('still') gives a still pose; ('test') numeric stats.
if nargin<1||isempty(mode),mode='animate';end
mode=lower(char(mode));
assert(any(strcmp(mode,{'animate','still','test','gif'})), ...
    'Mode must be animate, still, test or gif.');
if strcmp(mode,'gif'),assert(nargin>=2 && ~isempty(gifFile), ...
    'Provide GIF filename using hexapod_export_gif');end
M=hexapod_leg_geometry();c=M.cfg;g=M.g;x=M.x;
% Single-leg velocity charts live in hexapod_leg_motion.m.
near=M.footYZ(:,2)<=min(M.footYZ(:,2))+c.contactTolerance;
stats=struct('strokeMm',M.strokeMm,'liftMm',M.liftMm, ...
    'maxLinkError',M.lengthError,'footPathYZ',M.footYZ, ...
    'stanceFraction',mean(near),'blueLayerMm',1000*x.blueJ1, ...
    'greenLayerMm',1000*x.green,'pinSpanMm',M.pinCentreSpanMm, ...
    'clearAirMm',M.clearAirMm, ...
    'r2Xmm',M.blueR2OffsetMm,'r3Xmm',M.blueR3OffsetMm, ...
    'blueJ2Mm',1000*x.blueJ2,'toeXmm',1000*x.toe);
fprintf('\nHEXAPOD LEG | THIN RODS (SAME GEOMETRY AS CAPSULE VIEW)\n');
fprintf('Stroke %.3f mm | Lift %.3f mm | error %.2g\n', ...
    M.strokeMm,M.liftMm,M.lengthError);
fprintf('R1 %.1f | BLUE J1 %.1f | BLUE J2 %.1f | GREEN %.1f | TOE %.1f mm\n', ...
    1000*x.R1,1000*x.blueJ1,1000*x.blueJ2,1000*x.green,1000*x.toe);
fprintf('Regular joints: %.1f mm centre / %.1f mm air; J2 air: %.1f mm.\n', ...
    M.pinCentreSpanMm,M.clearAirMm,M.j2GapMm);
if strcmp(mode,'test'),return;end

f=figure('Name','Hexapod leg | thin rods and simple bevel drive', ...
    'Color','w','Position',[55 60 1460 810]);
t=tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
a3=nexttile(t,1,[2 1]);aXZ=nexttile(t,2);aYZ=nexttile(t,4);
for a=[a3,aXZ,aYZ],hold(a,'on');grid(a,'on');axis(a,'equal');end
xlabel(a3,'X outboard (m)');ylabel(a3,'Y forward (m)');zlabel(a3,'Z up (m)');
xlabel(aXZ,'X outboard (m)');ylabel(aXZ,'Z up (m)');
xlabel(aYZ,'Y forward (m)');ylabel(aYZ,'Z up (m)');
view(a3,38,23);try,camproj(a3,'perspective');catch,end
allY=[g.A(1);g.B(1);g.C(1);reshape(M.P(:,:,1),[],1)];
allZ=[g.A(2);g.B(2);g.C(2);reshape(M.P(:,:,2),[],1)];
yLimit=c.scale*([min(allY),max(allY)]-g.B(1))+[-.035 .030];
zLimit=M.zAtB+c.scale*([min(allZ),max(allZ)]-g.B(2))+[-.030 .030];
xLimit=[-.025 x.toe+.025];
zLimit3D=[zLimit(1),max(zLimit(2),M.zAtB+M.drive.inputShaftLength+.025)];
xlim(a3,xLimit);ylim(a3,yLimit);zlim(a3,zLimit3D);
xlim(aXZ,xLimit);ylim(aXZ,zLimit);
xlim(aYZ,yLimit);ylim(aYZ,zLimit);
set([a3,aXZ,aYZ],'XLimMode','manual','YLimMode','manual');
set(a3,'ZLimMode','manual');

% Grounded chassis and narrow support stubs.
fixed=[g.A;g.B;g.C];fixedYZ=worldYZ([fixed;fixed(1,:)],M);
plot3(a3,zeros(4,1),fixedYZ(:,1),fixedYZ(:,2),'-', ...
    'Color',[.43 .50 .58],'LineWidth',3.2);
plot(aYZ,fixedYZ(:,1),fixedYZ(:,2),':', ...
    'Color',[.43 .50 .58],'LineWidth',1.8);
fixedX=[x.A;x.Bsupport;x.Csupport];
for j=1:3
    pos=worldYZ(fixed(j,:),M);
    plot3(a3,[0 fixedX(j)],[pos(1) pos(1)],[pos(2) pos(2)], ...
        'Color',[.43 .50 .58],'LineWidth',3.2);
    plot(aYZ,pos(1),pos(2),'ks','MarkerFaceColor',[.31 .34 .39]);
end
foot3D=[x.foot*ones(M.N,1),M.footYZ];
plot3(a3,foot3D(:,1),foot3D(:,2),foot3D(:,3),':', ...
    'Color',[.60 .63 .65]);
plot(aYZ,M.footYZ(:,1),M.footYZ(:,2),':', ...
    'Color',[.13 .61 .39]);

% Schematic bevel pair, shafts, and bearings: same values as thick view,
% but drawn right here, so hexapod_drive_visual is NOT required.
r=M.drive.pitchRadius;z=M.zAtB;
plot3(a3,[0 0],[0 0],[z z+M.drive.inputShaftLength], ...
    'Color',[.93 .43 .13],'LineWidth',4.7);
plot3(a3,[0 x.R7],[0 0],[z z], ...
    'Color',[.61 .27 .78],'LineWidth',3.8);
[gr,ga]=ndgrid(linspace(.002,r,10),linspace(0,2*pi,40));
surf(a3,gr.*cos(ga),gr.*sin(ga),z+gr, ...
    'FaceColor',[.86 .64 .14],'FaceAlpha',.35,'EdgeColor','none');
surf(a3,gr,gr.*cos(ga),z+gr.*sin(ga), ...
    'FaceColor',[.61 .27 .78],'FaceAlpha',.35,'EdgeColor','none');
ring=linspace(0,2*pi,55);
for bearingZ=M.drive.inputBearingZ
    plot3(a3,.012*cos(ring),.012*sin(ring), ...
        (z+bearingZ)*ones(size(ring)), ...
        'Color',[.42 .48 .56],'LineWidth',1.8);
end
for xp=x.R7*M.drive.outputBearingFractions
    plot3(a3,xp*ones(size(ring)),.012*cos(ring),z+.012*sin(ring), ...
        'Color',[.42 .48 .56],'LineWidth',1.8);
end
hGearIn=plot3(a3,nan,nan,nan,'-','Color',[.87 .64 .14],'LineWidth',3);
hGearOut=plot3(a3,nan,nan,nan,'-','Color',[.61 .27 .78],'LineWidth',3);

for k=1:7
    h3(k)=plot3(a3,nan,nan,nan,'-', ...
        'Color',M.linkColors(k,:),'LineWidth',3.2);
    h2(k)=plot(aYZ,nan,nan,'-', ...
        'Color',M.linkColors(k,:),'LineWidth',2.7);
    hSide(k)=plot(aXZ,nan,nan,'-', ...
        'Color',M.linkColors(k,:),'LineWidth',2.8);
    hTag(k)=text(aYZ,0,0,M.rodNames{k},'FontSize',8, ...
        'FontWeight','bold','Color',M.linkColors(k,:));
end
hPin=plot3(a3,nan,nan,nan,'-','Color',[.18 .22 .26],'LineWidth',2);
hFoot=plot3(a3,nan,nan,nan,'o','MarkerFaceColor',[.12 .68 .40], ...
    'MarkerEdgeColor','k','MarkerSize',8);
% Foot-motion plots are intentionally separate: hexapod_leg_motion.
state.phase=0;state.dir=directionSign(c.direction);state.paused=false;
a3.Interactions=[rotateInteraction zoomInteraction];
set(f,'WindowKeyPressFcn',@onKey);
updatePose();drawnow;
if strcmp(mode,'still'),return;end
frameTime=1/c.fps;step=2*pi*c.rpm/(60*c.fps);
if strcmp(mode,'gif'),nFrames=ceil(c.gifCycles*60/c.rpm*c.fps);
else,nFrames=ceil(c.revolutions*60/c.rpm*c.fps);end
for frame=1:nFrames
    if ~isgraphics(f),return;end
    while state.paused&&isgraphics(f),drawnow;pause(.025);end
    if ~isgraphics(f),return;end
    ticFrame=tic;
    state.phase=mod(state.phase+state.dir*step,2*pi);
    updatePose();
    if strcmp(mode,'gif')
        drawnow;hexapod_export_gif('frame',f,gifFile,frame,c.fps);
    else
        drawnow limitrate;pause(max(0,frameTime-toc(ticFrame)));
    end
end

    function onKey(~,event)
        switch lower(event.Key)
            case 'space',state.paused=~state.paused;
            case 'd',state.dir=-state.dir;
            case 'r',view(a3,38,23);
        end
        if isgraphics(f),updatePose();drawnow;end
    end

    function updatePose()
        idx=1+mod(round(state.phase*M.N/(2*pi)),M.N);
        q=squeeze(M.P(idx,:,:));nodes=[g.A;g.B;g.C;q];
        for rod=1:7
            segment=worldYZ(nodes(M.edges(rod,:),:),M);
            tPath=x.routeT(rod,:)';
            yz=segment(1,:)+tPath*(segment(2,:)-segment(1,:));
            xyz=[x.routeX(rod,:)',yz];
            set(h3(rod),'XData',xyz(:,1),'YData',xyz(:,2), ...
                'ZData',xyz(:,3));
            set(h2(rod),'XData',yz(:,1),'YData',yz(:,2));
            set(hSide(rod),'XData',xyz(:,1),'YData',xyz(:,3));
            pos=mean(yz,1);
            set(hTag(rod),'Position',[pos(1),pos(2)+.004,0]);
        end
        joints=[g.A;g.B;g.C;q(1,:);q(2,:);q(4,:);q(5,:)];
        yz=worldYZ(joints,M);allPins=nan(7*3,3);
        for j=1:7
            ix=(j-1)*3+1;
            allPins(ix:ix+1,:)=[M.pinX(j,:)',repmat(yz(j,:),2,1)];
        end
        set(hPin,'XData',allPins(:,1),'YData',allPins(:,2), ...
            'ZData',allPins(:,3));
        set(hFoot,'XData',x.foot,'YData',M.footYZ(idx,1), ...
            'ZData',M.footYZ(idx,2));
        alpha=-state.phase;beta=pi+state.phase;
        in=[r*cos(alpha),r*sin(alpha),z+r;0,0,z+r];
        out=[r,r*cos(beta),z+r*sin(beta);r,0,z];
        set(hGearIn,'XData',in(:,1),'YData',in(:,2),'ZData',in(:,3));
        set(hGearOut,'XData',out(:,1),'YData',out(:,2),'ZData',out(:,3));
        dir='ANTICLOCKWISE';if state.dir<0,dir='CLOCKWISE';end
        title(a3,sprintf('THIN RODS | %s | D reverse, Space pause',dir));
        title(aXZ,'X-Z: red inner, blue stepped outward, green outer, toe furthest');
        title(aYZ,'Y-Z: rigid blue R2/R3 and green R4/R5');
    end

end
function yz=worldYZ(points,M)
yz=[M.cfg.scale*(points(:,1)-M.g.B(1)), ...
    M.zAtB+M.cfg.scale*(points(:,2)-M.g.B(2))];
end
function signValue=directionSign(d)
if strcmpi(d,'anticlockwise'),signValue=1;
elseif strcmpi(d,'clockwise'),signValue=-1;
else,error('Invalid direction');end
end