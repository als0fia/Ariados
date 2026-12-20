function stats = hexapod_drivetrain(mode,gifFile)
% HEXAPOD_DRIVETRAIN - one-input six-leg Klann drivetrain + spinneret PTO.
% Save as hexapod_drivetrain.m; run hexapod_drivetrain, ('still'), or ('test').
% TOP HAND CRANK about Z -> 90-degree bevel gear -> MIDDLE X shaft.
% Adjustable bevel tooth counts define the actual transmission ratio.
% Three transverse X-axis shafts are locked together by 1:1 timing belts.
% Both cranks on each shaft are phase-indexed 180 degrees apart.
% Rear shaft -> 1:1 PTO belt -> disengageable one-way feeder.
% The three-shaft belts are 1:1; the hand-input bevel pair sets the
% crank-to-walking-shaft ratio using actual integer tooth counts.
% Figure 2 compares ideal tripod scheduling with actual near-ground feet.
% 'Near-ground' means within a height tolerance; NOT verified load contact.
% A passive storage reel supplies cord: it is NOT the payout drive.
% All dimensions metres. Kinematic model, not toothed CAD or a load solver.
% D reverses crank; Space pauses; C toggles feeder clutch; R resets view.
% MATLAB R2019b+, basic MATLAB functions only.

if nargin < 1, mode='animate'; end
mode=lower(char(mode));
assert(any(strcmp(mode,{'animate','still','test','gif'})), ...
    'Use animate, still, test, or gif.');
if strcmp(mode,'gif'),assert(nargin>=2 && ~isempty(gifFile), ...
    'Provide GIF filename using hexapod_export_gif');end
% One authority for kinematic links, dimensions, X spacing and speed.
M=hexapod_leg_geometry(); sc=M.cfg;g=M.g;P=M.P;
%% CONFIGURATION
cfg.N=M.N;cfg.rpm=sc.rpm;cfg.fps=sc.fps;cfg.cycles=sc.revolutions;
% rpm above is HAND CRANK RPM, before bevel transmission.
cfg.bevelInputTeeth=sc.bevelInputTeeth;        % Z-axis hand crank bevel pinion
cfg.bevelOutputTeeth=sc.bevelOutputTeeth;       % X-axis middle shaft bevel gear
% Output crankshaft turns inputTeeth / outputTeeth revolutions per hand turn.
cfg.handCrankRadius=sc.handCrankRadius;      % rotating horizontal arm at top [m]
cfg.handGripHeight=sc.handGripHeight;      % vertical hand grip [m]
cfg.contactTol=sc.contactTolerance;          % foot within 3 mm of minimum Z (screen only)
cfg.showContactChart=sc.showContactChart;
cfg.direction=sc.direction;  % 'clockwise' or 'anticlockwise'
cfg.feederEngaged=sc.feederEngaged;        % clutch setting; press C when paused
cfg.feedRatio=sc.feedRatio;             % rear shaft / lower feed roller 1:1
cfg.feedRollerRadius=sc.feedRollerRadius;     % 12 mm, positive feed
cfg.ropeDiameter=sc.ropeDiameter;
cfg.stationSpacing=sc.stationSpacing;       % separation of leg stations along Y
cfg.scale=sc.scale; cfg.floorZ=sc.floorHeight; cfg.footOutX=M.x.foot;
assert(mod(cfg.N,2)==0 && cfg.N>=120 && cfg.rpm>0 && cfg.fps>0);
assert(cfg.bevelInputTeeth>=8 && cfg.bevelOutputTeeth>=8 && ...
    cfg.bevelInputTeeth==round(cfg.bevelInputTeeth) && ...
    cfg.bevelOutputTeeth==round(cfg.bevelOutputTeeth));
gearRatio=cfg.bevelInputTeeth/cfg.bevelOutputTeeth;
legRPM=cfg.rpm*gearRatio;
assert(cfg.handCrankRadius>0 && cfg.contactTol>0);

% Physical layers: identical to the single-leg 5 mm plate / 10 mm air model.
layer.frame=M.x.chassis;layer.rocker=M.x.R6;layer.r1=M.x.R1;
layer.crank=M.x.R7;layer.shoulder=M.x.blueJ1;layer.coupler=M.x.green;
layer.knee=M.x.blueJ2;layer.toe=M.x.foot;
maxError=M.lengthError;L=M.lengths;zB=M.zAtB;
assert(abs(layer.coupler-layer.knee-M.j2CentreSpanMm/1000)<1e-12);
% A hand-crank arm above the tallest moving link across all six modules.
maxLinkZ=zB+cfg.scale*(max(P(:,:,2),[],'all')-g.B(2));
crankPlaneZ=maxLinkZ+.075;
crankGripZ=crankPlaneZ+cfg.handGripHeight;

% Leg order: left front/mid/rear, right front/mid/rear.
% Equal speeds on ALL 3 shafts; crank indexing sets the tripod groups.
station=[1 2 3 1 2 3]; side=[-1 -1 -1 1 1 1];
phaseIndex=[0 1 0 1 0 1];      % 0 / 180 degrees
Ystation=[cfg.stationSpacing,0,-cfg.stationSpacing];
phaseOffset=phaseIndex*(cfg.N/2);
% The contact chart uses exactly these six phase offsets, not a fabricated
% 50% support interval. The ideal chart is shown separately for reference.
footHeights=zB+cfg.scale*(P(:,3,2)-g.B(2));
nearGround=footHeights<=min(footHeights)+cfg.contactTol;
contactBase=false(6,cfg.N);
idealBase=false(6,cfg.N);
% Align the ideal 50% stance at the actual stance entry; this makes the
% two charts directly comparable, not artificially offset by motor zero.
firstStance=find(nearGround & ~circshift(nearGround,1),1,'first');
assert(~isempty(firstStance),'No near-ground interval detected.');
for leg=1:6
    sequence=1+mod((0:cfg.N-1)+phaseOffset(leg),cfg.N);
    contactBase(leg,:)=reshape(nearGround(sequence),1,[]);
    idealBase(leg,:)=mod((0:cfg.N-1)+phaseOffset(leg) ...
        -(firstStance-1),cfg.N)<cfg.N/2;
end
supportCounts=sum(contactBase,1);
fprintf('BEVEL %d:%d | hand %.1f RPM => legs %.1f RPM\n', ...
    cfg.bevelInputTeeth,cfg.bevelOutputTeeth,cfg.rpm,legRPM);
fprintf('Near-ground test (%.1f mm above lowest point): ',1000*cfg.contactTol);
fprintf('%d legs for %.1f%% of the cycle, zero for %.1f%%.\n', ...
    max(supportCounts),100*mean(supportCounts==3), ...
    100*mean(supportCounts==0));

% Numerical test mode never creates UI figures.
stats=struct();
stats.gearRatio=gearRatio;
stats.handRPM=cfg.rpm;
stats.legRPM=legRPM;
stats.contactFraction=mean(supportCounts==3);
stats.noContactFraction=mean(supportCounts==0);
stats.supportCounts=supportCounts;
stats.nearGround=contactBase;
stats.idealContact=idealBase;
stats.maxLinkError=maxError;
stats.forwardStrokeMm=1000*cfg.scale*(max(P(:,3,1))-min(P(:,3,1)));
if strcmp(mode,'test'),return;end

% Nodes: A,B,C,J1,J2,J3,J4,J5. R2/R3 form ONE rigid body.
edges=M.edges;
startX=M.x.rodEndX(:,1)';endX=M.x.rodEndX(:,2)';
rodColor=M.linkColors;

% PTO spinneret installation behind the rear leg shaft.
rearY=Ystation(3);
feedY=rearY-.166;
feedZ=zB+.012;
rollerR=cfg.feedRollerRadius;
ropeZ=feedZ+rollerR+cfg.ropeDiameter/2;
topZ=feedZ+2*rollerR+cfg.ropeDiameter;
spoolY=rearY-.065;
spoolZ=ropeZ+.035;
outletY=feedY-.13;
ptoX=-.080; beltRadius=.018;

%% FIGURE: SIX LEGS AND TRANSMISSION
fig=figure('Name','Six-legged drivetrain + spinneret PTO', ...
    'Color','w','Position',[45 60 1500 810]);
tiles=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
ax=nexttile(tiles,1,[2 1]);
axTop=nexttile(tiles,2);
axRear=nexttile(tiles,4);
for a=[ax axTop axRear]
    hold(a,'on');grid(a,'on');axis(a,'equal');
end
xlabel(ax,'X sideways'); ylabel(ax,'Y forward');zlabel(ax,'Z up');
view(ax,35,26);try,camproj(ax,'perspective');catch,end
xlabel(axTop,'X sideways');ylabel(axTop,'Y forward');view(axTop,0,90);
xlabel(axRear,'Y forward');ylabel(axRear,'Z up');view(axRear,90,0);
title(axTop,'TOP: hand crank + 90-degree bevel + three timed shafts');
title(axRear,'REAR: feeder drive, spool, pinch wheels');
xlim(ax,[-.30 .30]); ylim(ax,[-.60 .37]); zlim(ax,[0 max(.34,crankGripZ+.050)]);
xlim(axTop,[-.30 .30]);ylim(axTop,[-.60 .37]);
xlim(axRear,[-.14 .08]);ylim(axRear,[-.60 -.20]);zlim(axRear,[0 max(.28,ropeZ+.080)]);

% Transparent body as reference only.
chassis=[-.094 -.345 0; .094 -.345 0; .094 .345 0; -.094 .345 0];
patch(ax,'XData',chassis(:,1),'YData',chassis(:,2), ...
    'ZData',.045*ones(4,1),'FaceColor',[.6 .68 .75], ...
    'FaceAlpha',.10,'EdgeColor',[.45 .51 .60]);
patch(axTop,'XData',chassis(:,1),'YData',chassis(:,2), ...
    'ZData',.045*ones(4,1),'FaceColor',[.6 .68 .75], ...
    'FaceAlpha',.10,'EdgeColor',[.45 .51 .60]);

% Drive shafts are stationary in space, but rotate in place.
for n=1:3
    ys=Ystation(n);
    for target=[ax axTop]
        plot3(target,[-.159 .159],[ys ys],[zB zB],'-', ...
            'Color',[.90 .46 .17],'LineWidth',4);
        for sx=[-.080,.080]
            drawRing(target,[sx ys zB],.010,'x',[.4 .48 .56]);
        end
    end
end

% Hand crank: accessible horizontal rotating arm at TOP of chassis.
% Vertical Z input shaft meshes through a 90-degree bevel pair with the
% middle X-axis shaft. Gear ratio is set by the tooth counts above.
handShaftColor=[.91 .44 .12];
plot3(ax,[0 0],[0 0],[zB crankPlaneZ],'-', ...
    'Color',handShaftColor,'LineWidth',4.3);
plot3(axTop,[0 0],[0 0],[zB crankPlaneZ],'-', ...
    'Color',handShaftColor,'LineWidth',3.2);
% Two upright input shaft bearing collars.
for zRing=[zB+.045,crankPlaneZ-.020]
    angCircle=linspace(0,2*pi,60);
    plot3(ax,.013*cos(angCircle),.013*sin(angCircle), ...
        zRing*ones(size(angCircle)),'-', ...
        'Color',[.42 .48 .55],'LineWidth',2.1);
end
% Pitch cones share an intersecting-axis apex at the shaft crossing.
% The pitch cone half-angles respond to selected tooth counts.
coneLength=.032;
inputHalfAngle=atan(cfg.bevelInputTeeth/cfg.bevelOutputTeeth);
outputHalfAngle=pi/2-inputHalfAngle;
[coneSlant,coneAz]=ndgrid(linspace(.001,coneLength,13), ...
    linspace(0,2*pi,45));
inRad=coneSlant*sin(inputHalfAngle);
inAx=coneSlant*cos(inputHalfAngle);
outRad=coneSlant*sin(outputHalfAngle);
outAx=coneSlant*cos(outputHalfAngle);
surf(ax,inRad.*cos(coneAz),inRad.*sin(coneAz),zB+inAx, ...
    'FaceColor',[.90 .67 .17],'FaceAlpha',.43,'EdgeColor','none');
surf(ax,outAx,outRad.*cos(coneAz),zB+outRad.*sin(coneAz), ...
    'FaceColor',[.63 .28 .77],'FaceAlpha',.43,'EdgeColor','none');
handArm=plot3(ax,nan,nan,nan,'-', ...
    'Color',handShaftColor,'LineWidth',5);
handGrip=plot3(ax,nan,nan,nan,'-', ...
    'Color',[.22 .26 .30],'LineWidth',7);
handTop=plot3(axTop,nan,nan,nan,'-', ...
    'Color',handShaftColor,'LineWidth',4);
bevelInputMark=plot3(ax,nan,nan,nan,'-', ...
    'Color',[.68 .49 .07],'LineWidth',2.8);
bevelOutputMark=plot3(ax,nan,nan,nan,'-', ...
    'Color',[.49 .21 .67],'LineWidth',2.8);
text(ax,.020,.016,crankPlaneZ+.020,'TOP HAND CRANK', ...
    'FontSize',9,'Color',[.65 .32 .11]);
for target=[ax axTop]
    % Open, equal-size timing belts between parallel X-axis shafts.
    % Tangents appear as straight lines; pulley circles show wrap.
    for pair=[1 2;2 3]'
        i=pair(1);j=pair(2);
        for zz=[zB-beltRadius zB+beltRadius]
            plot3(target,[.055 .055],[Ystation(i) Ystation(j)], ...
                [zz zz],'-','Color',[.23 .44 .76],'LineWidth',2);
        end
    end
    for n=1:3
        drawRing(target,[.055 Ystation(n) zB],beltRadius, ...
            'x',[.23 .44 .76]);
    end
end

% Leg-reference triangles omitted for clarity; chassis and complete
% transmission (shafts, bevel, belts, hand crank, feeder) remain unchanged.

% One rear-shaft 1:1 belt to freely rotating input pulley of feeder.
for target=[ax axRear]
    drawRing(target,[ptoX rearY zB],beltRadius,'x',[.22 .46 .73]);
    drawRing(target,[ptoX feedY feedZ],beltRadius,'x',[.22 .46 .73]);
    % Schematic two belt runs (shaft centres lie at different heights).
    plot3(target,[ptoX ptoX],[rearY feedY], ...
        [zB+beltRadius feedZ+beltRadius],'-', ...
        'Color',[.22 .46 .73],'LineWidth',2);
    plot3(target,[ptoX ptoX],[rearY feedY], ...
        [zB-beltRadius feedZ-beltRadius],'-', ...
        'Color',[.22 .46 .73],'LineWidth',2);
end

% Lower and upper feed wheels share the rope nip; axes both along X.
for target=[ax axRear]
    drawRing(target,[.004 feedY feedZ],rollerR,'x',[.24 .63 .69]);
    drawRing(target,[.004 feedY topZ],rollerR,'x',[.24 .63 .69]);
    % External equal spur gears share the same centres; actual teeth omitted.
    pitchG=(topZ-feedZ)/2;
    drawRing(target,[+.037 feedY feedZ],pitchG,'x',[.68 .48 .17]);
    drawRing(target,[+.037 feedY topZ],pitchG,'x',[.68 .48 .17]);
    plot3(target,[.004 .004],[feedY feedY],[feedZ topZ],':', ...
        'Color',[.45 .50 .55]);
    % The passive storage reel is a separate freely rotating shaft.
    drawRing(target,[0 spoolY spoolZ],.026,'x',[.54 .59 .65]);
    % Rope enters between wheels and then passes through outlet guide.
    plot3(target,[0 0],[spoolY-.026 feedY], ...
        [spoolZ ropeZ],'-','LineWidth',2,'Color',[.73 .50 .27]);
    plot3(target,[0 0],[feedY outletY],[ropeZ ropeZ], ...
        '-','LineWidth',2,'Color',[.73 .50 .27]);
    plot3(target,[0 0],[outletY-.008 outletY+.008], ...
        [ropeZ ropeZ],'-','LineWidth',5,'Color',[.37 .40 .45]);
end

% A visual dog clutch collar on X-axis (position indicates engagement).
clutch=plot3(ax,nan,nan,nan,'-', ...
    'LineWidth',7,'Color',[.76 .63 .22]);
clutchRear=plot3(axRear,nan,nan,nan,'-', ...
    'LineWidth',7,'Color',[.76 .63 .22]);

% Only the rigid BLUE J1-J2-J3 position is shown at each leg station.
% The complete drivetrain (3 shafts, bevel, belts, PTO, feeder) is retained.
rodH=gobjects(6,2);toeH=gobjects(6,1);
for leg=1:6
    for r=2:3
        rodH(leg,r-1)=plot3(ax,nan,nan,nan,'-', ...
            'Color',rodColor(r,:),'LineWidth',3.2);
    end
    toeH(leg)=plot3(ax,nan,nan,nan,'o', ...
        'MarkerFaceColor',[.16 .65 .41], ...
        'MarkerEdgeColor','k','MarkerSize',5);
end
% Rotating transmission markers, including counter-rotating feed wheels.
shaftMarks=gobjects(3,1);
for n=1:3
    shaftMarks(n)=plot3(ax,nan,nan,nan,'-', ...
        'Color',[.85 .55 .15],'LineWidth',3);
end
lowerMark=plot3(axRear,nan,nan,nan,'-', ...
    'Color',[.05 .51 .57],'LineWidth',3);
upperMark=plot3(axRear,nan,nan,nan,'-', ...
    'Color',[.05 .51 .57],'LineWidth',3);
spoolMark=plot3(axRear,nan,nan,nan,'-', ...
    'Color',[.43 .48 .54],'LineWidth',3);
text(axRear,0,feedY,ropeZ+.050, ...
    'Belt / dog clutch / geared pinch rollers', ...
    'FontSize',9,'Color',[.22 .26 .31]);

%% FIGURE 2: SIX-LEG CONTACT TIMELINE (ACTUAL VS IDEAL)
figContact=[];
if cfg.showContactChart
    figContact=figure('Name','Six-leg contact timing | near-ground vs ideal', ...
        'Color','w','Position',[105 85 1180 785]);
    ct=tiledlayout(figContact,3,1, ...
        'TileSpacing','compact','Padding','compact');
    axContact=nexttile(ct,1);
    axIdeal=nexttile(ct,2);
    axCount=nexttile(ct,3);
    cycleDeg=(0:cfg.N-1)*360/cfg.N;
    legNames={'LF','LM','LR','RF','RM','RR'};
    actualImage=imagesc(axContact,cycleDeg,1:6,double(contactBase));
    idealImage=imagesc(axIdeal,cycleDeg,1:6,double(idealBase));
    for chartAx=[axContact,axIdeal]
        colormap(chartAx,[.93 .94 .95; .18 .64 .43]);
        caxis(chartAx,[0 1]);
        set(chartAx,'YTick',1:6,'YTickLabel',legNames, ...
            'YDir','reverse','XLim',[0 360],'YLim',[.5 6.5]);
        ylabel(chartAx,'Leg');
        xlabel(chartAx,'Output crank cycle (degrees)');
        grid(chartAx,'on');
    end
    title(axContact,sprintf('ACTUAL geometry: Z within %.1f mm of minimum (NOT load contact)', ...
        1000*cfg.contactTol));
    title(axIdeal,'IDEAL 50/50 alternating tripod schedule (design target)');
    hold(axContact,'on');hold(axIdeal,'on');
    contactCursor=plot(axContact,[0 0],[.5 6.5],'-', ...
        'Color',[.77 .19 .19],'LineWidth',1.8);
    idealCursor=plot(axIdeal,[0 0],[.5 6.5],'-', ...
        'Color',[.77 .19 .19],'LineWidth',1.8);
    hold(axCount,'on');grid(axCount,'on');
    countLine=stairs(axCount,cycleDeg,sum(contactBase,1), ...
        'Color',[.24 .45 .78],'LineWidth',1.8);
    idealLine=plot(axCount,[0 360],[3 3],'--', ...
        'Color',[.17 .60 .36],'LineWidth',1.5);
    countCursor=plot(axCount,[0 0],[0 6],'-', ...
        'Color',[.77 .19 .19],'LineWidth',1.6);
    set(axCount,'XLim',[0 360],'YLim',[-.3 6.3],'YTick',0:6);
    xlabel(axCount,'Output crank cycle (degrees)');
    ylabel(axCount,'Feet near ground');
    legend(axCount,[countLine,idealLine], ...
        {'Actual height-proximity count','Ideal constant-three'}, ...
        'Location','northeast');
    title(axCount,'Red cursor follows the 3D drivetrain animation');
end

%% CONTROLS / ONE CONTINUOUS INPUT ANGLE
state.phi=0;
state.handAngle=0;   % unwrapped hand-shaft angle (important for non-1:1 ratios)
state.sign=parseDirection(cfg.direction);
state.paused=false;
state.engaged=cfg.feederEngaged;
state.feedAngle=0;
state.spoolAngle=0;
state.paidLength=0;
state.clutchMessage='';
ax.Interactions=[rotateInteraction zoomInteraction];
set(fig,'WindowKeyPressFcn',@onKey);
render();refreshContactGraph();drawnow;
if strcmp(mode,'still'),return;end
frameTime=1/cfg.fps;
handStep=2*pi*cfg.rpm/(60*cfg.fps);
if strcmp(mode,'gif'),nFrames=ceil(sc.gifCycles*60/legRPM*cfg.fps);
else,nFrames=ceil(cfg.cycles*60/legRPM*cfg.fps);end
for k=1:nFrames
    if ~isgraphics(fig),return;end
    if cfg.showContactChart && ~isgraphics(figContact),return;end
    while state.paused && isgraphics(fig)
        drawnow;pause(.025);
    end
    if ~isgraphics(fig),return;end
    start=tic;
    % Bevel gears reverse angular direction and apply the tooth ratio.
    % Track handAngle independently so non-1:1 gearing stays continuous.
    dHand=-state.sign*handStep;
    dphi=-gearRatio*dHand;
    state.handAngle=state.handAngle+dHand;
    state.phi=mod(state.phi+dphi,2*pi);
    % Ideal positive mechanical payout. One-way drive blocks reverse.
    if state.engaged && dphi>0
        dLower=dphi*cfg.feedRatio;
        state.feedAngle=state.feedAngle+dLower;
        state.paidLength=state.paidLength+rollerR*dLower;
        state.spoolAngle=state.spoolAngle+rollerR*dLower/.026;
    end
    render();updateContactCursor();
    if strcmp(mode,'gif')
        drawnow;hexapod_export_gif('frame',fig,gifFile,k,cfg.fps);
    else
        drawnow limitrate;pause(max(0,frameTime-toc(start)));
    end
end

    function onKey(~,ev)
        switch lower(ev.Key)
            case 'space'
                state.paused=~state.paused;
            case 'd'
                state.sign=-state.sign;
            case 'c'
                % The simple dog clutch is only shifted at zero speed.
                if state.paused
                    state.engaged=~state.engaged;
                    state.clutchMessage='';
                else
                    state.clutchMessage='Pause before shifting clutch';
                end
            case 'r'
                view(ax,35,26);
        end
        if isgraphics(fig)
            render();
            updateContactCursor();drawnow;
        end
    end

    function refreshContactGraph()
        if ~cfg.showContactChart || ~isgraphics(figContact),return;end
        % A phase-indexed chart stays fixed. Reversing the crank makes
        % the moving cursor travel backwards through the SAME foot states.
        set(actualImage,'CData',double(contactBase));
        set(idealImage,'CData',double(idealBase));
        count=sum(contactBase,1);
        set(countLine,'YData',count);
        title(axCount,sprintf( ...
            'Exactly 3 near ground: %.1f%% | No feet near ground: %.1f%% (height test)', ...
            100*mean(count==3),100*mean(count==0)));
        updateContactCursor();
    end

    function updateContactCursor()
        if ~cfg.showContactChart || ~isgraphics(figContact),return;end
        cursorDeg=mod(state.phi,2*pi)*180/pi;
        set(contactCursor,'XData',[cursorDeg cursorDeg]);
        set(idealCursor,'XData',[cursorDeg cursorDeg]);
        set(countCursor,'XData',[cursorDeg cursorDeg]);
    end

    function render()
        % Three shafts are truly synchronous (one phi for all shafts).
        for n=1:3
            q=[.055,Ystation(n),zB];
            set3(shaftMarks(n),[q;q+[0,.012*cos(state.phi), ...
                .012*sin(state.phi)]]);
        end
        % Right-angle bevel gears: input rotates in opposite angular sense
        % to the middle shaft and with reciprocal tooth-count ratio.
        handAngle=state.handAngle;
        handTip=[cfg.handCrankRadius*cos(handAngle), ...
            cfg.handCrankRadius*sin(handAngle),crankPlaneZ];
        set3(handArm,[[0 0 crankPlaneZ];handTip]);
        set3(handGrip,[handTip;handTip+[0 0 cfg.handGripHeight]]);
        set3(handTop,[[0 0 crankPlaneZ];handTip]);
        inMarker=[inRad(end)*cos(handAngle), ...
            inRad(end)*sin(handAngle),zB+inAx(end)];
        outMarker=[outAx(end),outRad(end)*cos(state.phi), ...
            zB+outRad(end)*sin(state.phi)];
        set3(bevelInputMark,[[0 0 zB];inMarker]);
        set3(bevelOutputMark,[[0 0 zB];outMarker]);
        for leg=1:6
            i=1+mod(round(state.phi*cfg.N/(2*pi))+phaseOffset(leg),cfg.N);
            q=squeeze(P(i,:,:));
            nodes=[g.A;g.B;g.C;q];
            s=side(leg);st=Ystation(station(leg));
            for r=2:3
                pEnds=nodes(edges(r,:),:);
                tRoute=M.x.routeT(r,:)';
                pRoute=pEnds(1,:)+tRoute*(pEnds(2,:)-pEnds(1,:));
                xyz=map2D(pRoute,M.x.routeX(r,:)', ...
                    s,st,g.B,cfg.scale,zB);
                set3(rodH(leg,r-1),xyz);
            end
            toe=map2D(q(3,:),layer.toe,s,st,g.B,cfg.scale,zB);
            set3(toeH(leg),toe);

        end
        % Roller surface movement at the nip is toward REAR (-Y).
        a=state.feedAngle;
        set3(lowerMark,[.004 feedY feedZ; ...
            .004,feedY+rollerR*cos(a),feedZ+rollerR*sin(a)]);
        set3(upperMark,[.004 feedY topZ; ...
            .004,feedY+rollerR*cos(-a),topZ+rollerR*sin(-a)]);
        set3(spoolMark,[0 spoolY spoolZ; ...
            0,spoolY+.022*cos(state.spoolAngle), ...
            spoolZ+.022*sin(state.spoolAngle)]);
        if state.engaged
            collarX=-.063; clutchString='ENGAGED';
        else
            collarX=-.035; clutchString='DISENGAGED';
        end
        set3(clutch,[collarX feedY feedZ; ...
            collarX+.016 feedY feedZ]);
        set3(clutchRear,[collarX feedY feedZ; ...
            collarX+.016 feedY feedZ]);
        dir='CCW';if state.sign<0,dir='CW';end
        if state.sign<0
            driveStatus='ONE-WAY FREEWHEEL (no payout)';
        elseif state.engaged
            driveStatus='ROPE FEEDING';
        else
            driveStatus='FEED DISENGAGED';
        end
        title(ax,sprintf('TOP HAND CRANK -> %d:%d BEVEL -> 3 SHAFTS | %s | D reverse', ...
            cfg.bevelInputTeeth,cfg.bevelOutputTeeth,dir));
        title(axTop,sprintf('Tripod 1 LF/LR/RM | Tripod 2 LM/RF/RR | legs %.1f RPM',legRPM));
        title(axRear,sprintf('%s | %s | paid out: %.2f m  %s', ...
            clutchString,driveStatus,state.paidLength,state.clutchMessage));
    end
end

function W=map2D(Q,x,s,station,B,scale,zB)
% Convert local YZ linkage into either outward-facing X side.
if isscalar(x),x=repmat(x,size(Q,1),1);else,x=x(:);end
assert(size(Q,2)==2 && size(Q,1)==numel(x));
W=[s*x,station+scale*(Q(:,1)-B(1)),zB+scale*(Q(:,2)-B(2))];
end

% No private solver: positions come from hexapod_leg_geometry.m.

function drawRing(ax,p,r,axisName,c)
a=linspace(0,2*pi,60);
switch axisName
    case 'x'
        q=[p(1)*ones(size(a));p(2)+r*cos(a);p(3)+r*sin(a)];
    otherwise
        error('Only X-axis rings are used.');
end
plot3(ax,q(1,:),q(2,:),q(3,:),'-','Color',c,'LineWidth',1.8);
end

function set3(h,p)
set(h,'XData',p(:,1),'YData',p(:,2),'ZData',p(:,3));
end

function s=parseDirection(str)
if strcmpi(str,'anticlockwise'),s=1;
elseif strcmpi(str,'clockwise'),s=-1;
else,error('direction must be clockwise or anticlockwise');end
end