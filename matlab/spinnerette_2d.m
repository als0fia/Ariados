function spinnerette_2d(mode,gifFile)
% SPINNERETTE_2D - independently crank-driven planar rope feeder.
% Mirrors the existing passive-reel / pinch-roller / clutch concept.
% Unlike spinneret_feeder.m, this is a simple 2D mechanism study.
% D: reverse hand crank; Space: pause; C: clutch (only while paused).
% One-way feed blocks reverse payout. Ideal no-slip kinematics only.
if nargin<1 || isempty(mode),mode='animate';end
mode=lower(char(mode));
assert(any(strcmp(mode,{'animate','still','gif'})), ...
    'Use animate, still or gif.');
if strcmp(mode,'gif')
    assert(nargin>=2 && ~isempty(gifFile), ...
        'Provide a GIF filename using hexapod_export_gif');
end
M=hexapod_leg_geometry(360);c=M.cfg;
rpm=c.rpm;fps=c.fps;ratio=c.feedRatio;
r=c.feedRollerRadius;ropeDia=c.ropeDiameter;
lower=[0 .076];upper=[0 .076+2*r+ropeDia];
nip=[0 .076+r+ropeDia/2];
pto=[.245 .095];spool=[.145 .145];outlet=[-.17 nip(2)];
pitchGear=norm(upper-lower)/2;
inputPulleyR=c.feederPulleyRadius;
fig=figure('Name','Spinnerette | 2D hand crank + rope feed', ...
    'Color','w','Position',[150 110 1110 680]);
ax=axes('Parent',fig);hold(ax,'on');grid(ax,'on');axis(ax,'equal');
xlim(ax,[-.26 .34]);ylim(ax,[.015 .245]);
xlabel(ax,'Y direction (m; left is rearward)');
ylabel(ax,'Z (m)');
title(ax,'2D spinnerette | hand crank, belt, pinch rollers, passive reel');
% Fixed circular components, grooves, and rope path.
circ(ax,pto,inputPulleyR,[.83 .40 .17],2.3);
circ(ax,lower,inputPulleyR,[.24 .48 .75],2);
circ(ax,lower,r,[.11 .62 .67],3);
circ(ax,upper,r,[.11 .62 .67],3);
circ(ax,lower,pitchGear,[.83 .60 .15],1.5);
circ(ax,upper,pitchGear,[.83 .60 .15],1.5);
circ(ax,spool,c.spoolRadius,[.48 .53 .59],3);
circ(ax,spool,.015,[.71 .48 .25],2);
% Open belt tangents between equal-radius pulleys.
d=lower-pto;n=[-d(2) d(1)]/norm(d);
for side=[-1 1]
    a=pto+side*inputPulleyR*n;
    b=lower+side*inputPulleyR*n;
    plot(ax,[a(1) b(1)],[a(2) b(2)],'-', ...
        'Color',[.24 .48 .75],'LineWidth',2);
end
plot(ax,[spool(1)-c.spoolRadius nip(1) outlet(1)], ...
    [spool(2) nip(2) outlet(2)],'-', ...
    'Color',[.72 .48 .26],'LineWidth',2.8);
plot(ax,[outlet(1)-.010 outlet(1)+.010], ...
    [outlet(2) outlet(2)],'k-','LineWidth',6);
text(ax,.25,.14,'HAND CRANK','FontWeight','bold');
text(ax,.052,.044,'DRIVE ROLLER');
text(ax,.065,.189,'PASSIVE STORAGE REEL');
text(ax,-.22,.11,'REARWARD OUTPUT');
plot(ax,nip(1),nip(2),'ko','MarkerSize',4,'MarkerFaceColor','k');
% Markers show actual angular motion; the bulk circles do not move in space.
h.crank=plot(ax,nan,nan,'-','LineWidth',4,'Color',[.89 .36 .14]);
h.lower=plot(ax,nan,nan,'-','LineWidth',3,'Color',[.05 .52 .57]);
h.upper=plot(ax,nan,nan,'-','LineWidth',3,'Color',[.05 .52 .57]);
h.spool=plot(ax,nan,nan,'-','LineWidth',2.5,'Color',[.56 .42 .23]);
h.clutch=plot(ax,nan,nan,'s','MarkerSize',12,'MarkerFaceColor', ...
    [.80 .63 .22],'MarkerEdgeColor',[.23 .25 .29]);
state.inputAngle=0;state.feedAngle=0;state.spoolAngle=0;
state.paid=0;state.paused=false;
state.engaged=c.feederEngaged;state.sign=1;
if strcmpi(c.direction,'clockwise'),state.sign=-1;end
set(fig,'WindowKeyPressFcn',@onKey);
render();drawnow;
if strcmp(mode,'still'),return;end
step=2*pi*rpm/(60*fps);frameTime=1/fps;
if strcmp(mode,'gif'),nFrames=ceil(c.gifCycles*60/rpm*fps);
else,nFrames=ceil(c.revolutions*60/rpm*fps);end
for k=1:nFrames
    if ~isgraphics(fig),return;end
    while state.paused && isgraphics(fig),drawnow;pause(.03);end
    if ~isgraphics(fig),return;end
    started=tic;
    delta=state.sign*step;
    state.inputAngle=state.inputAngle+delta;
    % One-way overrunning clutch: reverse crank does not retract the cord.
    if state.engaged && delta>0
        turn=ratio*delta;
        state.feedAngle=state.feedAngle+turn;
        movement=r*turn;
        state.paid=state.paid+movement;
        state.spoolAngle=state.spoolAngle+movement/c.spoolRadius;
    end
    render();
    if strcmp(mode,'gif')
        drawnow;hexapod_export_gif('frame',fig,gifFile,k,fps);
    else
        drawnow limitrate;pause(max(0,frameTime-toc(started)));
    end
end
    function onKey(~,event)
        switch lower(event.Key)
            case 'd',state.sign=-state.sign;
            case 'space',state.paused=~state.paused;
            case 'c'
                if state.paused,state.engaged=~state.engaged;end
        end
        if isgraphics(fig),render();drawnow;end
    end
    function render()
        a=state.inputAngle;
        set(h.crank,'XData',[pto(1) pto(1)+.056*cos(a)], ...
            'YData',[pto(2) pto(2)+.056*sin(a)]);
        a=state.feedAngle;
        set(h.lower,'XData',[lower(1) lower(1)+r*cos(a)], ...
            'YData',[lower(2) lower(2)+r*sin(a)]);
        set(h.upper,'XData',[upper(1) upper(1)+r*cos(-a)], ...
            'YData',[upper(2) upper(2)+r*sin(-a)]);
        a=state.spoolAngle;
        set(h.spool,'XData',[spool(1) spool(1)+c.spoolRadius*cos(a)], ...
            'YData',[spool(2) spool(2)+c.spoolRadius*sin(a)]);
        if state.engaged,col=[.17 .63 .40];clutchText='ENGAGED';
        else,col=[.85 .33 .26];clutchText='DISENGAGED';end
        set(h.clutch,'XData',-.055,'YData',lower(2), ...
            'MarkerFaceColor',col);
        if state.sign<0,status='ONE-WAY OVERRUN: no reverse payout';
        elseif ~state.engaged,status='CLUTCH OPEN: no feed';
        else,status='PINCH ROLLERS FEED REARWARD';end
        title(ax,sprintf('%s | %s | %.3f m dispensed | D reverse, Space pause, C clutch', ...
            clutchText,status,state.paid));
    end
end
function circ(ax,p,r,color,width)
a=linspace(0,2*pi,90);
plot(ax,p(1)+r*cos(a),p(2)+r*sin(a), ...
    'Color',color,'LineWidth',width);
end
