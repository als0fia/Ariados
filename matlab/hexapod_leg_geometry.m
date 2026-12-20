function M = hexapod_leg_geometry(N,jointType)
% HEXAPOD_LEG_GEOMETRY - shared physical dimensions and Klann kinematics.
% Single source for all active COMP0205 MATLAB mechanisms and renderers.
% Coordinates: X outboard, Y forward, Z up; all dimensions in metres.
if nargin<1 || isempty(N), N=720; end
assert(N>=120 && mod(N,2)==0, 'N must be even and >= 120');

%% USER-EDITABLE MECHANICAL CONFIGURATION
c.scale            = .080;   % metres per original 2D drawing unit
c.plateThickness   = .005;   % wooden link thickness along X, 5 mm
c.clearAirGap      = .010;   % free air at regular spaced plate joints
c.greenBlueJointType = 'face';  % 'face' = zero modeled gap at J2; 'spacer' = normal 10 mm air
if nargin>=2 && ~isempty(jointType),c.greenBlueJointType=char(jointType);end
c.linkWidth        = .014;   % rounded-link width in YZ plane, 14 mm
c.pinDiameter      = .005;   % axle / dowel diameter, 5 mm
c.collarDiameter   = .010;   % retaining disk outer diameter, 10 mm
c.collarThickness  = .003;   % each retaining collar, 3 mm
c.axialPlay        = .0005;  % clearance at each retaining collar, 0.5 mm
c.sleeveDiameter   = .008;   % optional spacing sleeve outer diameter
c.blueLayerShiftX  = .003;   % shift entire assembly away from chassis [m]
% Restore original rigid BLUE depth geometry; values are METRES.
% R1 -> blue J1 have one plate-pitch; J2 is 23 mm further out;
% green J2 is face-to-face on its OUTSIDE by default; the toe still
% extends 54 mm from BLUE J2, independent of the green plate's position.
c.blueR2OffsetX    = .023;   % original J1-to-J2 depth gain (23 mm)
c.blueR3OffsetX    = .054;   % original J2-to-toe gain (54 mm)
c.flatTabLength    = .010;   % 10 mm straight constant-X tabs near pivots
c.maxFlatFraction  = .30;    % leave ample room for diagonal transitions
c.floorHeight      = .020;
c.contactTolerance = .003;
c.rpm              = 12;
c.fps              = 22;
c.revolutions      = 10;
c.gifCycles        = 1;   % one walking cycle per GIF
c.direction        = 'anticlockwise';
c.showVelocity     = true;   % optional foot-height / speed plot
% One set of full robot, gearing, feeder and animation settings.
c.bevelInputTeeth    = 20;
c.bevelOutputTeeth   = 20;
c.stationSpacing     = .250;
c.handCrankRadius    = .060;
c.handGripHeight     = .035;
c.showContactChart   = true;
c.feederEngaged      = true;
c.feedRatio          = 1;
c.feedRollerRadius   = .012;
c.ropeDiameter       = .0025;
c.spoolRadius        = .026;
c.feederPulleyRadius = .019;

assert(c.linkWidth > c.pinDiameter+0.004, ...
    'Increase capsule width for reasonable wood around the 5 mm hole.');
assert(c.plateThickness>0 && c.clearAirGap>0 && c.blueLayerShiftX>=0);
assert(c.pinDiameter>0 && c.collarDiameter>c.pinDiameter);
pitch=c.plateThickness+c.clearAirGap;  % 15 mm at spaced joints
switch lower(c.greenBlueJointType)
    case 'face',   j2Pitch=c.plateThickness; % ideal face contact; no CAD tolerance
    case 'spacer', j2Pitch=pitch;
    otherwise, error('greenBlueJointType must be face or spacer');
end
j2Gap=j2Pitch-c.plateThickness;

%% PLANAR MECHANISM - ORIGINAL BLUE LEG AND REVISED FIXED PIVOTS
p.A =[1.40049212,1.85847688];
p.B =[1.91,.90];
p.C =[1.14481538,.71752094];
p.J1=[1.02,1.68];
p.J2=[.34,.93];
p.J3=[.14,.00];
p.J4=[.94189038,.89849150];
p.J5=[1.70,.90];

%% PHYSICAL X POSITIONS - RIGID, DEPTH-BENT BLUE LEG
% X is outboard from chassis. Regular pivots have 10 mm air between
% 5 mm plates; the J2 BLUE/GREEN joint defaults to face contact. The blue
% J1--J2--J3 rigid member steps outward TWICE but has NO joint between
% its constituent R2/R3 bars. J2 is a genuine pin to the green coupler.
% Only R2 and R3 change their X coordinate; red R1, green R4/R5,
% orange R6 and purple R7 are planar/straight at constant X.
x.chassis=0;
x.A=c.blueLayerShiftX;
x.R1=x.A+pitch;                  % RED R1, e.g. 18 mm
x.blueJ1=x.R1+pitch;              % BLUE driven by RED, e.g. 33 mm
x.blueJ2=x.blueJ1+c.blueR2OffsetX; % blue elbow, e.g. 56 mm
x.green=x.blueJ2+j2Pitch;        % GREEN touches BLUE J2 in face mode
x.toe=x.blueJ2+c.blueR3OffsetX;  % furthest out, e.g. 110 mm
x.R6=x.green-pitch;              % straight R6, directly inside GREEN
x.R7=x.green-pitch;              % straight R7 crank, inside GREEN
x.Bsupport=x.R7-pitch;           % frame bracket near R7
x.Csupport=x.R6-pitch;           % frame bracket near R6
x.foot=x.toe;
x.blue=x.blueJ1;                % legacy reference to blue shoulder
assert(x.toe>x.green+pitch, ...
    'Toe must be past the green coupler with room for plate thickness.');
assert(c.blueR2OffsetX>0 && c.blueR3OffsetX>0);

% R1, R2, R3, R4, R5, R6, R7: endpoint X values.
x.rodEndX=[x.R1     x.R1; ...
           x.blueJ1 x.blueJ2; ...
           x.blueJ2 x.toe; ...
           x.green  x.green; ...
           x.green  x.green; ...
           x.R6     x.R6; ...
           x.R7     x.R7];
% Four X control points per segment: FLAT - DIAGONAL - FLAT.
% The values are constant in the local rigid body's rotating frame.
% Flat rods stay in a single depth plane throughout.
x.routeX=[x.rodEndX(:,1),x.rodEndX(:,1), ...
          x.rodEndX(:,2),x.rodEndX(:,2)];
% A B C J1 J2 J3 J4 J5
edges=[1 4; 4 5; 5 6; 5 7; 7 8; 3 7; 2 8];
linkProjected=vecnorm(([p.J1;p.J2;p.J3;p.J4;p.J5;p.J4;p.J5]- ...
    [p.A;p.J1;p.J2;p.J2;p.J4;p.C;p.B])*c.scale,2,2);
flatFrac=min(c.flatTabLength./linkProjected,c.maxFlatFraction);
assert(all(flatFrac>0 & flatFrac<.5),'Flat tabs would consume rod.');
x.routeT=[zeros(7,1),flatFrac,1-flatFrac,ones(7,1)];
x.rods=x.rodEndX(:,1)';    % for legacy consumers, but do NOT use to draw bends.

% A B C J1 J2 J4 J5: J2 face-to-face by default, others spaced.
pinX=[x.A x.R1; x.Bsupport x.R7; x.Csupport x.R6; ...
      x.R1 x.blueJ1; x.blueJ2 x.green; ...
      x.R6 x.green; x.R7 x.green];
expectedPinSpan=[pitch;pitch;pitch;pitch;j2Pitch;pitch;pitch];
assert(all(abs(abs(diff(pinX,1,2))-expectedPinSpan)<1e-10), ...
    'Pin centre-plane spans are inconsistent with selected joint type.');
assert(x.R1<x.blueJ1 && x.blueJ1<x.blueJ2 && ...
    x.blueJ2<x.green && x.green<x.toe, ...
    'Expected RED -> BLUE SHOULDER -> BLUE J2 -> GREEN -> TOE depth order.');

%% COMPUTE SAME CLOSE-LOOP KINEMATICS FOR BOTH PROGRAMS
phase=(0:N-1)'*2*pi/N;
[P,lengths,lengthError]=solveKlann(p,phase);
rawZ=P(:,3,2);
zAtB=c.floorHeight+c.scale*(p.B(2)-min(rawZ));
footYZ=[c.scale*(P(:,3,1)-p.B(1)), ...
        zAtB+c.scale*(P(:,3,2)-p.B(2))];
assert(lengthError<1e-8);

M.cfg=c;M.g=p;M.x=x;M.edges=edges;
M.pinX=pinX;M.phase=phase;M.P=P;
M.lengths=lengths;M.lengthError=lengthError;
M.zAtB=zAtB;M.footYZ=footYZ;M.N=N;
M.rodNames={'R1','R2','R3','R4','R5','R6','R7'};
M.linkColors=[.89 .28 .24; .18 .41 .81; .18 .41 .81; ...
              .13 .61 .37; .13 .61 .37; .88 .58 .16; .63 .30 .78];
M.strokeMm=1000*(max(footYZ(:,1))-min(footYZ(:,1)));
M.liftMm=1000*(max(footYZ(:,2))-min(footYZ(:,2)));
% Schematic bevel drive shared settings; drawings only, not true gear teeth.
M.drive.pitchRadius=.021;
M.drive.inputShaftLength=.145; % input shaft now along +Z
M.drive.inputBearingZ=[.075,.110];  % from B height; vertical input shaft
M.drive.outputBearingFractions=[.30,.65,.88];
M.maxXmm=1000*(x.toe+c.plateThickness/2);
% Check blue depth bends do not vary the rigid 3D segment lengths.
for rBlue=2:3
    u1=squeeze(P(:,edges(rBlue,1)-3,:));
    u2=squeeze(P(:,edges(rBlue,2)-3,:));
    d3=sqrt(sum((c.scale*(u1-u2)).^2,2) + diff(x.rodEndX(rBlue,:))^2);
    assert(max(d3)-min(d3)<1e-8,'Blue member has changing 3D link length');
end
M.blueR2OffsetMm=1000*c.blueR2OffsetX;
M.blueR3OffsetMm=1000*c.blueR3OffsetX;
M.pinCentreSpanMm=1000*pitch;
M.clearAirMm=1000*c.clearAirGap;
M.j2GapMm=1000*j2Gap;
M.j2CentreSpanMm=1000*j2Pitch;
end

function [P,L,maxErr]=solveKlann(g,phase)
L=[norm(g.J1-g.A),norm(g.J1-g.J2),norm(g.J2-g.J3), ...
    norm(g.J2-g.J4),norm(g.J4-g.J5),norm(g.C-g.J4),norm(g.J5-g.B)];
u=(g.J5-g.J4)/L(5);v=[-u(2),u(1)];
cu=dot(g.J2-g.J4,u);cv=dot(g.J2-g.J4,v);
u=(g.J1-g.J2)/L(2);v=[-u(2),u(1)];
lu=dot(g.J3-g.J2,u);lv=dot(g.J3-g.J2,v);
N=numel(phase);P=zeros(N,5,2);
prev1=g.J1;prev4=g.J4;maxErr=0;
for k=1:N
    beta=pi+phase(k);
    j5=g.B+L(7)*[cos(beta),sin(beta)];
    c=circleCross(g.C,L(6),j5,L(5));
    assert(~isempty(c),'C/J4/J5 loop does not close at sample %d',k);
    [~,j]=min(sum((c-prev4).^2,2));j4=c(j,:);
    u=(j5-j4)/L(5);v=[-u(2),u(1)];j2=j4+cu*u+cv*v;
    c=circleCross(g.A,L(1),j2,L(2));
    assert(~isempty(c),'A/J1/J2 loop does not close at sample %d',k);
    [~,j]=min(sum((c-prev1).^2,2));j1=c(j,:);
    u=(j1-j2)/L(2);v=[-u(2),u(1)];j3=j2+lu*u+lv*v;
    err=[norm(g.A-j1),norm(j1-j2),norm(j2-j3), ...
         norm(j2-j4),norm(j4-j5),norm(g.C-j4),norm(j5-g.B)]-L;
    maxErr=max(maxErr,max(abs(err)));
    P(k,:,:)=reshape([j1;j2;j3;j4;j5],[1 5 2]);
    prev1=j1;prev4=j4;
end
first=squeeze(P(1,:,:));
assert(max(abs(first(:)-reshape([g.J1;g.J2;g.J3;g.J4;g.J5],[],1)))<1e-7, ...
    'Reference starting joint coordinates changed.');
end

function pts=circleCross(c1,r1,c2,r2)
diffv=c2-c1;d=norm(diffv);
if d<1e-12 || d>r1+r2+1e-10 || d<abs(r1-r2)-1e-10
    pts=[];return;
end
e=diffv/d;a=(r1^2-r2^2+d^2)/(2*d);
h=sqrt(max(0,r1^2-a^2));p=c1+a*e;v=h*[-e(2),e(1)];
pts=[p+v;p-v];
end