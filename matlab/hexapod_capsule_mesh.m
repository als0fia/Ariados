function [vertices,faces,outline,perimeter] = hexapod_capsule_mesh(p1,p2,xPath,width,thickness,tPath)
% HEXAPOD_CAPSULE_MESH - round-ended 14 mm wooden link with 5 mm X thickness.
% Regular flat link: hexapod_capsule_mesh(p1,p2,x,width,thickness)
% Depth-offset link: hexapod_capsule_mesh(p1,p2,[x1 x1 x2 x2], ...
%                      width,thickness,[0 f 1-f 1])
% xPath/tPath define exactly FLAT -> STRAIGHT DIAGONAL -> FLAT.
% Both blue R2/R3 form a single rigid member across J2. The return value
% is a visual mesh, not an interference-tested CAD solid.
if nargin==0
    [vertices,faces,outline,perimeter]=hexapod_capsule_mesh( ...
        [0 0],[.085 .032],.025,.014,.005);
    fig=figure('Name','Capsule mesh | sample 5 mm thick wooden link', ...
        'Color','w','Position',[100 120 1000 460]);
    t=tiledlayout(fig,1,2);
    ax3=nexttile(t,1);hold(ax3,'on');grid(ax3,'on');axis(ax3,'equal');
    patch(ax3,'Vertices',vertices,'Faces',faces, ...
        'FaceColor',[.73 .55 .34],'EdgeColor','none','FaceAlpha',.95);
    xlabel(ax3,'X (m)');ylabel(ax3,'Y (m)');zlabel(ax3,'Z (m)');
    view(ax3,35,25);ax3.Interactions=[rotateInteraction zoomInteraction];
    title(ax3,'5 mm thick 3D capsule');
    axYZ=nexttile(t,2);hold(axYZ,'on');grid(axYZ,'on');axis(axYZ,'equal');
    plot(axYZ,[perimeter(:,1);perimeter(1,1)], ...
        [perimeter(:,2);perimeter(1,2)],'LineWidth',2);
    xlabel(axYZ,'Y (m)');ylabel(axYZ,'Z (m)');
    title(axYZ,'14 mm wide 2D outline');
    return;
end
if nargin==5
    tPath=[0 .25 .75 1];
end
assert(nargin==5||nargin==6,'Provide p1,p2,xPath,width,thickness[,tPath].');
p1=reshape(p1,1,2);p2=reshape(p2,1,2);
length2D=norm(p2-p1);
assert(length2D>1e-10 && width>0 && thickness>0, ...
    'Capsule needs nonzero length and positive width/thickness.');
if isscalar(xPath),xPath=repmat(xPath,1,4);end
xPath=reshape(xPath,1,[]);tPath=reshape(tPath,1,[]);
assert(numel(xPath)==4 && numel(tPath)==4 && ...
    max(abs([tPath(1),tPath(end)]-[0 1]))<1e-12 && ...
    all(diff(tPath)>0),'X path needs four ordered vertices.');

u=(p2-p1)/length2D; n=[-u(2),u(1)];radius=width/2;
startAngles=linspace(pi/2,3*pi/2,14)';
endAngles=linspace(-pi/2,pi/2,14)';
startCap=p1+radius*(cos(startAngles)*u+sin(startAngles)*n);
endCap=p2+radius*(cos(endAngles)*u+sin(endAngles)*n);
% Polygon winds from start upper edge, around start cap, along lower
% straight edge, around end cap, then back via upper straight edge.
lo1=p1+tPath(2)*(p2-p1)-radius*n;
lo2=p1+tPath(3)*(p2-p1)-radius*n;
hi2=p1+tPath(3)*(p2-p1)+radius*n;
hi1=p1+tPath(2)*(p2-p1)+radius*n;
perimeter=[startCap;lo1;lo2;endCap;hi2;hi1];
xLevels=[repmat(xPath(1),14,1);xPath(2);xPath(3); ...
    repmat(xPath(4),14,1);xPath(3);xPath(2)];
num=size(perimeter,1);
low=[xLevels-thickness/2,perimeter];
high=[xLevels+thickness/2,perimeter];
vertices=[low;high];
% Triangulate each constant/diagonal X strip LOCALLY. A fan spanning
% the entire depth-bent capsule folds across intermediate X levels and
% causes the blue links to look twisted even though their centres are
% kinematically rigid. Keep the two semicircular end caps and three
% longitudinal strips separate, so every face follows the actual X path.
nCap=numel(startAngles);
iEnd= nCap+3;  % first point of end semicircle
tri=zeros(2*(nCap-2)+6,3); t=0;
for j=2:nCap-1
    t=t+1;tri(t,:)=[1 j+1 j];
    t=t+1;tri(t,:)=[iEnd iEnd+j-1 iEnd+j];
end
quads=[1 nCap nCap+1 num; ...
       num nCap+1 nCap+2 num-1; ...
       num-1 nCap+2 nCap+3 2*nCap+2];
for j=1:3
    t=t+1;tri(t,:)=quads(j,[1 2 3]);
    t=t+1;tri(t,:)=quads(j,[1 3 4]);
end
faces=nan(2*size(tri,1)+num,4);
faces(1:size(tri,1),1:3)=tri;
faces(size(tri,1)+(1:size(tri,1)),1:3)=fliplr(tri)+num;
for j=1:num
    k=mod(j,num)+1;
    faces(2*size(tri,1)+j,:)=[j k num+k num+j];
end
outline=[high;high(1,:)];
end