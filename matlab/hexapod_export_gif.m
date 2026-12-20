function hexapod_export_gif(action,varargin)
% HEXAPOD_EXPORT_GIF - choose an existing mechanism animation and save a GIF.
% Run hexapod_export_gif. The 'frame' action is used by existing animations.
% Captures the original animation figure; no duplicate geometry or solver.
if nargin<1 || isempty(action),action='choose';end
if strcmpi(action,'frame')
    fig=varargin{1};file=varargin{2};index=varargin{3};fps=varargin{4};
    if ~isgraphics(fig),error('Animation figure was closed');end
    f=getframe(fig);
    % Stable 3-3-2 indexed palette, so no Image Processing Toolbox and
    % no changing colour tables from frame to frame.
    rgb=f.cdata;
    reds=double(bitshift(rgb(:,:,1),-5));
    greens=double(bitshift(rgb(:,:,2),-5));
    blues=double(bitshift(rgb(:,:,3),-6));
    A=uint8(32*reds+4*greens+blues);
    persistent palette
    if isempty(palette)
        palette=zeros(256,3);
        for j=0:255
            palette(j+1,:)=[floor(j/32)/7, ...
                floor(mod(j,32)/4)/7,mod(j,4)/3];
        end
    end
    map=palette;
    if index==1
        imwrite(A,map,file,'gif','LoopCount',Inf,'DelayTime',1/fps);
    else
        imwrite(A,map,file,'gif','WriteMode','append','DelayTime',1/fps);
    end
    return;
end
assert(strcmpi(action,'choose'),'Run hexapod_export_gif with no arguments.');
options={'Single leg - thin rods (3D + projections)', ...
         'Single leg - wooden capsules (3D + YZ)', ...
         'Full six-leg drivetrain (transmission retained)', ...
         'Spinnerette - crank-driven 2D', ...
         'Spinneret - existing 3D feeder'};
[k,ok]=listdlg('PromptString','Choose the animation to export:', ...
    'ListString',options,'SelectionMode','single','ListSize',[380 110]);
if ~ok,return;end
[file,folder]=uiputfile('*.gif','Save animation as GIF', ...
    'hexapod_animation.gif');
if isequal(file,0),return;end
[~,~,ext]=fileparts(file);
if ~strcmpi(ext,'.gif'),file=[file '.gif'];end
destination=fullfile(folder,file);
switch k
    case 1,hexapod_leg_rods('gif',destination);
    case 2,hexapod_leg_layered('gif',destination);
    case 3,hexapod_drivetrain('gif',destination);
    case 4,spinnerette_2d('gif',destination);
    case 5,spinneret_feeder('gif',destination);
end
fprintf('GIF saved: %s\n',destination);
end
