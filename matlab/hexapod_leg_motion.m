function result=hexapod_leg_motion()
% HEXAPOD_LEG_MOTION - compare foot velocities for CW and CCW input.
% All positions and dimensions come from hexapod_leg_geometry.m.
% Horizontal = robot forward Y, vertical = world Z; axes are NOT X/Y.
% "Near ground" is a height test, NOT proof of physical load contact.
M=hexapod_leg_geometry();c=M.cfg;
dt=60/c.rpm/M.N;
t=(0:M.N-1)'*dt;
foot=M.footYZ;
vForward=(circshift(foot(:,1),-1)-circshift(foot(:,1),1))/(2*dt);
vUp=(circshift(foot(:,2),-1)-circshift(foot(:,2),1))/(2*dt);
low=min(foot(:,2))+c.contactTolerance;
vY=zeros(M.N,2);vZ=vY;z=vY;near=false(M.N,2);
signs=[1 -1];names={'Anticlockwise (CCW)','Clockwise (CW)'};
result=struct();
fig=figure('Name','Single-leg foot motion | CW versus CCW', ...
    'Color','w','Position',[90 70 1080 880]);
tiles=tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
for k=1:2
    ids=1+mod(signs(k)*(0:M.N-1)',M.N);
    vY(:,k)=signs(k)*vForward(ids);
    vZ(:,k)=signs(k)*vUp(ids);
    z(:,k)=foot(ids,2);
    near(:,k)=z(:,k)<=low;
    % A forward-moving foot contacting the ground tends to push the body
    % backward. This is an unweighted kinematic indicator, not force.
    positiveDuringNear=max(0,vY(near(:,k),k));
    result(k).direction=names{k};
    result(k).meanForwardFootSpeedNearGroundMmS= ...
        1000*mean(vY(near(:,k),k));
    result(k).meanBackwardRobotPushIndicatorMmS= ...
        1000*mean(positiveDuringNear);
    result(k).fractionNearGroundFootMovesBackward= ...
        mean(vY(near(:,k),k)<0);
end
colors=[.16 .44 .80;.87 .40 .21];
ax1=nexttile(tiles,1);hold(ax1,'on');grid(ax1,'on');
for k=1:2
    plot(ax1,t,1000*vY(:,k),'Color',colors(k,:),'LineWidth',1.5);
    plot(ax1,t(near(:,k)),1000*vY(near(:,k),k),'.', ...
        'Color',colors(k,:),'MarkerSize',9);
end
yline(ax1,0,':');
ylabel(ax1,'Forward speed (mm/s)');
title(ax1,'Horizontal (Y): positive foot motion may push the robot backward');
legend(ax1,{'CCW','CCW near ground','CW','CW near ground'}, ...
    'Location','best');
ax2=nexttile(tiles,2);hold(ax2,'on');grid(ax2,'on');
for k=1:2
    plot(ax2,t,1000*vZ(:,k),'Color',colors(k,:),'LineWidth',1.5);
    plot(ax2,t(near(:,k)),1000*vZ(near(:,k),k),'.', ...
        'Color',colors(k,:),'MarkerSize',9);
end
yline(ax2,0,':');
ylabel(ax2,'Vertical speed (mm/s)');
title(ax2,'Vertical (Z): positive rising, negative descending');
ax3=nexttile(tiles,3);hold(ax3,'on');grid(ax3,'on');
for k=1:2
    plot(ax3,t,1000*z(:,k),'Color',colors(k,:),'LineWidth',1.5);
end
yline(ax3,1000*low,'--','Near-ground threshold');
ylabel(ax3,'Foot height (mm)');
xlabel(ax3,'Time from same starting crank pose (s)');
title(ax3,'Foot height and arbitrary 3 mm near-ground window');
for k=1:2
    fprintf('%s: mean horizontal foot velocity near floor = %.2f mm/s; ', ...
        names{k},result(k).meanForwardFootSpeedNearGroundMmS);
    fprintf('backward-push indicator = %.2f mm/s\n', ...
        result(k).meanBackwardRobotPushIndicatorMmS);
end
[~,best]=min([result.meanBackwardRobotPushIndicatorMmS]);
fprintf('Lower positive horizontal speed during near-floor phase: %s\n', ...
    result(best).direction);
end
