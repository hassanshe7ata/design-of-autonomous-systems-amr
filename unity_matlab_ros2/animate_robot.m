%% ANIMATE_ROBOT  Play back the robot motion from a saved log.
% Run AFTER robot_line_sim.m (or build_robot_simulink.m).
% Top view: whole line + trail.  Bottom view: camera following the robot.
clear; clc;

%% ---- settings
logfile    = 'robot_line_log.mat';   % or 'robot_line_simulink_log.mat'
speedup    = 2;        % 1 = real time, 2 = twice as fast, ...
fps        = 30;       % animation frame rate
save_video = false;    % true -> also writes robot_motion.mp4

%% ---- load
S = load(logfile);  T = S.T;  p = S.p;  c = S.c;
dtlog = T.t(2) - T.t(1);
step  = max(1, round(speedup/(fps*dtlog)));   % log rows per frame

%% ---- robot geometry in the BODY frame (x forward, y left)
Lb = p.a + 2*p.r + 0.04;           % body length [m]
Wb = p.B - 0.03;                   % body width  [m]
wl = 2*p.r;  ww = 0.03;            % wheel length / width
body  = [-Lb/2 -Wb/2; Lb/2 -Wb/2; Lb/2 Wb/2; -Lb/2 Wb/2];
wheel = [-wl/2 -ww/2; wl/2 -ww/2; wl/2 ww/2; -wl/2 ww/2];
wc    = [ p.a/2  p.B/2;  p.a/2 -p.B/2; -p.a/2  p.B/2; -p.a/2 -p.B/2];

%% ---- figure
fig = figure('Name','Robot animation','Color','w','Position',[80 80 1100 650]);
ax1 = subplot(3,1,1); ax2 = subplot(3,1,[2 3]);
tf  = gobjects(1,2);  trail = gobjects(1,2);
for i = 1:2
    ax = [ax1 ax2]; ax = ax(i);
    hold(ax,'on'); grid(ax,'on'); daspect(ax,[1 1 1]);
    plot(ax, [c.P0(1) c.P1(1)], [c.P0(2) c.P1(2)], 'k--', 'LineWidth', 1);
    plot(ax, c.P1(1), c.P1(2), 'rx', 'MarkerSize', 12, 'LineWidth', 2);
    trail(i) = plot(ax, nan, nan, 'b', 'LineWidth', 1.5);
    tf(i) = hgtransform('Parent', ax);
    patch('Parent', tf(i), 'XData', body(:,1), 'YData', body(:,2), ...
          'FaceColor', [0.3 0.6 0.9], 'EdgeColor', 'k');
    for j = 1:4
        patch('Parent', tf(i), 'XData', wheel(:,1)+wc(j,1), ...
              'YData', wheel(:,2)+wc(j,2), 'FaceColor', [0.15 0.15 0.15]);
    end
    line('Parent', tf(i), 'XData', [0 Lb/2+0.08], 'YData', [0 0], ...
         'Color', 'r', 'LineWidth', 2);                 % heading arrow
    xlabel(ax,'X [m]'); ylabel(ax,'Y [m]');
end
xlim(ax1, [min(c.P0(1),c.P1(1))-0.5, max(c.P0(1),c.P1(1))+0.5]);
ylim(ax1, [min([T.Y; c.P0(2); c.P1(2)])-0.5, max([T.Y; c.P0(2); c.P1(2)])+0.5]);
title(ax1, 'Overview');

if save_video
    vw = VideoWriter('robot_motion.mp4', 'MPEG-4'); vw.FrameRate = fps; open(vw);
end

%% ---- play
tic;
idx = [1:step:height(T), height(T)];
for k = idx
    if ~isvalid(fig), break; end
    M = makehgtform('translate', [T.X(k) T.Y(k) 0], 'zrotate', T.theta(k));
    set(tf, 'Matrix', M);
    set(trail, 'XData', T.X(1:k), 'YData', T.Y(1:k));
    xlim(ax2, T.X(k) + [-0.8 0.8]);
    ylim(ax2, T.Y(k) + [-0.45 0.45]);
    title(ax2, sprintf(['t = %5.2f s    v_x = %6.3f m/s    v_y = %6.3f m/s' ...
        '    \\theta = %6.2f\\circ'], T.t(k), T.vx(k), T.vy(k), rad2deg(T.theta(k))));
    drawnow;
    if save_video
        writeVideo(vw, getframe(fig));
    else
        lag = T.t(k)/speedup - toc;      % keep playback in time
        if lag > 0, pause(lag); end
    end
end
if save_video, close(vw); fprintf('Saved robot_motion.mp4\n'); end
