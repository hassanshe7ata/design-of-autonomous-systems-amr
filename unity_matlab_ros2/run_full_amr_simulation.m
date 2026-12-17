%% run_full_amr_simulation.m
% Full Integrated MCT443s Autonomous Mobile Robot (AMR) Simulation Runner
% Runs Full_AMR_Simulation.slx (native R2024b), verifies obstacle clearance,
% lane boundaries, ultrasonic/Stateflow triggering, IMU/Encoders, and 6-State EKF,
% generates a 6-panel analysis figure, and plays a 2D moving-robot animation
% when run interactively in MATLAB Desktop.

clear; clc; close all;

%% ===================== USER SETTINGS =====================================
feedback_mode  = 0;                 % 0 = True-Pose Feedback (drop-in slot ready for unfinished state estimator)
                                    % 1 = Full Closed-Loop 6-State EKF Feedback
ctrl_mode      = 1;                 % 1 = Pure Pursuit, 2 = Heading PID
show_animation = usejava('desktop');% Auto-plays moving 4WD robot animation in MATLAB Desktop
save_png       = true;              % Saves 6-panel summary figure to full_amr_results.png

%% ===================== LOAD & CONFIGURE MODEL ============================
mdl = 'Full_AMR_Simulation';
load_system(mdl);
mws = get_param(mdl, 'ModelWorkspace');
mws.assignin('feedback_mode', feedback_mode);
mws.assignin('ctrl_mode',     ctrl_mode);

modeStr = 'Mode 0: Open-Loop EKF Monitoring (Estimator Drop-In Ready)';
if feedback_mode == 1
    modeStr = 'Mode 1: Full Closed-Loop EKF Feedback Control';
end
fprintf('Running %s.slx [%s]...\n', mdl, modeStr);

t0 = tic;
simOut = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
fprintf('Simulation completed in %.2f s wall time.\n\n', toc(t0));

%% ===================== EXTRACT LOGGED SIGNALS ============================
logs   = simOut.logsout;
getSig = @(nm) double(squeeze(logs.getElement(nm).Values.Data));

t_50   = logs.getElement('pose_true').Values.Time;
P_tr   = getSig('pose_true'); if size(P_tr,2) ~= 5, P_tr = P_tr.'; end
X_tr   = P_tr(:,1); Y_tr = P_tr(:,2); th_tr = P_tr(:,3); v_tr = P_tr(:,4); w_tr = P_tr(:,5);

CMD    = getSig('cmd'); if size(CMD,2) ~= 2, CMD = CMD.'; end
v_cmd  = CMD(:,1); w_cmd = CMD(:,2);

distCm = getSig('distCm');
stFlag = getSig('steerFlag');
stCode = getSig('statusCode');
lane   = getSig('lane');
stCmd  = getSig('steerCmd');

t_100  = logs.getElement('x_est').Values.Time;
x_es   = getSig('x_est');        y_es   = getSig('y_est');        th_es = getSig('theta_est');
bg_es  = getSig('gyroBias_est'); v_es   = getSig('v_est');        w_es  = getSig('omega_est');
gz     = getSig('gyroZ');        rpmL_m = getSig('rpmL_meas');    rpmR_m = getSig('rpmR_meas');

% Uncompensated gyro + encoder speed baseline (100 Hz)
r_wheel = 0.04; dt = 0.01;
N100 = numel(t_100);
x_g = zeros(N100,1); y_g = zeros(N100,1); th_g = zeros(N100,1);
for k = 1:N100-1
    ve = 0.5 * (rpmL_m(k) + rpmR_m(k)) * (2*pi/60) * r_wheel;
    th_m = th_g(k) + 0.5 * gz(k) * dt;
    x_g(k+1)  = x_g(k)  + ve * cos(th_m) * dt;
    y_g(k+1)  = y_g(k)  + ve * sin(th_m) * dt;
    th_g(k+1) = atan2(sin(th_g(k) + gz(k)*dt), cos(th_g(k) + gz(k)*dt));
end

% Interpolate 100 Hz signals onto 50 Hz true pose timestamps
x_es50  = interp1(t_100, x_es,  t_50);
y_es50  = interp1(t_100, y_es,  t_50);
th_es50 = interp1(t_100, th_es, t_50);
v_es50  = interp1(t_100, v_es,  t_50);
w_es50  = interp1(t_100, w_es,  t_50);
x_g50   = interp1(t_100, x_g,   t_50);
y_g50   = interp1(t_100, y_g,   t_50);
th_g50  = interp1(t_100, th_g,  t_50);

%% ===================== SAFETY & PERFORMANCE METRICS ======================
obs = [3.88, 4.12, -0.11, 0.11;   % Obstacle 1: Right Lane @ 4 m
       7.88, 8.12,  0.29, 0.51];  % Obstacle 2: Left Lane  @ 8 m
corners = [ 0.185,  0.14;  0.185, -0.14; -0.185,  0.14; -0.185, -0.14;
            0.000,  0.14;  0.000, -0.14];
minClearance = [inf, inf];
minWheelY = inf; maxWheelY = -inf;
for k = 1:numel(t_50)
    cT = cos(th_tr(k)); sT = sin(th_tr(k));
    wx = X_tr(k) + corners(:,1)*cT - corners(:,2)*sT;
    wy = Y_tr(k) + corners(:,1)*sT + corners(:,2)*cT;
    minWheelY = min(minWheelY, min(wy));
    maxWheelY = max(maxWheelY, max(wy));
    for o = 1:2
        dx = max([obs(o,1) - wx, zeros(size(wx)), wx - obs(o,2)], [], 2);
        dy = max([obs(o,3) - wy, zeros(size(wy)), wy - obs(o,4)], [], 2);
        minClearance(o) = min(minClearance(o), min(hypot(dx, dy)));
    end
end

pos_err   = hypot(x_es50 - X_tr, y_es50 - Y_tr);
pos_err_g = hypot(x_g50  - X_tr, y_g50  - Y_tr);
th_err    = rad2deg(atan2(sin(th_es50 - th_tr), cos(th_es50 - th_tr)));
th_err_g  = rad2deg(atan2(sin(th_g50  - th_tr), cos(th_g50  - th_tr)));

fprintf('================ FULL AMR SIMULATION SUMMARY ================\n');
fprintf('Task Completion Time : %.2f s | Final Pos: (%.4f, %.4f) m\n', t_50(end), X_tr(end), Y_tr(end));
fprintf('Obstacle 1 Clearance : %.3f m | Obstacle 2 Clearance: %.3f m\n', minClearance(1), minClearance(2));
fprintf('Outer Lane Tape [-0.20, +0.60] m | Wheel Y Span: [%.3f, %.3f] m\n', minWheelY, maxWheelY);
fprintf('Uncomp. Gyro+EncV    : Pos RMSE = %.4f m (Final %.4f m) | Yaw RMSE = %.3f deg\n', ...
    sqrt(mean(pos_err_g.^2)), pos_err_g(end), sqrt(mean(th_err_g.^2)));
fprintf('6-State EKF Fusion   : Pos RMSE = %.4f m (Final %.4f m) | Yaw RMSE = %.3f deg\n', ...
    sqrt(mean(pos_err.^2)), pos_err(end), sqrt(mean(th_err.^2)));
fprintf('EKF Velocity RMSE    : v = %.4f m/s | omega = %.3f deg/s\n', ...
    sqrt(mean((v_es50 - v_tr).^2)), sqrt(mean(rad2deg(w_es50 - w_tr).^2)));
fprintf('Gyro Bias Z Estimate : final = %.4f deg/s (true = 1.0000 deg/s)\n', rad2deg(bg_es(end)));

%% ===================== 6-PANEL ANALYSIS FIGURE ===========================
vis = 'on'; if ~usejava('desktop'), vis = 'off'; end
fig = figure('Name', 'Full AMR Simulation Results', 'Visible', vis, 'Position', [50 40 1380 860]);
tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel 1: 2D Track & Trajectories
nexttile;
plot(X_tr, Y_tr, 'k-', 'LineWidth', 2.0); hold on;
plot(x_g,  y_g,  'r:', 'LineWidth', 1.4);
plot(x_es, y_es, 'g--', 'LineWidth', 1.7);
yline(-0.20, 'k-', 'LineWidth', 1.2); yline(0.20, 'k--'); yline(0.60, 'k-', 'LineWidth', 1.2);
rectangle('Position', [3.88 -0.11 0.24 0.22], 'FaceColor', [0.85 0.25 0.25], 'EdgeColor', 'k');
rectangle('Position', [7.88  0.29 0.24 0.22], 'FaceColor', [0.85 0.25 0.25], 'EdgeColor', 'k');
grid on; xlim([-0.2 10.4]); ylim([-0.35 1.35]);
xlabel('X (m)'); ylabel('Y (m)');
title('1. Full 4WD Robot Trajectory (MCT443s Task 2)');
legend('True 4WD Plant', 'Uncomp. Gyro + Enc V', '6-State EKF', 'Location', 'northwest');

% Panel 2: Ultrasonic Distance (m) & Stateflow Lane Decisions (single clean axis)
nexttile;
plot(t_50, distCm/100, 'b-', 'LineWidth', 1.6); hold on;
yline(0.90, 'r--', 'Trigger = 0.90 m (90 cm)', 'LineWidth', 1.2, 'LabelHorizontalAlignment', 'left');
stairs(t_50, lane,  'm-', 'LineWidth', 1.8);
stairs(t_50, stCmd, 'k:', 'LineWidth', 1.4);
grid on; ylim([-0.2 4.35]);
xlabel('Time (s)'); ylabel('Distance (m)  |  Stateflow ID');
title('2. HC-SR04 Ultrasonic Detection & Stateflow Obstacle Avoidance');
legend('dist (m)', 'Trigger (0.90 m)', 'Active Lane (1=R, 2=L)', 'steerCmd (0/1/2)', 'Location', 'northeast');

% Panel 3: Velocity & Yaw Rate Tracking
nexttile;
yyaxis left;
plot(t_50, v_tr, 'k-', 'LineWidth', 1.6); hold on;
plot(t_100, v_es, 'g--', 'LineWidth', 1.5);
ylabel('Linear Speed v (m/s)'); ylim([-0.05 0.50]);
yyaxis right;
plot(t_50, rad2deg(w_tr), 'b-', 'LineWidth', 1.4); hold on;
plot(t_100, rad2deg(w_es), 'c:', 'LineWidth', 1.5);
ylabel('Yaw Rate \omega (deg/s)'); ylim([-60 60]);
grid on; xlabel('Time (s)');
title('3. Linear Velocity & Yaw Rate (4WD Plant vs EKF)');
legend('v True', 'v EKF', '\omega True', '\omega EKF', 'Location', 'southwest');

% Panel 4: Heading Comparison
nexttile;
plot(t_50,  rad2deg(th_tr), 'k-',  'LineWidth', 2.0); hold on;
plot(t_100, rad2deg(th_g),  'r:',  'LineWidth', 1.4);
plot(t_100, rad2deg(th_es), 'g--', 'LineWidth', 1.6);
grid on; xlabel('Time (s)'); ylabel('Heading \theta (deg)');
title('4. Heading Estimation Comparison');
legend('True 4WD Plant', 'Uncomp. Gyro', '6-State EKF', 'Location', 'northwest');

% Panel 5: Euclidean Position Error
nexttile;
plot(t_50, pos_err_g, 'r:', 'LineWidth', 1.5); hold on;
plot(t_50, pos_err,   'g-', 'LineWidth', 1.8);
grid on; xlabel('Time (s)'); ylabel('Position Error (m)');
title('5. Euclidean Position Error vs Time');
legend('Uncomp. Gyro + Enc V', '6-State EKF', 'Location', 'northwest');

% Panel 6: Online Gyroscope Bias Estimation
nexttile;
plot(t_100, ones(size(t_100))*1.0, 'k--', 'LineWidth', 1.5); hold on;
plot(t_100, rad2deg(bg_es), 'b-', 'LineWidth', 1.7);
grid on; xlabel('Time (s)'); ylabel('Gyro Z Bias (deg/s)');
title('6. Online MPU-6050 Gyroscope Bias Estimation');
legend('True Bias (1.0 deg/s)', 'EKF Estimated Bias', 'Location', 'southeast');

sgtitle(['Full\_AMR\_Simulation.slx — ' modeStr]);

if save_png
    exportgraphics(fig, 'full_amr_results.png', 'Resolution', 150);
    fprintf('\nSaved 6-panel plot to full_amr_results.png\n');
end
if ~usejava('desktop')
    close_system(mdl, 0);
end

%% ===================== OPTIONAL LIVE 2D MOVING-ROBOT ANIMATION ===========
if show_animation
    r = 0.04; B = 0.28; a = 0.25;
    Lb = a + 2*r + 0.04; Wb = B - 0.03; wl = 2*r; ww = 0.03;
    body  = [-Lb/2 -Wb/2; Lb/2 -Wb/2; Lb/2 Wb/2; -Lb/2 Wb/2];
    wheel = [-wl/2 -ww/2; wl/2 -ww/2; wl/2 ww/2; -wl/2 ww/2];
    wc    = [a/2 B/2; a/2 -B/2; -a/2 B/2; -a/2 -B/2];

    figA = figure('Name', 'Full AMR Moving Robot Animation', 'Color', 'w', 'Position', [90 90 1150 560]);
    ax = axes('Parent', figA); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
    xlim(ax, [-0.4 10.6]); ylim(ax, [-0.45 0.90]);
    xlabel(ax, 'X [m]'); ylabel(ax, 'Y [m]');
    % Road & obstacles
    yline(ax, -0.20, 'k-', 'LineWidth', 2); yline(ax, 0.20, 'k--', 'LineWidth', 1.2); yline(ax, 0.60, 'k-', 'LineWidth', 2);
    rectangle(ax, 'Position', [3.88 -0.11 0.24 0.22], 'FaceColor', [0.85 0.25 0.25], 'EdgeColor', 'k');
    rectangle(ax, 'Position', [7.88  0.29 0.24 0.22], 'FaceColor', [0.85 0.25 0.25], 'EdgeColor', 'k');
    trTrue = plot(ax, nan, nan, 'b-',  'LineWidth', 1.6);
    trEkf  = plot(ax, nan, nan, 'g--', 'LineWidth', 1.5);
    coneH  = patch(ax, nan, nan, [0.2 0.8 0.2], 'FaceAlpha', 0.18, 'EdgeColor', 'none');
    tf = hgtransform('Parent', ax);
    patch('Parent', tf, 'XData', body(:,1), 'YData', body(:,2), 'FaceColor', [0.25 0.55 0.88], 'EdgeColor', 'k');
    for j = 1:4
        patch('Parent', tf, 'XData', wheel(:,1)+wc(j,1), 'YData', wheel(:,2)+wc(j,2), 'FaceColor', [0.15 0.15 0.15]);
    end
    line('Parent', tf, 'XData', [0 Lb/2+0.08], 'YData', [0 0], 'Color', 'r', 'LineWidth', 2);
    legend(ax, [trTrue, trEkf], {'True 4WD Robot', '6-State EKF Estimate'}, 'Location', 'northwest');

    for k = 1:4:numel(t_50)
        if ~isvalid(figA), break; end
        set(tf, 'Matrix', makehgtform('translate', [X_tr(k) Y_tr(k) 0], 'zrotate', th_tr(k)));
        set(trTrue, 'XData', X_tr(1:k), 'YData', Y_tr(1:k));
        set(trEkf,  'XData', x_es50(1:k), 'YData', y_es50(1:k));
        % Ultrasonic cone visualization
        dVis = min(distCm(k)/100, 1.5);
        xs = X_tr(k) + 0.185*cos(th_tr(k)); ys = Y_tr(k) + 0.185*sin(th_tr(k));
        a1 = th_tr(k) - deg2rad(12); a2 = th_tr(k) + deg2rad(12);
        set(coneH, 'XData', [xs, xs + dVis*cos(a1), xs + dVis*cos(a2)], ...
                   'YData', [ys, ys + dVis*sin(a1), ys + dVis*sin(a2)]);
        if distCm(k) <= 90, set(coneH, 'FaceColor', [0.9 0.2 0.2]);
        else,               set(coneH, 'FaceColor', [0.2 0.8 0.2]); end
        title(ax, sprintf('t = %5.2f s | Lane = %d | dist = %5.1f cm | v = %.2f m/s | EKF err = %.1f mm', ...
            t_50(k), lane(k), distCm(k), v_tr(k), pos_err(k)*1000));
        drawnow;
    end
end
