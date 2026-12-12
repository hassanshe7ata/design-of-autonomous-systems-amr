%% run_ekf_verification.m
% Runs IMU_Model.slx (MCT443s Design of Autonomous Systems — EKF Verification),
% verifies IMU (100 Hz MPU-6050) and Wheel Encoders (50 Hz, X4 CPR=1980),
% and plots Ground Truth vs Uncompensated Gyro vs Pure Encoders vs 6-State EKF.

clear; clc; close all;

mdl = 'IMU_Model_EKF';
fprintf('Running %s.slx (15 s MCT443s Task 2 double lane-change)...\n', mdl);
t0 = tic;
simOut = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
fprintf('Simulation finished in %.2f s.\n\n', toc(t0));

%% Extract Logged Signals
logs   = simOut.logsout;
getSig = @(nm) double(squeeze(logs.getElement(nm).Values.Data));
t_sim  = logs.getElement('x_est').Values.Time;

x_tr   = getSig('x_true');      y_tr   = getSig('y_true');      th_tr  = getSig('theta_true');
v_tr   = getSig('v_true');      w_tr   = getSig('omega_true');
x_es   = getSig('x_est');       y_es   = getSig('y_est');       th_es  = getSig('theta_est');
v_es   = getSig('v_est');       w_es   = getSig('omega_est');   bg_es  = getSig('gyroBias_est');
gz     = getSig('gyroZ');
rpmL_t = getSig('rpmL_true');   rpmR_t = getSig('rpmR_true');
rpmL_m = getSig('rpmL_meas');   rpmR_m = getSig('rpmR_meas');
encNew = getSig('encoderNew');

r_wheel = 0.04;
b_track = 0.15;
dt      = 0.01;
true_bias_dps = 1.0;

%% Baseline Dead-Reckoning Comparisons (Uncompensated Gyro & Pure Encoders)
N = numel(t_sim);
x_g = zeros(N,1); y_g = zeros(N,1); th_g = zeros(N,1);
x_e = zeros(N,1); y_e = zeros(N,1); th_e = zeros(N,1);

for k = 1:N-1
    vL = rpmL_m(k) * (2*pi/60) * r_wheel;
    vR = rpmR_m(k) * (2*pi/60) * r_wheel;
    ve = 0.5 * (vR + vL);
    we = (vR - vL) / b_track;

    % Uncompensated Gyro + Encoder linear speed
    thm1    = th_g(k) + 0.5 * gz(k) * dt;
    x_g(k+1)  = x_g(k)  + ve * cos(thm1) * dt;
    y_g(k+1)  = y_g(k)  + ve * sin(thm1) * dt;
    th_g(k+1) = atan2(sin(th_g(k) + gz(k)*dt), cos(th_g(k) + gz(k)*dt));

    % Pure Encoder differential-drive odometry
    thm2    = th_e(k) + 0.5 * we * dt;
    x_e(k+1)  = x_e(k)  + ve * cos(thm2) * dt;
    y_e(k+1)  = y_e(k)  + ve * sin(thm2) * dt;
    th_e(k+1) = atan2(sin(th_e(k) + we*dt), cos(th_e(k) + we*dt));
end

%% Metrics
gyro_err  = gz - w_tr;
idxEnc    = find(encNew > 0.5);
pos_err   = hypot(x_es - x_tr, y_es - y_tr);
pos_err_g = hypot(x_g  - x_tr, y_g  - y_tr);
pos_err_e = hypot(x_e  - x_tr, y_e  - y_tr);
th_err    = rad2deg(atan2(sin(th_es - th_tr), cos(th_es - th_tr)));
th_err_g  = rad2deg(atan2(sin(th_g  - th_tr), cos(th_g  - th_tr)));
th_err_e  = rad2deg(atan2(sin(th_e  - th_tr), cos(th_e  - th_tr)));

fprintf('--- SENSOR VERIFICATION ---\n');
fprintf('IMU Gyro Z (100 Hz):  mean error = %.4f deg/s (bias = %.2f deg/s), std = %.4f deg/s\n', ...
    rad2deg(mean(gyro_err)), true_bias_dps, rad2deg(std(gyro_err)));
fprintf('Encoder L  ( 50 Hz):  RPM RMSE = %.3f RPM | Updates = %d\n', ...
    sqrt(mean((rpmL_m(idxEnc) - rpmL_t(idxEnc)).^2)), numel(idxEnc));
fprintf('Encoder R  ( 50 Hz):  RPM RMSE = %.3f RPM | Updates = %d\n\n', ...
    sqrt(mean((rpmR_m(idxEnc) - rpmR_t(idxEnc)).^2)), numel(idxEnc));

fprintf('--- EKF PERFORMANCE SUMMARY ---\n');
fprintf('Uncomp. Gyro + EncV:  Pos RMSE = %.4f m (Final = %.4f m) | Yaw RMSE = %.3f deg\n', ...
    sqrt(mean(pos_err_g.^2)), pos_err_g(end), sqrt(mean(th_err_g.^2)));
fprintf('Pure Encoder Only:    Pos RMSE = %.4f m (Final = %.4f m) | Yaw RMSE = %.3f deg\n', ...
    sqrt(mean(pos_err_e.^2)), pos_err_e(end), sqrt(mean(th_err_e.^2)));
fprintf('6-State EKF Fusion:   Pos RMSE = %.4f m (Final = %.4f m) | Yaw RMSE = %.3f deg\n', ...
    sqrt(mean(pos_err.^2)), pos_err(end), sqrt(mean(th_err.^2)));
fprintf('EKF Velocity RMSE:    v = %.4f m/s | omega = %.3f deg/s\n', ...
    sqrt(mean((v_es - v_tr).^2)), sqrt(mean(rad2deg(w_es - w_tr).^2)));
fprintf('Gyro Bias Estimate:   final = %.4f deg/s (true = %.4f deg/s)\n', ...
    rad2deg(bg_es(end)), true_bias_dps);

%% Plots
figure('Name', 'MCT443s EKF Verification', 'Position', [80 80 1250 820]);
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(x_tr, y_tr, 'k-',  'LineWidth', 2.0); hold on;
plot(x_g,  y_g,  'r:',  'LineWidth', 1.5);
plot(x_e,  y_e,  'b--', 'LineWidth', 1.3);
plot(x_es, y_es, 'g-',  'LineWidth', 1.6);
yline(-0.20, 'k--'); yline(0.20, 'k--'); yline(0.60, 'k--');
rectangle('Position', [3.85 -0.12 0.30 0.24], 'FaceColor', [0.85 0.3 0.3], 'EdgeColor', 'k');
rectangle('Position', [7.85  0.28 0.30 0.24], 'FaceColor', [0.85 0.3 0.3], 'EdgeColor', 'k');
grid on; xlim([-0.2 10.6]); ylim([-0.35 1.45]);
xlabel('X (m)'); ylabel('Y (m)');
title('2D Trajectory — MCT443s Task 2 Double Lane Change');
legend('Ground Truth', 'Uncomp. Gyro + Enc V', 'Pure Encoders', '6-State EKF', 'Location', 'northwest');

nexttile;
plot(t_sim, pos_err_g, 'r:',  'LineWidth', 1.5); hold on;
plot(t_sim, pos_err_e, 'b--', 'LineWidth', 1.3);
plot(t_sim, pos_err,   'g-',  'LineWidth', 1.8);
grid on;
xlabel('Time (s)'); ylabel('Position Error (m)');
title('Euclidean Position Error vs Time');
legend('Uncomp. Gyro', 'Pure Encoders', '6-State EKF', 'Location', 'northwest');

nexttile;
plot(t_sim, rad2deg(th_tr), 'k-',  'LineWidth', 2.0); hold on;
plot(t_sim, rad2deg(th_g),  'r:',  'LineWidth', 1.5);
plot(t_sim, rad2deg(th_es), 'g--', 'LineWidth', 1.6);
grid on;
xlabel('Time (s)'); ylabel('Heading \theta (deg)');
title('Heading Estimation Comparison');
legend('Ground Truth', 'Uncomp. Gyro', '6-State EKF', 'Location', 'southwest');

nexttile;
plot(t_sim, ones(size(t_sim))*true_bias_dps, 'k--', 'LineWidth', 1.6); hold on;
plot(t_sim, rad2deg(bg_es), 'b-', 'LineWidth', 1.8);
grid on;
xlabel('Time (s)'); ylabel('Gyro Z Bias (deg/s)');
title('Online Gyroscope Bias Estimation');
legend('True Bias (1.0 deg/s)', 'EKF Estimated Bias', 'Location', 'southeast');

sgtitle('IMU\_Model\_EKF.slx — Fixed IMU/Encoders & 6-State EKF Verification');
