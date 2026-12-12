%% ROBOT_LINE_SIM  Drive 10 m along a straight line and stop (pure MATLAB).
% Logs vx, vy, theta (and more) at EVERY integration step (c.dt = 1 ms) and
% saves them to robot_line_log.mat / .csv for your state estimator.
% Needs in the same folder: robot_params.m, robot_plant.m, line_controller.m
clear; clc; close all;

[p, c] = robot_params();
% c.mode = 2;                 % uncomment to use the PID controller
% c.pose0 = [0; 0.2; deg2rad(15)]; c.z0(1:3) = c.pose0;  % start off the line

rng(1);                       % repeatable sensor noise
N     = round(c.T_end/c.dt);
nCtrl = round(c.dt_ctrl/c.dt);
z     = c.z0;
cs    = zeros(3,1);
cmd   = [0; 0];
info  = [0; 0; 0];
done  = 0;
L     = nan(N, 17);

for k = 1:N
    t = (k-1)*c.dt;

    % ---- controller at 50 Hz
    if mod(k-1, nCtrl) == 0
        [cmd, cs, done, info] = line_controller(z, cs, c);
    end

    % ---- outputs at this step (BEFORE integrating -> t matches state)
    [~, tau] = robot_plant(z, cmd, p);
    th = z(3); v = z(4); w = z(5);
    vx = v*cos(th);  vy = v*sin(th);
    wL = (v - w*p.B/2)/p.r;  wR = (v + w*p.B/2)/p.r;
    % simulated noisy sensors
    encL = wL + c.sig_enc*randn;  encR = wR + c.sig_enc*randn;
    gyro = w  + c.sig_gyro*randn;

    L(k,:) = [t z(1) z(2) th vx vy v w wL wR tau(1) tau(2) info(2) ...
              encL encR gyro done];

    if done, L = L(1:k,:); break; end

    % ---- integrate one step (RK4)
    k1 = robot_plant(z,             cmd, p);
    k2 = robot_plant(z + c.dt/2*k1, cmd, p);
    k3 = robot_plant(z + c.dt/2*k2, cmd, p);
    k4 = robot_plant(z + c.dt*k3,   cmd, p);
    z  = z + c.dt/6*(k1 + 2*k2 + 2*k3 + k4);
    z(3) = mod(z(3) + pi, 2*pi) - pi;
end

%% ---- table of outputs, every step
T = array2table(L, 'VariableNames', {'t','X','Y','theta','vx','vy','v','w', ...
    'wL','wR','tauL','tauR','cross_track','enc_L','enc_R','gyro','done'});
save('robot_line_log.mat', 'T', 'p', 'c');
writetable(T, 'robot_line_log.csv');
fprintf('Stopped at t = %.2f s, position (%.4f, %.4f) m, end error %.4f m\n', ...
    T.t(end), T.X(end), T.Y(end), norm([T.X(end); T.Y(end)] - c.P1));
fprintf('Max |cross-track| = %.4f m.  %d rows saved (every %.0f ms).\n', ...
    max(abs(T.cross_track)), height(T), 1e3*c.dt);

%% ---- plots
figure('Name','Path');
plot([c.P0(1) c.P1(1)], [c.P0(2) c.P1(2)], 'k--', T.X, T.Y, 'b', 'LineWidth', 1.3);
axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]'); legend('line','robot');

figure('Name','vx vy theta');
subplot(3,1,1); plot(T.t, T.vx); grid on; ylabel('v_x [m/s]');
subplot(3,1,2); plot(T.t, T.vy); grid on; ylabel('v_y [m/s]');
subplot(3,1,3); plot(T.t, rad2deg(T.theta)); grid on; ylabel('\theta [deg]');
xlabel('t [s]');
