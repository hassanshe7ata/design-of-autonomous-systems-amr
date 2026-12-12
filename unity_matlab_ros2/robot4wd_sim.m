%% 4-Wheel Skid-Steer (Differential) Robot - Dynamic Model + Path Tracking
%  Outputs: world-frame vx, vy and heading theta
%  Controllers: 'purepursuit' or 'pid'  (choose below)
%
%  Structure (cascaded, like a real robot):
%    path -> [Pure Pursuit / PID] -> (v_ref, w_ref)
%         -> inverse kinematics -> left/right wheel speed refs
%         -> wheel PI speed loops -> wheel torques (saturated)
%         -> rigid-body DYNAMICS (mass, inertia, friction, skid moment)
%         -> v, w -> kinematics -> X, Y, theta, vx, vy
%
%  Requires MATLAB R2016b+ (local functions at the end of a script).
clear; clc; close all;

%% ===================== USER SETTINGS =====================================
controller = 'pid';     % 'purepursuit'  or  'pid'

%% ===================== ROBOT PARAMETERS ==================================
p.r     = 0.04;     % wheel radius [m]                (given)
p.B     = 0.28;     % axle length / track width [m]   (given)
p.a     = 0.25;     % wheelbase front-rear [m]        (ASSUMED - measure yours)
p.m     = 2.5;      % robot mass [kg]                 (ASSUMED)
p.Iz    = p.m*(p.a^2 + p.B^2)/12;   % yaw inertia [kg m^2] (box approx)
p.g     = 9.81;
p.bv    = 0.5;      % linear viscous friction [N/(m/s)]
p.bw    = 0.05;     % rotational viscous friction [N m/(rad/s)]
p.mu_lat= 0.3;      % lateral wheel friction coeff (skid-steer turning resistance)
p.tau_max = 0.6;    % max torque per wheel [N m]      (motor limit)

% Wheel speed PI loop (one per side; front+rear on a side get same torque)
p.Kp_w = 0.05;      % [N m /(rad/s)]
p.Ki_w = 0.8;       % [N m /rad]

%% ===================== SIMULATION SETTINGS ===============================
dt      = 1e-3;     % dynamics integration step [s]
dt_ctrl = 0.02;     % outer controller sample time [s] (50 Hz)
T_end   = 30;       % max sim time [s]
v_ref   = 0.4;      % cruise speed [m/s]
w_max   = 3.0;      % yaw-rate command limit [rad/s]

% Pure pursuit
Ld = 0.30;          % lookahead distance [m]

% Heading PID (used when controller = 'pid')
pid.Kp = 4.0;  pid.Ki = 0.3;  pid.Kd = 0.15;

%% ===================== REFERENCE PATH ====================================
xs = 0:0.01:4;
path = [xs; 0.5*sin(1.5*xs)]';      % N x 2 waypoints  (replace with yours)

%% ===================== INITIAL STATE =====================================
% state x = [X; Y; theta; v; w]   (v = body forward speed, w = yaw rate)
x = [0; -0.3; 0; 0; 0];

%% ===================== MAIN LOOP =========================================
N  = round(T_end/dt);
log = nan(N, 11);       % t X Y th vx vy v w tauL tauR cte
intL = 0; intR = 0;     % wheel PI integrators
pidI = 0; pidPrev = 0;  % heading PID memory
idx  = 1;               % nearest path index (searched forward only)
cmd  = [0 0];           % [v_cmd w_cmd]
nCtrl = round(dt_ctrl/dt);

for k = 1:N
    t = (k-1)*dt;

    % ---------- Outer loop (path tracking) at dt_ctrl ----------
    if mod(k-1, nCtrl) == 0
        [tgt, idx, cte] = lookahead_point(path, x(1:2), idx, Ld);
        alpha = wrapToPi_(atan2(tgt(2)-x(2), tgt(1)-x(1)) - x(3));

        switch lower(controller)
            case 'purepursuit'
                v_cmd = v_ref;
                kappa = 2*sin(alpha)/Ld;          % path curvature
                w_cmd = v_cmd*kappa;
            case 'pid'
                pidI  = pidI + alpha*dt_ctrl;
                pidI  = max(min(pidI, 1), -1);    % anti-windup
                dErr  = (alpha - pidPrev)/dt_ctrl;
                pidPrev = alpha;
                w_cmd = pid.Kp*alpha + pid.Ki*pidI + pid.Kd*dErr;
                v_cmd = v_ref*max(cos(alpha), 0); % slow down on big errors
            otherwise
                error('controller must be ''purepursuit'' or ''pid''');
        end
        w_cmd = max(min(w_cmd, w_max), -w_max);

        % stop at end of path
        if idx >= size(path,1)-1 && norm(path(end,:)' - x(1:2)) < 0.05
            v_cmd = 0; w_cmd = 0;
        end
        cmd = [v_cmd w_cmd];
    end

    % ---------- Inverse kinematics: body -> wheel speeds ----------
    wL_ref = (cmd(1) - cmd(2)*p.B/2)/p.r;    % [rad/s]
    wR_ref = (cmd(1) + cmd(2)*p.B/2)/p.r;
    wL = (x(4) - x(5)*p.B/2)/p.r;            % actual (no longitudinal slip)
    wR = (x(4) + x(5)*p.B/2)/p.r;

    % ---------- Wheel speed PI -> torque per wheel ----------
    eL = wL_ref - wL;   eR = wR_ref - wR;
    tauL = p.Kp_w*eL + p.Ki_w*intL;
    tauR = p.Kp_w*eR + p.Ki_w*intR;
    % saturate + conditional anti-windup
    tauLs = max(min(tauL, p.tau_max), -p.tau_max);
    tauRs = max(min(tauR, p.tau_max), -p.tau_max);
    if tauLs == tauL, intL = intL + eL*dt; end
    if tauRs == tauR, intR = intR + eR*dt; end

    % ---------- Dynamics (RK4) ----------
    u = [tauLs; tauRs];
    k1 = robot_dynamics(x,          u, p);
    k2 = robot_dynamics(x + dt/2*k1, u, p);
    k3 = robot_dynamics(x + dt/2*k2, u, p);
    k4 = robot_dynamics(x + dt*k3,   u, p);
    x  = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    x(3) = wrapToPi_(x(3));

    % ---------- Outputs ----------
    vx = x(4)*cos(x(3));         % world-frame velocity
    vy = x(4)*sin(x(3));
    log(k,:) = [t x(1) x(2) x(3) vx vy x(4) x(5) tauLs tauRs cte];

    if cmd(1) == 0 && abs(x(4)) < 1e-3 && idx >= size(path,1)-1
        log = log(1:k,:); break;
    end
end

%% ===================== PLOTS =============================================
t = log(:,1);
figure('Name','Trajectory');
plot(path(:,1), path(:,2), 'k--', 'LineWidth', 1.2); hold on;
plot(log(:,2), log(:,3), 'b', 'LineWidth', 1.5);
plot(log(1,2), log(1,3), 'go', 'MarkerFaceColor','g');
axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]');
legend('reference','robot','start'); title(['Tracking - ' controller]);

figure('Name','States');
subplot(4,1,1); plot(t, log(:,5)); grid on; ylabel('v_x [m/s]');
subplot(4,1,2); plot(t, log(:,6)); grid on; ylabel('v_y [m/s]');
subplot(4,1,3); plot(t, rad2deg(log(:,4))); grid on; ylabel('\theta [deg]');
subplot(4,1,4); plot(t, log(:,11)); grid on; ylabel('cross-track [m]');
xlabel('t [s]');

figure('Name','Wheel torques');
plot(t, log(:,9), t, log(:,10)); grid on;
legend('\tau_L','\tau_R'); xlabel('t [s]'); ylabel('torque per wheel [N m]');

fprintf('Final time %.2f s | RMS cross-track %.4f m | max %.4f m\n', ...
    t(end), sqrt(mean(log(:,11).^2)), max(abs(log(:,11))));

%% ===================== LOCAL FUNCTIONS ===================================
function dx = robot_dynamics(x, u, p)
% Dynamic model of a 4-wheel skid-steer robot.
% x = [X; Y; theta; v; w],  u = [tauL; tauR]  (torque PER WHEEL, 2 wheels/side)
th = x(3); v = x(4); w = x(5);
FL = 2*u(1)/p.r;                 % traction force, left side  (2 wheels)
FR = 2*u(2)/p.r;                 % traction force, right side (2 wheels)

% Lateral-skid resistive moment while turning (smoothed Coulomb friction):
% each of 4 wheels slides sideways at lever arm a/2 with normal load mg/4
Mr = p.mu_lat*p.m*p.g*(p.a/2)*tanh(w/0.05);

v_dot = (FL + FR - p.bv*v)/p.m;
w_dot = ((FR - FL)*p.B/2 - p.bw*w - Mr)/p.Iz;

dx = [v*cos(th);                 % X_dot  = vx (world)
      v*sin(th);                 % Y_dot  = vy (world)
      w;                         % theta_dot
      v_dot;
      w_dot];
end

function [tgt, idx, cte] = lookahead_point(path, pos, idx, Ld)
% nearest point (searching forward only) then walk ahead by Ld
N = size(path,1);
win = idx:min(idx+200, N);
d = vecnorm(path(win,:) - pos', 2, 2);
[cte, j] = min(d);
idx = win(j);
k = idx;
while k < N && norm(path(k,:) - pos') < Ld
    k = k + 1;
end
tgt = path(k,:)';
end

function a = wrapToPi_(a)
a = mod(a + pi, 2*pi) - pi;
end
