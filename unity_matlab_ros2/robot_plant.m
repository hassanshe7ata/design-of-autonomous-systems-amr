function [dz, tau] = robot_plant(z, cmd, p)
% ROBOT_PLANT  Dynamic model of the 4-wheel skid-steer robot + wheel PI loops.
%   z   = [X; Y; theta; v; w; intL; intR]
%         X,Y,theta : world pose          v : body forward speed [m/s]
%         w         : yaw rate [rad/s]    intL,intR : wheel PI integrators
%   cmd = [v_cmd; w_cmd]  from the path controller
%   dz  = time derivative of z,   tau = [tauL; tauR] torque per wheel [N m]

th = z(3); v = z(4); w = z(5);

% --- inverse kinematics: body command -> wheel speed references [rad/s]
wL_ref = (cmd(1) - cmd(2)*p.B/2)/p.r;
wR_ref = (cmd(1) + cmd(2)*p.B/2)/p.r;
% --- actual wheel speeds (no longitudinal slip assumed)
wL = (v - w*p.B/2)/p.r;
wR = (v + w*p.B/2)/p.r;

% --- wheel-speed PI controllers -> torque, saturated, anti-windup
eL = wL_ref - wL;   eR = wR_ref - wR;
tL_raw = p.Kp_w*eL + p.Ki_w*z(6);
tR_raw = p.Kp_w*eR + p.Ki_w*z(7);
tauL = min(max(tL_raw, -p.tau_max), p.tau_max);
tauR = min(max(tR_raw, -p.tau_max), p.tau_max);
dIL = eL*(tauL == tL_raw);      % stop integrating while saturated
dIR = eR*(tauR == tR_raw);

% --- rigid-body dynamics
FL = 2*tauL/p.r;                % 2 wheels per side
FR = 2*tauR/p.r;
Mr = p.mu_lat*p.m*p.g*(p.a/2)*tanh(w/0.05);   % skid turning resistance

v_dot = (FL + FR - p.bv*v)/p.m;
w_dot = ((FR - FL)*p.B/2 - p.bw*w - Mr)/p.Iz;

dz  = [v*cos(th);   % X_dot = vx (world)
       v*sin(th);   % Y_dot = vy (world)
       w;           % theta_dot
       v_dot;
       w_dot;
       dIL;
       dIR];
tau = [tauL; tauR];
end
