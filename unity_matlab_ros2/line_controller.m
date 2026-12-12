function [cmd, cs, done, info] = line_controller(z, cs, c)
% LINE_CONTROLLER  Follow the straight line P0 -> P1 and stop at P1.
%   z    = plant state [X; Y; theta; v; w; ...]
%   cs   = controller memory [I_err; prev_err; prev_vcmd]  (start with zeros(3,1))
%   cmd  = [v_cmd; w_cmd]
%   done = 1 when the robot has stopped at the end of the line
%   info = [s; e; togo]  along-track distance, cross-track error, distance to go
% Called every c.dt_ctrl seconds. No persistent variables, so it works the same
% in a MATLAB loop and inside a Simulink MATLAB Function block.

X = z(1); Y = z(2); th = z(3); v = z(4); w = z(5);

% ---- line geometry
d    = c.P1 - c.P0;
L    = sqrt(d(1)^2 + d(2)^2);
u    = d/L;                     % unit vector along the line
nrm  = [-u(2); u(1)];           % unit normal (left of the line)
rel  = [X; Y] - c.P0;
s    = u(1)*rel(1) + u(2)*rel(2);       % distance travelled along line
e    = nrm(1)*rel(1) + nrm(2)*rel(2);   % cross-track error (+ = left)
togo = L - s;

% ---- speed profile: accelerate, cruise, decelerate, stop
if togo <= c.stop_tol
    v_tgt = 0;
else
    v_tgt = min([c.v_ref, sqrt(2*c.a_dec*togo), c.k_stop*togo]);
end
v_cmd = min(v_tgt, cs(3) + c.a_acc*c.dt_ctrl);   % accel limit
v_cmd = max(v_cmd, 0);

% ---- steering: lookahead point on the (extended) line
tgt   = c.P0 + u*(s + c.Ld);
alpha = atan2(tgt(2) - Y, tgt(1) - X) - th;
alpha = mod(alpha + pi, 2*pi) - pi;               % wrap to [-pi, pi)

I = cs(1);
if c.mode == 1
    % Pure pursuit: curvature kappa = 2 sin(alpha)/Ld
    w_cmd = 2*v_cmd*sin(alpha)/c.Ld;
else
    % PID on heading error to the lookahead point
    I     = min(max(I + alpha*c.dt_ctrl, -1), 1); % anti-windup
    D     = (alpha - cs(2))/c.dt_ctrl;
    w_cmd = c.Kp*alpha + c.Ki*I + c.Kd*D;
    v_cmd = v_cmd*max(cos(alpha), 0);
end
if v_cmd == 0
    w_cmd = 0; I = 0;
end
w_cmd = min(max(w_cmd, -c.w_max), c.w_max);

cmd  = [v_cmd; w_cmd];
cs   = [I; alpha; v_cmd];
done = double(v_tgt == 0 && abs(v) < 0.005 && abs(w) < 0.01);
info = [s; e; togo];
end
