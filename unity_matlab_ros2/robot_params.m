function [p, c] = robot_params()
% ROBOT_PARAMS  All parameters for the 4-wheel skid-steer robot.
% Used by BOTH robot_line_sim.m (MATLAB) and build_robot_simulink.m (Simulink).
% Everything is numeric so the structs can be used inside Simulink
% MATLAB Function blocks.

%% ---------------- Robot (plant) ----------------
p.r       = 0.04;    % wheel radius [m]                 (given)
p.B       = 0.28;    % axle length / track width [m]    (given)
p.a       = 0.25;    % wheelbase front-rear [m]         (ASSUMED - measure)
p.m       = 2.5;     % mass [kg]                        (ASSUMED - weigh)
p.Iz      = p.m*(p.a^2 + p.B^2)/12;   % yaw inertia [kg m^2]
p.g       = 9.81;
p.bv      = 0.5;     % linear viscous friction [N/(m/s)]
p.bw      = 0.05;    % rotational viscous friction [N m/(rad/s)]
p.mu_lat  = 0.3;     % lateral friction coeff (skid-steer turning resistance)
p.tau_max = 0.6;     % max torque per wheel [N m]
p.Kp_w    = 0.05;    % wheel-speed PI gains (inner loop)
p.Ki_w    = 0.8;

%% ---------------- Task / controller ----------------
c.mode    = 1;       % 1 = pure pursuit, 2 = PID (heading)
c.P0      = [0; 0];  % line start [m]
c.P1      = [10; 0]; % line end   [m]   -> 10 m straight line
c.v_ref   = 0.4;     % cruise speed [m/s]
c.a_acc   = 0.5;     % accel limit on speed command [m/s^2]
c.a_dec   = 0.3;     % decel used for the stopping profile [m/s^2]
c.k_stop  = 1.5;     % final-approach gain (v = k_stop * distance-to-go)
c.stop_tol= 0.005;   % stop when this close to the end [m]
c.w_max   = 2.0;     % yaw-rate command limit [rad/s]
c.Ld      = 0.4;     % pure pursuit lookahead [m]
c.Kp      = 3.0;     % heading PID
c.Ki      = 0.2;
c.Kd      = 0.1;

%% ---------------- Simulation ----------------
c.dt      = 1e-3;    % integration / logging step [s]
c.dt_ctrl = 0.02;    % controller sample time [s] (50 Hz)
c.T_end   = 60;      % safety max time [s]
% initial pose [X; Y; theta]. Try [0; 0.2; deg2rad(15)] to see it converge.
c.pose0   = [0; 0; 0];
% full plant state z = [X; Y; theta; v; w; intL; intR]
c.z0      = [c.pose0; 0; 0; 0; 0];

%% ---------------- Simulated sensors (for your state estimator) -------
c.sig_enc  = 0.2;    % encoder wheel-speed noise std [rad/s]
c.sig_gyro = 0.01;   % gyro yaw-rate noise std [rad/s]
end
