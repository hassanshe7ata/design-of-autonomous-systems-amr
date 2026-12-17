%% BUILD_ROBOT_SIMULINK  Builds robot_line_model.slx, runs it, logs vx vy theta.
% Run this script from the folder that contains robot_params.m, robot_plant.m
% and line_controller.m. It creates the Simulink model automatically (re-run it
% after changing robot_params.m), then simulates and saves the log.
%
% Model layout:
%   States (Integrator, z) --> Plant (MATLAB Fcn: dz = robot_plant) --> States
%   States --> Zero-Order Hold (50 Hz) --> Controller (line_controller) --> Plant
%   Controller 'done' --> Stop Simulation
%   States --> Outputs (vx, vy, theta) --> To Workspace + Scope
clear; clc;

[p, c] = robot_params();   % p and c must be in the base workspace (used by blocks)
% c.mode = 2;              % uncomment for PID

mdl = 'robot_line_model';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);

%% ---- solver: fixed step = logging step
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
    'FixedStep', num2str(c.dt), 'StopTime', num2str(c.T_end), ...
    'ReturnWorkspaceOutputs', 'on');
try, set_param(mdl, 'EnableMultiTasking', 'off'); catch, end
try, set_param(mdl, 'SolverMode', 'SingleTasking'); catch, end

%% ---- blocks
MF = 'simulink/User-Defined Functions/MATLAB Function';
TW = 'simulink/Sinks/To Workspace';

add_block(MF, [mdl '/Plant'],      'Position', [380 160 500 220]);
add_block('simulink/Continuous/Integrator', [mdl '/States'], ...
    'InitialCondition', mat2str(c.z0), 'Position', [560 170 600 210]);
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Sample'], ...
    'SampleTime', num2str(c.dt_ctrl), 'Position', [80 60 120 100]);
add_block(MF, [mdl '/Controller'], 'Position', [180 50 300 130]);
add_block('simulink/Sinks/Stop Simulation', [mdl '/Stop'], 'Position', [380 80 410 110]);
add_block(MF, [mdl '/Outputs'],    'Position', [680 260 800 340]);

add_block(TW, [mdl '/vx_log'],    'VariableName', 'vx',    'Position', [880 250 960 270]);
add_block(TW, [mdl '/vy_log'],    'VariableName', 'vy',    'Position', [880 290 960 310]);
add_block(TW, [mdl '/theta_log'], 'VariableName', 'theta', 'Position', [880 330 960 350]);
add_block(TW, [mdl '/state_log'], 'VariableName', 'state', 'Position', [680 180 760 200]);
add_block(TW, [mdl '/cmd_log'],   'VariableName', 'cmd',   'Position', [380 20 460 40]);
add_block(TW, [mdl '/info_log'],  'VariableName', 'info',  'Position', [380 120 460 140]);
add_block('simulink/Sinks/Scope', [mdl '/Scope'], 'NumInputPorts', '3', ...
    'Position', [880 380 920 440]);

tw = {'vx_log','vy_log','theta_log','state_log','cmd_log','info_log'};
for i = 1:numel(tw)
    set_param([mdl '/' tw{i}], 'SaveFormat', 'Timeseries', 'MaxDataPoints', 'inf');
end

%% ---- MATLAB Function block code
setMF([mdl '/Plant'], sprintf([ ...
    'function dz = plant(z, cmd, p)\n' ...
    '%% 4WD skid-steer dynamics + wheel PI loops (see robot_plant.m)\n' ...
    'dz = robot_plant(z, cmd, p);\n']), {'p'});

setMF([mdl '/Controller'], sprintf([ ...
    'function [cmd, done, info] = controller(z, c)\n' ...
    '%% Line following + stop (see line_controller.m). Runs at c.dt_ctrl.\n' ...
    'persistent cs\n' ...
    'if isempty(cs), cs = zeros(3,1); end\n' ...
    '[cmd, cs, done, info] = line_controller(z, cs, c);\n']), {'c'});

setMF([mdl '/Outputs'], sprintf([ ...
    'function [vx, vy, theta] = outputs(z)\n' ...
    '%% World-frame velocities and heading\n' ...
    'vx    = z(4)*cos(z(3));\n' ...
    'vy    = z(4)*sin(z(3));\n' ...
    'theta = mod(z(3) + pi, 2*pi) - pi;\n']), {});

%% ---- wiring
ln = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');
ln('Plant/1',      'States/1');
ln('States/1',     'Plant/1');
ln('States/1',     'Sample/1');
ln('Sample/1',     'Controller/1');
ln('Controller/1', 'Plant/2');
ln('Controller/1', 'cmd_log/1');
ln('Controller/2', 'Stop/1');
ln('Controller/3', 'info_log/1');
ln('States/1',     'Outputs/1');
ln('States/1',     'state_log/1');
ln('Outputs/1',    'vx_log/1');
ln('Outputs/2',    'vy_log/1');
ln('Outputs/3',    'theta_log/1');
ln('Outputs/1',    'Scope/1');
ln('Outputs/2',    'Scope/2');
ln('Outputs/3',    'Scope/3');

save_system(mdl);
fprintf('Model %s.slx built.\n', mdl);

%% ---- run and collect outputs at EVERY step
out = sim(mdl);

t   = out.vx.Time;
vx  = squeeze(out.vx.Data);
vy  = squeeze(out.vy.Data);
th  = squeeze(out.theta.Data);
Z   = squeeze(out.state.Data);   if size(Z,2) ~= 7, Z = Z.'; end
Ci  = squeeze(out.cmd.Data);     if size(Ci,2) ~= 2, Ci = Ci.'; end
In  = squeeze(out.info.Data);    if size(In,2) ~= 3, In = In.'; end
% controller signals are 50 Hz -> hold them onto the 1 ms time grid
Ci  = interp1(out.cmd.Time,  Ci, t, 'previous', 'extrap');
In  = interp1(out.info.Time, In, t, 'previous', 'extrap');

T = table(t, Z(:,1), Z(:,2), th, vx, vy, Z(:,4), Z(:,5), Ci(:,1), Ci(:,2), In(:,2), ...
    'VariableNames', {'t','X','Y','theta','vx','vy','v','w','v_cmd','w_cmd','cross_track'});
save('robot_line_simulink_log.mat', 'T', 'p', 'c');
writetable(T, 'robot_line_simulink_log.csv');
fprintf('Stopped at t = %.2f s, position (%.4f, %.4f) m. %d rows saved.\n', ...
    t(end), Z(end,1), Z(end,2), height(T));

figure('Name','Simulink: vx vy theta');
subplot(3,1,1); plot(t, vx); grid on; ylabel('v_x [m/s]');
subplot(3,1,2); plot(t, vy); grid on; ylabel('v_y [m/s]');
subplot(3,1,3); plot(t, rad2deg(th)); grid on; ylabel('\theta [deg]'); xlabel('t [s]');

%% ---- helper: put code into a MATLAB Function block, mark parameters
function setMF(blk, code, params)
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = code;
for i = 1:numel(params)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', params{i});
    if isempty(d)
        d = Stateflow.Data(ch);
        d.Name = params{i};
    end
    d.Scope = 'Parameter';    % taken from base workspace, not an input port
end
end
