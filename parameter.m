%% SIMPLIFIED TYRE DYNAMICS V1.1 - PARAMETER INITIALISATION
% MATLAB R2024b
% Bidirectional longitudinal/lateral tests and combined-slip saturation.
% Run this script, then the builder, then the simulation/plotting script.
% This script does NOT automatically run the simulation.

clearvars;
clc;

%% 1. MODEL AND SOLVER SETTINGS
MODEL_NAME = 'Simplified_Tyre_Dynamics_V11';
SIM_START_TIME = 0;
SIM_STOP_TIME = 38;
SOLVER_TYPE = 'ode45';
MAX_STEP_SIZE = 0.01;

%% 2. TYRE PARAMETERS (illustrative; calibrate against measured tyre data)
Re = 0.31;                  % Effective rolling radius [m]
mu = 1.00;                  % Road friction coefficient [-]
C_KAPPA = 10;               % Longitudinal slip shape factor [-]
C_ALPHA = 5;                % Lateral slip shape factor [-]
V_MIN = 0.5;                % Low-speed denominator protection [m/s]
FZ_NOMINAL = 4000;          % Nominal single-tyre vertical load [N]

%% 3. TEST SCHEDULE
% 0-2 s    baseline
% 2-6 s    positive longitudinal slip (traction)
% 6-8 s    recovery
% 8-12 s   negative longitudinal slip (braking)
% 12-14 s  recovery
% 14-18 s  positive steering (left-turn input)
% 18-20 s  recovery
% 20-24 s  negative steering (right-turn input)
% 24-26 s  recovery
% 26-30 s  combined traction + cornering (designed to approach/exceed limit)
% 30-32 s  recovery
% 32-36 s  combined braking + cornering
% 36-38 s  recovery

dt = MAX_STEP_SIZE;
t = (SIM_START_TIME:dt:SIM_STOP_TIME)';

% Smooth raised-cosine transitions, avoiding discontinuous commands.
ramp = @(x,t0,t1) max(0,min(1,(x-t0)./(t1-t0)));
smoothRamp = @(x,t0,t1) 0.5-0.5*cos(pi*ramp(x,t0,t1));
pulse = @(x,t0,t1,t2,t3) smoothRamp(x,t0,t1).*(1-smoothRamp(x,t2,t3));

% Longitudinal slip command: positive traction, negative braking.
kappa_cmd = 0.20*pulse(t,2,3,5,6) ...
          - 0.20*pulse(t,8,9,11,12) ...
          + 0.18*pulse(t,26,27,29,30) ...
          - 0.18*pulse(t,32,33,35,36);

% Steering command: positive and negative steering tests.
delta_cmd = deg2rad(8)*pulse(t,14,15,17,18) ...
          - deg2rad(8)*pulse(t,20,21,23,24) ...
          + deg2rad(8)*pulse(t,26,27,29,30) ...
          + deg2rad(8)*pulse(t,32,33,35,36);

% Vehicle speed and lateral velocity.
Vx_profile = 20 + 0*t;      % Forward speed [m/s]
Vy_profile = 0 + 0*t;       % Lateral velocity in vehicle coordinates [m/s]

% Modest periodic load variation retained to exercise load sensitivity.
Fz_profile = FZ_NOMINAL .* (1 + 0.05*sin(2*pi*t/8));

% Select wheel speed to impose the commanded slip ratio using the same
% wheel-frame longitudinal velocity convention as the Simulink model.
Vxt_profile = Vx_profile.*cos(delta_cmd) + Vy_profile.*sin(delta_cmd);
omega_profile = (Vxt_profile .* (1+kappa_cmd)) ./ Re; % [rad/s]

%% 4. FROM WORKSPACE INPUTS
Vx_ts    = timeseries(Vx_profile,t);
Vy_ts    = timeseries(Vy_profile,t);
delta_ts = timeseries(delta_cmd,t);
omega_ts = timeseries(omega_profile,t);
Fz_ts    = timeseries(Fz_profile,t);

%% 5. DISPLAY SUMMARY
fprintf('\nSimplified tyre dynamics V1.1 parameters initialised.\n');
fprintf('Model: %s.slx\n',MODEL_NAME);
fprintf('Simulation: %.1f to %.1f s | max step %.4f s\n', ...
    SIM_START_TIME,SIM_STOP_TIME,MAX_STEP_SIZE);
fprintf('Re = %.3f m | mu = %.2f | nominal Fz = %.1f N\n', ...
    Re,mu,FZ_NOMINAL);
fprintf('Slip command range: %.3f to %.3f\n',min(kappa_cmd),max(kappa_cmd));
fprintf('Steering command range: %.2f to %.2f deg\n\n', ...
    min(rad2deg(delta_cmd)),max(rad2deg(delta_cmd)));
