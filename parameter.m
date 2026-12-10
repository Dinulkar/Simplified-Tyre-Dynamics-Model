%% TYRE DYNAMICS AND THERMAL MODEL - PARAMETER INITIALISATION
% MATLAB R2024b
% Run this script before simulating Tyre_Dynamics_Thermal_Model.slx.
%
% IMPORTANT:
% 1) These are illustrative baseline values for model development.
% 2) This script creates variables in the MATLAB base workspace.
% 3) A Simulink Constant/Gain/Integrator block must refer to the matching
%    variable name for that variable to control the block.
% 4) Top-level Inports still need signal sources (e.g. Constant blocks,
%    From Workspace, or an external test harness). Workspace variables
%    do not automatically drive Inports.
% 5) The traction-circle slide parameters are retained as named parameters;
%    confirm the intended scale factors against the slide definitions.

clearvars -except ans;
clc;

%% 1. MODEL AND SIMULATION SETTINGS
MODEL_NAME = 'Tyre_Dynamics_Thermal_Model.slx';
SIM_START_TIME = 0;
SIM_STOP_TIME = 20;
SOLVER_TYPE = 'ode45';
MAX_STEP_SIZE = 1e-3;

%% 2. EXTERNAL TYRE / VEHICLE INPUTS
% Single-tyre test condition
Fz = 4000;                 % Vertical tyre load [N]
Vx = 20;                   % Longitudinal vehicle velocity [m/s]
Vy = 0.5;                  % Lateral vehicle velocity [m/s]
delta = deg2rad(3);        % Wheel steer angle [rad]
omega = 65;                % Wheel angular velocity [rad/s]
Re = 0.31;                 % Effective rolling radius [m]
Tamb = 25;                 % Ambient temperature [deg C]
Qin = 0;                   % Initial externally supplied heat input [W]
T_initial = 30;            % Initial tyre temperature [deg C]

%% 3. SLIP KINEMATICS
V_MIN = 0.5;               % Low-speed denominator protection [m/s]
KAPPA_INITIAL = 0;
ALPHA_INITIAL = 0;

%% 4. PURE-SLIP FORCE MODEL
C_KAPPA = 10;              % Longitudinal tanh shape factor [-]
C_ALPHA = 5;               % Lateral tanh shape factor [-]
% Force equations:
% Fx = mu * Fz * tanh(C_KAPPA*kappa)
% Fy = -mu * Fz * tanh(C_ALPHA*alpha)

%% 5. LOAD-DEPENDENT TRACTION CIRCLE
% Quadratic model: TC_RAD = ka*(1-kb*Fz)*Fz
ka = 2;
kb = 5e-5;                 % [1/N]
FZ_PEAK_QUADRATIC = 1/(2*kb);

% Tanh model:
% TC_RAD = sf_TANH_MU*ka*tanh(Fz/(sf_TANH_FZ*L_OPT))
sf_TANH_MU = 1;
sf_TANH_FZ = 1;
L_OPT = 10000;             % Reference load [N], provisional baseline
TRACTION_MODEL = 1;        % 1 = tanh active; 2 = quadratic active

%% 6. CONTACT PATCH AND PRESSURE
PATCH_LENGTH = 0.14;       % Contact length [m]
PATCH_WIDTH = 0.18;        % Contact width [m]
PATCH_HALF_LENGTH = PATCH_LENGTH/2;
PATCH_AREA = PATCH_LENGTH*PATCH_WIDTH;
PATCH_X = linspace(-PATCH_HALF_LENGTH, PATCH_HALF_LENGTH, 50);
% Parabolic pressure profile:
% p(x) = P_MAX*(1-(x/PATCH_HALF_LENGTH)^2)
P_MAX = 3*Fz/(2*PATCH_LENGTH*PATCH_WIDTH);

%% 7. BRUSH TYRE MODEL
N_BRISTLES = 50;
BRISTLE_KX = 20000;        % Longitudinal bristle stiffness [N/m]
BRISTLE_KY = 20000;        % Lateral bristle stiffness [N/m]
BRISTLE_MU = 1.0;          % Local friction coefficient [-]
BRISTLE_POSITION = linspace(0, PATCH_LENGTH, N_BRISTLES);
BRISTLE_NORMAL_WEIGHT = ones(1,N_BRISTLES)/N_BRISTLES;

%% 8. VISCOELASTIC MODEL
VISCO_KX = 20000;          % Longitudinal stiffness [N/m]
VISCO_KY = 20000;          % Lateral stiffness [N/m]
VISCO_CX = 100;            % Longitudinal damping [N*s/m]
VISCO_CY = 100;            % Lateral damping [N*s/m]

%% 9. TRANSIENT STICK-SLIP MODEL
TRANSIENT_K = 20000;       % Bristle stiffness [N/m]
TRANSIENT_C = 100;         % Bristle damping [N*s/m]
TRANSIENT_N_BRISTLES = N_BRISTLES;
TRANSIENT_V_MAX = 1;       % Slip-velocity ramp maximum [m/s]
TRANSIENT_RAMP_TIME = 1e-3;% Ramp duration [s]

%% 10. LUMPED THERMAL MODEL
C_TH = 12000;              % Thermal capacity [J/K]
H_TH = 25;                 % Heat transfer coefficient [W/K]
TAU_TH = C_TH/H_TH;        % Thermal time constant [s]
% dT/dt = (Qin - H_TH*(T-Tamb))/C_TH

%% 11. BASELINE CHECK VALUES (REFERENCE ONLY)
% Slip kinematics reference for the baseline inputs:
VXT_REFERENCE = Vx*cos(delta) + Vy*sin(delta);
VYT_REFERENCE = -Vx*sin(delta) + Vy*cos(delta);
KAPPA_REFERENCE = (Re*omega - VXT_REFERENCE) / ...
                  max(abs(VXT_REFERENCE), V_MIN);
ALPHA_REFERENCE = atan2(VYT_REFERENCE, VXT_REFERENCE);

%% 12. DISPLAY SUMMARY
fprintf('\nTyre model parameters initialised.\n');
fprintf('Model: %s\n', MODEL_NAME);
fprintf('Fz = %.1f N (single-tyre vertical load)\n', Fz);
fprintf('Vx = %.2f m/s | Vy = %.2f m/s\n', Vx, Vy);
fprintf('delta = %.2f deg | omega = %.2f rad/s | Re = %.3f m\n', ...
    rad2deg(delta), omega, Re);
fprintf('Reference kappa = %.6f\n', KAPPA_REFERENCE);
fprintf('Reference alpha = %.4f deg\n', rad2deg(ALPHA_REFERENCE));
fprintf('Patch area = %.5f m^2 | Pmax = %.1f Pa\n', PATCH_AREA, P_MAX);
fprintf('Thermal time constant = %.1f s\n\n', TAU_TH);

%% 13. OPTIONAL SIMULATION CONFIGURATION
% Apply solver settings manually or uncomment after confirming the model
% name and solver compatibility:
% set_param(MODEL_NAME, 'StartTime', num2str(SIM_START_TIME));
% set_param(MODEL_NAME, 'StopTime', num2str(SIM_STOP_TIME));
% set_param(MODEL_NAME, 'Solver', SOLVER_TYPE);
% set_param(MODEL_NAME, 'MaxStep', num2str(MAX_STEP_SIZE));
