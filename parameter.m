%% PARAMETER.M - PRE-SIMULATION ENGINEERING PARAMETER CALCULATIONS
% Run this script before the model builder:
%   manoeuvreMode = 'steering'; parameter
%   manoeuvreMode = 'acceleration'; parameter
%   manoeuvreMode = 'braking'; parameter
%
% This file calculates the engineering values and selected driver profiles.
% The builder copies the resulting variables into the Simulink Model
% Workspace. The generated SLX therefore does not depend on this file.

% Select a test before running this script, for example:
%   manoeuvreMode = 'acceleration'; parameter
%   manoeuvreMode = 'steering';     parameter
%   manoeuvreMode = 'braking';      parameter
% If no selection exists, use the steering test by default.
if ~exist('manoeuvreMode','var') || isempty(manoeuvreMode)
    selectedManoeuvre = 'steering';
else
    selectedManoeuvre = lower(strtrim(char(manoeuvreMode)));
end
clearvars -except selectedManoeuvre
manoeuvreMode = selectedManoeuvre;

validModes = {'acceleration','steering','braking'};
if ~any(strcmp(manoeuvreMode,validModes))
    error('Unknown manoeuvreMode "%s". Choose acceleration, steering, or braking.', manoeuvreMode);
end

%% Vehicle parameters
m       = 1500;          % vehicle mass [kg]
Iz      = 2500;          % yaw moment of inertia [kg m^2]
lf      = 1.20;          % CG to front axle [m]
lr      = 1.50;          % CG to rear axle [m]
L       = lf + lr;       % wheelbase [m]
tf      = 1.60;          % front track [m]
tr      = 1.58;          % rear track [m]
hCG     = 0.55;          % CG height [m]
g       = 9.81;          % gravity [m/s^2]

%% Wheel parameters
R       = 0.31;          % effective rolling radius [m]
Jw      = 1.20;          % wheel rotational inertia [kg m^2]
omega0  = 15/R;          % initial wheel angular speed [rad/s]

%% Tyre parameters - illustrative starting values
muRoad  = 1.00;          % road friction coefficient [-]
sigmaX  = 0.80;          % longitudinal relaxation length [m]
sigmaY  = 1.20;          % lateral relaxation length [m]

% Pacejka pure-slip coefficients
Bx = 12.0; Cx = 1.65; Dx = 1.0; Ex = 0.50;
By = 8.0;  Cy = 1.30; Dy = 1.0; Ey = -1.60;

% Camber angles [rad]
gammaFL = -deg2rad(1.5);
gammaFR =  deg2rad(1.5);
gammaRL = -deg2rad(1.0);
gammaRR =  deg2rad(1.0);
Kcamber = 0.15;          % camber thrust scale

%% Environment and resistance
rhoAir = 1.225;          % air density [kg/m^3]
CdA    = 0.65;           % drag coefficient x frontal area [m^2]
Crr    = 0.012;          % rolling resistance coefficient [-]

%% Actuators
TdriveMax = 2200;        % total drive torque [Nm]
TbrakeMax = 6000;        % total brake torque [Nm]
frontDriveShare = 0.50;
frontBrakeShare = 0.60;
deltaMax = deg2rad(5);

%% Initial conditions and simulation
u0 = 15;                 % initial longitudinal velocity [m/s]
v0 = 0;                  % initial lateral velocity [m/s]
r0 = 0;                  % initial yaw rate [rad/s]
stopTime = 30;           % simulation stop time [s]
maxStep = 0.002;         % maximum solver step [s]
Vmin = 0.5;              % low-speed denominator protection [m/s]

%% Lookup tables for native 1-D Lookup Table blocks
kappaBP = linspace(-1.5,1.5,601);
alphaBP = linspace(-0.8,0.8,601);
FxNormTable = pacejkaMF(Bx,Cx,Dx,Ex,kappaBP);
FyNormTable = -pacejkaMF(By,Cy,Dy,Ey,alphaBP);

%% Selectable driver manoeuvre profiles - From Workspace blocks
% Select one test by setting manoeuvreMode before running parameter.m:
%   'acceleration' : straight-line throttle ramp, no steering/braking
%   'steering'     : constant light throttle with a smooth two-sided sine steer
%   'braking'      : build speed, release throttle, then apply/release brakes
%
% All transitions use smoothstep ramps to avoid command discontinuities.
profileTime = (0:0.01:stopTime)';
throttle = zeros(size(profileTime));
steering = zeros(size(profileTime));
brake = zeros(size(profileTime));

switch manoeuvreMode
    case 'acceleration'
        % Straight-line acceleration with a smooth throttle application.
        accelThrottle = 0.35;
        throttle = accelThrottle .* smoothstep01((profileTime-0.5)./1.0) .* ...
            (1 - smoothstep01((profileTime-20.0)./1.0));

    case 'steering'
        % Constant modest propulsion while applying two-sided sinusoidal steer.
        steerThrottle = 0.22;
        steeringAmplitude = 0.60 * deltaMax;  % 3 deg for a 5 deg deltaMax
        throttle = steerThrottle .* smoothstep01((profileTime-0.5)./1.0) .* ...
            (1 - smoothstep01((profileTime-22.0)./1.0));

        steerStart = 4.0;
        steerEnd = 20.0;
        steerPeriod = 8.0;
        steerEnvelope = smoothstep01((profileTime-steerStart)./0.75) .* ...
            (1 - smoothstep01((profileTime-(steerEnd-0.75))./0.75));
        steering = steeringAmplitude .* ...
            sin(2*pi*(profileTime-steerStart)./steerPeriod) .* steerEnvelope;

    case 'braking'
        % Build speed first, release drive, then apply a controlled brake pulse.
        brakeTestThrottle = 0.25;
        brakeTestLevel = 0.25;
        throttle = brakeTestThrottle .* smoothstep01((profileTime-0.5)./0.8) .* ...
            (1 - smoothstep01((profileTime-4.5)./0.6));
        brake = brakeTestLevel .* smoothstep01((profileTime-5.0)./0.8) .* ...
            (1 - smoothstep01((profileTime-9.0)./0.8));
end

throttleProfile = timeseries(throttle,profileTime);
steeringProfile = timeseries(steering,profileTime);
brakeProfile    = timeseries(brake,profileTime);

fprintf('Selected manoeuvre: %s\n', manoeuvreMode);
fprintf('Peak throttle: %.3f | Peak steer: %.3f deg | Peak brake: %.3f\n', ...
    max(throttle), rad2deg(max(abs(steering))), max(brake));

%% Initial normal loads (static reference values)
FzFrontStatic = m*g*lr/L/2;
FzRearStatic  = m*g*lf/L/2;

%% Simplified roll-stiffness distribution and normal-load floor
frontRollShare = 0.55;
rearRollShare  = 1 - frontRollShare;
FzMin          = 50;       % minimum contact normal load per tyre [N]

%% Sprung-body suspension pitch and roll dynamics
% Two rotational DOFs: pitch about the lateral axis and roll about the
% longitudinal axis. These are illustrative starting values; replace them
% with measured vehicle/suspension data before quantitative use.
mSprung = 1350;             % sprung body mass [kg]
hSprung = 0.55;              % CG height above effective pitch/roll axes [m]

Ipitch = 2600;               % sprung-body pitch inertia [kg m^2]
Iroll  = 650;                % sprung-body roll inertia [kg m^2]

kPitch = 220000;             % effective pitch stiffness [Nm/rad]
cPitch = 16800;              % effective pitch damping [Nms/rad]
kRoll  = 65000;              % effective roll stiffness [Nm/rad]
cRoll  = 4550;               % effective roll damping [Nms/rad]

pitch0 = 0;                  % initial pitch angle [rad]
pitchRate0 = 0;              % initial pitch rate [rad/s]
roll0 = 0;                   % initial roll angle [rad]
rollRate0 = 0;               % initial roll rate [rad/s]

zetaPitch = cPitch/(2*sqrt(Ipitch*kPitch));
zetaRoll  = cRoll /(2*sqrt(Iroll*kRoll));
wnPitch   = sqrt(kPitch/Ipitch); % undamped natural frequency [rad/s]
wnRoll    = sqrt(kRoll/Iroll);   % undamped natural frequency [rad/s]

%% Load-sensitive tyre peak-force law
% Fpeak = muRoad*FzRef*(Fz/FzRef)^q.
% q<1 represents the reduction of effective friction coefficient as load rises.
% These are illustrative values; identify qX/qY from measured tyre data.
FzRef = m*g/4;              % reference wheel load [N]
loadSensitivityX = 0.90;    % longitudinal peak-force exponent [-]
loadSensitivityY = 0.90;    % lateral peak-force exponent [-]
loadSensitivityMu = 0.90;   % friction-envelope exponent [-]
FzRatioBP = linspace(0,2.5,251);
FxLoadEquivalentTable = FzRef .* (FzRatioBP.^loadSensitivityX);
FyLoadEquivalentTable = FzRef .* (FzRatioBP.^loadSensitivityY);
FzAvailableEquivalentTable = FzRef .* (FzRatioBP.^loadSensitivityMu);

%% Bundle values for the builder to embed in the Model Workspace
modelParameters = struct;
names = {'m','Iz','lf','lr','L','tf','tr','hCG','g','R','Jw','omega0', ...
    'muRoad','sigmaX','sigmaY','Bx','Cx','Dx','Ex','By','Cy','Dy','Ey', ...
    'gammaFL','gammaFR','gammaRL','gammaRR','Kcamber','rhoAir','CdA','Crr', ...
    'TdriveMax','TbrakeMax','frontDriveShare','frontBrakeShare','deltaMax', ...
    'u0','v0','r0','stopTime','maxStep','Vmin','kappaBP','alphaBP', ...
    'FxNormTable','FyNormTable','throttleProfile','steeringProfile', ...
    'brakeProfile','FzFrontStatic','FzRearStatic', ...
    'frontRollShare','rearRollShare','FzMin','FzRef', ...
    'loadSensitivityX','loadSensitivityY','loadSensitivityMu','FzRatioBP', ...
    'FxLoadEquivalentTable','FyLoadEquivalentTable', ...
    'FzAvailableEquivalentTable', ...
    'mSprung','hSprung','Ipitch','Iroll','kPitch','cPitch','kRoll','cRoll', ...
    'pitch0','pitchRate0','roll0','rollRate0','zetaPitch','zetaRoll', ...
    'wnPitch','wnRoll'};
for n = 1:numel(names)
    modelParameters.(names{n}) = eval(names{n}); %#ok<EVLDIR>
end

fprintf('Engineering parameters and driver profiles calculated.\\n');

function y = pacejkaMF(B,C,D,E,x)
    z = B.*x;
    y = D.*sin(C.*atan(z-E.*(z-atan(z))));
end


function y = smoothstep01(x)
    x = min(max(x,0),1);
    y = x.^2 .* (3 - 2.*x);
end
