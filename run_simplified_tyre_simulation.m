%% RUN AND PLOT SIMPLIFIED TYRE DYNAMICS V1.1
% Run parameter.m and build_simplified_tyre_model.m first.

if ~exist('MODEL_NAME','var') || ~bdIsLoaded(MODEL_NAME)
    error('Run parameter.m and build_simplified_tyre_model.m first.');
end

simOut = sim(MODEL_NAME);

% Retrieve logged timeseries.
required = {'kappa_log','alpha_log','Fx_raw_log','Fy_raw_log', ...
    'Fx_log','Fy_log','Fz_log','utilisation_log'};
for k = 1:numel(required)
    try
        value = simOut.get(required{k});
    catch
        value = [];
    end
    if isempty(value) && evalin('base',['exist(''' required{k} ''',''var'')'])
        value = evalin('base',required{k});
    end
    if isempty(value)
        error('Missing logged signal %s. Check model logging connections.',required{k});
    end
    assignin('base',required{k},value);
end

% Convert logged timeseries into column vectors.
t = kappa_log.Time(:);
kappa = squeeze(kappa_log.Data); kappa = kappa(:);
alpha = squeeze(alpha_log.Data); alpha = alpha(:);
Fx = squeeze(Fx_log.Data); Fx = Fx(:);
Fy = squeeze(Fy_log.Data); Fy = Fy(:);
Fx_raw = squeeze(Fx_raw_log.Data); Fx_raw = Fx_raw(:);
Fy_raw = squeeze(Fy_raw_log.Data); Fy_raw = Fy_raw(:);
Fz = squeeze(Fz_log.Data); Fz = Fz(:);
util = squeeze(utilisation_log.Data); util = util(:);

%% FIGURE 1: SLIP INPUT/RESPONSE
figure('Name','V1.1 - Tyre Slip Responses','Color','w');
tiledlayout(2,1);
nexttile;
plot(t,kappa,'LineWidth',1.5); grid on;
ylabel('Slip ratio, \kappa [-]'); title('Longitudinal slip ratio');
yline(0,'k:');
nexttile;
plot(t,rad2deg(alpha),'LineWidth',1.5); grid on;
ylabel('Slip angle, \alpha [deg]'); xlabel('Time [s]');
title('Lateral slip angle'); yline(0,'k:');

%% FIGURE 2: TYRE FORCES
figure('Name','V1.1 - Tyre Force Responses','Color','w');
tiledlayout(2,1);
nexttile;
plot(t,Fx,'LineWidth',1.6); hold on;
plot(t,Fx_raw,'--','LineWidth',1.0); grid on;
ylabel('F_x [N]'); title('Longitudinal tyre force');
legend('Combined-slip limited','Pure-slip raw','Location','best');
nexttile;
plot(t,Fy,'LineWidth',1.6); hold on;
plot(t,Fy_raw,'--','LineWidth',1.0); grid on;
ylabel('F_y [N]'); xlabel('Time [s]'); title('Lateral tyre force');
legend('Combined-slip limited','Pure-slip raw','Location','best');

%% FIGURE 3: BIDIRECTIONAL FORCE-VERSUS-SLIP CHARACTERISTICS
% Isolate pure-slip windows so combined manoeuvres do not contaminate curves.
longTraction = t >= 2 & t <= 6;
longBraking  = t >= 8 & t <= 12;
latLeft      = t >= 14 & t <= 18;
latRight     = t >= 20 & t <= 24;

figure('Name','V1.1 - Force Versus Slip Characteristics','Color','w');
tiledlayout(1,2);
nexttile;
plot(kappa(longTraction),Fx(longTraction),'LineWidth',1.5); hold on;
plot(kappa(longBraking),Fx(longBraking),'LineWidth',1.5);
grid on; xlabel('Longitudinal slip ratio, \kappa [-]');
ylabel('Longitudinal force, F_x [N]');
title('Longitudinal force characteristic');
legend('Traction','Braking','Location','best');
nexttile;
plot(rad2deg(alpha(latLeft)),Fy(latLeft),'LineWidth',1.5); hold on;
plot(rad2deg(alpha(latRight)),Fy(latRight),'LineWidth',1.5);
grid on; xlabel('Slip angle, \alpha [deg]');
ylabel('Lateral force, F_y [N]');
title('Lateral force characteristic');
legend('Positive steering','Negative steering','Location','best');

%% FIGURE 4: COMBINED-SLIP FRICTION ENVELOPE
% Scatter avoids artificial straight lines joining separate manoeuvres.
figure('Name','V1.1 - Combined Slip Friction Envelope','Color','w');
scatter(Fx,Fy,12,t,'filled'); hold on; grid on; axis equal;
theta = linspace(0,2*pi,400);
plot(mu*FZ_NOMINAL*cos(theta),mu*FZ_NOMINAL*sin(theta), ...
    'k--','LineWidth',1.3);
xlabel('Longitudinal force, F_x [N]');
ylabel('Lateral force, F_y [N]');
title('Combined-slip force trajectory (colour = time)');
cb = colorbar; cb.Label.String = 'Time [s]';
legend('Simulated force samples','Nominal friction circle','Location','best');

%% FIGURE 5: FRICTION UTILISATION AND VERTICAL LOAD
figure('Name','V1.1 - Friction Utilisation and Vertical Load','Color','w');
tiledlayout(2,1);
nexttile;
plot(t,util,'LineWidth',1.5); hold on; yline(1,'r--','Friction limit');
grid on; ylabel('Utilisation [-]'); title('Combined-slip friction utilisation');
nexttile;
plot(t,Fz,'LineWidth',1.5); grid on;
ylabel('F_z [N]'); xlabel('Time [s]'); title('Dynamic vertical load');

%% FIGURE 6: RAW FORCE DEMAND VERSUS AVAILABLE FRICTION
rawDemand = hypot(Fx_raw,Fy_raw);
available = mu.*Fz;
figure('Name','V1.1 - Friction Saturation Check','Color','w');
plot(t,rawDemand,'LineWidth',1.5); hold on;
plot(t,available,'k--','LineWidth',1.3); grid on;
xlabel('Time [s]'); ylabel('Force magnitude [N]');
title('Raw combined force demand and available friction');
legend('Raw force demand','\mu F_z available','Location','best');

%% NUMERICAL SUMMARY
fprintf('\nV1.1 simulation and plotting completed.\n');
fprintf('Peak |Fx| limited = %.1f N\n',max(abs(Fx)));
fprintf('Peak |Fy| limited = %.1f N\n',max(abs(Fy)));
fprintf('Peak raw combined force = %.1f N\n',max(rawDemand));
fprintf('Peak available friction = %.1f N\n',max(available));
fprintf('Peak friction utilisation = %.3f\n',max(util));
fprintf('Samples at/above friction limit = %d\n',sum(util >= 0.999));
