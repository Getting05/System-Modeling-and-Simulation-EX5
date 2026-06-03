function metrics = evaluateOfflineControllers(includeNMPC)
%EVALUATEOFFLINECONTROLLERS Compare nonlinear closed-loop performance.
%
% This script is independent of Simscape and is used for fast controller
% verification, disturbance tests, and parameter-variation tests. It uses
% the same nonlinear equations embedded in the original NMPC controller.
%
% Usage:
%   metrics = evaluateOfflineControllers(false); % fast LQR/LSTM/DDPG
%   metrics = evaluateOfflineControllers(true);  % additionally evaluate NMPC

if nargin < 1
    includeNMPC = false;  % NMPC repeatedly solves fmincon and is slower.
end

cfg = experiment4Config();
initExperiment4('ALL');
controllers = availableControllers(includeNMPC);
if numel(controllers) == 1
    fprintf('Only LQR is currently available. Train LSTM/DDPG before advanced comparisons.\n');
end

scenarios = buildScenarios(cfg);
time = 0:cfg.dt:cfg.simTime;
numSteps = numel(time);
records = struct([]);
row = 0;

for s = 1:numel(scenarios)
    scenario = scenarios(s);
    for c = 1:numel(controllers)
        controller = controllers{c};
        resetControllerState(controller);
        x = cfg.initialState;
        X = zeros(6, numSteps);
        U = zeros(1, numSteps);
        D = zeros(1, numSteps);
        X(:,1) = x;

        for k = 1:numSteps-1
            u = controllerAction(controller, x);
            disturbance = scenario.disturbance(time(k));
            x = simulatePlantStep(x, u + disturbance, cfg.dt, scenario.p);
            U(k) = u;
            D(k) = disturbance;
            X(:,k+1) = x;
        end
        U(end) = U(end-1);
        D(end) = D(end-1);

        row = row + 1;
        records(row).controller = controller;
        records(row).scenario = scenario.name;
        records(row).time = time;
        records(row).X = X;
        records(row).U = U;
        records(row).D = D;
        records(row).rmsAngleDeg = sqrt(mean((X(3,:).^2 + X(5,:).^2)/2))*180/pi;
        records(row).maxAngleDeg = max(max(abs(X([3 5],:))))*180/pi;
        records(row).rmsPosition = sqrt(mean(X(1,:).^2));
        records(row).rmsForce = sqrt(mean(U.^2));
        records(row).iseAngle = trapz(time, X(3,:).^2 + X(5,:).^2);
        records(row).success = all(abs(X(1,:)) < cfg.eval.failurePosition) && ...
            all(max(abs(X([3 5],:)), [], 1) < cfg.eval.failureAngle);
    end
    plotScenario(records(row-numel(controllers)+1:row), scenario.name, cfg);
end

metrics = table({records.controller}', {records.scenario}', [records.rmsAngleDeg]', ...
    [records.maxAngleDeg]', [records.rmsPosition]', [records.rmsForce]', ...
    [records.iseAngle]', logical([records.success]'), ...
    'VariableNames', {'Controller','Scenario','RMS_Angle_deg','Max_Angle_deg', ...
    'RMS_Position_m','RMS_Force_N','ISE_Angle','Success'});

outFile = fullfile(cfg.resultsDir, 'offline_controller_metrics.csv');
writetable(metrics, outFile);
disp(metrics);
fprintf('Offline metrics written to: %s\n', outFile);
end

function u = controllerAction(name, x)
switch upper(name)
    case 'LQR'
        u = LQRControl(x);
    case 'NMPC'
        u = NMPCControl(x);
    case 'LSTM'
        u = LSTMControl(x);
    case {'RL', 'DDPG'}
        u = RLControl(x);
    otherwise
        error('Unsupported controller %s.', name);
end
end

function scenarios = buildScenarios(cfg)
pNom = cfg.nominal;
pVar = pNom;
pVar.M = pNom.M*cfg.eval.paramMassScale;
pVar.m = pNom.m*cfg.eval.paramMassScale;
pVar.l1 = pNom.l1*cfg.eval.paramLengthScale;
pVar.l2 = pNom.l2*cfg.eval.paramLengthScale;

zeroDisturbance = @(t) 0;
disturbed = @(t) cfg.eval.disturbanceStd*sin(2*pi*1.3*t) + ...
    cfg.eval.impulseAmplitude*(t >= cfg.eval.impulseWindow(1) && t <= cfg.eval.impulseWindow(2));

scenarios(1) = struct('name', 'Nominal', 'p', pNom, 'disturbance', zeroDisturbance);
scenarios(2) = struct('name', 'InputDisturbance', 'p', pNom, 'disturbance', disturbed);
scenarios(3) = struct('name', 'ParameterPlus10Percent', 'p', pVar, 'disturbance', zeroDisturbance);
scenarios(4) = struct('name', 'CombinedUncertainty', 'p', pVar, 'disturbance', disturbed);
end

function plotScenario(resultRecords, scenarioName, cfg)
figure('Name', scenarioName, 'Color', 'w', 'Position', [120, 120, 980, 720]);
tiledlayout(4,1, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile; hold on;
for i = 1:numel(resultRecords)
    plot(resultRecords(i).time, resultRecords(i).X(1,:), 'LineWidth', 1.1);
end
ylabel('x / m'); grid on; title(strrep(scenarioName, '_', '\_'));

nexttile; hold on;
for i = 1:numel(resultRecords)
    plot(resultRecords(i).time, resultRecords(i).X(3,:)*180/pi, 'LineWidth', 1.1);
end
ylabel('\theta_1 / deg'); grid on;

nexttile; hold on;
for i = 1:numel(resultRecords)
    plot(resultRecords(i).time, resultRecords(i).X(5,:)*180/pi, 'LineWidth', 1.1);
end
ylabel('\theta_2 / deg'); grid on;

nexttile; hold on;
for i = 1:numel(resultRecords)
    plot(resultRecords(i).time, resultRecords(i).U, 'LineWidth', 1.1);
end
ylabel('F_x / N'); xlabel('Time / s'); grid on;
legend({resultRecords.controller}, 'Location', 'bestoutside');

exportgraphics(gcf, fullfile(cfg.resultsDir, ['offline_' scenarioName '.png']), 'Resolution', 200);
end
