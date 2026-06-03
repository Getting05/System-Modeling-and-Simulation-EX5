function result = experiment5RunOfflineScenario(controllerList, scenarioName, p, q0Deg, q1Deg, simTime, dt)
%EXPERIMENT5RUNOFFLINESCENARIO Run one GUI-selected nonlinear test case.
%
% Inputs:
%   controllerList : cell array, for example {'LQR','LSTM','DDPG'}
%   scenarioName   : Nominal / InputDisturbance / ParameterPlus10Percent /
%                    CombinedUncertainty
%   p              : plant parameter structure with M, m, l1, l2, g
%   q0Deg, q1Deg   : initial angles used by the original Simscape model
%   simTime, dt    : simulation duration and sample time
%
% Output:
%   result.records : response curves for each controller
%   result.metrics : performance table

if ischar(controllerList)
    controllerList = {controllerList};
end
if isempty(controllerList)
    error('controllerList cannot be empty.');
end

cfg = experiment4Config();
scenario = experiment5BuildScenario(scenarioName, p, cfg);
time = 0:dt:simTime;
numSteps = numel(time);
initialState = [0; 0; q0Deg*pi/180; 0; (q0Deg + q1Deg)*pi/180; 0];

records = struct([]);
for c = 1:numel(controllerList)
    controller = upper(controllerList{c});
    resetControllerState(controller);
    x = initialState;
    X = zeros(6, numSteps);
    U = zeros(1, numSteps);
    D = zeros(1, numSteps);
    X(:,1) = x;

    for k = 1:numSteps-1
        u = experiment5ControllerAction(controller, x);
        d = scenario.disturbance(time(k));
        x = simulatePlantStep(x, u + d, dt, scenario.p);
        U(k) = u;
        D(k) = d;
        X(:,k+1) = x;
    end
    if numSteps > 1
        U(numSteps) = U(numSteps-1);
        D(numSteps) = D(numSteps-1);
    end

    records(c).controller = controller; %#ok<AGROW>
    records(c).scenario = scenario.name; %#ok<AGROW>
    records(c).time = time; %#ok<AGROW>
    records(c).X = X; %#ok<AGROW>
    records(c).U = U; %#ok<AGROW>
    records(c).D = D; %#ok<AGROW>
end

rmsAngle = zeros(numel(records),1);
maxAngle = zeros(numel(records),1);
rmsPosition = zeros(numel(records),1);
rmsForce = zeros(numel(records),1);
iseAngle = zeros(numel(records),1);
success = false(numel(records),1);
controllers = cell(numel(records),1);
scenarios = cell(numel(records),1);

for i = 1:numel(records)
    X = records(i).X;
    U = records(i).U;
    controllers{i} = records(i).controller;
    scenarios{i} = records(i).scenario;
    rmsAngle(i) = sqrt(mean((X(3,:).^2 + X(5,:).^2)/2))*180/pi;
    maxAngle(i) = max(max(abs(X([3 5],:))))*180/pi;
    rmsPosition(i) = sqrt(mean(X(1,:).^2));
    rmsForce(i) = sqrt(mean(U.^2));
    iseAngle(i) = trapz(time, X(3,:).^2 + X(5,:).^2);
    success(i) = all(abs(X(1,:)) < cfg.eval.failurePosition) && ...
        all(max(abs(X([3 5],:)), [], 1) < cfg.eval.failureAngle);
end

metrics = table(controllers, scenarios, rmsAngle, maxAngle, rmsPosition, rmsForce, iseAngle, success, ...
    'VariableNames', {'Controller','Scenario','RMS_Angle_deg','Max_Angle_deg', ...
    'RMS_Position_m','RMS_Force_N','ISE_Angle','Success'});

if exist(cfg.resultsDir, 'dir') ~= 7
    mkdir(cfg.resultsDir);
end
writetable(metrics, fullfile(cfg.resultsDir, ['experiment5_gui_' scenario.name '_metrics.csv']));

result = struct();
result.records = records;
result.metrics = metrics;
result.scenario = scenario;
end

function scenario = experiment5BuildScenario(scenarioName, p, cfg)
%EXPERIMENT5BUILDSCENARIO Build disturbance and parameter-variation setting.

p.forceSign = cfg.forceSign;
pVar = p;
pVar.M = p.M * cfg.eval.paramMassScale;
pVar.m = p.m * cfg.eval.paramMassScale;
pVar.l1 = p.l1 * cfg.eval.paramLengthScale;
pVar.l2 = p.l2 * cfg.eval.paramLengthScale;
pVar.forceSign = cfg.forceSign;

zeroDisturbance = @(t) 0;
disturbed = @(t) cfg.eval.disturbanceStd*sin(2*pi*1.3*t) + ...
    cfg.eval.impulseAmplitude*(t >= cfg.eval.impulseWindow(1) && t <= cfg.eval.impulseWindow(2));

switch upper(scenarioName)
    case 'NOMINAL'
        scenario = struct('name', 'Nominal', 'p', p, 'disturbance', zeroDisturbance);
    case 'INPUTDISTURBANCE'
        scenario = struct('name', 'InputDisturbance', 'p', p, 'disturbance', disturbed);
    case 'PARAMETERPLUS10PERCENT'
        scenario = struct('name', 'ParameterPlus10Percent', 'p', pVar, 'disturbance', zeroDisturbance);
    case 'COMBINEDUNCERTAINTY'
        scenario = struct('name', 'CombinedUncertainty', 'p', pVar, 'disturbance', disturbed);
    otherwise
        error('Unknown scenario: %s.', scenarioName);
end
end

function u = experiment5ControllerAction(controller, x)
%EXPERIMENT5CONTROLLERACTION Unified controller call used by GUI simulation.

switch upper(controller)
    case 'LQR'
        u = LQRControl(x);
    case 'LSTM'
        u = LSTMControl(x);
    case {'DDPG','RL'}
        u = RLControl(x);
    case 'NMPC'
        u = NMPCControl(x);
    otherwise
        error('Unsupported controller %s.', controller);
end
end
