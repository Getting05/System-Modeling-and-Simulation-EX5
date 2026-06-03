function metrics = runSimscapeControllerComparison(controllerNames)
%RUNSIMSCAPECONTROLLERCOMPARISON Run available controllers on the original model.
%
% This function preserves the experiment-3 Simscape plant and switches only
% the function called by its existing controller block. It marks the plant
% output state vector and controller force for logsout recording.
%
% Usage after training:
%   runSimscapeControllerComparison({'LQR','LSTM','DDPG'});

cfg = experiment4Config();
if nargin < 1 || isempty(controllerNames)
    controllerNames = availableControllers(false);
end
setupExperiment4Path();
addpath(cfg.modelDir);
load_system(fullfile(cfg.modelDir, [cfg.modelName '.slx']));
mdl = cfg.modelName;

results = struct([]);
validCount = 0;
for k = 1:numel(controllerNames)
    name = controllerNames{k};
    if strcmpi(name, 'LSTM') && exist(cfg.lstm.modelFile, 'file') ~= 2
        warning('Skip LSTM: trained model file does not exist.');
        continue;
    end
    if any(strcmpi(name, {'RL','DDPG'})) && exist(cfg.rl.agentFile, 'file') ~= 2
        warning('Skip DDPG: trained agent file does not exist.');
        continue;
    end

    initExperiment4(name);
    selectControllerInModel(name);
    configureLogging(mdl);
    resetControllerState(name);

    simOut = sim(mdl, 'StopTime', num2str(cfg.simTime), ...
        'SignalLogging', 'on', 'SignalLoggingName', 'logsout', ...
        'DatasetSignalFormat', 'timeseries', ...
        'ReturnWorkspaceOutputs', 'on');
    logs = simOut.logsout;

    [stateTime, stateData] = unpackLoggedSignal(logs.getElement('states').Values, 'states');
    [forceTime, forceData] = unpackLoggedSignal(logs.getElement('Fx').Values, 'Fx');

    X = orientLoggedData(stateData, numel(stateTime), 6, 'states');
    U = orientLoggedData(forceData, numel(forceTime), 1, 'Fx');

    % If the force and state streams are logged on different sample grids,
    % align force samples to the state time vector for comparison and metrics.
    if numel(forceTime) ~= numel(stateTime) || ...
            any(abs(forceTime(:) - stateTime(:)) > 1e-12)
        U = interp1(forceTime(:), U(:), stateTime(:), 'linear', 'extrap')';
    end

    validCount = validCount + 1;
    results(validCount).controller = upper(name);
    results(validCount).time = stateTime(:)';
    results(validCount).X = X;
    results(validCount).U = U;
end

if validCount == 0
    error('No controller was executed. Train requested learned controllers first.');
end

figure('Name', 'Simscape Controller Comparison', 'Color', 'w', 'Position', [100, 100, 1000, 740]);
tiledlayout(4,1, 'Padding', 'compact', 'TileSpacing', 'compact');
labels = {results.controller};

nexttile; hold on;
for i = 1:validCount, plot(results(i).time, results(i).X(1,:), 'LineWidth', 1.1); end
ylabel('x / m'); title('Original Simscape Plant Response'); grid on;

nexttile; hold on;
for i = 1:validCount, plot(results(i).time, results(i).X(3,:)*180/pi, 'LineWidth', 1.1); end
ylabel('\theta_1 / deg'); grid on;

nexttile; hold on;
for i = 1:validCount, plot(results(i).time, results(i).X(5,:)*180/pi, 'LineWidth', 1.1); end
ylabel('\theta_2 / deg'); grid on;

nexttile; hold on;
for i = 1:validCount, plot(results(i).time, results(i).U, 'LineWidth', 1.1); end
ylabel('F_x / N'); xlabel('Time / s'); grid on; legend(labels, 'Location', 'bestoutside');
exportgraphics(gcf, fullfile(cfg.resultsDir, 'simscape_controller_comparison.png'), 'Resolution', 220);

rmsAngle = zeros(validCount,1); maxAngle = zeros(validCount,1); rmsPosition = zeros(validCount,1); rmsForce = zeros(validCount,1);
for i = 1:validCount
    rmsAngle(i) = sqrt(mean((results(i).X(3,:).^2 + results(i).X(5,:).^2)/2))*180/pi;
    maxAngle(i) = max(max(abs(results(i).X([3 5],:))))*180/pi;
    rmsPosition(i) = sqrt(mean(results(i).X(1,:).^2));
    rmsForce(i) = sqrt(mean(results(i).U.^2));
end
metrics = table(labels', rmsAngle, maxAngle, rmsPosition, rmsForce, ...
    'VariableNames', {'Controller','RMS_Angle_deg','Max_Angle_deg','RMS_Position_m','RMS_Force_N'});
writetable(metrics, fullfile(cfg.resultsDir, 'simscape_controller_metrics.csv'));
disp(metrics);
close_system(mdl, 0);
end


function [time, data] = unpackLoggedSignal(values, signalName)
%UNPACKLOGGEDSIGNAL Read ordinary, structured, and bus-type logged signals.
%
% Returns:
%   time : nSample-by-1 simulation time vector
%   data : nSample-by-nChannel numeric matrix

if isa(values, 'timeseries')
    time = values.Time(:);
    data = samplesByTime(values.Data, numel(time), signalName);
    return;
end

if isa(values, 'timetable')
    rowTimes = values.Properties.RowTimes;
    if isduration(rowTimes)
        time = seconds(rowTimes(:));
    elseif isdatetime(rowTimes)
        time = seconds(rowTimes(:) - rowTimes(1));
    else
        time = double(rowTimes(:));
    end
    data = samplesByTime(values.Variables, numel(time), signalName);
    return;
end

if isstruct(values)
    fields = fieldnames(values);
    fprintf('Logged signal "%s" is struct with fields: %s\n', ...
        signalName, strjoin(fields', ', '));

    % Format A: Structure with time, for example:
    % values.time and values.signals(i).values
    if isfield(values, 'time') && isfield(values, 'signals')
        time = values.time(:);
        signals = values.signals;
        data = [];
        for i = 1:numel(signals)
            if isfield(signals(i), 'values')
                part = samplesByTime(signals(i).values, numel(time), ...
                    sprintf('%s.signals(%d).values', signalName, i));
            elseif isfield(signals(i), 'Values')
                part = samplesByTime(signals(i).Values, numel(time), ...
                    sprintf('%s.signals(%d).Values', signalName, i));
            else
                error('Signal "%s" uses an unsupported Structure-with-time payload.', signalName);
            end
            data = [data, part]; %#ok<AGROW>
        end
        return;
    end

    % Format B: struct whose members are logged timeseries/timetables.
    % This occurs when a bus or structured signal is marked for logging.
    [time, data, leafNames] = unpackStructLeaves(values, signalName);
    fprintf('Parsed "%s" channel order from struct leaves: %s\n', ...
        signalName, strjoin(leafNames, ', '));
    return;
end

error(['Unsupported logged format for signal "%s": %s. ' ...
    'Run "disp(logs.getElement(''%s'').Values)" to inspect the payload.'], ...
    signalName, class(values), signalName);
end

function [time, data, leafNames] = unpackStructLeaves(s, prefix)
%UNPACKSTRUCTLEAVES Flatten timeseries/timetable leaves from a logged bus.
time = [];
data = [];
leafNames = {};
fields = fieldnames(s);

for i = 1:numel(fields)
    fieldName = fields{i};
    value = s.(fieldName);
    fullName = [prefix '.' fieldName];

    if isa(value, 'timeseries') || isa(value, 'timetable')
        [partTime, partData] = unpackLoggedSignal(value, fullName);
        [time, data] = appendOnCommonTime(time, data, partTime, partData);
        leafNames{end+1} = fullName; %#ok<AGROW>
    elseif isstruct(value)
        [partTime, partData, partNames] = unpackStructLeaves(value, fullName);
        if ~isempty(partTime)
            [time, data] = appendOnCommonTime(time, data, partTime, partData);
            leafNames = [leafNames, partNames]; %#ok<AGROW>
        end
    end
end

if isempty(time)
    error(['Struct logged for "%s" contains no timeseries or timetable leaves. ' ...
        'In MATLAB, execute: v = logs.getElement(''%s'').Values; fieldnames(v), disp(v)'], ...
        prefix, prefix);
end
end

function [baseTime, baseData] = appendOnCommonTime(baseTime, baseData, partTime, partData)
%APPENDONCOMMONTIME Append channels, interpolating if logging grids differ.
if isempty(baseTime)
    baseTime = partTime(:);
    baseData = partData;
    return;
end

if numel(partTime) ~= numel(baseTime) || ...
        any(abs(partTime(:) - baseTime(:)) > 1e-12)
    partData = interp1(partTime(:), partData, baseTime(:), 'linear', 'extrap');
end
baseData = [baseData, partData]; %#ok<AGROW>
end

function data = samplesByTime(rawData, nTime, signalName)
%SAMPLESBYTIME Return logged data as nSample-by-nChannel.
rawData = squeeze(rawData);

if isvector(rawData) && numel(rawData) == nTime
    data = reshape(rawData, [], 1);
elseif ismatrix(rawData) && size(rawData, 1) == nTime
    data = rawData;
elseif ismatrix(rawData) && size(rawData, 2) == nTime
    data = rawData';
elseif numel(rawData) == nTime
    data = reshape(rawData, [], 1);
else
    error(['Unexpected sample dimensions for "%s": [%s], ' ...
        'while the time vector has %d samples.'], ...
        signalName, num2str(size(rawData)), nTime);
end
end

function data = orientLoggedData(rawData, nTime, nChannel, signalName)
%ORIENTLOGGEDDATA Return logged samples as nChannel-by-nTime.
rawData = squeeze(rawData);

if nChannel == 1 && isvector(rawData) && numel(rawData) == nTime
    data = reshape(rawData, 1, []);
elseif ismatrix(rawData) && size(rawData, 1) == nTime && size(rawData, 2) == nChannel
    data = rawData';
elseif ismatrix(rawData) && size(rawData, 1) == nChannel && size(rawData, 2) == nTime
    data = rawData;
elseif numel(rawData) == nTime * nChannel
    data = reshape(rawData, nTime, nChannel)';
else
    error(['Unexpected dimensions for signal "%s": [%s]. ' ...
        'Expected %d channels and %d time samples.'], ...
        signalName, num2str(size(rawData)), nChannel, nTime);
end
end


function configureLogging(mdl)
statePorts = get_param([mdl '/Cart-Pole Dynamics'], 'PortHandles');
forcePorts = get_param([mdl '/controllers'], 'PortHandles');

if isempty(statePorts.Outport)
    error('Cart-Pole Dynamics block has no output port to log.');
end
if isempty(forcePorts.Outport)
    error('controllers block has no output port to log.');
end

% In R2021a, signal logging properties are configured on the source
% output-port handle, not on the connected line handle.
statePort = statePorts.Outport(1);
forcePort = forcePorts.Outport(1);

set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
set_param(statePort, 'DataLogging', 'on', ...
    'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'states');
set_param(forcePort, 'DataLogging', 'on', ...
    'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'Fx');
end
