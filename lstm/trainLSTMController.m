function [net, trainingInfo] = trainLSTMController(dataFile)
%TRAINLSTMCONTROLLER Train a sequence-to-sequence recurrent force policy.
%
% Usage:
%   setupExperiment4Path;
%   generateLSTMTrainingData('LQR', 160);
%   trainLSTMController;
%
% The LSTM receives six measured states per sample and outputs cart force.

cfg = experiment4Config();
if nargin < 1 || isempty(dataFile)
    dataFile = cfg.lstm.dataFile;
end
if exist(dataFile, 'file') ~= 2
    error('Training dataset not found. Run generateLSTMTrainingData first: %s', dataFile);
end

data = load(dataFile, 'XTrain', 'YTrain', 'teacherType');
X = data.XTrain;
Y = data.YTrain;
numSequences = numel(X);

rng(2026, 'twister');
order = randperm(numSequences);
numValidation = max(1, round(0.15*numSequences));
valIdx = order(1:numValidation);
trainIdx = order(numValidation+1:end);

allX = cat(2, X{trainIdx});
allY = cat(2, Y{trainIdx});
muX = mean(allX, 2);
sigmaX = std(allX, 0, 2) + 1e-6;
muU = mean(allY, 2);
sigmaU = std(allY, 0, 2) + 1e-6;

normalizeX = @(sequence) (sequence - muX)./sigmaX;
normalizeY = @(sequence) (sequence - muU)./sigmaU;
XTrain = cellfun(normalizeX, X(trainIdx), 'UniformOutput', false);
YTrain = cellfun(normalizeY, Y(trainIdx), 'UniformOutput', false);
XValidation = cellfun(normalizeX, X(valIdx), 'UniformOutput', false);
YValidation = cellfun(normalizeY, Y(valIdx), 'UniformOutput', false);

layers = [
    sequenceInputLayer(6, 'Name', 'states')
    lstmLayer(cfg.lstm.hiddenUnits, 'OutputMode', 'sequence', 'Name', 'lstm')
    fullyConnectedLayer(48, 'Name', 'feature_fc')
    tanhLayer('Name', 'feature_tanh')
    fullyConnectedLayer(1, 'Name', 'force')
    regressionLayer('Name', 'regression')];

options = trainingOptions('adam', ...
    'MaxEpochs', cfg.lstm.maxEpochs, ...
    'MiniBatchSize', cfg.lstm.miniBatchSize, ...
    'InitialLearnRate', cfg.lstm.initialLearnRate, ...
    'GradientThreshold', 1, ...
    'Shuffle', 'every-epoch', ...
    'ValidationData', {XValidation, YValidation}, ...
    'ValidationFrequency', max(1, floor(numel(trainIdx)/cfg.lstm.miniBatchSize)), ...
    'Plots', 'training-progress', ...
    'Verbose', true);

[net, trainingInfo] = trainNetwork(XTrain, YTrain, layers, options);
teacherType = data.teacherType;
save(cfg.lstm.modelFile, 'net', 'trainingInfo', 'muX', 'sigmaX', 'muU', 'sigmaU', 'teacherType', 'cfg');
fprintf('Saved LSTM controller trained from %s expert trajectories: %s\n', upper(teacherType), cfg.lstm.modelFile);
end
