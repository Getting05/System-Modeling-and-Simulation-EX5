function cfg = experiment4Config()
%EXPERIMENT4CONFIG Centralized settings for advanced control experiments.
%
% State convention, identical to LQRControl.m and NMPCControl.m:
%   x = [cart_position; cart_velocity; theta1; dtheta1; theta2; dtheta2]
% where theta1/theta2 are absolute pole angles from the upright position.

thisFile = mfilename('fullpath');
cfg.rootDir = fileparts(fileparts(thisFile));
cfg.modelDir = fullfile(cfg.rootDir, 'model');
cfg.modelName = 'cgt_2023141470158_R2021a';

cfg.dt = 0.02;                 % controller/training sample time, s
cfg.simTime = 8.0;             % default comparison duration, s
cfg.forceLimit = 120;          % actuator saturation, N
cfg.forceSign = 1;             % same convention as original NMPCControl

% Experiment-3 nominal physical parameters.
cfg.nominal.M = 1.0;
cfg.nominal.m = 1.0;
cfg.nominal.l1 = 0.5;
cfg.nominal.l2 = 0.8;
cfg.nominal.g = 9.81;
cfg.nominal.forceSign = cfg.forceSign;

% Simscape initial condition used in the original project.
cfg.initial.x0 = 0;
cfg.initial.y0 = 0.125;
cfg.initial.q0Deg = 10;
cfg.initial.q1Deg = -10;
cfg.initialState = [0; 0; cfg.initial.q0Deg*pi/180; 0; ...
                    (cfg.initial.q0Deg + cfg.initial.q1Deg)*pi/180; 0];

cfg.wheelDamping = 1e-5;
cfg.jointDamping = 1e-5;

% Baseline LQR configuration.
cfg.lqr.Q = diag([10, 30, 1500, 150, 2500, 250]);
cfg.lqr.R = 2;

% Evaluation disturbance and uncertainty settings.
cfg.eval.disturbanceStd = 4;                     % N
cfg.eval.impulseAmplitude = 20;                  % N
cfg.eval.impulseWindow = [2.0, 2.25];            % s
cfg.eval.paramMassScale = 1.10;
cfg.eval.paramLengthScale = 1.10;
cfg.eval.failureAngle = 50*pi/180;               % rad
cfg.eval.failurePosition = 2.0;                  % m

% LSTM behavior-cloning settings.
cfg.lstm.numEpisodes = 160;
cfg.lstm.sequenceLength = round(6/cfg.dt);
cfg.lstm.hiddenUnits = 96;
cfg.lstm.maxEpochs = 80;
cfg.lstm.miniBatchSize = 16;
cfg.lstm.initialLearnRate = 2e-3;
cfg.lstm.trainDisturbanceStd = 3;
cfg.lstm.paramRandomization = 0.08;
cfg.lstm.teacher = 'LQR';   % Change to 'NMPC' for higher-fidelity but slower labels.
cfg.lstm.dataFile = fullfile(cfg.rootDir, 'trained_models', 'lstm_training_data.mat');
cfg.lstm.modelFile = fullfile(cfg.rootDir, 'trained_models', 'lstm_controller.mat');

% DDPG continuous-action reinforcement-learning settings.
cfg.rl.maxEpisodes = 800;
cfg.rl.maxSteps = round(cfg.simTime/cfg.dt);
cfg.rl.miniBatchSize = 128;
cfg.rl.bufferLength = 1e5;
cfg.rl.discountFactor = 0.995;
cfg.rl.targetSmoothFactor = 1e-3;
cfg.rl.actorLearnRate = 1e-4;
cfg.rl.criticLearnRate = 5e-4;
cfg.rl.noiseVariance = 25;
cfg.rl.noiseDecayRate = 2e-5;
cfg.rl.trainDisturbanceStd = 4;
cfg.rl.paramRandomization = 0.10;
cfg.rl.stopAverageReward = 300;
cfg.rl.agentFile = fullfile(cfg.rootDir, 'trained_models', 'ddpg_controller.mat');

cfg.resultsDir = fullfile(cfg.rootDir, 'results');
if ~exist(cfg.resultsDir, 'dir')
    mkdir(cfg.resultsDir);
end
if ~exist(fullfile(cfg.rootDir, 'trained_models'), 'dir')
    mkdir(fullfile(cfg.rootDir, 'trained_models'));
end
end
