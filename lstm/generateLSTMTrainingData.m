function data = generateLSTMTrainingData(teacherType, numEpisodes)
%GENERATELSTMTRAININGDATA Generate recurrent policy supervision trajectories.
%
% A behavior-cloning LSTM is trained on expert state-action sequences.
% Default teacher is LQR for fast data generation. Use:
%   generateLSTMTrainingData('NMPC', 80)
% for NMPC labels when Optimization Toolbox runtime is acceptable.

cfg = experiment4Config();
if nargin < 1 || isempty(teacherType)
    teacherType = cfg.lstm.teacher;
end
if nargin < 2 || isempty(numEpisodes)
    numEpisodes = cfg.lstm.numEpisodes;
end

rng(2026, 'twister');
initExperiment4('LQR');
[K, ~, ~] = computeLQRGain(cfg.nominal, cfg.lqr.Q, cfg.lqr.R);

XTrain = cell(numEpisodes, 1);
YTrain = cell(numEpisodes, 1);
parameters = cell(numEpisodes, 1);

for ep = 1:numEpisodes
    p = samplePlantParameters(cfg, cfg.lstm.paramRandomization);
    x = cfg.initialState;
    x(1) = 0.08*randn;
    x(2) = 0.05*randn;
    x(3) = (3 + 12*rand)*pi/180 * sign(randn);
    x(4) = 0.06*randn;
    x(5) = (10*rand)*pi/180 * sign(randn);
    x(6) = 0.06*randn;

    Xseq = zeros(6, cfg.lstm.sequenceLength);
    Useq = zeros(1, cfg.lstm.sequenceLength);

    if strcmpi(teacherType, 'NMPC')
        resetControllerState('NMPC');
    end

    for k = 1:cfg.lstm.sequenceLength
        switch upper(teacherType)
            case 'LQR'
                u = -K*x;
            case 'NMPC'
                % NMPC keeps the original six-state function interface.
                u = NMPCControl(x);
            otherwise
                error('teacherType must be LQR or NMPC.');
        end
        u = min(max(u, -cfg.forceLimit), cfg.forceLimit);

        disturbance = cfg.lstm.trainDisturbanceStd*randn;
        if rand < 0.008
            disturbance = disturbance + 18*(2*rand-1);
        end

        Xseq(:,k) = x;
        Useq(:,k) = u;
        x = simulatePlantStep(x, u + disturbance, cfg.dt, p);

        % Restart a failed trajectory so that the dataset remains useful
        % for local stabilization rather than unbounded falling motion.
        if abs(x(1)) > cfg.eval.failurePosition || ...
                max(abs(x([3 5]))) > cfg.eval.failureAngle
            x = [0.03*randn; 0; (8*randn)*pi/180; 0; ...
                 (8*randn)*pi/180; 0];
        end
    end
    XTrain{ep} = Xseq;
    YTrain{ep} = Useq;
    parameters{ep} = p;

    if mod(ep, 20) == 0 || ep == numEpisodes
        fprintf('Generated LSTM trajectory %d/%d using %s teacher.\n', ep, numEpisodes, upper(teacherType));
    end
end

data.XTrain = XTrain;
data.YTrain = YTrain;
data.parameters = parameters;
data.teacherType = teacherType;
data.cfg = cfg;
save(cfg.lstm.dataFile, '-struct', 'data');
fprintf('Saved LSTM training dataset: %s\n', cfg.lstm.dataFile);
end
