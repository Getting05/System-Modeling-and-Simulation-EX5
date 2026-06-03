function runExperiment4Workflow(trainRL)
%RUNEXPERIMENT4WORKFLOW Entry script for the complete experiment-4 workflow.
%
% LSTM training is executed by default. DDPG training can require many
% episodes, so it is enabled explicitly:
%   runExperiment4Workflow(true)

if nargin < 1
    trainRL = false;
end
setupExperiment4Path();
cfg = experiment4Config();
initExperiment4('LQR');

fprintf('\n[1/4] Generating LSTM expert trajectories...\n');
generateLSTMTrainingData(cfg.lstm.teacher, cfg.lstm.numEpisodes);
fprintf('\n[2/4] Training LSTM controller...\n');
trainLSTMController();

if trainRL
    fprintf('\n[3/4] Training DDPG controller...\n');
    trainDDPGController();
else
    fprintf('\n[3/4] DDPG training skipped. Execute trainDDPGController when required.\n');
end

fprintf('\n[4/4] Performing nonlinear offline controller comparisons...\n');
evaluateOfflineControllers(false);
fprintf('\nThe original Simscape plant can be evaluated with runSimscapeControllerComparison after trained models exist.\n');
end
