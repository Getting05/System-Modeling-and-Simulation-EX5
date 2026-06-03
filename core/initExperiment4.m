function cfg = initExperiment4(controllerName)
%INITEXPERIMENT4 Initialize globals/base workspace for MATLAB and Simscape.
%
% Example:
%   setupExperiment4Path;
%   initExperiment4('LSTM');
%   open_system('cgt_2023141470158_R2021a');

if nargin < 1
    controllerName = 'LQR';
end

cfg = experiment4Config();

global M m l1 l2 g K_LQR FORCE_SIGN_NMPC NMPC_U_PREV
global LSTM_MODEL_FILE LSTM_FORCE_LIMIT LSTM_RESET_REQUEST
global RL_AGENT_FILE RL_FORCE_LIMIT RL_RESET_REQUEST

M = cfg.nominal.M;
m = cfg.nominal.m;
l1 = cfg.nominal.l1;
l2 = cfg.nominal.l2;
g = cfg.nominal.g;
FORCE_SIGN_NMPC = cfg.forceSign;
NMPC_U_PREV = [];
[K_LQR, ~, ~] = computeLQRGain(cfg.nominal, cfg.lqr.Q, cfg.lqr.R);

LSTM_MODEL_FILE = cfg.lstm.modelFile;
LSTM_FORCE_LIMIT = cfg.forceLimit;
LSTM_RESET_REQUEST = true;
RL_AGENT_FILE = cfg.rl.agentFile;
RL_FORCE_LIMIT = cfg.forceLimit;
RL_RESET_REQUEST = true;

% Variables used by the original Simscape model must exist in base workspace.
assignin('base', 'M', M);
assignin('base', 'm', m);
assignin('base', 'l1', l1);
assignin('base', 'l2', l2);
assignin('base', 'g', g);
assignin('base', 'wheel_damping', cfg.wheelDamping);
assignin('base', 'joint_damping', cfg.jointDamping);
assignin('base', 'x_0', cfg.initial.x0);
assignin('base', 'y_0', cfg.initial.y0);
assignin('base', 'q_0', cfg.initial.q0Deg);
assignin('base', 'q_1', cfg.initial.q1Deg);
assignin('base', 'theta1_0', cfg.initial.q0Deg);
assignin('base', 'theta2_0', cfg.initial.q0Deg + cfg.initial.q1Deg);

resetControllerState(controllerName);
fprintf('Initialized Experiment 4 controller: %s, sample time %.3f s.\n', upper(controllerName), cfg.dt);
end
