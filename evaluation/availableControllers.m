function names = availableControllers(includeNMPC)
%AVAILABLECONTROLLERS Return controllers with all required trained files.

if nargin < 1
    includeNMPC = true;
end
cfg = experiment4Config();
names = {'LQR'};
if includeNMPC
    names{end+1} = 'NMPC';
end
if exist(cfg.lstm.modelFile, 'file') == 2
    names{end+1} = 'LSTM';
end
if exist(cfg.rl.agentFile, 'file') == 2
    names{end+1} = 'DDPG';
end
end
