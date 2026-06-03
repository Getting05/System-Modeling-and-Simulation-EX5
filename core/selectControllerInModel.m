function blockPath = selectControllerInModel(controllerName)
%SELECTCONTROLLERINMODEL Set the original Simscape model's controller function.
%
% The experiment-3 model already contains an Interpreted MATLAB Function
% block in subsystem "controllers". This function changes only its function
% name and sample time; plant topology remains unchanged.

cfg = experiment4Config();
addpath(cfg.modelDir);
modelFile = fullfile(cfg.modelDir, [cfg.modelName '.slx']);
load_system(modelFile);
mdl = cfg.modelName;

switch upper(controllerName)
    case 'LQR'
        fcnName = 'LQRControl';
    case 'NMPC'
        fcnName = 'NMPCControl';
    case 'LSTM'
        fcnName = 'LSTMControl';
    case {'RL', 'DDPG'}
        fcnName = 'RLControl';
    otherwise
        error('Unknown controller: %s. Use LQR, NMPC, LSTM, or DDPG.', controllerName);
end

blocks = find_system([mdl '/controllers'], 'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', 'BlockType', 'MATLABFcn');
if isempty(blocks)
    error('No Interpreted MATLAB Function controller block found in %s/controllers.', mdl);
end
blockPath = blocks{1};
set_param(blockPath, 'MATLABFcn', fcnName);

rates = find_system([mdl '/controllers'], 'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', 'BlockType', 'RateTransition');
if ~isempty(rates)
    set_param(rates{1}, 'OutPortSampleTime', num2str(cfg.dt));
end

save_system(mdl);
fprintf('Simscape controller block switched to %s (%s).\n', fcnName, blockPath);
end
