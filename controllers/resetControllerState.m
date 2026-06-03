function resetControllerState(controllerName)
%RESETCONTROLLERSTATE Reset temporal state before a new simulation episode.

if nargin < 1
    controllerName = 'ALL';
end
global NMPC_U_PREV LSTM_RESET_REQUEST RL_RESET_REQUEST
NMPC_U_PREV = [];

if strcmpi(controllerName, 'LSTM') || strcmpi(controllerName, 'ALL')
    LSTM_RESET_REQUEST = true;
end
if strcmpi(controllerName, 'RL') || strcmpi(controllerName, 'DDPG') || strcmpi(controllerName, 'ALL')
    RL_RESET_REQUEST = true;
end
end
