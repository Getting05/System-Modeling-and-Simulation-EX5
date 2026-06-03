function Fx = RLControl(states)
%RLCONTROL DDPG policy interface for the existing Simscape controller block.
%
% Interface retained from experiment 3:
%   Fx = RLControl(states)
% The agent is trained and saved by trainDDPGController.m.

global RL_AGENT_FILE RL_FORCE_LIMIT RL_RESET_REQUEST
persistent agent loadedFile warnedFallback

X = states(:);
if numel(X) ~= 6
    error('RLControl: states must be a 6-by-1 vector.');
end
if isempty(RL_FORCE_LIMIT)
    RL_FORCE_LIMIT = 120;
end
if isempty(RL_AGENT_FILE)
    cfg = experiment4Config();
    RL_AGENT_FILE = cfg.rl.agentFile;
end

if exist(RL_AGENT_FILE, 'file') ~= 2
    if isempty(warnedFallback) || ~warnedFallback
        warning('DDPG agent not trained; RLControl temporarily uses LQRControl. Run trainDDPGController first.');
        warnedFallback = true;
    end
    Fx = LQRControl(X);
    Fx = min(max(Fx, -RL_FORCE_LIMIT), RL_FORCE_LIMIT);
    return;
end

if isempty(agent) || isempty(loadedFile) || ~strcmp(loadedFile, RL_AGENT_FILE)
    saved = load(RL_AGENT_FILE, 'agent');
    agent = saved.agent;
    loadedFile = RL_AGENT_FILE;
end

if ~isempty(RL_RESET_REQUEST) && RL_RESET_REQUEST
    agent = reset(agent);
    RL_RESET_REQUEST = false;
end

action = getAction(agent, {X});
if iscell(action)
    action = action{1};
end
Fx = double(action(1));
Fx = min(max(Fx, -RL_FORCE_LIMIT), RL_FORCE_LIMIT);
end
