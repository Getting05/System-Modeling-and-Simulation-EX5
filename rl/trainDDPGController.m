function [agent, trainingStats] = trainDDPGController()
%TRAINDDPGCONTROLLER Train a DDPG controller with MATLAB RL Toolbox.
%
% Targeted compatibility: MATLAB/Simulink R2021a as used by the original
% model. Required toolboxes: Reinforcement Learning Toolbox and Deep
% Learning Toolbox.

cfg = experiment4Config();
rng(2026, 'twister');
[env, cfg] = createDoubleCartPoleRLEnv(cfg);
validateEnvironment(env);

obsInfo = getObservationInfo(env);
actInfo = getActionInfo(env);
numObs = obsInfo.Dimension(1);
numAct = actInfo.Dimension(1);

actorNetwork = [
    featureInputLayer(numObs, 'Normalization', 'none', 'Name', 'state')
    fullyConnectedLayer(128, 'Name', 'actor_fc1')
    reluLayer('Name', 'actor_relu1')
    fullyConnectedLayer(128, 'Name', 'actor_fc2')
    reluLayer('Name', 'actor_relu2')
    fullyConnectedLayer(numAct, 'Name', 'actor_raw_action')
    tanhLayer('Name', 'actor_tanh')
    scalingLayer('Name', 'action', 'Scale', cfg.forceLimit)];

actorOptions = rlRepresentationOptions( ...
    'LearnRate', cfg.rl.actorLearnRate, ...
    'GradientThreshold', 1);
actor = rlDeterministicActorRepresentation(actorNetwork, obsInfo, actInfo, ...
    'Observation', {'state'}, 'Action', {'action'}, actorOptions);

statePath = [
    featureInputLayer(numObs, 'Normalization', 'none', 'Name', 'state')
    fullyConnectedLayer(128, 'Name', 'critic_state_fc1')
    reluLayer('Name', 'critic_state_relu')
    fullyConnectedLayer(128, 'Name', 'critic_state_fc2')];

actionPath = [
    featureInputLayer(numAct, 'Normalization', 'none', 'Name', 'action')
    fullyConnectedLayer(128, 'Name', 'critic_action_fc')];

commonPath = [
    additionLayer(2, 'Name', 'critic_add')
    reluLayer('Name', 'critic_relu')
    fullyConnectedLayer(1, 'Name', 'QValue')];

criticNetwork = layerGraph(statePath);
criticNetwork = addLayers(criticNetwork, actionPath);
criticNetwork = addLayers(criticNetwork, commonPath);
criticNetwork = connectLayers(criticNetwork, 'critic_state_fc2', 'critic_add/in1');
criticNetwork = connectLayers(criticNetwork, 'critic_action_fc', 'critic_add/in2');

criticOptions = rlRepresentationOptions( ...
    'LearnRate', cfg.rl.criticLearnRate, ...
    'GradientThreshold', 1);
critic = rlQValueRepresentation(criticNetwork, obsInfo, actInfo, ...
    'Observation', {'state'}, 'Action', {'action'}, criticOptions);

agentOptions = rlDDPGAgentOptions( ...
    'SampleTime', cfg.dt, ...
    'TargetSmoothFactor', cfg.rl.targetSmoothFactor, ...
    'DiscountFactor', cfg.rl.discountFactor, ...
    'MiniBatchSize', cfg.rl.miniBatchSize, ...
    'ExperienceBufferLength', cfg.rl.bufferLength);
agentOptions.NoiseOptions.Variance = cfg.rl.noiseVariance;
agentOptions.NoiseOptions.VarianceDecayRate = cfg.rl.noiseDecayRate;
agent = rlDDPGAgent(actor, critic, agentOptions);

trainOptions = rlTrainingOptions( ...
    'MaxEpisodes', cfg.rl.maxEpisodes, ...
    'MaxStepsPerEpisode', cfg.rl.maxSteps, ...
    'ScoreAveragingWindowLength', 20, ...
    'StopTrainingCriteria', 'AverageReward', ...
    'StopTrainingValue', cfg.rl.stopAverageReward, ...
    'Verbose', true, ...
    'Plots', 'training-progress');

trainingStats = train(agent, env, trainOptions);
save(cfg.rl.agentFile, 'agent', 'trainingStats', 'cfg');
fprintf('Saved DDPG controller: %s\n', cfg.rl.agentFile);
end
