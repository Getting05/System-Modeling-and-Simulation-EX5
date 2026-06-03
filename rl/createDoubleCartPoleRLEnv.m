function [env, cfg] = createDoubleCartPoleRLEnv(cfg)
%CREATEDOUBLECARTPOLERLENV Continuous-action RL environment for DDPG.
%
% Observation: [x; dx; theta1; dtheta1; theta2; dtheta2].
% Action: horizontal cart force bounded by +/- cfg.forceLimit N.
% Training includes plant parameter randomization and random force noise.

if nargin < 1 || isempty(cfg)
    cfg = experiment4Config();
end

observationInfo = rlNumericSpec([6 1], ...
    'LowerLimit', [-inf; -inf; -pi; -inf; -pi; -inf], ...
    'UpperLimit', [ inf;  inf;  pi;  inf;  pi;  inf]);
observationInfo.Name = 'double_pendulum_states';

actionInfo = rlNumericSpec([1 1], ...
    'LowerLimit', -cfg.forceLimit, ...
    'UpperLimit', cfg.forceLimit);
actionInfo.Name = 'cart_force';

env = rlFunctionEnv(observationInfo, actionInfo, @stepFunction, @resetFunction);

    function [initialObservation, loggedSignals] = resetFunction()
        loggedSignals.p = samplePlantParameters(cfg, cfg.rl.paramRandomization);
        x0 = cfg.initialState;
        x0(1) = 0.08*randn;
        x0(2) = 0.04*randn;
        x0(3) = (3 + 12*rand)*pi/180*sign(randn);
        x0(4) = 0.05*randn;
        x0(5) = (10*rand)*pi/180*sign(randn);
        x0(6) = 0.05*randn;
        loggedSignals.state = x0;
        loggedSignals.previousAction = 0;
        loggedSignals.step = 0;
        initialObservation = x0;
    end

    function [nextObservation, reward, isDone, loggedSignals] = stepFunction(action, loggedSignals)
        u = double(action(1));
        u = min(max(u, -cfg.forceLimit), cfg.forceLimit);
        disturbance = cfg.rl.trainDisturbanceStd*randn;
        loggedSignals.step = loggedSignals.step + 1;

        % Occasional impulse forces force the policy to learn recovery.
        if rand < 0.006
            disturbance = disturbance + 20*(2*rand - 1);
        end

        x = loggedSignals.state;
        nextObservation = simulatePlantStep(x, u + disturbance, cfg.dt, loggedSignals.p);

        angleCost = 160*nextObservation(3)^2 + 240*nextObservation(5)^2;
        velocityCost = 0.5*nextObservation(2)^2 + 5*nextObservation(4)^2 + 8*nextObservation(6)^2;
        positionCost = 8*nextObservation(1)^2;
        actionCost = 0.0005*u^2 + 0.002*(u - loggedSignals.previousAction)^2;
        uprightBonus = 2.5*exp(-35*(nextObservation(3)^2 + nextObservation(5)^2));
        reward = uprightBonus - 0.02*(angleCost + velocityCost + positionCost + actionCost);

        isFailed = abs(nextObservation(1)) > cfg.eval.failurePosition || ...
            max(abs(nextObservation([3 5]))) > cfg.eval.failureAngle;
        isTimeout = loggedSignals.step >= cfg.rl.maxSteps;
        isDone = isFailed || isTimeout;
        if isFailed
            reward = reward - 30;
        end

        loggedSignals.state = nextObservation;
        loggedSignals.previousAction = u;
    end
end
