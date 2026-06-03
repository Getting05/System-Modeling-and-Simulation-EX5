function p = samplePlantParameters(cfg, randomizationAmount)
%SAMPLEPLANTPARAMETERS Generate a plant instance for robust training.
%
% randomizationAmount = 0 means the nominal model; 0.10 means each mass or
% length varies uniformly within +/-10 percent.

if nargin < 2
    randomizationAmount = 0;
end
p = cfg.nominal;
scale = @() 1 + randomizationAmount*(2*rand - 1);
p.M = p.M*scale();
p.m = p.m*scale();
p.l1 = p.l1*scale();
p.l2 = p.l2*scale();
p.forceSign = cfg.forceSign;
end
