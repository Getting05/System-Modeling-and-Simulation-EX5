function setupExperiment4Path()
%SETUPEXPERIMENT4PATH Add all experiment-4 folders to the MATLAB path.
%
% Run this file once after opening MATLAB in the "源程序" directory:
%   setupExperiment4Path

rootDir = fileparts(mfilename('fullpath'));
addpath(rootDir);
addpath(genpath(fullfile(rootDir, 'baseline')));
addpath(genpath(fullfile(rootDir, 'core')));
addpath(genpath(fullfile(rootDir, 'controllers')));
addpath(genpath(fullfile(rootDir, 'lstm')));
addpath(genpath(fullfile(rootDir, 'rl')));
addpath(genpath(fullfile(rootDir, 'evaluation')));
addpath(genpath(fullfile(rootDir, 'model')));

fprintf('Experiment 4 path configured: %s\n', rootDir);
fprintf('Available controller interface: Fx = Controller(states), states is 6-by-1.\n');
end
