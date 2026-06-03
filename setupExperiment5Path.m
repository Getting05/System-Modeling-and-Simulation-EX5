function setupExperiment5Path()
%SETUPEXPERIMENT5PATH Add Experiment 5 GUI and Experiment 4 code to path.
%
% This script keeps Experiment 4 source files unchanged and only adds the
% GUI wrapper files. It can be executed repeatedly without side effects.

rootDir = fileparts(mfilename('fullpath'));
addpath(rootDir);
addpath(genpath(fullfile(rootDir, 'baseline')));
addpath(genpath(fullfile(rootDir, 'core')));
addpath(genpath(fullfile(rootDir, 'controllers')));
addpath(genpath(fullfile(rootDir, 'lstm')));
addpath(genpath(fullfile(rootDir, 'rl')));
addpath(genpath(fullfile(rootDir, 'evaluation')));
addpath(genpath(fullfile(rootDir, 'model')));
addpath(genpath(fullfile(rootDir, 'gui')));
addpath(genpath(fullfile(rootDir, 'assets')));

fprintf('Experiment 5 GUI path configured: %s\n', rootDir);
end
