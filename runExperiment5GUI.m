function runExperiment5GUI()
%RUNEXPERIMENT5GUI Entry script for Experiment 5 GUI.
%
% Put MATLAB current folder at this source_code directory, then execute:
%   runExperiment5GUI
%
% The GUI wraps the Experiment 4 double inverted pendulum control workflow:
% system parameter analysis, LQR gain calculation, advanced controller
% selection, offline simulation, Simscape simulation, and result display.

setupExperiment5Path();
initExperiment4('LQR');
experiment5_gui();
end
