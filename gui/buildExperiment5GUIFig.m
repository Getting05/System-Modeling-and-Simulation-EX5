function buildExperiment5GUIFig()
%BUILDEXPERIMENT5GUIfIG Generate a .fig layout file from the code GUI.
%
% The submitted GUI is code-based for easy version control. If the teacher
% requires a separate FIG layout file, run this script in MATLAB once. It
% opens the GUI, saves the current layout as gui/experiment5_gui.fig, and
% closes the temporary window.

setupExperiment5Path();
h = experiment5_gui('returnFigure');
outFile = fullfile(fileparts(mfilename('fullpath')), 'experiment5_gui.fig');
savefig(h, outFile);
close(h);
fprintf('Experiment 5 GUI FIG written to: %s\n', outFile);
end
