# Experiment 5 GUI wrapper

## Run

1. Open MATLAB R2021a or later.
2. Set the current folder to this `source_code` directory.
3. Execute:

```matlab
runExperiment5GUI
```

The GUI wraps the Experiment 4 double inverted pendulum project and provides:

- plant parameter input and qualitative analysis;
- LQR `Q/R` input and feedback gain `K` output;
- LSTM/DDPG/NMPC controller selection and optional training entrance;
- offline nonlinear simulation and Simscape simulation entrance;
- response curves, metrics table, and result export.

## Optional FIG export

The GUI is implemented as code for better readability and easier modification. If a separate MATLAB `.fig` layout file is required, execute:

```matlab
buildExperiment5GUIFig
```

The script saves `gui/experiment5_gui.fig` automatically.

## Main files

- `runExperiment5GUI.m`: GUI entry script.
- `setupExperiment5Path.m`: path configuration.
- `gui/experiment5_gui.m`: main GUI layout and callback functions.
- `gui/experiment5RunOfflineScenario.m`: one-scenario nonlinear closed-loop evaluation used by GUI.
- `gui/buildExperiment5GUIFig.m`: optional `.fig` export script.
- `baseline/`, `core/`, `controllers/`, `lstm/`, `rl/`, `evaluation/`, `model/`: inherited from Experiment 4.
