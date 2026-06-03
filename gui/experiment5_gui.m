function hFig = experiment5_gui(varargin)
%EXPERIMENT5_GUI MATLAB GUI wrapper for the double inverted pendulum system.
%
% This GUI is written with ordinary figure/uicontrol/uitable objects so it
% can run in MATLAB R2021a without App Designer. The four functional areas
% correspond to Experiment 5 requirements:
%   1) plant parameters and qualitative analysis;
%   2) LQR/advanced-controller parameter input and gain output;
%   3) offline/Simscape simulation control;
%   4) response curves, metrics, and running messages.

if nargin > 0 && strcmpi(varargin{1}, 'returnFigure')
    returnOnly = true;
else
    returnOnly = false;
end

setupExperiment5Path();
cfg = experiment4Config();

hFig = figure('Name', 'Experiment 5 Double Inverted Pendulum GUI', ...
    'NumberTitle', 'off', ...
    'MenuBar', 'none', ...
    'ToolBar', 'none', ...
    'Color', [0.96 0.97 0.99], ...
    'Units', 'normalized', ...
    'Position', [0.04 0.06 0.92 0.84], ...
    'Resize', 'on');

handles = struct();
handles.cfg = cfg;
handles.params = cfg.nominal;
handles.controllers = {'LQR','LSTM','DDPG'};
handles.lastResult = [];
handles.rootDir = cfg.rootDir;

% -------------------------------------------------------------------------
% Top title and help text
% -------------------------------------------------------------------------
uicontrol(hFig, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.01 0.955 0.98 0.035], ...
    'BackgroundColor', [0.16 0.31 0.56], ...
    'ForegroundColor', 'white', ...
    'FontSize', 14, 'FontWeight', 'bold', ...
    'String', '实验5：控制系统 GUI 界面的设计与实现——二阶倒立摆控制系统封装');

% -------------------------------------------------------------------------
% Panel 1: system parameters and qualitative analysis
% -------------------------------------------------------------------------
handles.panelPlant = uipanel(hFig, 'Title', '1. 二阶倒立摆结构参数输入及定性分析', ...
    'Units', 'normalized', 'Position', [0.01 0.50 0.32 0.44], ...
    'FontSize', 10, 'FontWeight', 'bold', 'BackgroundColor', [0.98 0.98 1.00]);

handles.axDiagram = axes('Parent', handles.panelPlant, 'Units', 'normalized', ...
    'Position', [0.06 0.36 0.42 0.54]);
showPlantDiagram(handles.axDiagram, cfg);

handles.paramEdits = struct();
paramNames = {'M','m','l1','l2','g'};
paramLabels = {'小车质量 M / kg','摆杆质量 m / kg','下摆杆长度 l1 / m','上摆杆长度 l2 / m','重力加速度 g / m/s^2'};
paramValues = [cfg.nominal.M, cfg.nominal.m, cfg.nominal.l1, cfg.nominal.l2, cfg.nominal.g];
for i = 1:numel(paramNames)
    y = 0.86 - (i-1)*0.105;
    uicontrol(handles.panelPlant, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [0.53 y 0.26 0.055], 'BackgroundColor', [0.98 0.98 1.00], ...
        'HorizontalAlignment', 'right', 'String', paramLabels{i});
    handles.paramEdits.(paramNames{i}) = uicontrol(handles.panelPlant, 'Style', 'edit', ...
        'Units', 'normalized', 'Position', [0.81 y 0.13 0.06], ...
        'BackgroundColor', 'white', 'String', num2str(paramValues(i), '%.4g'));
end

uicontrol(handles.panelPlant, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.06 0.245 0.12 0.05], 'BackgroundColor', [0.98 0.98 1.00], ...
    'HorizontalAlignment', 'right', 'String', 'q0 / deg');
handles.editQ0 = uicontrol(handles.panelPlant, 'Style', 'edit', 'Units', 'normalized', ...
    'Position', [0.20 0.25 0.11 0.055], 'BackgroundColor', 'white', ...
    'String', num2str(cfg.initial.q0Deg));

uicontrol(handles.panelPlant, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.33 0.245 0.12 0.05], 'BackgroundColor', [0.98 0.98 1.00], ...
    'HorizontalAlignment', 'right', 'String', 'q1 / deg');
handles.editQ1 = uicontrol(handles.panelPlant, 'Style', 'edit', 'Units', 'normalized', ...
    'Position', [0.47 0.25 0.11 0.055], 'BackgroundColor', 'white', ...
    'String', num2str(cfg.initial.q1Deg));

handles.btnAnalyze = uicontrol(handles.panelPlant, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.63 0.245 0.14 0.07], 'String', '定性分析', ...
    'FontWeight', 'bold', 'Callback', @onAnalyzePlant);
handles.btnDefault = uicontrol(handles.panelPlant, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.79 0.245 0.14 0.07], 'String', '默认参数', ...
    'Callback', @onDefaultParams);

handles.textPole = makeOutputBox(handles.panelPlant, [0.06 0.135 0.88 0.085], '开环极点：');
handles.textCtr = makeOutputBox(handles.panelPlant, [0.06 0.055 0.42 0.060], '能控性：');
handles.textObs = makeOutputBox(handles.panelPlant, [0.52 0.055 0.42 0.060], '能观性：');

% -------------------------------------------------------------------------
% Panel 2: controller parameters and LQR gain
% -------------------------------------------------------------------------
handles.panelControl = uipanel(hFig, 'Title', '2. LQR/先进控制参数输入及状态反馈阵输出', ...
    'Units', 'normalized', 'Position', [0.34 0.50 0.31 0.44], ...
    'FontSize', 10, 'FontWeight', 'bold', 'BackgroundColor', [1.00 0.99 0.97]);

uicontrol(handles.panelControl, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.04 0.87 0.18 0.055], 'BackgroundColor', [1.00 0.99 0.97], ...
    'HorizontalAlignment', 'right', 'String', '控制算法');
handles.popupController = uicontrol(handles.panelControl, 'Style', 'popupmenu', ...
    'Units', 'normalized', 'Position', [0.24 0.875 0.24 0.06], ...
    'String', {'LQR','LSTM','DDPG','NMPC'}, 'BackgroundColor', 'white');

uicontrol(handles.panelControl, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.52 0.87 0.18 0.055], 'BackgroundColor', [1.00 0.99 0.97], ...
    'HorizontalAlignment', 'right', 'String', '仿真时长 / s');
handles.editSimTime = uicontrol(handles.panelControl, 'Style', 'edit', ...
    'Units', 'normalized', 'Position', [0.72 0.875 0.18 0.06], ...
    'BackgroundColor', 'white', 'String', num2str(cfg.simTime));

uicontrol(handles.panelControl, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.04 0.785 0.40 0.045], 'BackgroundColor', [1.00 0.99 0.97], ...
    'HorizontalAlignment', 'left', 'FontWeight', 'bold', 'String', 'LQR 权重 Q 对角元素');

qDefault = diag(cfg.lqr.Q);
handles.qEdits = gobjects(1,6);
qLabels = {'x','dx','theta1','dtheta1','theta2','dtheta2'};
for i = 1:6
    col = mod(i-1,3);
    row = floor((i-1)/3);
    x = 0.06 + col*0.30;
    y = 0.70 - row*0.105;
    uicontrol(handles.panelControl, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [x y+0.015 0.11 0.04], 'BackgroundColor', [1.00 0.99 0.97], ...
        'HorizontalAlignment', 'right', 'String', qLabels{i});
    handles.qEdits(i) = uicontrol(handles.panelControl, 'Style', 'edit', 'Units', 'normalized', ...
        'Position', [x+0.12 y 0.14 0.06], 'BackgroundColor', 'white', ...
        'String', num2str(qDefault(i), '%.4g'));
end

uicontrol(handles.panelControl, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.07 0.49 0.10 0.05], 'BackgroundColor', [1.00 0.99 0.97], ...
    'HorizontalAlignment', 'right', 'String', 'R');
handles.editR = uicontrol(handles.panelControl, 'Style', 'edit', 'Units', 'normalized', ...
    'Position', [0.19 0.495 0.13 0.06], 'BackgroundColor', 'white', ...
    'String', num2str(cfg.lqr.R));

handles.btnComputeLQR = uicontrol(handles.panelControl, 'Style', 'pushbutton', ...
    'Units', 'normalized', 'Position', [0.36 0.49 0.18 0.07], ...
    'String', '计算 K', 'FontWeight', 'bold', 'Callback', @onComputeLQR);
handles.btnTrainLSTM = uicontrol(handles.panelControl, 'Style', 'pushbutton', ...
    'Units', 'normalized', 'Position', [0.58 0.49 0.16 0.07], ...
    'String', '训练 LSTM', 'Callback', @onTrainLSTM);
handles.btnTrainDDPG = uicontrol(handles.panelControl, 'Style', 'pushbutton', ...
    'Units', 'normalized', 'Position', [0.77 0.49 0.16 0.07], ...
    'String', '训练 DDPG', 'Callback', @onTrainDDPG);

handles.tableK = uitable(handles.panelControl, 'Units', 'normalized', ...
    'Position', [0.05 0.20 0.90 0.24], ...
    'Data', zeros(1,6), 'ColumnName', qLabels, 'RowName', {'K'}, ...
    'ColumnEditable', false(1,6));
handles.textK = makeOutputBox(handles.panelControl, [0.05 0.055 0.90 0.11], 'K 尚未计算。');

% -------------------------------------------------------------------------
% Panel 3: simulation operation
% -------------------------------------------------------------------------
handles.panelSim = uipanel(hFig, 'Title', '3. 算法选择、仿真运行与指标输出', ...
    'Units', 'normalized', 'Position', [0.66 0.50 0.33 0.44], ...
    'FontSize', 10, 'FontWeight', 'bold', 'BackgroundColor', [0.97 1.00 0.98]);

uicontrol(handles.panelSim, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.04 0.875 0.18 0.055], 'BackgroundColor', [0.97 1.00 0.98], ...
    'HorizontalAlignment', 'right', 'String', '测试工况');
handles.popupScenario = uicontrol(handles.panelSim, 'Style', 'popupmenu', ...
    'Units', 'normalized', 'Position', [0.24 0.88 0.34 0.06], ...
    'String', {'Nominal','InputDisturbance','ParameterPlus10Percent','CombinedUncertainty'}, ...
    'BackgroundColor', 'white');

uicontrol(handles.panelSim, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.62 0.875 0.18 0.055], 'BackgroundColor', [0.97 1.00 0.98], ...
    'HorizontalAlignment', 'right', 'String', '步长 / s');
handles.editDt = uicontrol(handles.panelSim, 'Style', 'edit', 'Units', 'normalized', ...
    'Position', [0.82 0.88 0.12 0.06], 'BackgroundColor', 'white', ...
    'String', num2str(cfg.dt));

handles.chkLQR = uicontrol(handles.panelSim, 'Style', 'checkbox', 'Units', 'normalized', ...
    'Position', [0.08 0.79 0.16 0.055], 'BackgroundColor', [0.97 1.00 0.98], ...
    'String', 'LQR', 'Value', 1);
handles.chkLSTM = uicontrol(handles.panelSim, 'Style', 'checkbox', 'Units', 'normalized', ...
    'Position', [0.28 0.79 0.18 0.055], 'BackgroundColor', [0.97 1.00 0.98], ...
    'String', 'LSTM', 'Value', 1);
handles.chkDDPG = uicontrol(handles.panelSim, 'Style', 'checkbox', 'Units', 'normalized', ...
    'Position', [0.50 0.79 0.18 0.055], 'BackgroundColor', [0.97 1.00 0.98], ...
    'String', 'DDPG', 'Value', 1);
handles.chkNMPC = uicontrol(handles.panelSim, 'Style', 'checkbox', 'Units', 'normalized', ...
    'Position', [0.72 0.79 0.18 0.055], 'BackgroundColor', [0.97 1.00 0.98], ...
    'String', 'NMPC', 'Value', 0);

handles.btnOffline = uicontrol(handles.panelSim, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.06 0.685 0.25 0.075], 'String', '离线仿真', ...
    'FontWeight', 'bold', 'Callback', @onOfflineSim);
handles.btnSimscape = uicontrol(handles.panelSim, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.37 0.685 0.25 0.075], 'String', 'Simscape仿真', ...
    'FontWeight', 'bold', 'Callback', @onSimscapeSim);
handles.btnSave = uicontrol(handles.panelSim, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.68 0.685 0.25 0.075], 'String', '保存结果', ...
    'Callback', @onSaveResult);

handles.tableMetrics = uitable(handles.panelSim, 'Units', 'normalized', ...
    'Position', [0.04 0.25 0.92 0.39], 'Data', cell(0,6), ...
    'ColumnName', {'Controller','RMS angle/deg','Max angle/deg','RMS x/m','RMS F/N','Success'}, ...
    'ColumnEditable', false(1,6));

handles.textStatus = uicontrol(handles.panelSim, 'Style', 'listbox', 'Units', 'normalized', ...
    'Position', [0.04 0.055 0.92 0.15], 'BackgroundColor', 'white', ...
    'String', {'GUI 已启动。请先完成定性分析或计算 K。'}, 'Max', 2, 'Min', 0);

% -------------------------------------------------------------------------
% Panel 4: response curves
% -------------------------------------------------------------------------
handles.panelPlot = uipanel(hFig, 'Title', '4. 仿真结果曲线展示', ...
    'Units', 'normalized', 'Position', [0.01 0.02 0.98 0.46], ...
    'FontSize', 10, 'FontWeight', 'bold', 'BackgroundColor', 'white');

handles.axX = axes('Parent', handles.panelPlot, 'Units', 'normalized', 'Position', [0.06 0.58 0.40 0.32]);
ylabel(handles.axX, 'x / m'); title(handles.axX, '小车位移'); grid(handles.axX, 'on');
handles.axTheta1 = axes('Parent', handles.panelPlot, 'Units', 'normalized', 'Position', [0.56 0.58 0.40 0.32]);
ylabel(handles.axTheta1, '\theta_1 / deg'); title(handles.axTheta1, '一级摆角'); grid(handles.axTheta1, 'on');
handles.axTheta2 = axes('Parent', handles.panelPlot, 'Units', 'normalized', 'Position', [0.06 0.12 0.40 0.32]);
ylabel(handles.axTheta2, '\theta_2 / deg'); xlabel(handles.axTheta2, 'Time / s'); title(handles.axTheta2, '二级摆角'); grid(handles.axTheta2, 'on');
handles.axForce = axes('Parent', handles.panelPlot, 'Units', 'normalized', 'Position', [0.56 0.12 0.40 0.32]);
ylabel(handles.axForce, 'F_x / N'); xlabel(handles.axForce, 'Time / s'); title(handles.axForce, '控制力'); grid(handles.axForce, 'on');

% Initialize LQR information.
guidata(hFig, handles);
onAnalyzePlant();
onComputeLQR();

if returnOnly
    return;
end

% =========================================================================
% Callback functions
% =========================================================================
    function onDefaultParams(varargin)
        handles = guidata(hFig);
        set(handles.paramEdits.M, 'String', num2str(cfg.nominal.M));
        set(handles.paramEdits.m, 'String', num2str(cfg.nominal.m));
        set(handles.paramEdits.l1, 'String', num2str(cfg.nominal.l1));
        set(handles.paramEdits.l2, 'String', num2str(cfg.nominal.l2));
        set(handles.paramEdits.g, 'String', num2str(cfg.nominal.g));
        set(handles.editQ0, 'String', num2str(cfg.initial.q0Deg));
        set(handles.editQ1, 'String', num2str(cfg.initial.q1Deg));
        appendStatus('已恢复实验四名义参数。');
        guidata(hFig, handles);
    end

    function onAnalyzePlant(varargin)
        handles = guidata(hFig);
        try
            [p, q0Deg, q1Deg] = readPlantParams(handles);
            experiment5AssignBaseVariables(p, q0Deg, q1Deg, handles.cfg);
            [A, B, C, ~] = buildLinearModel(p);
            poles = eig(A);
            n = size(A, 1);
            ctrRank = rank(ctrb(A, B));
            obsRank = rank(obsv(A, C));
            set(handles.textPole, 'String', sprintf('开环极点：%s', formatComplexList(poles, 4)));
            if ctrRank == n
                ctrText = sprintf('能控性：能控，rank=%d/%d', ctrRank, n);
            else
                ctrText = sprintf('能控性：不能控，rank=%d/%d', ctrRank, n);
            end
            if obsRank == n
                obsText = sprintf('能观性：能观，rank=%d/%d', obsRank, n);
            else
                obsText = sprintf('能观性：不能观，rank=%d/%d', obsRank, n);
            end
            set(handles.textCtr, 'String', ctrText);
            set(handles.textObs, 'String', obsText);
            handles.params = p;
            appendStatus('已完成线性化模型、极点、能控性与能观性分析。');
        catch ME
            errordlg(ME.message, '定性分析错误');
            appendStatus(['定性分析失败：' ME.message]);
        end
        guidata(hFig, handles);
    end

    function onComputeLQR(varargin)
        handles = guidata(hFig);
        try
            [p, q0Deg, q1Deg] = readPlantParams(handles);
            experiment5AssignBaseVariables(p, q0Deg, q1Deg, handles.cfg);
            Qdiag = zeros(6,1);
            for iQ = 1:6
                Qdiag(iQ) = readPositiveScalar(handles.qEdits(iQ), ['Q(' num2str(iQ) ',' num2str(iQ) ')']);
            end
            R = readPositiveScalar(handles.editR, 'R');
            Q = diag(Qdiag);
            [K, ~, ~] = computeLQRGain(p, Q, R);
            global K_LQR
            K_LQR = K;
            assignin('base', 'K_LQR', K_LQR);
            set(handles.tableK, 'Data', K);
            set(handles.textK, 'String', ['状态反馈阵 K = ' mat2str(K, 4)]);
            appendStatus('LQR 状态反馈阵 K 已计算并写入 base workspace。');
        catch ME
            errordlg(ME.message, 'LQR 参数错误');
            appendStatus(['K 计算失败：' ME.message]);
        end
        guidata(hFig, handles);
    end

    function onTrainLSTM(varargin)
        choice = questdlg(['LSTM 训练会生成专家轨迹并训练神经网络，耗时较长。' newline ...
            '是否使用当前配置开始训练？'], '训练 LSTM', '开始训练', '取消', '取消');
        if ~strcmp(choice, '开始训练')
            return;
        end
        try
            appendStatus('开始生成 LSTM 专家轨迹，请等待 MATLAB 命令行输出。');
            cfgLocal = experiment4Config();
            generateLSTMTrainingData(cfgLocal.lstm.teacher, cfgLocal.lstm.numEpisodes);
            appendStatus('专家轨迹生成完成，开始训练 LSTM。');
            trainLSTMController();
            appendStatus('LSTM 训练完成，模型已保存至 trained_models。');
        catch ME
            errordlg(ME.message, 'LSTM 训练错误');
            appendStatus(['LSTM 训练失败：' ME.message]);
        end
    end

    function onTrainDDPG(varargin)
        choice = questdlg(['DDPG 训练通常需要较长时间，并依赖 Reinforcement Learning Toolbox。' newline ...
            '是否立即开始训练？'], '训练 DDPG', '开始训练', '取消', '取消');
        if ~strcmp(choice, '开始训练')
            return;
        end
        try
            appendStatus('开始训练 DDPG agent，请等待训练监视器输出。');
            trainDDPGController();
            appendStatus('DDPG 训练完成，agent 已保存至 trained_models。');
        catch ME
            errordlg(ME.message, 'DDPG 训练错误');
            appendStatus(['DDPG 训练失败：' ME.message]);
        end
    end

    function onOfflineSim(varargin)
        handles = guidata(hFig);
        try
            controllerList = getSelectedControllers(handles);
            if isempty(controllerList)
                error('至少选择一种控制器。');
            end
            [p, q0Deg, q1Deg] = readPlantParams(handles);
            experiment5AssignBaseVariables(p, q0Deg, q1Deg, handles.cfg);
            simTime = readPositiveScalar(handles.editSimTime, '仿真时长');
            dt = readPositiveScalar(handles.editDt, '步长');
            scenarioItems = get(handles.popupScenario, 'String');
            scenarioName = scenarioItems{get(handles.popupScenario, 'Value')};

            appendStatus(['开始离线仿真：' scenarioName '，控制器：' strjoin(controllerList, ', ')]);
            result = experiment5RunOfflineScenario(controllerList, scenarioName, p, q0Deg, q1Deg, simTime, dt);
            handles.lastResult = result;
            updateMetricTable(handles, result.metrics);
            plotResult(handles, result.records);
            appendStatus('离线仿真完成，曲线与指标已更新。');
        catch ME
            errordlg(ME.message, '离线仿真错误');
            appendStatus(['离线仿真失败：' ME.message]);
        end
        guidata(hFig, handles);
    end

    function onSimscapeSim(varargin)
        handles = guidata(hFig);
        try
            controllerList = getSelectedControllers(handles);
            if isempty(controllerList)
                error('至少选择一种控制器。');
            end
            appendStatus(['开始调用 Simscape 模型：' strjoin(controllerList, ', ')]);
            metrics = runSimscapeControllerComparison(controllerList);
            if istable(metrics)
                updateMetricTableFromTable(handles, metrics);
            end
            imgPath = fullfile(handles.cfg.resultsDir, 'simscape_controller_comparison.png');
            if exist(imgPath, 'file') == 2
                showSavedSimscapeImage(handles, imgPath);
            end
            appendStatus('Simscape 仿真完成，结果已写入 results 文件夹。');
        catch ME
            errordlg(ME.message, 'Simscape 仿真错误');
            appendStatus(['Simscape 仿真失败：' ME.message]);
        end
        guidata(hFig, handles);
    end

    function onSaveResult(varargin)
        handles = guidata(hFig);
        try
            if isempty(handles.lastResult)
                error('当前没有可保存的离线仿真结果，请先点击“离线仿真”。');
            end
            outDir = handles.cfg.resultsDir;
            if exist(outDir, 'dir') ~= 7
                mkdir(outDir);
            end
            outCsv = fullfile(outDir, 'experiment5_gui_metrics.csv');
            writetable(handles.lastResult.metrics, outCsv);
            outFig = fullfile(outDir, 'experiment5_gui_response.png');
            exportgraphics(handles.panelPlot, outFig, 'Resolution', 220);
            appendStatus(['结果已保存：' outCsv]);
            appendStatus(['曲线已保存：' outFig]);
        catch ME
            errordlg(ME.message, '保存结果错误');
            appendStatus(['保存失败：' ME.message]);
        end
    end

% =========================================================================
% UI helper functions
% =========================================================================
    function appendStatus(message)
        handlesNow = guidata(hFig);
        if isempty(handlesNow) || ~isfield(handlesNow, 'textStatus')
            return;
        end
        old = get(handlesNow.textStatus, 'String');
        if ischar(old)
            old = {old};
        end
        stamp = datestr(now, 'HH:MM:SS');
        newList = [old(:); {[stamp '  ' message]}];
        if numel(newList) > 80
            newList = newList(end-79:end);
        end
        set(handlesNow.textStatus, 'String', newList, 'Value', numel(newList));
        drawnow;
    end
end

% =========================================================================
% Local functions outside the main GUI closure
% =========================================================================
function h = makeOutputBox(parent, pos, content)
h = uicontrol(parent, 'Style', 'text', 'Units', 'normalized', ...
    'Position', pos, 'BackgroundColor', 'white', ...
    'HorizontalAlignment', 'left', 'FontName', 'Consolas', ...
    'String', content);
end

function showPlantDiagram(ax, cfg)
cla(ax);
assetPath = fullfile(cfg.rootDir, 'assets', 'double_cart_pole_diagram.png');
if exist(assetPath, 'file') == 2
    img = imread(assetPath);
    axes(ax); %#ok<LAXES>
    imshow(img, 'Parent', ax);
else
    axes(ax); %#ok<LAXES>
    plot(ax, [0 1], [0 0], 'k-', 'LineWidth', 2); hold(ax, 'on');
    rectangle('Parent', ax, 'Position', [0.35 -0.08 0.28 0.16], 'Curvature', 0.04);
    plot(ax, [0.49 0.40 0.32], [0.08 0.56 0.88], 'LineWidth', 2);
    plot(ax, 0.49, 0.08, 'ko', 0.40, 0.56, 'ko', 0.32, 0.88, 'ko');
    axis(ax, 'equal'); axis(ax, 'off');
end
title(ax, '结构示意图', 'FontSize', 9);
end

function [p, q0Deg, q1Deg] = readPlantParams(handles)
p = struct();
p.M = readPositiveScalar(handles.paramEdits.M, 'M');
p.m = readPositiveScalar(handles.paramEdits.m, 'm');
p.l1 = readPositiveScalar(handles.paramEdits.l1, 'l1');
p.l2 = readPositiveScalar(handles.paramEdits.l2, 'l2');
p.g = readPositiveScalar(handles.paramEdits.g, 'g');
p.forceSign = handles.cfg.forceSign;
q0Deg = str2double(get(handles.editQ0, 'String'));
q1Deg = str2double(get(handles.editQ1, 'String'));
if ~isfinite(q0Deg) || ~isfinite(q1Deg)
    error('初始角度必须是有限数值。');
end
end

function value = readPositiveScalar(handle, name)
value = str2double(get(handle, 'String'));
if ~isfinite(value) || value <= 0
    error('%s 必须为正数。', name);
end
end

function experiment5AssignBaseVariables(p, q0Deg, q1Deg, cfg)
global M m l1 l2 g FORCE_SIGN_NMPC
M = p.M; m = p.m; l1 = p.l1; l2 = p.l2; g = p.g;
FORCE_SIGN_NMPC = cfg.forceSign;
assignin('base', 'M', M);
assignin('base', 'm', m);
assignin('base', 'l1', l1);
assignin('base', 'l2', l2);
assignin('base', 'g', g);
assignin('base', 'x_0', cfg.initial.x0);
assignin('base', 'y_0', cfg.initial.y0);
assignin('base', 'q_0', q0Deg);
assignin('base', 'q_1', q1Deg);
assignin('base', 'theta1_0', q0Deg);
assignin('base', 'theta2_0', q0Deg + q1Deg);
assignin('base', 'wheel_damping', cfg.wheelDamping);
assignin('base', 'joint_damping', cfg.jointDamping);
end

function str = formatComplexList(values, precision)
parts = cell(1, numel(values));
fmt = ['%.' num2str(precision) 'g'];
for i = 1:numel(values)
    re = real(values(i));
    im = imag(values(i));
    if abs(im) < 1e-10
        parts{i} = sprintf(fmt, re);
    elseif im >= 0
        parts{i} = [sprintf(fmt, re) '+' sprintf(fmt, im) 'i'];
    else
        parts{i} = [sprintf(fmt, re) sprintf(fmt, im) 'i'];
    end
end
str = strjoin(parts, ', ');
end

function list = getSelectedControllers(handles)
list = {};
if get(handles.chkLQR, 'Value'), list{end+1} = 'LQR'; end %#ok<AGROW>
if get(handles.chkLSTM, 'Value'), list{end+1} = 'LSTM'; end %#ok<AGROW>
if get(handles.chkDDPG, 'Value'), list{end+1} = 'DDPG'; end %#ok<AGROW>
if get(handles.chkNMPC, 'Value'), list{end+1} = 'NMPC'; end %#ok<AGROW>
end

function updateMetricTable(handles, metrics)
data = cell(height(metrics), 6);
for i = 1:height(metrics)
    data{i,1} = metrics.Controller{i};
    data{i,2} = sprintf('%.4f', metrics.RMS_Angle_deg(i));
    data{i,3} = sprintf('%.4f', metrics.Max_Angle_deg(i));
    data{i,4} = sprintf('%.4f', metrics.RMS_Position_m(i));
    data{i,5} = sprintf('%.4f', metrics.RMS_Force_N(i));
    data{i,6} = string(metrics.Success(i));
end
set(handles.tableMetrics, 'Data', data);
end

function updateMetricTableFromTable(handles, metrics)
data = cell(height(metrics), 6);
for i = 1:height(metrics)
    if iscell(metrics.Controller)
        data{i,1} = metrics.Controller{i};
    else
        data{i,1} = char(metrics.Controller(i));
    end
    data{i,2} = sprintf('%.4f', metrics.RMS_Angle_deg(i));
    data{i,3} = sprintf('%.4f', metrics.Max_Angle_deg(i));
    data{i,4} = sprintf('%.4f', metrics.RMS_Position_m(i));
    data{i,5} = sprintf('%.4f', metrics.RMS_Force_N(i));
    data{i,6} = '-';
end
set(handles.tableMetrics, 'Data', data);
end

function plotResult(handles, records)
axesList = {handles.axX, handles.axTheta1, handles.axTheta2, handles.axForce};
for iAx = 1:numel(axesList)
    cla(axesList{iAx}); hold(axesList{iAx}, 'on'); grid(axesList{iAx}, 'on');
end
labels = cell(1, numel(records));
for i = 1:numel(records)
    t = records(i).time;
    X = records(i).X;
    U = records(i).U;
    labels{i} = records(i).controller;
    plot(handles.axX, t, X(1,:), 'LineWidth', 1.1);
    plot(handles.axTheta1, t, X(3,:)*180/pi, 'LineWidth', 1.1);
    plot(handles.axTheta2, t, X(5,:)*180/pi, 'LineWidth', 1.1);
    plot(handles.axForce, t, U, 'LineWidth', 1.1);
end
ylabel(handles.axX, 'x / m'); title(handles.axX, '小车位移');
ylabel(handles.axTheta1, '\theta_1 / deg'); title(handles.axTheta1, '一级摆角');
ylabel(handles.axTheta2, '\theta_2 / deg'); xlabel(handles.axTheta2, 'Time / s'); title(handles.axTheta2, '二级摆角');
ylabel(handles.axForce, 'F_x / N'); xlabel(handles.axForce, 'Time / s'); title(handles.axForce, '控制力');
legend(handles.axForce, labels, 'Location', 'best');
end

function showSavedSimscapeImage(handles, imgPath)
img = imread(imgPath);
cla(handles.axX); cla(handles.axTheta1); cla(handles.axTheta2); cla(handles.axForce);
axes(handles.axX); %#ok<LAXES>
imshow(img, 'Parent', handles.axX);
title(handles.axX, 'Simscape 结果图已生成');
axis(handles.axTheta1, 'off'); axis(handles.axTheta2, 'off'); axis(handles.axForce, 'off');
end
