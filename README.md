# 实验4：二阶倒立摆先进控制算法扩展说明

## 1. 与实验三接口的对应关系

本代码包直接复用实验三二阶倒立摆模型的控制器接口：

```matlab
Fx = Controller(states)
states = [x; dx; theta1; dtheta1; theta2; dtheta2]
```

其中 `theta1=q0`，`theta2=q0+q1` 均为相对竖直向上方向的绝对角度；角度输入应使用弧度。原模型中 `controllers` 子系统内的 `Interpreted MATLAB Function` 模块原本调用 `LQRControl`，`selectControllerInModel.m` 会将其自动切换为 `NMPCControl`、`LSTMControl` 或 `RLControl`，不改变 Simscape 被控对象结构。

## 2. 本次补充的控制器

### 2.1 LSTM 神经网络控制器

实现文件：

- `lstm/generateLSTMTrainingData.m`
- `lstm/trainLSTMController.m`
- `controllers/LSTMControl.m`

实现思路为“专家轨迹监督学习”。首先利用已有 LQR 或 NMPC 控制器作为专家，在非线性双倒立摆模型上生成多条状态—控制力序列，并在训练数据中引入随机外力与物理参数随机化。随后使用 LSTM 建立由历史状态序列到当前控制力的映射。该方法的优点是训练稳定、与实验三控制接口完全兼容，并且能够利用 LSTM 的隐状态吸收短时动态历史信息。

默认采用 LQR 专家以便快速完成数据生成；需要强化非线性控制表现时，在 `experiment4Config.m` 中将 `cfg.lstm.teacher='NMPC'`，或者执行：

```matlab
generateLSTMTrainingData('NMPC', 80);
trainLSTMController;
```

### 2.2 DDPG 强化学习控制器

实现文件：

- `rl/createDoubleCartPoleRLEnv.m`
- `rl/trainDDPGController.m`
- `controllers/RLControl.m`

动作空间为连续小车水平作用力 `Fx∈[-120,120] N`，因此采用 DDPG。训练环境调用与 NMPC 同构的非线性动力学，观测量仍为六维状态。奖励函数同时约束两摆杆角度、小车位置、状态速度、控制能量及控制力变化率；训练期间加入随机外力冲击和质量/杆长随机化，用于提升对实验四所要求“输入扰动”和“参数变化”的适应能力。

## 3. 目录结构

```text
源程序/
├─ model/               原实验三 Simscape 模型副本
├─ baseline/            原有 LQR 与 NMPC 控制器
├─ core/                动力学、配置、模型切换与初始化函数
├─ lstm/                LSTM 数据生成和训练脚本
├─ rl/                  DDPG 环境与训练脚本
├─ controllers/         LSTMControl、RLControl 及控制器复位
├─ evaluation/          非线性离线评价与 Simscape 响应对比
├─ trained_models/      训练权重输出目录
└─ results/             指标表和响应曲线输出目录
```

## 4. 所需 MATLAB 工具箱

- Simulink 与 Simscape：运行原物理模型；
- Control System Toolbox：LQR 求解；
- Optimization Toolbox：运行 NMPC 或以 NMPC 生成 LSTM 专家标签；
- Deep Learning Toolbox：训练与调用 LSTM；
- Reinforcement Learning Toolbox：训练及调用 DDPG。

模型文件来自 MATLAB R2021a，因此 DDPG 脚本采用 R2021a 的 `rlDDPGAgent` / `rlRepresentation` 接口。

## 5. 推荐执行顺序

在 MATLAB 中将当前文件夹切换到 `源程序`，执行：

```matlab
setupExperiment4Path;
cfg = initExperiment4('LQR');
```

先训练 LSTM：

```matlab
generateLSTMTrainingData('LQR', 160);   % 较快、用于完成实验流程
trainLSTMController;
```

需要以非线性专家生成更高质量标签时改为：

```matlab
generateLSTMTrainingData('NMPC', 80);   % 运行时间更长
trainLSTMController;
```

训练 DDPG：

```matlab
trainDDPGController;
```

在统一非线性模型下进行扰动与参数变化性能对比：

```matlab
metrics = evaluateOfflineControllers(false); % LQR、LSTM、DDPG
metrics = evaluateOfflineControllers(true);  % 额外包含计算较慢的 NMPC
```

在原 Simscape 模型下绘制至少两种控制器响应曲线：

```matlab
runSimscapeControllerComparison({'LQR','LSTM','DDPG'});
% 或在未训练网络前先验证原控制器：
runSimscapeControllerComparison({'LQR','NMPC'});
```

输出结果将写入 `results/`，包括角度、位置、控制力响应图和性能指标 CSV，可直接用于实验报告中的结果截图与分析。

## 6. 实验四对比工况及指标

`evaluateOfflineControllers.m` 自动生成四组工况：

| 工况 | 含义 |
|---|---|
| Nominal | 名义参数、无外力扰动 |
| InputDisturbance | 名义参数，加入周期扰动与短时冲击 |
| ParameterPlus10Percent | 质量和杆长均增大 10% |
| CombinedUncertainty | 参数变化与输入扰动同时存在 |

输出指标包括：两杆角度 RMS、最大角度、小车位置 RMS、控制力 RMS、角度误差积分 `ISE_Angle` 与稳定成功标志。报告中应使用这些指标比较 LQR、LSTM 与 DDPG 在名义工况和鲁棒性工况下的差异。

