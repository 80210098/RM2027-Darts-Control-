function cfg = m3508_pid_config()
% 修改实际采样周期、单位、限幅后，再用真实数据整定。
cfg.integralFormula = 'BackwardEuler'; % Ozone 入口会按固件自动选 Trapezoidal
cfg.controllerTs = 0.002;          % s；演示值，必须与实机速度环周期一致
cfg.speedWc = [];                  % rad/s；空值让 pidtune 自动选择
cfg.positionSpeedRatio = 5;        % 位置环目标穿越频率 = 速度环 / 此值
cfg.phaseMargin = 65;              % deg
cfg.trainFraction = 0.70;
cfg.orders = [1 0; 2 0; 2 1];      % [极点数 零点数]
cfg.delaySamples = [0 1];          % 额外纯延迟候选；不包含严格真有理模型固有延迟
cfg.minFitPercent = 70;            % 初筛门槛，不代表实机验收
cfg.fitTiePercent = 0.5;           % 相差不超过此值时优先保留简单模型
cfg.inputOffset = 0;               % 工作点电流指令；不自动去均值
cfg.outputOffset = 0;              % 工作点转速
cfg.inputUnit = 'CAN command count';
cfg.speedUnit = 'rotor deg/s';      % 必须全程统一；也可统一改用输出轴 deg/s
cfg.positionUnit = 'rotor deg';
cfg.currentLimit = 3000;           % 仅演示用的指令限幅，非实机推荐值
cfg.speedLimit = 1800;             % 仅演示用的位置环输出限幅，单位同 speedUnit
cfg.speedStep = 300;               % 线性速度环阶跃幅值，单位同 speedUnit
cfg.positionStep = 900;            % 演示中触发速度/电流限幅，单位同 positionUnit
cfg.simulationSeconds = 3;
cfg.makePlots = true;
end
