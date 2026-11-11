function result = m3508_auto_tune(source, cfg)
% M3508_AUTO_TUNE 电流指令->速度辨识，速度 PI + 位置 P 串级整定。
% source="demo" 明确生成合成数据；其余输入必须是存在的 CSV 文件。
% CSV 必须含 time,u,y，分别为 MCU 秒时间戳、实际发送电流指令、转速。
% 仅支持稳定的 SISO 速度对象；不操作任何硬件。
if nargin < 1, error('请明确指定 "demo" 或真实 CSV 路径。'); end
if nargin < 2, cfg = m3508_pid_config(); end
if ~isfield(cfg,'integralFormula'), cfg.integralFormula = 'BackwardEuler'; end
if ~ismember(string(cfg.integralFormula),["BackwardEuler","Trapezoidal"])
    error('integralFormula 必须为 BackwardEuler 或 Trapezoidal。');
end
root = fileparts(mfilename('fullpath'));
isDemo = strcmpi(string(source), "demo");
reference = [];
if isDemo, tag = 'demo'; else, tag = 'measured'; end
out = fullfile(root, [tag '_results']);
if ~isfolder(out), mkdir(out); end
validateattributes(cfg.controllerTs, {'numeric'}, {'scalar','positive','finite'});
validateattributes(cfg.positionSpeedRatio, {'numeric'}, {'scalar','>=',5});
validateattributes(cfg.currentLimit, {'numeric'}, {'scalar','positive','finite'});
validateattributes(cfg.speedLimit, {'numeric'}, {'scalar','positive','finite'});

if isDemo
    oldRng = rng; restoreRng = onCleanup(@() rng(oldRng));
    rng(3508);
    t = (0:cfg.controllerTs:12)';
    levels = [-1200 -800 -400 0 400 800 1200];
    block = floor(t/0.2) + 1;
    sequence = levels(randi(numel(levels), max(block), 1));
    u = sequence(block); u = u(:); u(t<0.2) = 0;
    % 虚构对象，绝非 M3508 的已知参数；零阶保持 + 一拍计算延迟。
    Gtrue = c2d(tf(0.8, conv([0.06 1], [0.008 1])), cfg.controllerTs, 'zoh');
    Gtrue.InputDelay = 1;
    y = lsim(Gtrue, u, t) + 2*randn(size(t));
    writetable(table(t,u,y,'VariableNames',{'time','u','y'}), ...
        fullfile(out,'synthetic_motor_data.csv'));
else
    if ~isfile(source)
        error('数据文件不存在：%s。不会回退到模拟数据。', string(source));
    end
    D = readtable(source);
    names = lower(string(D.Properties.VariableNames));
    if ~all(ismember(["time","u","y"], names))
        error('CSV 必须有 time,u,y 三列；time 单位为秒。');
    end
    t = D{:,names=="time"}; u = D{:,names=="u"}; y = D{:,names=="y"};
    if any(names=="r"),reference=D{:,names=="r"};end
end
validateattributes(t,{'numeric'},{'vector','real','finite','numel',numel(u)});
validateattributes(u,{'numeric'},{'vector','real','finite','numel',numel(y)});
validateattributes(y,{'numeric'},{'vector','real','finite'});
t = double(t(:)); u = double(u(:)); y = double(y(:));
if numel(t)<200 || any(diff(t)<=0)
    error('至少需要 200 个样本，时间戳必须严格递增，不能重复或复位。');
end
Ts = median(diff(t));
if ~isfield(cfg,'timestampResolutionSeconds'), cfg.timestampResolutionSeconds=0; end
validateattributes(cfg.timestampResolutionSeconds,{'numeric'}, ...
    {'scalar','finite','>=',0,'<=',1e-6});
timingTolerance = max(1e-9,0.02*Ts)+cfg.timestampResolutionSeconds;
if max(abs(diff(t)-Ts)) > timingTolerance+1e-12
    error('采样不均匀或有丢帧。请检查 MCU 时间戳及采集，不会自动插值。');
end
measuredTiming=struct('medianInterval',Ts,'maxIntervalDeviation',max(abs(diff(t)-Ts)), ...
    'timestampResolutionSeconds',cfg.timestampResolutionSeconds, ...
    'intervalToleranceSeconds',timingTolerance);
if abs(Ts-cfg.controllerTs)>max(1e-9,0.001*cfg.controllerTs)
    error('数据周期 %.9g s 与 cfg.controllerTs=%.9g s 不同；请先确认控制周期。',Ts,cfg.controllerTs);
end
% 舍入为配置周期；误差已通过以上校验。
Ts = cfg.controllerTs;
t = (0:numel(t)-1)'*Ts;
uDev = u-cfg.inputOffset; yDev = y-cfg.outputOffset;
nTrain = floor(cfg.trainFraction*numel(t));
if nTrain<100 || numel(t)-nTrain<100
    error('训练段和验证段各需至少 100 点。');
end
localCheckExcitation(uDev(1:nTrain),yDev(1:nTrain),'训练');
localCheckExcitation(uDev(nTrain+1:end),yDev(nTrain+1:end),'验证');
z = iddata(yDev,uDev,Ts,'TimeUnit','seconds');
z.InputName = 'current_command'; z.OutputName = 'speed';
ze = z(1:nTrain); zv = z(nTrain+1:end);
opt = tfestOptions('EnforceStability',true,'Display','off');
copt = compareOptions('InitialCondition','e');
rows = zeros(0,4); bestFit = -Inf; bestSys = []; bestOrder = [];
for k = 1:size(cfg.orders,1)
    np = cfg.orders(k,1); nz = cfg.orders(k,2);
    for delay = cfg.delaySamples
        try
            sys = tfest(ze,np,nz,delay,'Ts',Ts,'Feedthrough',false,opt);
            [~,fit] = compare(zv,sys,copt);
            fit = fit(1);
            rows(end+1,:) = [np nz delay fit]; %#ok<AGROW>
            fprintf('%d poles, %d zeros, delay %d: validation %.2f%%\n',np,nz,delay,fit);
            if isfinite(fit) && isstable(sys) && fit > bestFit+cfg.fitTiePercent
                bestFit = fit; bestSys = sys; bestOrder = [np nz delay];
            end
        catch ME
            warning('m3508:CandidateFailed','模型 %d/%d 延迟 %d 失败：%s',np,nz,delay,ME.message);
            rows(end+1,:) = [np nz delay NaN]; %#ok<AGROW>
        end
    end
end
history = array2table(rows,'VariableNames',{'Poles','Zeros','DelaySamples','FitPercent'});
writetable(history,fullfile(out,'model_candidates.csv'));
selectedMethod='tfest';referenceHistory=table();
if ~isempty(reference)
    [ivModel,ivFit,ivOrder,referenceHistory]=m3508_reference_iv(uDev,yDev,reference,Ts,nTrain);
    writetable(referenceHistory,fullfile(out,'reference_iv_candidates.csv'));
    fprintf('Reference-assisted IV best validation SIMULATION fit: %.2f%%\n',ivFit);
    if ~isempty(ivModel) && ivFit>bestFit+cfg.fitTiePercent
        bestSys=ivModel;bestFit=ivFit;bestOrder=ivOrder;selectedMethod='reference_iv';
    end
end
if isempty(bestSys), error('没有可用的稳定速度模型。'); end
if bestFit < cfg.minFitPercent
    error('验证拟合度 %.2f%% 低于门槛 %.2f%%，请检查数据、延迟范围和负载。',bestFit,cfg.minFitPercent);
end
G = tf(bestSys);
if dcgain(G)<=0 || ~isfinite(dcgain(G))
    error('模型静态增益必须为正且有限。先统一电流指令和速度反馈的方向。');
end
% 积分定义与固件一致；缺省保持原演示的反向欧拉。
template = pid(1,1,0,0,Ts,'IFormula',cfg.integralFormula);
tuneOpt = pidtuneOptions('PhaseMargin',cfg.phaseMargin);
if isempty(cfg.speedWc)
    [~,si] = pidtune(G,template,tuneOpt);
    % 保守限制自动选择的穿越频率到采样频率的 1/20。
    wc = min(si.CrossoverFrequency,0.05*2*pi/Ts);
    [Cs,si] = pidtune(G,template,wc,tuneOpt);
else
    validateattributes(cfg.speedWc,{'numeric'},{'scalar','positive','finite'});
    if cfg.speedWc>0.05*2*pi/Ts
        error('目标速度环穿越频率超过采样频率的 1/20，请降低 cfg.speedWc。');
    end
    [Cs,si] = pidtune(G,template,cfg.speedWc,tuneOpt);
end
Tv = feedback(Cs*G,1);
% theta[k+1]=theta[k]+Ts*speed[k]，位置和速度必须为同一轴及角度单位。
integrator = tf(Ts,[1 -1],Ts);
Gp = Tv*integrator;
[Cp,piInfo] = pidtune(Gp,'P',si.CrossoverFrequency/cfg.positionSpeedRatio,tuneOpt);
Tp = feedback(Cp*Gp,1);
TuSpeed = feedback(Cs,G);                     % 电流 / 速度给定
TuPosition = TuSpeed*feedback(Cp,Gp);         % 电流 / 位置给定
if ~si.Stable || ~piInfo.Stable || ~isstable(Tv) || ~isstable(Tp) || ...
        ~isstable(TuSpeed) || ~isstable(TuPosition)
    error('候选双环闭环不稳定，不输出参数供部署。');
end
% 对比图和限幅模拟使用完整模型，不以极零相消掩盖内部动态。
tv = (0:Ts:cfg.simulationSeconds)';
[yv,~] = step(cfg.speedStep*Tv,tv);
[uv,~] = step(cfg.speedStep*TuSpeed,tv);
[yp,~] = step(cfg.positionStep*Tp,tv);
nonlinear = localSaturatedCascade(G,Cs,Cp,cfg,tv);
gains = table(["speed_PI";"position_P"], [Cs.Kp;Cp.Kp], ...
    [Cs.Ki;Cp.Ki],[Cs.Kd;Cp.Kd],[Cs.Tf;Cp.Tf], ...
    'VariableNames',{'Loop','Kp','Ki','Kd','Tf'});
writetable(gains,fullfile(out,'controller_gains.csv'));
result = struct('isDemo',isDemo,'source',string(source),'config',cfg, ...
    'identificationMethod',selectedMethod,'referenceIVCandidates',referenceHistory, ...
    'measuredTiming',measuredTiming, ...
    'sampleTime',Ts,'identifiedPlant',bestSys,'plant',G, ...
    'validationFitPercent',bestFit,'bestOrder',bestOrder,'modelCandidates',history, ...
    'speedController',Cs,'positionController',Cp, ...
    'speedTuningInfo',si,'positionTuningInfo',piInfo, ...
    'speedClosedLoop',Tv,'positionClosedLoop',Tp, ...
    'speedStepInfo',stepinfo(Tv),'positionStepInfo',stepinfo(Tp), ...
    'nonlinearSimulation',nonlinear,'outputFolder',out);
if isDemo
    result.syntheticTruth = Gtrue;
    trueDiscretePlant = absorbDelay(ss(Gtrue));
    trueSpeedLoop = feedback(ss(Cs)*trueDiscretePlant,1);
    result.truePlantSpeedStable = isstable(trueSpeedLoop);
    result.truePlantPositionStable = isstable(feedback(ss(Cp)*trueSpeedLoop*ss(integrator),1));
end
save(fullfile(out,'tuning_result.mat'),'result');
if cfg.makePlots
    f = figure('Name',[tag ' - Identification validation'],'Color','w','Theme','light');
    tiledlayout(2,1);
    nexttile; plot(t,u); xline(t(nTrain),'--'); grid on; ylabel(cfg.inputUnit);
    title([tag ' data: training / validation']);
    nexttile; compare(zv,bestSys,copt); grid on;
    exportgraphics(f,fullfile(out,'01_identification.png'),'Resolution',150);
    f = figure('Name',[tag ' - Speed PI'],'Color','w','Theme','light');
    tiledlayout(2,1); nexttile; plot(tv,yv,'LineWidth',1.3); yline(cfg.speedStep,'--');
    grid on; ylabel(cfg.speedUnit); title('Linear speed-loop response');
    nexttile; plot(tv,uv,'LineWidth',1.3); yline(cfg.currentLimit,'--r'); yline(-cfg.currentLimit,'--r');
    grid on; ylabel(cfg.inputUnit); xlabel('Time (s)');
    exportgraphics(f,fullfile(out,'02_speed_loop.png'),'Resolution',150);
    f = figure('Name',[tag ' - Position cascade with limits'],'Color','w','Theme','light');
    tiledlayout(3,1);
    nexttile; plot(tv,yp,'--',tv,nonlinear.position,'LineWidth',1.3); yline(cfg.positionStep,':');
    legend('linear model','limited model','target'); grid on; ylabel(cfg.positionUnit);
    nexttile; plot(tv,nonlinear.speedReference,tv,nonlinear.speed); grid on;
    legend('speed reference','speed'); ylabel(cfg.speedUnit);
    nexttile; plot(tv,nonlinear.current); grid on; ylabel(cfg.inputUnit); xlabel('Time (s)');
    exportgraphics(f,fullfile(out,'03_position_cascade.png'),'Resolution',150);
end
fprintf('\nSource: %s; Ts=%.6g s; validation fit=%.2f%%\n',tag,Ts,bestFit);
disp(G); disp(gains);
fprintf('Speed wc=%.3f rad/s, PM=%.2f deg\n',si.CrossoverFrequency,si.PhaseMargin);
fprintf('Position wc=%.3f rad/s, PM=%.2f deg\n',piInfo.CrossoverFrequency,piInfo.PhaseMargin);
fprintf('Saved: %s\n',out);
if isDemo, fprintf('DEMO ONLY: synthetic data, not real M3508 gains.\n'); end
end

function localCheckExcitation(u,y,label)
scale = max(abs(u));
if scale==0 || sum(abs(diff(u))>max(1e-9,0.02*scale))<3
    error('%s段至少需包含数次明显输入变化；单个阶跃后的稳态尾段不能用于此流程。',label);
end
if norm(y-mean(y))<1e-9*max(1,norm(y))
    error('%s段输出几乎恒定，不能进行有效动态验证。',label);
end
end

function sim = localSaturatedCascade(G,Cs,Cp,cfg,t)
% 仅速度 PI、位置 P，所选离散积分，条件积分防止继续饱和。
plant = ss(G); plant = absorbDelay(plant);
[A,B,C,D] = ssdata(plant);
if any(abs(D(:))>1e-12), error('限幅仿真要求速度模型无直接馈通。'); end
x = zeros(size(A,1),1); angle = 0; integral = 0; lastError = 0;
n = numel(t); speed = zeros(n,1); position = speed; current = speed; speedReference = speed;
for k = 1:n
    speed(k) = C*x; position(k) = angle;
    ref = max(-cfg.speedLimit,min(cfg.speedLimit,Cp.Kp*(cfg.positionStep-angle)));
    e = ref-speed(k);
    integralError = e;
    if strcmp(cfg.integralFormula,'Trapezoidal'), integralError = (e+lastError)/2; end
    trial = integral+Cs.Ki*cfg.controllerTs*integralError;
    raw = Cs.Kp*e+trial;
    if (raw>cfg.currentLimit && Cs.Ki*integralError>0) || (raw<-cfg.currentLimit && Cs.Ki*integralError<0)
        raw = Cs.Kp*e+integral;
    else
        integral = trial;
    end
    current(k) = max(-cfg.currentLimit,min(cfg.currentLimit,raw)); speedReference(k) = ref;
    angle = angle+cfg.controllerTs*speed(k);
    x = A*x+B*current(k);
    lastError = e;
end
sim = struct('time',t,'position',position,'speed',speed,'current',current,'speedReference',speedReference);
end
