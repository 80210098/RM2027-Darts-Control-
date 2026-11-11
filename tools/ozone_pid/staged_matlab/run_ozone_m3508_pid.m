%% Ozone frozen MCU buffer -> real CSV -> existing M3508 tuner
% This script has no demo branch and does not communicate with hardware.
pidRoot = fileparts(mfilename('fullpath'));
addpath(pidRoot);
binFile = fullfile(pidRoot,'ozone_motor.bin');
dataFile = fullfile(pidRoot,'motor_data.csv');
cfg = m3508_pid_config();

% REQUIRED: replace these NaN with the actual allowed values and control period.
% Existing osDelay(1) suggests about 1 ms, not the demo's 2 ms. Confirm with capture.
cfg.controllerTs = NaN;          % s: actual speed AND position loop period
cfg.currentLimit = NaN;          % signed CAN command count, actual allowed limit
cfg.speedLimit = NaN;            % rotor deg/s, actual allowed limit
cfg.speedStep = NaN;             % rotor deg/s, simulation reference
cfg.positionStep = NaN;          % rotor deg, simulation reference
validateattributes(cfg.controllerTs,{'numeric'},{'scalar','positive','finite'});
validateattributes(cfg.currentLimit,{'numeric'},{'scalar','positive','finite','<=',16384});
validateattributes(cfg.speedLimit,{'numeric'},{'scalar','positive','finite'});
validateattributes(cfg.speedStep,{'numeric'},{'scalar','positive','finite'});
validateattributes(cfg.positionStep,{'numeric'},{'scalar','positive','finite'});
capture = import_ozone_m3508(); % validate and archive previous data automatically
cfg.timestampResolutionSeconds = capture.timestampResolutionSeconds;
if abs(capture.sampleTime-cfg.controllerTs)>max(1e-9,0.001*cfg.controllerTs)
    error('采样周期 %.9g s 与配置 %.9g s 不符，CSV 已保存；核对后直接调用 m3508_auto_tune。', ...
        capture.sampleTime,cfg.controllerTs);
end
% PID_Trapezoid_Intergral = bit 2 in current firmware.
if bitand(capture.speedPIDImprove,uint32(4))
    cfg.integralFormula = 'Trapezoidal';
else
    cfg.integralFormula = 'BackwardEuler';
end
result = m3508_auto_tune(dataFile,cfg);
assert(~result.isDemo && result.source==string(dataFile));
result.capture = capture;
save(fullfile(result.outputFolder,'tuning_result.mat'),'result');
fprintf('REAL DATA: %s; integral=%s. Candidate gains require hardware validation.\n', ...
    result.source,cfg.integralFormula);
