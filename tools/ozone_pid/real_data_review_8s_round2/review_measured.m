% Offline measured-data review only. Does not modify firmware gains.
root=fileparts(mfilename('fullpath'));addpath(root);
csv=fullfile(root,'motor_data.csv');
if ~isfile(csv)
    info=ozone_capture_to_csv(fullfile(root,'ozone_motor.bin'),csv);
else
    S=load([csv '.capture.mat']);info=S.info;
end
cfg=m3508_pid_config();cfg.controllerTs=.001;cfg.integralFormula='Trapezoidal';
cfg.timestampResolutionSeconds=info.timestampResolutionSeconds;
cfg.currentLimit=14000;cfg.speedLimit=3300; % firmware limits, not verified mechanical limits
cfg.speedStep=300;cfg.positionStep=30; % simulation only, no hardware command
cfg.makePlots=false;
try
    result=m3508_auto_tune(csv,cfg);
    assert(~result.isDemo);
    fprintf('MODEL_GATE_PASSED: CANDIDATE GAINS ONLY, NO HARDWARE VALIDATION.\n');
catch ME
    fprintf('MEASURED_REVIEW_REJECTED: %s\n',ME.message);
    writecell({ME.identifier;ME.message},fullfile(root,'review_rejection.txt'));
end
