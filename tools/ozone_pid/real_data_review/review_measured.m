% Preliminary offline review only. References below are simulation choices.
reviewRoot=fileparts(mfilename('fullpath'));
addpath(reviewRoot);
cfg=m3508_pid_config();
cfg.controllerTs=0.001;
cfg.integralFormula='Trapezoidal';
cfg.currentLimit=14000; % current firmware limit, not a verified mechanical safe limit
cfg.speedLimit=3300; % current firmware angle-loop limit
cfg.speedStep=300; % offline simulation reference only
cfg.positionStep=30; % offline simulation reference only, not commanded to hardware
cfg.makePlots=false;
try
    result=m3508_auto_tune(fullfile(reviewRoot,'motor_data.csv'),cfg);
    assert(~result.isDemo);
    disp('MEASURED_REVIEW_PASSED_MODEL_GATE_ONLY');
catch ME
    fprintf('MEASURED_REVIEW_REJECTED: %s\n',ME.message);
    writecell({ME.identifier;ME.message},fullfile(reviewRoot,'review_rejection.txt'));
end
