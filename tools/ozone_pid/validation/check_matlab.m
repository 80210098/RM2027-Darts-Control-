%% Synthetic fixtures only: no hardware result is asserted by this test.
testRoot=fileparts(mfilename('fullpath'));
addpath(fullfile(testRoot,'matlab'));
cfg=m3508_pid_config(); cfg.makePlots=false;
a=m3508_auto_tune('demo',cfg);
assert(a.isDemo && a.validationFitPercent>90 && isstable(a.speedClosedLoop));
cfg.integralFormula='Trapezoidal';
b=m3508_auto_tune('demo',cfg);
assert(b.isDemo && strcmp(b.speedController.IFormula,'Trapezoidal'));
assert(isstable(b.speedClosedLoop) && isstable(b.positionClosedLoop));
assert(max(abs(b.nonlinearSimulation.current))<=cfg.currentLimit);
assert(max(abs(b.nonlinearSimulation.speedReference))<=cfg.speedLimit);
D=readtable(fullfile(b.outputFolder,'synthetic_motor_data.csv'));
D=D(1:2048,:);
count=height(D); hz=168000000;
h=uint32([hex2dec('4D333538') 1 64 20 count count 2 hz 1 1 0 7 2 0 0 0]);
raw=zeros(5,count,'uint32');
raw(1,:)=uint32(round(D.time'*hz));
raw(2,:)=typecast(single(D.u),'uint32');
raw(3,:)=typecast(single(D.y),'uint32');
raw(4,:)=uint32(1:count); raw(5,:)=7;
bin=fullfile(testRoot,'synthetic_fixture.bin'); csv=fullfile(testRoot,'synthetic_fixture.csv');
if isfile(csv),delete(csv);end
writeFixture(bin,h,raw);
info=ozone_capture_to_csv(bin,csv);
C=readtable(csv);
assert(max(abs(C.u-D.u))==0 && max(abs(C.y-D.y))<0.001);
assert(abs(info.sampleTime-cfg.controllerTs)<1e-12 && info.motorId==1);
mustReject(@()ozone_capture_to_csv(bin,csv),'m3508:CaptureExists');
% Full measured code path with deliberately SYNTHETIC input.
c=m3508_auto_tune(csv,cfg);
assert(~c.isDemo && c.source==string(csv) && strcmp(c.speedController.IFormula,'Trapezoidal'));
bad=fullfile(testRoot,'rejected.csv');
hBad=h;hBad(7)=1;writeFixture(bin,hBad,raw);
mustReject(@()ozone_capture_to_csv(bin,bad),'m3508:CaptureState');
r=raw;r(5,100)=6;writeFixture(bin,h,r);
mustReject(@()ozone_capture_to_csv(bin,bad),'m3508:CaptureFlags');
r=raw;r(1,100)=r(1,99);writeFixture(bin,h,r);
mustReject(@()ozone_capture_to_csv(bin,bad),'m3508:CaptureTime');
r=raw;r(1,100)=r(1,100)+uint32(hz*0.0002);writeFixture(bin,h,r);
mustReject(@()ozone_capture_to_csv(bin,bad),'m3508:CaptureJitter');
r=raw;r(4,100:110)=r(4,99);writeFixture(bin,h,r);
mustReject(@()ozone_capture_to_csv(bin,bad),'m3508:CaptureFeedback');
r=raw;r(2,:)=0;writeFixture(bin,h,r);
mustReject(@()ozone_capture_to_csv(bin,bad),'m3508:CaptureExcitation');
hBad=h;hBad(1)=0;writeFixture(bin,hBad,raw);
mustReject(@()ozone_capture_to_csv(bin,bad),'m3508:CaptureHeader');
writeFixture(bin,h,raw(:,1:end-1));
mustReject(@()ozone_capture_to_csv(bin,bad),'m3508:CaptureSize');
mustReject(@()m3508_auto_tune(fullfile(testRoot,'missing.csv'),cfg),'');
writeFixture(bin,h,raw); % keep the clearly named valid synthetic fixture
fprintf('CHECKS_OK: binary round trip; invalid captures rejected; original and trapezoidal tuning stable.\n');
fprintf('ALL FIXTURES SYNTHETIC. NO MOTOR DATA OR HARDWARE GAINS VERIFIED.\n');

function writeFixture(path,h,raw)
f=fopen(path,'wb','ieee-le'); c=onCleanup(@()fclose(f));
fwrite(f,h,'uint32');fwrite(f,raw,'uint32');
end
function mustReject(action,identifier)
rejected=false;
try,action();catch ME
    rejected=true;
    if ~isempty(identifier),assert(strcmp(ME.identifier,identifier),ME.message);end
end
assert(rejected,'Expected rejection did not occur.');
end
