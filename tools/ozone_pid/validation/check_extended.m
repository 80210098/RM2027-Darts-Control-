% Test the compact 8-second format, legacy import, and automatic backup.
root=fileparts(mfilename('fullpath'));
stage=fullfile(root,'..','staged_matlab');
addpath(stage);
sandbox=fullfile(root,'extended');if ~isfolder(sandbox),mkdir(sandbox);end
n=8000;t=(0:n-1)'*.001;
u=int16(600*sign(sin(2*pi*t*2)));y=single(400*sin(2*pi*t*2-.3));
low=uint32(mod(round(t*1e6),65536));
raw=zeros(2,n,'uint32');
raw(1,:)=bitor(low,bitshift(uint32(typecast(u,'uint16')),16));
raw(2,:)=typecast(y,'uint32');
h=uint32([hex2dec('4D333538') 2 64 8 n n 2 168000000 1 1 0 7 1 0 2 1000]);
bin=fullfile(sandbox,'extended.bin'); csv=fullfile(sandbox,'extended.csv');
if isfile(csv),delete(csv);end
writeFixture(bin,h,raw);
info=ozone_capture_to_csv(bin,csv);D=readtable(csv);
assert(info.count==8000&&info.formatVersion==2&&abs(D.time(end)-7.999)<1e-10);
assert(isequal(D.u,double(u))&&max(abs(D.y-double(y)))<1e-8);
assert(abs(info.sampleTime-.001)<1e-12);
assert(info.timestampResolutionSeconds==1e-6);
% Boundary: 21 us accepted for v2's 1 us resolution, 22 us rejected.
boundary=fullfile(sandbox,'boundary.csv');if isfile(boundary),delete(boundary);end
r=raw;r(1,100)=r(1,100)+uint32(21);
writeFixture(bin,h,r);
edge=ozone_capture_to_csv(bin,boundary);assert(abs(edge.maxJitterFraction-.021)<1e-9);
r(1,100)=r(1,100)+uint32(1);writeFixture(bin,h,r);
mustReject(@()ozone_capture_to_csv(bin,fullfile(sandbox,'beyond.csv')),'m3508:CaptureJitter');
bad=fullfile(sandbox,'bad.csv');
hb=h;hb(14)=16;writeFixture(bin,hb,raw);
mustReject(@()ozone_capture_to_csv(bin,bad),'m3508:CaptureFlags');
hb=h;hb(16)=6000;writeFixture(bin,hb,raw);
mustReject(@()ozone_capture_to_csv(bin,bad),'m3508:CaptureFeedback');
r=raw;r(1,100)=bitand(r(1,100),uint32(hex2dec('FFFF0000')))+bitand(r(1,99),uint32(65535));
writeFixture(bin,h,r);mustReject(@()ozone_capture_to_csv(bin,bad),'m3508:CaptureTime');
% Actual legacy export remains readable. This only converts, not tunes.
legacy=fullfile(root,'..','real_data_review','ozone_motor.bin');
legacyCSV=fullfile(sandbox,'legacy.csv');if isfile(legacyCSV),delete(legacyCSV);end
old=ozone_capture_to_csv(legacy,legacyCSV);assert(old.formatVersion==1);
assert(old.timestampResolutionSeconds==0);
% Isolate the wrapper's canonical-directory logic in a temporary workflow.
wrapperRoot=fullfile(sandbox,'wrapper');if ~isfolder(wrapperRoot),mkdir(wrapperRoot);end
copyfile(fullfile(stage,'import_ozone_m3508.m'),wrapperRoot);
copyfile(fullfile(stage,'ozone_capture_to_csv.m'),wrapperRoot);
writeFixture(fullfile(wrapperRoot,'ozone_motor.bin'),h,raw);
addpath(wrapperRoot);clear import_ozone_m3508 ozone_capture_to_csv;
a=import_ozone_m3508();b=import_ozone_m3508();
assert(isfile(a.source)&&isfile(b.source)&&a.source~=b.source);
prev=fullfile(fileparts(b.source),'previous_motor_data.csv');assert(isfile(prev));
before=fileread(fullfile(wrapperRoot,'motor_data.csv'));
writeFixture(fullfile(wrapperRoot,'ozone_motor.bin'),hb,raw);
mustReject(@()import_ozone_m3508(),'m3508:CaptureFeedback');
assert(strcmp(before,fileread(fullfile(wrapperRoot,'motor_data.csv'))));
fprintf('EXTENDED_CHECKS_OK: 8000 points; 16-bit wraps; signed commands; legacy format; bad capture rejection; automatic backups; failure preserves active CSV.\n');

function writeFixture(path,h,raw)
f=fopen(path,'wb','ieee-le');c=onCleanup(@()fclose(f));fwrite(f,h,'uint32');fwrite(f,raw,'uint32');
end
function mustReject(action,id)
rejected=false;try,action();catch ME,rejected=true;assert(strcmp(ME.identifier,id),ME.message);end
assert(rejected,'Expected rejection');
end
