% Synthetic format-v3 pair tests. No hardware data or gains generated.
root=fileparts(mfilename('fullpath'));stage=fullfile(root,'..','staged_matlab');
addpath(stage);clear ozone_capture_to_csv import_ozone_m3508;
out=fullfile(root,'reference');if ~isfolder(out),mkdir(out);end
n=8000;t=(0:n-1)'*.001;u=int16(700*sign(sin(2*pi*t*2)));
y=single(350*sin(2*pi*t*2-.3));r=single(500+200*sign(sin(2*pi*t)));
raw=zeros(2,n,'uint32');
raw(1,:)=bitor(uint32(mod(round(t*1e6),65536)),bitshift(uint32(typecast(u,'uint16')),16));
raw(2,:)=typecast(y,'uint32');
h=uint32([hex2dec('4D333538') 3 80 8 n n 2 168000000 1 1 0 7 1 0 0 1000 123 456 0 64+4*n]);
rh=uint32([hex2dec('50494452') 1 64 4 n n 2 123 456 1 1 0 0 0 0 0]);
rh(12:14)=typecast(single([4.5 0 0]),'uint32');
bin=fullfile(out,'ozone_motor.bin');ref=fullfile(out,'ozone_reference.bin');csv=fullfile(out,'paired.csv');
writeMain(bin,h,raw);writeRef(ref,rh,r);
if isfile(csv),delete(csv);end
info=ozone_capture_to_csv(bin,csv,ref);D=readtable(csv);
assert(info.formatVersion==3 && all(ismember({'time','u','y','r'},D.Properties.VariableNames)));
assert(max(abs(D.r-double(r)))<1e-10 && max(abs(D.y-double(y)))<1e-8);
assert(isequal(D.u,double(u))&&info.capturedSpeedGains(1)==4.5);
assert(info.referenceTrainChanges>=3 && info.referenceValidationChanges>=3);
bad=fullfile(out,'rejected.csv');
mustReject(@()ozone_capture_to_csv(bin,bad),'m3508:ReferenceMissing');
wrong=rh;wrong(8)=124;writeRef(ref,wrong,r);
mustReject(@()ozone_capture_to_csv(bin,bad,ref),'m3508:ReferenceMismatch');
wrong=rh;wrong(7)=1;writeRef(ref,wrong,r);
mustReject(@()ozone_capture_to_csv(bin,bad,ref),'m3508:ReferenceMismatch');
writeRef(ref,rh,r(1:end-1));
mustReject(@()ozone_capture_to_csv(bin,bad,ref),'m3508:ReferenceSize');
badR=r;badR(100)=NaN;writeRef(ref,rh,badR);
mustReject(@()ozone_capture_to_csv(bin,bad,ref),'m3508:ReferenceValues');
writeRef(ref,rh,r);
% Verify actual wrapper backs up both files and commits r only on success.
copyfile(fullfile(stage,'import_ozone_m3508.m'),out);
copyfile(fullfile(stage,'ozone_capture_to_csv.m'),out);
addpath(out);clear ozone_capture_to_csv import_ozone_m3508;
a=import_ozone_m3508();assert(isfile(a.referenceSource));
before=fileread(fullfile(out,'motor_data.csv'));
writeRef(ref,wrong,r);
mustReject(@()import_ozone_m3508(),'m3508:ReferenceMismatch');
assert(strcmp(before,fileread(fullfile(out,'motor_data.csv'))));
writeRef(ref,rh,r);
fprintf('REFERENCE_CHECKS_OK: exact r/u/y roundtrip, gains snapshot, pair ID/state/size/value rejection, paired archive, failure preserves active CSV.\n');

function writeMain(path,h,raw)
f=fopen(path,'wb','ieee-le');c=onCleanup(@()fclose(f));fwrite(f,h,'uint32');fwrite(f,raw,'uint32');
end
function writeRef(path,h,r)
f=fopen(path,'wb','ieee-le');c=onCleanup(@()fclose(f));fwrite(f,h,'uint32');fwrite(f,r,'single');
end
function mustReject(action,id)
rejected=false;try,action();catch ME,rejected=true;assert(strcmp(ME.identifier,id),ME.message);end
assert(rejected,'Expected rejection');
end
