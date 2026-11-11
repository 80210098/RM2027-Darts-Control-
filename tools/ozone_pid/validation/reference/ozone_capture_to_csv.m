function info = ozone_capture_to_csv(binFile, csvFile, referenceFile)
% OZONE_CAPTURE_TO_CSV Decode MCU snapshot; reject incomplete/bad captures.
% Output: time (MCU seconds), u (final signed CAN count), y (rotor deg/s).
% This function never generates data, interpolates, or silently drops rows.
if nargin < 2 || nargin > 3, error('m3508:CaptureArgs','需要 .bin 输入和 .csv 输出路径。'); end
fid = fopen(binFile,'rb','ieee-le');
if fid < 0, error('m3508:CaptureFile','无法打开采集文件：%s',binFile); end
cleanup = onCleanup(@() fclose(fid));
h = fread(fid,16,'uint32=>double');
if numel(h) ~= 16 || h(1) ~= hex2dec('4D333538') || ...
        ~((h(2)==1 && h(3)==64 && h(4)==20) || ...
          (h(2)==2 && h(3)==64 && h(4)==8) || (h(2)==3 && h(3)==80 && h(4)==8))
    error('m3508:CaptureHeader','采集头无效：请从 &g_pid_capture 开始导出原始二进制。');
end
capacity = h(5); count = h(6); clockHz = h(8);
if h(7) ~= 2 || count < 400 || count > capacity || clockHz <= 0
    error('m3508:CaptureState','需先冻结，且至少记录 400 点；state=%g, count=%g。',h(7),count);
end
fseek(fid,0,'eof'); bytes = ftell(fid);
if ~ismember(bytes,[h(3)+h(4)*count,h(3)+h(4)*capacity])
    error('m3508:CaptureSize','导出长度不符；需要完整结构或头部加有效记录。');
end
ext=[];
if h(2)==3
    fseek(fid,64,'bof');ext=fread(fid,4,'uint32=>double');
end
fseek(fid,h(3),'bof');
timestampResolutionSeconds = 0;
if h(2)==1
raw = fread(fid,[5 count],'uint32=>uint32');
cycles = double(raw(1,:))';
u = double(typecast(reshape(raw(2,:),[],1),'single'));
y = double(typecast(reshape(raw(3,:),[],1),'single'));
seq = double(raw(4,:))'; flags = raw(5,:);
if any(bitand(flags,uint32(7)) ~= 7)
    error('m3508:CaptureFlags','存在停机/失联/反馈重连/发送入队失败；整段拒绝，请重新采集。');
end
if any(~isfinite(u)) || any(~isfinite(y)) || any(abs(u)>16384) || any(u~=fix(u))
    error('m3508:CaptureValues','电流/速度无效或数据损坏。');
end
if cycles(1) ~= 0 || any(diff(cycles)<=0)
    error('m3508:CaptureTime','时间戳不递增/采集过长发生回绕；不会拼接或修补。');
end
time = cycles/clockHz; dt = diff(time); Ts = median(dt);
jitter = max(abs(dt-Ts))/Ts;
if jitter > 0.02
    error('m3508:CaptureJitter','采样最大偏差 %.2f%% 超过 2%%；检查任务周期、CAN 阻塞，采集中不可暂停 CPU。',100*jitter);
end
% Sequence counter is diagnostic, not a manufactured timestamp.
changed = [true; diff(seq)~=0];
lastChange = 1;
for k=2:count
    if changed(k), lastChange=k; end
    if time(k)-time(lastChange)>0.005
        error('m3508:CaptureFeedback','同一速度反馈保持超过 5 ms，请检查反馈频率/丢帧。');
    end
end
if any(seq==0), error('m3508:CaptureFeedback','采集中存在未收到反馈的记录。'); end
repeatedFraction = mean(~changed);
else
    if h(14)~=0
        error('m3508:CaptureFlags','整段记录存在停机/失联/发送失败或时间缺口，错误位=%g；请重新采集。',h(14));
    end
    raw=fread(fid,[2 count],'uint32=>uint32');
    low=double(bitand(raw(1,:),uint32(65535)))';
    if low(1)~=0,error('m3508:CaptureTime','首点时间戳必须为 0。');end
    dtUs=mod(diff(low),65536);
    if any(dtUs<=0) || any(dtUs>=50000)
        error('m3508:CaptureTime','时间戳重复或存在过大缺口。');
    end
    time=[0;cumsum(dtUs)]/1e6;
    u=double(typecast(reshape(uint16(bitshift(raw(1,:),-16)),[],1),'int16'));
    y=double(typecast(reshape(raw(2,:),[],1),'single'));
    if any(~isfinite(y)) || any(abs(u)>16384)
        error('m3508:CaptureValues','电流/速度无效或数据损坏。');
    end
    Ts=median(diff(time));jitter=max(abs(diff(time)-Ts))/Ts;
    % Each v2 timestamp is floor(actual microseconds); a difference of two
    % rounded timestamps has at most one microsecond of quantization error.
    timestampResolutionSeconds = 1e-6;
    timingTolerance = 0.02*Ts + timestampResolutionSeconds;
    if max(abs(diff(time)-Ts)) > timingTolerance + 1e-12
        error('m3508:CaptureJitter', ...
            '最大采样偏差 %.2f%% 超过 2%% 加 1 us 时间量化余量（本次 %.2f%%）。', ...
            100*jitter,100*timingTolerance/Ts);
    end
    if jitter>0.02+1e-9
        warning('m3508:TimestampQuantization', ...
            '最大间隔偏差 %.2f%%；按 2%% 加 1 us 量化余量接受，原始时间戳保留。',100*jitter);
    end
    if h(16)>5000,error('m3508:CaptureFeedback','反馈保持超过 5 ms。');end
    repeatedFraction=h(15)/count;
end
nTrain = floor(0.70*count);
localExcitation(u(1:nTrain),y(1:nTrain),'训练');
localExcitation(u(nTrain+1:end),y(nTrain+1:end),'验证');
if isfile(csvFile), error('m3508:CaptureExists','输出已存在：%s；请备份或换名，避免覆盖原始实测数据。',csvFile); end
T=table(time,u,y);
referenceInfo=struct();
if h(2)==3
    if nargin<3 || ~isfile(referenceFile)
        error('m3508:ReferenceMissing','新版需同时导出 ozone_reference.bin；在 Ozone 执行 Script.Exec("ExportPIDCapture");');
    end
    rf=fopen(referenceFile,'rb','ieee-le');rc=onCleanup(@()fclose(rf));
    rh=fread(rf,16,'uint32=>uint32');
    if numel(rh)~=16 || rh(1)~=hex2dec('50494452') || rh(2)~=1 || rh(3)~=64 || rh(4)~=4
        error('m3508:ReferenceHeader','目标速度文件头无效。');
    end
    if double(rh(5))~=capacity || double(rh(6))~=count || rh(7)~=2 || ...
            double(rh(8))~=ext(1) || double(rh(9))~=ext(2) || double(rh(10))~=h(9) || double(rh(11))~=h(10)
        error('m3508:ReferenceMismatch','两个文件不属于同一轮冻结采集，需重新一起导出。');
    end
    fseek(rf,0,'eof');rb=ftell(rf);
    if ~ismember(rb,[64+4*count,64+4*capacity])
        error('m3508:ReferenceSize','目标速度文件长度不符。');
    end
    fseek(rf,64,'bof');r=fread(rf,count,'single=>double');
    if any(~isfinite(r)),error('m3508:ReferenceValues','目标速度存在无效数值。');end
    T.r=r;
    referenceInfo=struct('referenceSource',string(referenceFile), ...
        'capturedSpeedGains',double(typecast(rh(12:14),'single'))', ...
        'captureId',ext(1:2)', 'referenceTrainChanges',sum(abs(diff(r(1:nTrain)))>1), ...
        'referenceValidationChanges',sum(abs(diff(r(nTrain+1:end)))>1));
end
writetable(T,csvFile);
info = struct('source',string(binFile),'csvFile',string(csvFile), ...
    'sampleTime',Ts,'maxJitterFraction',jitter,'count',count, ...
    'canBus',h(9),'motorId',h(10),'feedbackEpoch',h(11), ...
    'speedPIDImprove',uint32(h(12)),'feedforwardFlags',uint32(h(13)), ...
    'repeatedFeedbackFraction',repeatedFraction,'formatVersion',h(2), ...
    'timestampResolutionSeconds',timestampResolutionSeconds);
for field=string(fieldnames(referenceInfo))'
    info.(field)=referenceInfo.(field);
end
fprintf('CAN%g ID%g: %g points, Ts=%.9g s, jitter=%.2f%%, repeated feedback=%.2f%%\n', ...
    info.canBus,info.motorId,count,Ts,100*jitter,100*info.repeatedFeedbackFraction);
save([char(csvFile) '.capture.mat'],'info');
end

function localExcitation(u,y,label)
scale=max(abs(u));
if scale==0 || sum(abs(diff(u))>max(1e-9,0.02*scale))<3 || ...
        norm(y-mean(y))<1e-9*max(1,norm(y))
    error('m3508:CaptureExcitation','%s段缺少动态变化；请让整段尤其最后 30%% 含多次输入变化。',label);
end
end
