function info = import_ozone_m3508()
% Validate first; archive existing data automatically before replacing CSV.
pidRoot=fileparts(mfilename('fullpath'));
binFile=fullfile(pidRoot,'ozone_motor.bin');
if ~isfile(binFile),error('未找到 %s，请先从 Ozone 保存。',binFile);end
archiveRoot=fullfile(pidRoot,'capture_backups');
if ~isfolder(archiveRoot),mkdir(archiveRoot);end
archive=tempname(archiveRoot);mkdir(archive);
% Preserve the incoming binary even when validation fails.
copyfile(binFile,fullfile(archive,'ozone_motor.bin'));
f=fopen(binFile,'rb','ieee-le');header=fread(f,2,'uint32');fclose(f);
needsReference=numel(header)==2 && header(2)==3;
if needsReference
    referenceFile=fullfile(pidRoot,'ozone_reference.bin');
    if ~isfile(referenceFile)
        error('m3508:ReferenceMissing','缺少 ozone_reference.bin，请在 Ozone 执行 Script.Exec("ExportPIDCapture");');
    end
    copyfile(referenceFile,fullfile(archive,'ozone_reference.bin'));
end
csvFile=fullfile(pidRoot,'motor_data.csv');
for file={csvFile,[csvFile '.capture.mat']}
    if isfile(file{1})
        [~,name,ext]=fileparts(file{1});
        copyfile(file{1},fullfile(archive,['previous_' name ext]));
    end
end
staging=fullfile(archive,'motor_data.csv');
if needsReference
    info=ozone_capture_to_csv(fullfile(archive,'ozone_motor.bin'),staging,fullfile(archive,'ozone_reference.bin'));
else
    info=ozone_capture_to_csv(fullfile(archive,'ozone_motor.bin'),staging);
end
% Only validated captures replace the active CSV. The original binary stays archived.
info.source=string(fullfile(archive,'ozone_motor.bin'));
info.csvFile=string(csvFile);
save([staging '.capture.mat'],'info');
copyfile(staging,csvFile,'f');copyfile([staging '.capture.mat'],[csvFile '.capture.mat'],'f');
fprintf('导入成功，原始文件和上一轮 CSV 已自动备份：\n%s\n',archive);
end
