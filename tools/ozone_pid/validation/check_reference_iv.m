% Closed-loop synthetic verification, never a physical motor result.
root=fileparts(mfilename('fullpath'));addpath(fullfile(root,'..','staged_matlab'));
rng(3508);n=12000;Ts=.001;
levels=[-800 -400 0 400 800];r=levels(randi(numel(levels),ceil(n/100),1));
r=repelem(r(:),100);r=r(1:n);
x=zeros(n,1);y=x;u=x;
for k=1:n
    if k>2,x(k)=.96*x(k-1)+.03*u(k-2)+.3*randn;end
    y(k)=x(k)+3*randn;
    u(k)=2*(r(k)-y(k));
end
[m,fit,order,H]=m3508_reference_iv(u,y,r,Ts,floor(.7*n));
assert(~isempty(m)&&isstable(m)&&fit>90);
assert(abs(dcgain(m)-.75)<.15);
fprintf('REFERENCE_IV_SYNTHETIC_OK: fit %.2f%%, gain %.4g (fictional truth .75), order %s\n',fit,dcgain(m),mat2str(order));
rejected=false;
try,m3508_reference_iv(u,y,zeros(n,1),Ts,floor(.7*n));catch ME,rejected=strcmp(ME.identifier,'m3508:ReferenceExcitation');end
assert(rejected);
out=fullfile(root,'reference_iv');if ~isfolder(out),mkdir(out);end
writetable(H,fullfile(out,'synthetic_candidates.csv'));
% Exercise complete measured-code branch in an isolated directory.
workflow=fullfile(out,'workflow');if ~isfolder(workflow),mkdir(workflow);end
for name=["m3508_auto_tune.m","m3508_pid_config.m","m3508_reference_iv.m"]
    copyfile(fullfile(root,'..','staged_matlab',name),fullfile(workflow,name));
end
addpath(workflow,'-begin');clear m3508_auto_tune m3508_pid_config m3508_reference_iv
cfg=m3508_pid_config();cfg.controllerTs=Ts;cfg.makePlots=false;
% Restrict the baseline to an insufficient order to exercise IV selection.
cfg.orders=[1 0];cfg.integralFormula='Trapezoidal';
t=(0:n-1)'*Ts;file=fullfile(out,'SYNTHETIC_closed_loop.csv');
writetable(table(t,u,y,r,'VariableNames',{'time','u','y','r'}),file);
result=m3508_auto_tune(file,cfg);
assert(~result.isDemo && result.source==string(file));
assert(height(result.referenceIVCandidates)>0 && result.validationFitPercent>90);
assert(strcmp(result.identificationMethod,'reference_iv'));
assert(isstable(result.speedClosedLoop)&&isstable(result.positionClosedLoop));
fprintf('REFERENCE_IV_INTEGRATION_OK: method=%s, fit=%.2f%%\n',result.identificationMethod,result.validationFitPercent);
fprintf('SYNTHETIC ONLY: no measured model success or hardware gains established.\n');
