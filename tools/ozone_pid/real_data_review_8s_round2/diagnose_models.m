% Diagnostics only; chronological holdout, no gains sent to hardware.
root=fileparts(mfilename('fullpath'));
D=readtable(fullfile(root,'motor_data.csv'));Ts=0.001;
n=floor(.7*height(D));
rows=cell(0,8); best=-Inf; bestModel=[];
for centered=[false true]
    u0=0;y0=0;
    if centered,u0=mean(D.u(1:n));y0=mean(D.y(1:n));end
    z=iddata(D.y-y0,D.u-u0,Ts);
    ze=z(1:n);zv=z(n+1:end);
    co=compareOptions('InitialCondition','e');
    to=tfestOptions('EnforceStability',true,'Display','off');
    for delay=[0 1 2 3 4 6]
        try
            m=tfest(ze,2,1,delay,'Ts',Ts,'Feedthrough',false,to);
            [~,fit]=compare(zv,m,co);g=dcgain(m);
            rows(end+1,:)={'tfest21',centered,delay,fit,isstable(m),g,u0,y0}; %#ok<SAGROW>
            fprintf('tfest21 center=%d delay=%d fit=%.2f%% gain=%.4g stable=%d\n',centered,delay,fit,g,isstable(m));
            if isstable(m)&&g>0&&fit>best,best=fit;bestModel=m;bestOffsets=[u0 y0];end
        catch ME,fprintf('candidate failure: %s\n',ME.message);end
    end
    % ARX provides a different initialization/estimation check. Its prediction
    % fit must not be mistaken for free-running simulation fit.
    for order=[1 2 3]
        for delay=[1 2 3 4 6]
            m=arx(ze,[order order delay]);
            [~,fit]=compare(zv,m,co);g=dcgain(m);
            rows(end+1,:)={sprintf('arx%d',order),centered,delay,fit,isstable(m),g,u0,y0}; %#ok<SAGROW>
            if isstable(m)&&g>0&&fit>best,best=fit;bestModel=m;bestOffsets=[u0 y0];end
        end
    end
end
T=cell2table(rows,'VariableNames',{'Method','Centered','DelaySamples','ValidationFit','Stable','DCGain','InputOffset','OutputOffset'});
T=sortrows(T,'ValidationFit','descend');
writetable(T,fullfile(root,'diagnostic_candidates.csv'));
disp(T(1:min(12,height(T)),:));
fprintf('BEST_STABLE_POSITIVE_GAIN_FIT=%.3f%%\n',best);
save(fullfile(root,'diagnostic_models.mat'),'bestModel','best','bestOffsets','T');
