% Diagnose feedback-correlated measurements with explicit noise/IV models.
% No firmware changes; no controller gains are produced here.
root=fileparts(mfilename('fullpath'));D=readtable(fullfile(root,'motor_data.csv'));
Ts=.001;n=floor(.7*height(D));u0=mean(D.u(1:n));y0=mean(D.y(1:n));
z=iddata(D.y-y0,D.u-u0,Ts);ze=z(1:n);zv=z(n+1:end);
co=compareOptions('InitialCondition','e');rows=cell(0,6);models={};
for method=["iv4","oe","bj","ssest"]
    for order=[1 2 3]
        try
            switch method
                case "iv4"
                    model=iv4(ze,[order order 2]);
                case "oe"
                    op=oeOptions('Display','off','Focus','simulation','EnforceStability',true);
                    model=oe(ze,[order order 2],op);
                case "bj"
                    op=bjOptions('Display','off','Focus','prediction','EnforceStability',true);
                    model=bj(ze,[order 2 2 order 2],op);
                case "ssest"
                    op=ssestOptions('Display','off','Focus','prediction','EnforceStability',true);
                    model=ssest(ze,order,'Ts',Ts,'Feedthrough',false,'DisturbanceModel','estimate',op);
            end
            [~,fit]=compare(zv,model,co);gain=dcgain(model);stable=isstable(model);
            rows(end+1,:)={char(method),order,fit,stable,gain,model.Report.Fit.FitPercent}; %#ok<SAGROW>
            models{end+1}=model; %#ok<SAGROW>
            fprintf('%s order=%d: validation SIMULATION %.2f%% stable=%d gain=%.5g\n',method,order,fit,stable,gain);
        catch ME
            fprintf('FAILED %s order=%d: %s\n',method,order,ME.message);
        end
    end
end
T=cell2table(rows,'VariableNames',{'Method','Order','ValidationSimulationFit','Stable','DCGain','TrainingReportedFit'});
writetable(T,fullfile(root,'closed_loop_candidates.csv'));
save(fullfile(root,'closed_loop_models.mat'),'models','T','u0','y0');
disp(sortrows(T,'ValidationSimulationFit','descend'));
