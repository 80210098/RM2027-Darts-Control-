% Operating-direction diagnostic; preserves original data and time order.
root=fileparts(mfilename('fullpath'));D=readtable(fullfile(root,'motor_data.csv'));
rows=cell(0,6);
for direction=[-1 1]
    % Fixed time windows chosen from speed sign before model estimation;
    % exclude the reversal transient, never shuffle train/validation samples.
    if direction<0,index=1:3000;else,index=4001:8000;end
    d=D(index,:);n=floor(.7*height(d));
    u0=mean(d.u(1:n));y0=mean(d.y(1:n));
    z=iddata(d.y-y0,d.u-u0,.001);ze=z(1:n);zv=z(n+1:end);
    for method=["tfest","iv4","bj"]
        for order=[1 2 3]
            try
                switch method
                    case "tfest"
                        op=tfestOptions('EnforceStability',true,'Display','off');
                        m=tfest(ze,order,max(0,order-1),1,'Ts',.001,'Feedthrough',false,op);
                    case "iv4"
                        m=iv4(ze,[order order 2]);
                    case "bj"
                        op=bjOptions('EnforceStability',true,'Display','off');
                        m=bj(ze,[order 2 2 order 2],op);
                end
                [~,fit]=compare(zv,m,compareOptions('InitialCondition','e'));
                rows(end+1,:)={direction,char(method),order,fit,isstable(m),dcgain(m)}; %#ok<SAGROW>
                fprintf('direction=%d %s order=%d simulation fit=%.2f%% stable=%d gain=%.5g\n', ...
                    direction,method,order,fit,isstable(m),dcgain(m));
            catch ME,fprintf('FAILED: %s\n',ME.message);end
        end
    end
end
T=cell2table(rows,'VariableNames',{'Direction','Method','Order','ValidationSimulationFit','Stable','DCGain'});
writetable(T,fullfile(root,'direction_candidates.csv'));
