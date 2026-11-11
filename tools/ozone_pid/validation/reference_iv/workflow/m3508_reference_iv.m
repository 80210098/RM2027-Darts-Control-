function [bestModel,bestFit,bestOrder,history] = m3508_reference_iv(u,y,r,Ts,nTrain)
% Reference-assisted two-stage IV estimate of current->speed, not r->speed.
% Instruments contain ONLY delayed external speed reference. Output/current
% feedback noise therefore does not enter the instrument matrix directly.
% Assumes reference is externally generated and uncorrelated with disturbances.
validateattributes(r,{'numeric'},{'vector','real','finite','numel',numel(u)});
u=double(u(:));y=double(y(:));r=double(r(:));
if numel(y)~=numel(u),error('m3508:IVLength','u/y 长度不同。');end
if sum(abs(diff(r(1:nTrain)))>1)<3 || sum(abs(diff(r(nTrain+1:end)))>1)<3
    error('m3508:ReferenceExcitation','训练和验证段各需多次目标速度变化。');
end
rows=zeros(0,7);bestModel=[];bestFit=-Inf;bestOrder=[];
lags=0:3:57;
for na=1:3
    nb=na;
    for nk=1:3
        first=max([na,nk+nb-1,max(lags)])+1;
        k=(first:nTrain)';
        Phi=zeros(numel(k),na+nb);Z=zeros(numel(k),numel(lags));
        for j=1:na,Phi(:,j)=-y(k-j);end
        for j=1:nb,Phi(:,na+j)=u(k-nk-j+1);end
        for j=1:numel(lags),Z(:,j)=r(k-lags(j));end
        % Scale columns before least squares, never form normal equations.
        scale=sqrt(sum(Z.^2,1));
        if any(scale==0),continue;end
        Z=Z./scale;
        if rank(Z)<na+nb,continue;end
        projected=Z*(Z\Phi);
        if rank(projected)<na+nb,continue;end
        theta=projected\y(k);
        sys=idpoly([1 theta(1:na)'],[zeros(1,nk) theta(na+1:end)'],[],[],[],0,Ts);
        stable=isstable(sys);gain=dcgain(sys);fit=NaN;
        if stable && isfinite(gain) && gain>0
            zv=iddata(y(nTrain+1:end),u(nTrain+1:end),Ts);
            [~,fit]=compare(zv,sys,compareOptions('InitialCondition','e'));
        end
        rows(end+1,:)=[na nb nk fit stable gain cond(projected)]; %#ok<AGROW>
        if isfinite(fit)&&fit>bestFit
            bestModel=sys;bestFit=fit;bestOrder=[na nb-1 nk];
        end
    end
end
history=array2table(rows,'VariableNames',{'na','nb','nk','ValidationFit','Stable','DCGain','ProjectedCondition'});
end
