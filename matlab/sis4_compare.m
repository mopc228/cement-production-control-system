if ~exist('Kp_ZN_P','var')||~exist('Kp_PD','var')
error('Run sis4_main.m before sis4_compare.m.');
end
sim_result=sim('sis4_control','StopTime','0.5','ReturnWorkspaceOutputs','on');
data=sim_result.get('response_data');t_all=data.time(:);signals_all=data.signals.values;
if size(signals_all,2)~=6
error('Expected six signals at the Mux output.');
end
step_time=0.01;idx=t_all>=step_time;t_response=t_all(idx)-step_time;
reference=signals_all(idx,1);Y=signals_all(idx,2:6);r_final=r_amp_mm;
P_static_gain=K_mm*Kp_ZN_P;PD_static_gain=K_mm*Kp_PD;
y_final=r_final*[1;P_static_gain/(1+P_static_gain);1;1;PD_static_gain/(1+PD_static_gain)];
Configuration={'No feedback';'P';'PI';'PID';'PD'};n_cases=length(Configuration);
RiseTime_s=NaN(n_cases,1);SettlingTime_s=Inf(n_cases,1);Overshoot_pct=NaN(n_cases,1);
SteadyStateError_pct=NaN(n_cases,1);EndError_pct=NaN(n_cases,1);
PeakDeviation_mm=NaN(n_cases,1);FinalDeviation_mm=y_final;
for j=1:n_cases
y=Y(:,j);yf=y_final(j);PeakDeviation_mm(j)=max(y);
Overshoot_pct(j)=max(0,100*(max(y)-yf)/abs(yf));
SteadyStateError_pct(j)=100*abs(r_final-yf)/abs(r_final);
EndError_pct(j)=100*abs(r_final-y(end))/abs(r_final);
i10=find(y>=0.1*yf,1,'first');i90=find(y>=0.9*yf,1,'first');
if ~isempty(i10)&&~isempty(i90)
RiseTime_s(j)=t_response(i90)-t_response(i10);
end
outside=find(abs(y-yf)>0.02*abs(yf));
if isempty(outside)
SettlingTime_s(j)=0;
elseif outside(end)<length(y)
SettlingTime_s(j)=t_response(outside(end)+1);
else
SettlingTime_s(j)=Inf;
end
end
Comparison_results=table(Configuration,RiseTime_s,SettlingTime_s,Overshoot_pct,...
SteadyStateError_pct,EndError_pct,PeakDeviation_mm,FinalDeviation_mm);
disp(' ');disp('=== Simulink response comparison ===');disp(Comparison_results);
writetable(Comparison_results,'Controller_comparison.csv');
save('SIS4_comparison_data.mat','t_all','signals_all','t_response','Y','y_final','Comparison_results');
if ~exist('figures','dir')
mkdir('figures');
end
fig_comparison=figure('Color','w','Position',[100 100 1100 650]);subplot(2,1,1);
plot(t_response,reference,'k--','LineWidth',1.4);hold on;plot(t_response,Y,'LineWidth',1.4);
grid on;box on;xlabel('Time after reference change, s');ylabel('Displacement deviation, mm');
title('Comparison over the simulation interval');
legend('Reference','No feedback','P','PI','PID','PD','Location','northeast');
xlim([0 t_response(end)]);subplot(2,1,2);
plot(t_response,reference,'k--','LineWidth',1.4);hold on;plot(t_response,Y,'LineWidth',1.4);
grid on;box on;xlabel('Time after reference change, s');ylabel('Displacement deviation, mm');
title('Initial transient response');xlim([0 0.12]);
savefig(fig_comparison,fullfile('figures','Fig_4_14_Controller_comparison.fig'));
print(fig_comparison,fullfile('figures','Fig_4_14_Controller_comparison.png'),'-dpng','-r300');
fprintf('\nComparison table, data and figure saved.\n');
