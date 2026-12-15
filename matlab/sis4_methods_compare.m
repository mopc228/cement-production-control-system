required_variables={'G_mm','r_amp_mm','Kp_ZN_PI','Ki_ZN_PI','Kp_ZN_PID','Ki_ZN_PID',...
'Kd_ZN_PID','Td_ZN_PID','Kp_relay_PI','Ki_relay_PI','Kp_relay_PID','Ki_relay_PID',...
'Kd_relay_PID','Td_relay_PID'};
for k=1:numel(required_variables)
if ~exist(required_variables{k},'var')
error('Missing variable: %s. Run sis4_main.m first.',required_variables{k});
end
end
s=tf('s');t_methods=(0:1e-5:0.5)';reference_mm=r_amp_mm;
Configuration={'PI - Ziegler-Nichols';'PI - Relay / Tyreus-Luyben';...
'PID - Ziegler-Nichols';'PID - Relay / Tyreus-Luyben'};
Kp=[Kp_ZN_PI;Kp_relay_PI;Kp_ZN_PID;Kp_relay_PID];
Ki=[Ki_ZN_PI;Ki_relay_PI;Ki_ZN_PID;Ki_relay_PID];
Kd=[0;0;Kd_ZN_PID;Kd_relay_PID];Tf=[0;0;Td_ZN_PID/10;Td_relay_PID/10];
n_cases=numel(Configuration);Y_methods=nan(numel(t_methods),n_cases);
ClosedLoop_methods=cell(n_cases,1);Stable=false(n_cases,1);RiseTime_s=nan(n_cases,1);
SettlingTime_s=nan(n_cases,1);Overshoot_pct=nan(n_cases,1);SteadyStateError_pct=nan(n_cases,1);
PeakDeviation_mm=nan(n_cases,1);GainMargin_dB=nan(n_cases,1);PhaseMargin_deg=nan(n_cases,1);
for k=1:n_cases
C_reference=Kp(k)+Ki(k)/s;
if Kd(k)==0
C_derivative=tf(0);
else
C_derivative=Kd(k)*s/(Tf(k)*s+1);
end
C_feedback=C_reference+C_derivative;
T_case=minreal(C_reference*feedback(G_mm,C_feedback),1e-8);
ClosedLoop_methods{k}=T_case;Stable(k)=isstable(T_case);L_case=G_mm*C_feedback;
[gm_case,pm_case]=margin(L_case);GainMargin_dB(k)=20*log10(gm_case);PhaseMargin_deg(k)=pm_case;
if ~Stable(k)
warning('Unstable configuration: %s',Configuration{k});
continue
end
y_case=reference_mm*step(T_case,t_methods);y_case=y_case(:);Y_methods(:,k)=y_case;
y_final_case=reference_mm*dcgain(T_case);
info_case=stepinfo(y_case,t_methods,y_final_case,...
'RiseTimeLimits',[0.1 0.9],'SettlingTimeThreshold',0.02);
RiseTime_s(k)=info_case.RiseTime;SettlingTime_s(k)=info_case.SettlingTime;
Overshoot_pct(k)=info_case.Overshoot;
SteadyStateError_pct(k)=100*abs(reference_mm-y_final_case)/abs(reference_mm);
PeakDeviation_mm(k)=max(y_case);
end
Methods_results=table(Configuration,Stable,RiseTime_s,SettlingTime_s,Overshoot_pct,...
SteadyStateError_pct,PeakDeviation_mm,GainMargin_dB,PhaseMargin_deg);
fprintf('\n=== Comparison of controller tuning methods ===\n');disp(Methods_results);
Pass_transient_tracking=Stable&RiseTime_s<=0.02&SettlingTime_s<=0.05&...
Overshoot_pct<=5&SteadyStateError_pct<=1e-6;
Pass_stability_margins=Stable&GainMargin_dB>=6&PhaseMargin_deg>=45;
Requirements_results=table(Configuration,Pass_transient_tracking,Pass_stability_margins);
fprintf('\n=== Requirement checks: 1 = satisfied, 0 = not satisfied ===\n');disp(Requirements_results);
writetable(Methods_results,'Tuning_methods_comparison.csv');
writetable(Requirements_results,'Tuning_methods_requirements.csv');
save('SIS4_methods_data.mat','t_methods','Y_methods','Configuration','Kp','Ki','Kd','Tf',...
'ClosedLoop_methods','Methods_results','Requirements_results');
if ~exist('figures','dir')
mkdir('figures');
end
fig_methods=figure('Color','w','Position',[100 100 1100 750]);plot_colors=lines(n_cases);
for panel=1:2
subplot(2,1,panel);hold on;
plot(t_methods,reference_mm*ones(size(t_methods)),'k--','LineWidth',1.5);
for k=1:n_cases
plot(t_methods,Y_methods(:,k),'Color',plot_colors(k,:),'LineWidth',1.5);
end
grid on;xlabel('Time after reference change, s');ylabel('Displacement deviation, mm');
if panel==1
title('Comparison of controller tuning methods');xlim([0 0.5]);
legend([{'Reference'};Configuration],'Location','northeast');
else
title('Initial transient response');xlim([0 0.12]);
end
end
savefig(fig_methods,fullfile('figures','Fig_4_15_Tuning_methods.fig'));
print(fig_methods,fullfile('figures','Fig_4_15_Tuning_methods.png'),'-dpng','-r300');
fprintf('\nMethod comparison tables, data and figure saved.\n');
