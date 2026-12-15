if ~exist('Kp_final','var')
error('Run sis4_main.m and sis4_pid_refined.m first.');
end
model_gain='sis4_pid_final';load_system(model_gain);plant_block_gain=[model_gain '/Valve_PID'];
original_numerator_gain=get_param(plant_block_gain,'Numerator');
GainFactor=[0.9;1.0;1.1];Case={'Gain -10%';'Nominal gain';'Gain +10%'};
RiseTime_s=nan(3,1);SettlingTime_s=nan(3,1);Overshoot_pct=nan(3,1);EndError_pct=nan(3,1);
time_gain=cell(3,1);output_gain=cell(3,1);
try
for k=1:3
numerator_case=192500*GainFactor(k);
set_param(plant_block_gain,'Numerator',num2str(numerator_case,16));
result_gain=sim(model_gain,'StopTime','0.5','ReturnWorkspaceOutputs','on');
data_gain=result_gain.get('final_response_data');
t_case=data_gain.time(:);signals_case=data_gain.signals.values;
if size(signals_case,2)~=2
error('Expected two signals: reference and output.');
end
selected_gain=t_case>=0.01;t_case=t_case(selected_gain)-0.01;y_case=signals_case(selected_gain,2);
time_gain{k}=t_case;output_gain{k}=y_case;
info_gain=stepinfo(y_case,t_case,r_amp_mm,...
'RiseTimeLimits',[0.1 0.9],'SettlingTimeThreshold',0.02);
RiseTime_s(k)=info_gain.RiseTime;SettlingTime_s(k)=info_gain.SettlingTime;
Overshoot_pct(k)=info_gain.Overshoot;EndError_pct(k)=100*abs(r_amp_mm-y_case(end))/abs(r_amp_mm);
end
catch gain_check_error
set_param(plant_block_gain,'Numerator',original_numerator_gain);rethrow(gain_check_error);
end
set_param(plant_block_gain,'Numerator',original_numerator_gain);
Pass_transient=RiseTime_s<=0.02&SettlingTime_s<=0.05&Overshoot_pct<=5;
Gain_check_results=table(Case,GainFactor,RiseTime_s,SettlingTime_s,...
Overshoot_pct,EndError_pct,Pass_transient);
fprintf('\n=== Actuator gain variation check ===\n');disp(Gain_check_results);
writetable(Gain_check_results,'PID_gain_variation.csv');
save('SIS4_gain_variation_data.mat','Gain_check_results','time_gain','output_gain');
if ~exist('figures','dir')
mkdir('figures');
end
fig_gain=figure('Color','w');plot([0 0.15],[r_amp_mm r_amp_mm],'k--','LineWidth',1.4);
hold on;gain_colors=lines(3);
for k=1:3
plot(time_gain{k},output_gain{k},'Color',gain_colors(k,:),'LineWidth',1.5);
end
grid on;xlim([0 0.15]);xlabel('Time after reference change, s');
ylabel('Displacement deviation, mm');title('Sensitivity to actuator gain variations');
legend('Reference','Gain -10%','Nominal gain','Gain +10%','Location','southeast');
savefig(fig_gain,fullfile('figures','Fig_4_20_Gain_variation.fig'));
print(fig_gain,fullfile('figures','Fig_4_20_Gain_variation.png'),'-dpng','-r300');
fprintf('\nGain variation results saved.\n');
