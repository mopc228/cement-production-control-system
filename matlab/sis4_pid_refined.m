if ~exist('G_mm','var')||~exist('Kp_relay_PID','var')
error('Run sis4_main.m first.');
end
s=tf('s');t_check=(0:1e-5:0.5)';Kp_final=4.79;Ti_final=0.021;Td_final=0.00416;
Ki_final=Kp_final/Ti_final;Kd_final=Kp_final*Td_final;Tf_final=Td_final/10;
C_ref_final=Kp_final+Ki_final/s;D_final=Kd_final*s/(Tf_final*s+1);
C_fb_final=C_ref_final+D_final;L_final=G_mm*C_fb_final;
T_final=minreal(C_ref_final*feedback(G_mm,C_fb_final),1e-8);
U_final=minreal(C_ref_final*feedback(tf(1),L_final),1e-8);stable_final=isstable(T_final);
if ~stable_final
error('The refined closed-loop model is unstable.');
end
y_final=r_amp_mm*step(T_final,t_check);y_final=y_final(:);
du_final=r_amp_mm*step(U_final,t_check);du_final=du_final(:);
u_total_final=u0_V+du_final;y_ss_final=r_amp_mm*dcgain(T_final);
info_final=stepinfo(y_final,t_check,y_ss_final,...
'RiseTimeLimits',[0.1 0.9],'SettlingTimeThreshold',0.02);
[gm_final,pm_final]=margin(L_final);gm_final_dB=20*log10(gm_final);
error_final_pct=100*abs(r_amp_mm-y_ss_final)/abs(r_amp_mm);
C_ref_initial=Kp_relay_PID+Ki_relay_PID/s;
D_initial=Kd_relay_PID*s/((Td_relay_PID/10)*s+1);
T_initial=minreal(C_ref_initial*feedback(G_mm,C_ref_initial+D_initial),1e-8);
y_initial=r_amp_mm*step(T_initial,t_check);y_initial=y_initial(:);
fprintf('\n=== Refined PID settings ===\n');fprintf('Kp = %.6f\n',Kp_final);
fprintf('Ti = %.6f s\n',Ti_final);fprintf('Td = %.6f s\n',Td_final);
fprintf('Ki = %.6f\n',Ki_final);fprintf('Kd = %.6f\n',Kd_final);fprintf('Tf = %.6f s\n',Tf_final);
Metric={'Rise time, s';'Settling time, s';'Overshoot, percent';...
'Steady-state tracking error, percent';'Gain margin, dB';'Phase margin, deg'};
Value=[info_final.RiseTime;info_final.SettlingTime;info_final.Overshoot;...
error_final_pct;gm_final_dB;pm_final];
Requirement={'<= 0.02';'<= 0.05';'<= 5';'Zero, within numerical tolerance';'>= 6';'>= 45'};
Satisfied=[info_final.RiseTime<=0.02;info_final.SettlingTime<=0.05;...
info_final.Overshoot<=5;error_final_pct<=1e-6;gm_final_dB>=6;pm_final>=45];
Final_PID_results=table(Metric,Value,Requirement,Satisfied);
fprintf('\n=== Nominal performance verification ===\n');disp(Final_PID_results);
fprintf('Closed-loop stable: %d\n',stable_final);
fprintf('All listed requirements satisfied: %d\n',all(Satisfied));
fprintf('\nTotal control voltage: %.6f to %.6f V\n',min(u_total_final),max(u_total_final));
fprintf('\nClosed-loop poles:\n');disp(pole(T_final));
Final_PID_settings=table(Kp_final,Ti_final,Td_final,Ki_final,Kd_final,Tf_final);
writetable(Final_PID_settings,'Final_PID_settings.csv');
writetable(Final_PID_results,'Final_PID_verification.csv');
save('SIS4_final_PID_data.mat','Final_PID_settings','Final_PID_results','T_final','L_final',...
'U_final','t_check','y_final','y_initial','du_final','u_total_final');
if ~exist('figures','dir')
mkdir('figures');
end
fig_final=figure('Color','w','Position',[100 100 1100 750]);subplot(2,1,1);
plot(t_check,r_amp_mm*ones(size(t_check)),'k--','LineWidth',1.5);hold on;
plot(t_check,y_initial,'Color',[0.6 0.6 0.6],'LineWidth',1.5);
plot(t_check,y_final,'b','LineWidth',1.7);
plot(t_check,1.02*r_amp_mm*ones(size(t_check)),'g:','LineWidth',1);
plot(t_check,0.98*r_amp_mm*ones(size(t_check)),'g:','LineWidth',1);
grid on;xlim([0 0.15]);xlabel('Time after reference change, s');
ylabel('Displacement deviation, mm');title('Initial and refined PID responses');
legend('Reference','Initial relay-based PID','Refined PID',...
'Upper 2% boundary','Lower 2% boundary','Location','southeast');
subplot(2,1,2);plot(t_check,u_total_final,'r','LineWidth',1.5);grid on;xlim([0 0.15]);
xlabel('Time after reference change, s');ylabel('Total control voltage, V');
title('Control voltage with refined PID settings');
savefig(fig_final,fullfile('figures','Fig_4_16_Refined_PID.fig'));
print(fig_final,fullfile('figures','Fig_4_16_Refined_PID.png'),'-dpng','-r300');
fprintf('\nRefined PID results and figure saved.\n');
