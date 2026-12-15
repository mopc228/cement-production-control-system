clear;clc;format short g;num_m=192.5;den=[0.033 21.621334 3707.317427 317100];G_m=tf(num_m,den);G_mm=1000*G_m;
disp('=== Original model: output in m, input in V ===');G_m
disp('=== Converted model: output in mm, input in V ===');G_mm
K_m=dcgain(G_m);K_mm=dcgain(G_mm);fprintf('\n=== Static gain ===\n');fprintf('Static gain: %.9f m/V\n',K_m);
fprintf('Static gain: %.6f mm/V\n',K_mm);disp('Plant poles, 1/s:');plant_poles=pole(G_mm)
plant_stable=isstable(G_mm);fprintf('Plant asymptotically stable: %d\n',plant_stable);plant_ss=ss(G_mm);
[A,B,C,D]=ssdata(plant_ss);n_states=size(A,1);rank_control=rank(ctrb(A,B));rank_observe=rank(obsv(A,C));
fprintf('\n=== State-space model verification ===\n');fprintf('Number of states: %d\n',n_states);
fprintf('Controllability rank: %d\n',rank_control);fprintf('Observability rank: %d\n',rank_observe);
plant_info=stepinfo(G_mm,'RiseTimeLimits',[0.1 0.9],'SettlingTimeThreshold',0.02);
fprintf('\n=== Open-loop plant: 1 V step ===\n');fprintf('Steady displacement variation: %.6f mm\n',K_mm);
fprintf('Rise time, 10-90 percent: %.6f s\n',plant_info.RiseTime);
fprintf('Settling time, 2 percent band: %.6f s\n',plant_info.SettlingTime);
fprintf('Overshoot: %.4f percent\n',plant_info.Overshoot);spec.RiseTime=0.02;spec.SettlingTime=0.05;spec.Overshoot=5;
spec.GainMargin_dB=6;spec.PhaseMargin_deg=45;zeta_des=0.8;wn_des=150;G_des=tf(wn_des^2,[1 2*zeta_des*wn_des wn_des^2]);
disp(' ');disp('=== Desired response model ===');G_des
desired_info=stepinfo(G_des,'RiseTimeLimits',[0.1 0.9],'SettlingTimeThreshold',0.02);
fprintf('Desired rise time: %.6f s\n',desired_info.RiseTime);
fprintf('Desired settling time: %.6f s\n',desired_info.SettlingTime);
fprintf('Desired overshoot: %.4f percent\n',desired_info.Overshoot);
fprintf('Reference model static gain: %.6f\n',dcgain(G_des));x0_mm=2.2;u0_V=x0_mm/K_mm;r_amp_mm=0.22;
fprintf('\n=== Test conditions ===\n');fprintf('Nominal position: %.3f mm\n',x0_mm);
fprintf('Nominal voltage: %.3f V\n',u0_V);fprintf('Reference deviation: %.3f mm\n',r_amp_mm);
fprintf('Final reference position: %.3f mm\n',x0_mm+r_amp_mm);G_no_feedback=G_mm/K_mm;t_des=(0:1e-5:0.1)';
[y_des_unit,t_plot]=step(G_des,t_des);y_no_unit=step(G_no_feedback,t_des);y_des=r_amp_mm*y_des_unit;
y_no_feedback=r_amp_mm*y_no_unit;r_line=r_amp_mm*ones(size(t_plot));
fig_desired=figure('Color','w','Position',[100 100 1000 600]);hold on;grid on;box on;
h_des=plot(t_plot,y_des,'b-','LineWidth',2);
h_no=plot(t_plot,y_no_feedback,'Color',[0.45 0.45 0.45],'LineStyle','-.','LineWidth',1.6);
h_ref=plot(t_plot,r_line,'k--','LineWidth',1.2);
h_band=plot([0 0.1],[0.98 0.98]*r_amp_mm,'Color',[0 0.55 0],'LineStyle',':','LineWidth',1.2);
plot([0 0.1],[1.02 1.02]*r_amp_mm,'Color',[0 0.55 0],'LineStyle',':','LineWidth',1.2);
h_os=plot([0 0.1],[1.05 1.05]*r_amp_mm,'r--','LineWidth',1.2);
h_deadline=plot( [spec.SettlingTime spec.SettlingTime],[0 1.15*r_amp_mm],'m--','LineWidth',1.2);
i10=find(y_des >=0.1*r_amp_mm,1,'first');i90=find(y_des >=0.9*r_amp_mm,1,'first');
h_levels=plot(t_plot([i10 i90]),y_des([i10 i90]),'ko','MarkerFaceColor',[1 0.65 0],'MarkerSize',6);xlabel('Time, s');
ylabel('Spool displacement deviation, mm');title('Desired trajectory and nominal valve response');
legend([h_des h_no h_ref h_band h_os h_deadline h_levels],{'Desired trajectory','Valve without feedback, static feedforward','Reference deviation','2% settling band','5% overshoot limit','Settling-time limit: 0.05 s','10% and 90% levels'},'Location','southeast');
set(gca,'FontSize',11);xlim([0 0.1]);ylim([0 1.15*r_amp_mm]);
if ~exist('figures','dir')
mkdir('figures');
end
savefig(fig_desired,fullfile('figures','Fig_4_1_Desired_dynamics.fig'));
print(fig_desired,fullfile('figures','Fig_4_1_Desired_dynamics.png'),'-dpng','-r300');
fprintf('\nFigure saved in the figures folder.\n');relay_d=0.1;relay_dt=1e-5;relay_duration=0.6;
[A_relay,B_relay,C_relay,D_relay]=ssdata(ss(G_mm));relay_discrete=c2d(ss(G_mm),relay_dt,'zoh');
[Ad_relay,Bd_relay,Cd_relay,Dd_relay]=ssdata(relay_discrete);t_relay=(0:relay_dt:relay_duration)';
n_relay=length(t_relay);x_relay=zeros(size(Ad_relay,1),1);y_relay=zeros(n_relay,1);du_relay=zeros(n_relay,1);
for k=1:n_relay
y_relay(k)=Cd_relay*x_relay;error_relay=-y_relay(k);
if error_relay >=0
du_relay(k)=relay_d;
else
du_relay(k)=-relay_d;
end
x_relay=Ad_relay*x_relay+Bd_relay*du_relay(k);
end
cross_idx=find( y_relay(1:end-1) < 0 & y_relay(2:end) >=0);
if length(cross_idx) < 9
error('Too few cycles. Increase relay_duration.');
end
cross_idx=cross_idx(end-8:end);
cross_times=t_relay(cross_idx) - y_relay(cross_idx)*relay_dt ./(y_relay(cross_idx+1) - y_relay(cross_idx));
relay_periods=diff(cross_times);Tu_relay=mean(relay_periods);cycle_range=cross_idx(1):cross_idx(end);
a_relay=0.5*(max(y_relay(cycle_range)) - min(y_relay(cycle_range)));Ku_relay=4*relay_d/(pi*a_relay);
period_variation=100*std(relay_periods)/Tu_relay;fprintf('\n=== Relay-feedback autotuning ===\n');
fprintf('Relay amplitude: %.4f V\n',relay_d);fprintf('Displacement amplitude: %.6f mm\n',a_relay);
fprintf('Mean period: %.6f s\n',Tu_relay);fprintf('Estimated ultimate gain: %.6f V/mm\n',Ku_relay);
fprintf('Period coefficient of variation: %.4f percent\n',period_variation);
fprintf('Total applied voltage: %.3f to %.3f V\n',u0_V-relay_d,u0_V+relay_d);Kp_relay_PI=Ku_relay/3.2;
Ti_relay_PI=2.2*Tu_relay;Ki_relay_PI=Kp_relay_PI/Ti_relay_PI;Kp_relay_PID=Ku_relay/2.2;Ti_relay_PID=2.2*Tu_relay;
Td_relay_PID=Tu_relay/6.3;Ki_relay_PID=Kp_relay_PID/Ti_relay_PID;Kd_relay_PID=Kp_relay_PID*Td_relay_PID;
Controller={'PI';'PID'};Kp=[Kp_relay_PI;Kp_relay_PID];Ti_s=[Ti_relay_PI;Ti_relay_PID];Td_s=[0;Td_relay_PID];
Ki=[Ki_relay_PI;Ki_relay_PID];Kd=[0;Kd_relay_PID];Relay_settings=table( Controller,Kp,Ti_s,Td_s,Ki,Kd);disp(' ');
disp('=== Relay-based controller settings ===');disp(Relay_settings);
writetable(Relay_settings,'Relay_controller_settings.csv');fig_relay=figure('Color','w','Position',[100 100 1000 650]);
subplot(2,1,1);plot(t_relay,y_relay,'b-','LineWidth',1.3);hold on;plot([0 relay_duration],[0 0],'k:');grid on;box on;
xlabel('Time, s');ylabel('Displacement deviation, mm');title('Relay-feedback test: displacement response');
subplot(2,1,2);stairs(t_relay,du_relay,'r-','LineWidth',1);grid on;box on;xlabel('Time, s');
ylabel('Voltage deviation, V');title('Relay switching signal');subplot(2,1,1);xlim([relay_duration-0.1 relay_duration]);
subplot(2,1,2);xlim([relay_duration-0.1 relay_duration]);ylim([-1.3*relay_d 1.3*relay_d]);
savefig(fig_relay,fullfile('figures','Fig_4_2_Relay_test.fig'));
print(fig_relay,fullfile('figures','Fig_4_2_Relay_test.png'),'-dpng','-r300');
fprintf('\nRelay figure and coefficient table saved.\n');[~,den_ZN]=tfdata(G_mm,'v');a3_ZN=den_ZN(1);a1_ZN=den_ZN(3);
wu_ZN=sqrt(a1_ZN/a3_ZN);G_at_wu=squeeze(freqresp(G_mm,wu_ZN));Ku_ZN=1/abs(G_at_wu);Tu_ZN=2*pi/wu_ZN;
fprintf('\n=== Ziegler-Nichols ultimate-gain method ===\n');fprintf('Ultimate frequency: %.6f rad/s\n',wu_ZN);
fprintf('Ultimate gain: %.6f V/mm\n',Ku_ZN);fprintf('Ultimate period: %.9f s\n',Tu_ZN);
fprintf('Plant phase at ultimate frequency: %.3f deg\n',angle(G_at_wu)*180/pi);
fprintf('Loop magnitude at ultimate frequency: %.6f\n',abs(Ku_ZN*G_at_wu));Kp_ZN_P=0.5*Ku_ZN;Kp_ZN_PI=0.45*Ku_ZN;
Ti_ZN_PI=Tu_ZN/1.2;Ki_ZN_PI=Kp_ZN_PI/Ti_ZN_PI;Kp_ZN_PID=0.6*Ku_ZN;Ti_ZN_PID=Tu_ZN/2;Td_ZN_PID=Tu_ZN/8;
Ki_ZN_PID=Kp_ZN_PID/Ti_ZN_PID;Kd_ZN_PID=Kp_ZN_PID*Td_ZN_PID;Controller_ZN={'P';'PI';'PID'};
Kp_ZN=[Kp_ZN_P;Kp_ZN_PI;Kp_ZN_PID];Ti_ZN_s=[Inf;Ti_ZN_PI;Ti_ZN_PID];Td_ZN_s=[0;0;Td_ZN_PID];
Ki_ZN=[0;Ki_ZN_PI;Ki_ZN_PID];Kd_ZN=[0;0;Kd_ZN_PID];ZN_settings=table( Controller_ZN,Kp_ZN,Ti_ZN_s,Td_ZN_s,Ki_ZN,Kd_ZN);
disp(' ');disp('=== Ziegler-Nichols controller settings ===');disp(ZN_settings);
writetable(ZN_settings,'ZN_controller_settings.csv');Ku_difference_percent=100*(Ku_relay-Ku_ZN)/Ku_ZN;
Tu_difference_percent=100*(Tu_relay-Tu_ZN)/Tu_ZN;fprintf('\n=== Comparison with relay estimates ===\n');
fprintf('Relay ultimate gain: %.6f V/mm\n',Ku_relay);fprintf('Frequency ultimate gain: %.6f V/mm\n',Ku_ZN);
fprintf('Relative gain difference: %.3f percent\n',Ku_difference_percent);
fprintf('Relative period difference: %.3f percent\n',Tu_difference_percent);L_ultimate=Ku_ZN*G_mm;
w_ZN=logspace(1,4,2000);[mag_ZN,phase_ZN]=bode(L_ultimate,w_ZN);mag_ZN_dB=20*log10(squeeze(mag_ZN));
phase_ZN_deg=squeeze(phase_ZN);fig_ZN=figure('Color','w','Position',[100 100 1000 650]);subplot(2,1,1);
semilogx(w_ZN,mag_ZN_dB,'b-','LineWidth',1.7);hold on;grid on;box on;plot([w_ZN(1) w_ZN(end)],[0 0],'k--');
mag_limits=ylim;plot([wu_ZN wu_ZN],mag_limits,'r--');plot(wu_ZN,0,'ro','MarkerFaceColor','r');ylabel('Magnitude, dB');
title('Loop frequency response at ultimate proportional gain');text(wu_ZN*1.15,5,sprintf('wu = %.2f rad/s',wu_ZN));
subplot(2,1,2);semilogx(w_ZN,phase_ZN_deg,'b-','LineWidth',1.7);hold on;grid on;box on;
plot([w_ZN(1) w_ZN(end)],[-180 -180],'k--');phase_limits=ylim;plot([wu_ZN wu_ZN],phase_limits,'r--');
plot(wu_ZN,-180,'ro','MarkerFaceColor','r');xlabel('Angular frequency, rad/s');ylabel('Phase, deg');
text(wu_ZN*1.15,-165,'Phase crossing: -180 deg');savefig(fig_ZN,fullfile('figures','Fig_4_3_Ultimate_gain.fig'));
print(fig_ZN,fullfile('figures','Fig_4_3_Ultimate_gain.png'),'-dpng','-r300');
fprintf('\nZN coefficient table and figure saved.\n');Kp_PD=Kp_ZN_P;Ki_PD=0;Td_PD=Td_ZN_PID;Kd_PD=Kp_PD*Td_PD;
Tf_PD=Td_PD/10;fprintf('\n=== PD comparison settings ===\n');fprintf('Kp: %.6f V/mm\n',Kp_PD);
fprintf('Ki: %.6f V/(mm*s)\n',Ki_PD);fprintf('Td: %.9f s\n',Td_PD);fprintf('Kd: %.9f V*s/mm\n',Kd_PD);
fprintf('Tf: %.9f s\n',Tf_PD);
