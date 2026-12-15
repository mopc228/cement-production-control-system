if ~exist('Kp_relay_PID','var')
    error('Run sis4_main.m first.');
end

s=tf('s');
t_trials=(0:1e-5:0.5)';

Set={'A - Initial relay';'B - Intermediate';...
     'C - Intermediate';'D - Selected'};

Kp=[Kp_relay_PID;4.79;4.79;4.79];
Ti_s=[Ti_relay_PID;0.030;0.016;0.021];
Td_s=[Td_relay_PID;0.00416;0.00416;0.00416];

Ki=Kp./Ti_s;
Kd=Kp.*Td_s;
Tf_s=Td_s/10;

Stable=false(4,1);
RiseTime_s=nan(4,1);
SettlingTime_s=nan(4,1);
Overshoot_pct=nan(4,1);
GainMargin_dB=nan(4,1);
PhaseMargin_deg=nan(4,1);
SteadyStateError_pct=nan(4,1);
Y_trials=nan(numel(t_trials),4);

for k=1:4
    Cr=Kp(k)+Ki(k)/s;
    Cf=Cr+Kd(k)*s/(Tf_s(k)*s+1);
    T=minreal(Cr*feedback(G_mm,Cf),1e-8);
    Stable(k)=isstable(T);

    if ~Stable(k)
        continue
    end

    y=r_amp_mm*step(T,t_trials);
    Y_trials(:,k)=y(:);
    yf=r_amp_mm*dcgain(T);

    q=stepinfo(y,t_trials,yf,...
        'RiseTimeLimits',[0.1 0.9],...
        'SettlingTimeThreshold',0.02);

    RiseTime_s(k)=q.RiseTime;
    SettlingTime_s(k)=q.SettlingTime;
    Overshoot_pct(k)=q.Overshoot;

    SteadyStateError_pct(k)=...
        100*abs(r_amp_mm-yf)/abs(r_amp_mm);

    [gm,pm]=margin(G_mm*Cf);
    GainMargin_dB(k)=20*log10(gm);
    PhaseMargin_deg(k)=pm;
end

Pass=Stable & RiseTime_s<=0.02 &...
    SettlingTime_s<=0.05 & Overshoot_pct<=5 &...
    SteadyStateError_pct<=1e-6 &...
    GainMargin_dB>=6 & PhaseMargin_deg>=45;

PID_trial_settings=table(Set,Kp,Ti_s,Td_s,Ki,Kd,Tf_s);

PID_trial_results=table(Set,Stable,RiseTime_s,...
    SettlingTime_s,Overshoot_pct,SteadyStateError_pct,...
    GainMargin_dB,PhaseMargin_deg,Pass);

disp('=== Tested PID settings ===');
disp(PID_trial_settings);
disp('=== Performance comparison ===');
disp(PID_trial_results);

writetable(PID_trial_settings,'PID_trial_settings.csv');
writetable(PID_trial_results,'PID_trial_results.csv');

save('SIS4_PID_trials.mat','PID_trial_settings',...
    'PID_trial_results','t_trials','Y_trials');

if ~exist('figures','dir')
    mkdir('figures');
end

fig_trials=figure('Color','w');
plot(t_trials,r_amp_mm*ones(size(t_trials)),...
    'k--','LineWidth',1.3);
hold on;
plot(t_trials,Y_trials,'LineWidth',1.4);
grid on;
xlim([0 0.15]);
xlabel('Time after reference change, s');
ylabel('Displacement deviation, mm');
title('Comparison of tested PID parameter sets');
legend([{'Reference'};Set],'Location','southeast');

savefig(fig_trials,fullfile('figures','PID_tuning_trials.fig'));
print(fig_trials,fullfile('figures','PID_tuning_trials.png'),...
    '-dpng','-r300');