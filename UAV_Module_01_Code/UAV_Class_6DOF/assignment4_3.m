figure
hold on
xlabel('time s')
ylabel('pitch (deg)')
title('pitch vs time (short time)')
plot(out.time_s(1:100), out.pitch_deg(1:100), color= 'red')


figure
hold on
xlabel('time s')
ylabel('rate (deg/s)')
title('body rate vs time (short time)')
plot(out.time_s(1:100), out.q_dps(1:100))
legend('q')

figure
hold on
xlabel('time s')
ylabel('angle-of-attack (deg)')
title('angle-of-attack vs time (short time)')
plot(out.time_s(1:100), out.alpha_deg(1:100), color= 'cyan')