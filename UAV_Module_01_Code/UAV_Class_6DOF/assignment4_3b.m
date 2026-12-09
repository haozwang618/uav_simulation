figure
hold on
xlabel('time s')
ylabel('roll (deg)')
title('roll vs time (short time)')
plot(out.time_s(1:100), out.roll_deg(1:100), color= 'red')


figure
hold on
xlabel('time s')
ylabel('rate (deg/s)')
title('body rate vs time (short time)')
plot(out.time_s(1:100), out.p_dps(1:100), color = 'green')
legend('p')

figure
hold on
xlabel('time s')
ylabel('roll (deg)')
title('roll vs time')
plot(out.time_s, out.roll_deg, color= 'red')


figure
hold on
xlabel('time s')
ylabel('rate (deg/s)')
title('body rate vs time')
plot(out.time_s, out.p_dps, color = 'green')
legend('p')
