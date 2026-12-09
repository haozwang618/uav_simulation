figure
hold on
xlabel('time s')
ylabel('altitude m')
title('altitude vs time')
plot(out.time_s, out.alt_m)
figure
hold on
xlabel('time s')
ylabel('airspeed m/s')
title('airspeed vs time')
plot(out.time_s, out.airspeed_mps, color= 'r')
figure
hold on
xlabel('time s')
ylabel('pitch (deg)')
title('pitch vs time')
plot(out.time_s, out.pitch_deg, color= 'red')


figure
hold on
xlabel('time s')
ylabel('rate (deg/s)')
title('body rate vs time')
plot(out.time_s, out.q_dps)
legend('q')

figure
hold on
xlabel('time s')
ylabel('angle-of-attack (deg)')
title('angle-of-attack vs time')
plot(out.time_s, out.alpha_deg, color= 'cyan')