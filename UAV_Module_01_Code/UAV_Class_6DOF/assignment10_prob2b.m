figure
hold on
plot(out.time_s, out.p_dps, 'r--')
plot(out.time_s, out.p_gyro_dps, 'b')
plot(out.time_s, out.p_est_dps, 'g')
legend('p dps', 'p gyro dps', 'p est dps')
xlabel('time (s)')
ylabel('dps')

figure
hold on
plot(out.time_s, out.q_dps, 'r--')
plot(out.time_s, out.q_gyro_dps, 'b')
plot(out.time_s, out.q_est_dps, 'g')
legend('q dps', 'q gyro dps', 'q est dps')
xlabel('time (s)')
ylabel('dps')

figure
hold on
plot(out.time_s, out.r_dps, 'r--')
plot(out.time_s, out.r_gyro_dps, 'b')
plot(out.time_s, out.r_est_dps, 'g')
legend('r dps', 'r gyro dps', 'r est dps')
xlabel('time (s)')
ylabel('dps')

figure
hold on
plot(out.time_s, out.yaw_deg, 'r--')
plot(out.time_s, out.yaw_mag_deg, 'b')
plot(out.time_s, out.yaw_est_deg, 'g')
legend('yaw deg', 'yaw mag deg', 'yaw est deg')
xlabel('time (s)')
ylabel('deg')