figure
hold on
plot(out.time_s, out.p_gyro_dps, 'g')
plot(out.time_s, out.p_dps, 'b--')
legend('gyro measurements p','p (roll body rate)')
xlabel('time (s)')
ylabel('dps')