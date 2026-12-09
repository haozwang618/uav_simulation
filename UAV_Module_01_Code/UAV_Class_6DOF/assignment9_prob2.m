figure
hold on
plot(out.time_s, out.ax_accel_mps2, 'b')
plot(out.time_s, out.ay_accel_mps2, 'r')
plot(out.time_s, out.az_accel_mps2, 'g')
legend('ax','ay','az')
xlabel('time (s)')
ylabel('acceleration')