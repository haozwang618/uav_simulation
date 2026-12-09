figure
hold on
plot(out.time_s, out.yaw_mag_deg, 'g')
plot(out.time_s, out.yaw_deg, 'b--')
legend('mag yaw','actual yaw')
xlabel('time (s)')
ylabel('deg')