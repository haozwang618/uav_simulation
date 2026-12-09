figure
hold on
plot(out.time_s, out.roll_deg, 'r--')

plot(out.time_s, out.yaw_deg, 'g--')
legend("Roll", "Yaw")
xlabel('time(s)')
ylabel('rotation (deg)')

figure
plot(out.time_s, out.pitch_deg, 'b')
legend("Pitch")
xlabel('time(s)')
ylabel('rotation (deg)')