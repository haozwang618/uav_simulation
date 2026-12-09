figure
hold on
plot(out.time_s, out.alt_cmd_m, 'r--')
plot(out.time_s, out.alt_m, 'b')
legend("Altitude")
xlabel('time(s)')
ylabel('distance (m)')