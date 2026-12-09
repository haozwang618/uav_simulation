figure
hold on
plot(out.time_s, out.alt_m, 'r--')
plot(out.time_s, out.north_m, 'b')
plot(out.time_s, out.east_m, 'g--')
legend("Altitude","North", "East")
xlabel('time(s)')
ylabel('distance (m)')