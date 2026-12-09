figure
hold on
plot(out.north_m, out.alt_m, 'r--')
plot(out.east_m, out.alt_m, 'b--')

title('Distance (m) vs. Altitude (m)')
xlabel('distance (m)')
ylabel('altitude(m)')
legend('North', "East")

figure
hold on
plot(out.time_s, out.north_m,  'r--')
plot(out.time_s, out.east_m,  'b--')
plot(out.time_s, out.alt_m,  'g--')

title('Disance (m) vs. Time')
ylabel('distance (m)')
xlabel('time (s)')
legend('North', "East", 'Altitude')