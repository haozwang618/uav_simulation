figure
hold on
axis equal
plot(out.east_m, out.north_m, 'r--')
plot(out.east_gps_m, out.north_gps_m, 'b.')
plot(out.east_estimate_m, out.north_estimate_m, 'g')
legend('truth', 'gps raw', 'estimate')
xlabel('east (m)')
ylabel('north (m)')

figure
hold on
plot(out.time_s, out.north_estimate_m-out.north_m, 'r')
ylabel('north (m)')
xlabel('time (s)')
legend('north error')

figure
hold on
plot(out.time_s, out.east_estimate_m-out.east_m, 'r')
ylabel('east (m)')
xlabel('time (s)')
legend('east error')

