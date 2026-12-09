figure
hold on
plot(out.time_s, out.north_m, 'r--')
plot(out.time_s, out.north_gps_m, 'b')
legend('north', 'north gps')
xlabel('time (s)')
ylabel('distance m')

figure
hold on
plot(out.time_s, out.east_m, 'r--')
plot(out.time_s, out.east_gps_m, 'b')
legend('east', 'east gps')
xlabel('time (s)')
ylabel('distance m')

figure
hold on
plot(out.time_s, out.alt_m, 'r--')
plot(out.time_s, out.alt_gps_m, 'b')
legend('alt', 'alt gps')
xlabel('time (s)')
ylabel('distance m')

figure
hold on
plot(out.time_s, out.groundspeed_mps, 'r--')
plot(out.time_s, out.groundspeed_gps_mps, 'b')
legend('groundspeed', 'groundspeed gps')
xlabel('time (s)')
ylabel('mps')

figure
hold on
plot(out.time_s, out.course_deg, 'r--')
plot(out.time_s, out.course_gps_deg, 'b')
legend('course', 'course gps')
xlabel('time (s)')
ylabel('deg')