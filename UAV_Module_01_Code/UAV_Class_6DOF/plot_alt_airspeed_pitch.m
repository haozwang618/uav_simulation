figure
hold on
plot(out.time_s, out.alt_cmd_m, 'r--')
plot(out.time_s, out.alt_m, 'b')
plot(out.time_s, out.alt_baro_m, 'g')
legend('alt cmd','alt', 'alt baro estimate')
xlabel('time (s)')
ylabel('altitude (m)')

figure
hold on
plot(out.time_s, out.airspeed_cmd_mps, 'r--')
plot(out.time_s, out.airspeed_mps, 'b')
plot(out.time_s, out.airspeed_pitot_mps, 'g')
legend('airspeed cmd','airspeed', 'airspeed estimate')
xlabel('time (s)')
ylabel('airspeed (mps)')

figure
hold on
plot(out.time_s, out.pitch_cmd_deg, 'r--')
plot(out.time_s, out.pitch_deg, 'b')
plot(out.time_s, out.pitch_est_deg, 'g')
legend('pitch cmd','pitch', 'pitch estimate')
xlabel('time (s)')
ylabel('pitch (deg)')

figure
hold on
plot(out.time_s, out.roll_cmd_deg, 'r--')
plot(out.time_s, out.roll_deg, 'b')
plot(out.time_s, out.roll_est_deg, 'g')
legend('roll cmd','roll', 'roll estimate')
xlabel('time (s)')
ylabel('roll (deg)')

figure
hold on
plot(out.time_s, out.course_cmd_deg, 'r--')
plot(out.time_s, out.course_deg, 'b')
plot(out.time_s, out.course_gps_deg, 'g')
legend('course cmd','course', 'course estimate')
xlabel('time (s)')
ylabel('course (deg)')

figure
hold on
plot(out.time_s, out.groundspeed_mps, 'r--')
plot(out.time_s, out.groundspeed_est_mps, 'g')
legend('groundspeed','groundspeed estimate')
xlabel('time (s)')
ylabel('groundspeed (mps)')

figure
hold on
plot(out.time_s, out.course_deg, 'r--')
plot(out.time_s, out.course_est_deg, 'g')
legend('course','course estimate')
xlabel('time (s)')
ylabel('course (deg)')

%figure
%hold on
%plot(out.time_s, out.throttle, 'Color', '#FF8800')
%xlabel('time (s)')
%ylabel('throttle')

%figure
%hold on
%plot(out.time_s, out.de_deg, 'yellow')
%legend('elevator')
%xlabel('time (s)')
%ylabel('degree')