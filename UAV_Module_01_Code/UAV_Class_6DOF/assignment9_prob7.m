wp_east   = [0 400 500 500   0];
wp_north  = [100 100 300 500 300]; % m
figure
hold on
plot(wp_east,wp_north,'r.--',out.east_m,out.north_m); axis equal 
xlabel("east (m)")
ylabel("north (m)")
legend('waypoint', 'pathway')

figure
hold on
plot(out.time_s,out.airspeed_cmd_mps, 'r--')
plot(out.time_s,out.airspeed_mps, 'b')
xlabel("time (s)")
ylabel("airspeed (mps)")
legend('airspeed cmd', 'airspeed')

figure
hold on
plot(out.time_s,out.course_cmd_deg, 'r--')
plot(out.time_s,out.course_deg, 'b')
xlabel("time (s)")
ylabel("course (m)")
legend('course cmd', 'course')

figure
hold on
plot(out.time_s,out.alt_cmd_m, 'r--')
plot(out.time_s,out.alt_m, 'b')
xlabel("time (s)")
ylabel("alt (m)")
legend('alt cmd', 'alt')