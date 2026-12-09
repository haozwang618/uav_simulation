figure
hold on
plot(out.time_s, out.course_deg, 'r--')
plot(out.time_s, out.yaw_deg, 'g--')
plot(out.time_s, out.beta_deg, 'b')
plot(out.time_s, (out.course_deg-out.yaw_deg), color = 'yellow')
legend('Course', 'Yaw', 'Sideslip (beta)', 'Crab Angle')