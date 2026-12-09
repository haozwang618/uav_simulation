
figure
hold on
plot(out.time_s, out.course_cmd_deg, 'r')
plot(out.time_s, out.course_deg, 'b--')
legend('course cmd', 'course')
xlabel('time (s)')
ylabel('degree')
figure
hold on
plot(out.time_s, out.roll_cmd_deg, 'r')
plot(out.time_s, out.roll_deg, 'c--')
legend('roll cmd', 'roll', 'Aileron')
xlabel('time (s)')
ylabel('degree')

figure
hold on
plot(out.time_s, out.da_deg, 'Color', '#FF8800')
legend('aileron')
xlabel('time (s)')
ylabel('degree')
