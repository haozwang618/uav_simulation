figure
hold on
plot(out.time_s(1:1000), course1(1:1000), 'b')
plot(out.time_s(1:1000), course2(1:1000), 'r--')
legend('course -270 deg', 'course 90 deg')
xlabel('time(s)')
ylabel('degree')