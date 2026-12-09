figure
hold on
plot(out.time_s, out.alt_cmd_m, 'r')
plot(out.time_s, out.alt_m, 'b--')
legend('altitude cmd', 'altitude')
xlabel('time (s)')
ylabel('meters ')
title('altitude command and response')
figure
hold on
plot(out.time_s, out.pitch_cmd_deg, 'g')
plot(out.time_s, out.pitch_deg, 'c--')
plot(out.time_s, out.de_deg, 'Color', '#FF8800')
legend('pitch cmd', 'pitch', 'elevator')
xlabel('time (s)')
ylabel('degree')
title('command and response')