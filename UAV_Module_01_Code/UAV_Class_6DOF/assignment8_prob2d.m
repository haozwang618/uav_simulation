figure
hold on
plot(out.time_s(1:1000), out.pitch_cmd_deg(1:1000), 'r')
plot(out.time_s(1:1000), out.pitch_deg(1:1000), 'b--')
plot(out.time_s(1:1000), out.de_deg(1:1000), 'g')
legend('pitch cmd', 'pitch', 'elevator')
xlabel('time (s)')
ylabel('degree ')