figure
hold on
plot(out.time_s, out.airspeed_cmd_mps, 'r--')
plot(out.time_s, out.airspeed_mps, 'b')
legend('airspeed cmd', 'airspeed')
xlabel('time (s)')
ylabel('mps')
title('airspeed command and response')
figure
hold on
plot(out.time_s, out.throttle, 'b')
legend('throttle')
xlabel('time (s)')
ylabel('throttle')
title('throttle')