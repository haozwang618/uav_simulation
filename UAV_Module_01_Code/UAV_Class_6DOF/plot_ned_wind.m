figure
hold on
plot(out.time_s, out.wind_north_mps, 'r--')
plot(out.time_s, out.wind_east_mps, 'b--')
plot(out.time_s, out.wind_down_mps, 'g--')
legend("North wind", "East wind", "Down wind")
xlabel('time(s)')
ylabel('mps')