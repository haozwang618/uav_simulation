figure
hold on
plot(out.time_s, out.alt_m, 'r--')
plot(out.time_s, out.alt_baro_m, 'b')
legend('alt m', 'alt baro m')
xlabel('time (s)')
ylabel('dps')