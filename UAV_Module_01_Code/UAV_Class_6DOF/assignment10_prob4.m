figure
hold on
plot(out.time_s, out.airspeed_mps, 'r--')
plot(out.time_s, out.airspeed_pitot_mps, 'b')
legend('airspeed', 'airspeed pitot')
xlabel('time (s)')
ylabel('mps')