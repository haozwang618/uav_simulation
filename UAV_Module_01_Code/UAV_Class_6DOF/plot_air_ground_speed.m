figure
hold on
plot(out.time_s, out.groundspeed_mps, 'g-')
plot(out.time_s, out.airspeed_mps, 'b--')
legend('Groundspeed','Airspeed')
title('Groundspeed and airspeed over time')
xlabel('time(s)')
ylabel('speed (mps)')