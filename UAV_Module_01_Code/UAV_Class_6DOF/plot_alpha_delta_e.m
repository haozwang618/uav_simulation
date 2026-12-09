figure
hold on
plot(out.time_s, out.alpha_deg, 'r')
plot(out.time_s, out.de_deg, 'g--')

title('Groundspeed over time')
xlabel('time(s)')
ylabel('angle (deg)')

figure
hold on
title('delta t over time')
plot(out.time_s, out.throttle, 'g--')
xlabel('time(s)')
ylabel('dt ')