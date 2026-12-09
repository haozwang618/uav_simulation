figure
hold on
plot(out.time_s, out.diff_press_Npm2, 'r')
legend('differential pressure')
xlabel('time (s)')
ylabel('pressure N/m^2')

figure
hold on
plot(out.time_s, sqrt(2*out.diff_press_Npm2/P.rho), 'b')
legend('measured airspeed')
xlabel('time (s)')
ylabel('speed m/s')
