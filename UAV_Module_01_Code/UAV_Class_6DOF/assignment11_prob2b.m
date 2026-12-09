figure
hold on
plot(out.time_s, out.pitch_deg, 'r--')
plot(out.time_s, out.pitch_est_deg, 'b')
xlabel('time (s)')
ylabel('deg')
legend('pitch true', 'pitch estimate')
figure
hold on
plot(out.time_s, out.roll_deg, 'Color', [1 0 0], 'LineStyle', '--')
plot(out.time_s, out.roll_est_deg, 'g')
xlabel('time (s)')
ylabel('deg')
legend('roll true', 'roll estimate')
figure
hold on
plot(out.time_s, out.pitch_est_deg-out.pitch_deg, ... 
              out.time_s, out.theta_hat_unc, out.time_s, -out.theta_hat_unc)
xlabel('time (s)')
ylabel('deg')
legend('pitch error')

figure
hold on
plot(out.time_s, out.roll_est_deg-out.roll_deg, ... 
              out.time_s, out.phi_hat_unc, out.time_s, -out.phi_hat_unc)
xlabel('time (s)')
ylabel('deg')
legend('roll error')