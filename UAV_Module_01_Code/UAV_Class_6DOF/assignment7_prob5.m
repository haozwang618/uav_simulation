[A,B] =linearize_uavsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
S = H(7,2)
Gcl_roll_low =PI_rateFeedback_TF(models.G_da2phi, P.roll_kp,P.roll_ki,P.roll_kd); 
Gcl_roll_high =PI_rateFeedback_TF(S, P.roll_kp,P.roll_ki,P.roll_kd); 
t = linspace(0,20,2001);
figure
hold on
plot(out.time_s, out.roll_deg, 'g')
plot(t, step(Gcl_roll_low, t), 'b')
plot(t, step(Gcl_roll_high, t), 'r:') 
xlabel('time (s)')
legend('simulation run: roll deg','Low Fidelity Model','High Fidelity Model')