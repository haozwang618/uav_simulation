[A,B] =linearize_quadsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
S = -H(3,4)

alt_kp =0.25/5;
alt_ki = 0.005;
alt_kd = 0.06;

Kfp = P.rho*P.C_prop*P.S_prop*P.k_motor*P.k_motor/(P.k_omega*P.k_omega);
analytical_dt2alt = (8/P.mass) *Kfp * P.k_omega*P.k_omega*P.delta_t0 

s1 = tf('s');



GhCmd2h =PI_rateFeedback_TF(S, alt_kp, alt_ki, alt_kd); 
t = linspace(0,35,200);
figure
hold on
plot(t, step(S,t), 'b')
plot(t, step(analytical_dt2alt/(s1*s1),t), 'r--')
legend('numerical dt2alt', 'analytical dt2alt')
figure
plot(t, step(GhCmd2h, t), 'b')
hold on 
plot(out.time_s,out.alt_m - P.h0_m, 'r--')
xlabel('time (s)')
ylabel('alt (m)')
legend('linear step', 'small step')
