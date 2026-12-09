[A,B] =linearize_quadsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
S = H(8,1)
Kfp = P.rho*P.C_prop*P.S_prop*P.k_motor*P.k_motor/(P.k_omega*P.k_omega);
analytical_de2theta = P.L_to_motor*cos(pi/4)*Kfp*P.k_omega*P.k_omega*8*P.delta_t0/P.Jy

pitch_kp = 0.01/deg2rad(5);
pitch_ki = 0.06;
pitch_kd = 0.0175;
GthetaCmd2theta =PI_rateFeedback_TF(S, pitch_kp, pitch_ki, pitch_kd); 
t = linspace(0,35,200);

s1 = tf('s');

figure
hold on
plot(t, step(S,t), 'b')
plot(t, step(analytical_de2theta/(s1*s1),t), 'r--')
legend('numerical de2theta', 'analytical de2theta')
figure

hold on
plot(t, step(GthetaCmd2theta, t), 'b')
plot(out.time_s,out.pitch_deg, 'r--')
xlabel('time (s)')
ylabel('pitch (deg)')
legend('linear step', 'small step')