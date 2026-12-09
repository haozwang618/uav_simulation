[A,B] =linearize_quadsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
S = H(7,2)
Kfp = P.rho*P.C_prop*P.S_prop*P.k_motor*P.k_motor/(P.k_omega*P.k_omega);
analytical_da2phi = P.L_to_motor*sin(pi/4)*Kfp*P.k_omega*P.k_omega*8*P.delta_t0/P.Jx

s1= tf('s');
t = linspace(0,45,200);

figure
hold on
plot(t, step(S,t), 'b')
plot(t, step(analytical_da2phi/(s1*s1),t), 'r--')
legend('numerical da2phi', 'analytical da2phi')
figure
hold on
plot(t, step(GthetaCmd2theta, t), 'b')
plot(out.time_s,out.roll_deg, 'r--')
xlabel('time (s)')
ylabel('roll (deg)')
legend('linear step', 'small step')