s1 = tf('s');
VHx = -P.gravity/(s1 + (P.mu_rotorDrag/P.mass));
VHy = P.gravity/(s1 + (P.mu_rotorDrag/P.mass));
[A,B] =linearize_quadsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
S = H(8,1)
Kfp = P.rho*P.C_prop*P.S_prop*P.k_motor*P.k_motor/(P.k_omega*P.k_omega);
analytical = P.L_to_motor*cos(pi/4)*Kfp*P.k_omega*P.k_omega*8*P.delta_t0/P.Jy


hx_kp = deg2rad(-10)/5;
hx_ki = -0.04;

hy_kp = deg2rad(10)/5;
hy_ki = 0.04;

GHx = PI_rateFeedback_TF(VHx, hx_kp, hx_ki, 0) 
GHy = PI_rateFeedback_TF(VHy, hy_kp, hy_ki, 0) 
t = linspace(0,40,200);
figure
hold on
plot(t, step(GHx, t), 'b')
plot(t, step(GHy, t),'r--')
plot(out.time_s, out.hx_v, 'g')
plot(out.time_s, out.hy_v, 'yellow')
legend('linear step VHx', 'linear step VHy', 'small step VHx',  'small step VHy')