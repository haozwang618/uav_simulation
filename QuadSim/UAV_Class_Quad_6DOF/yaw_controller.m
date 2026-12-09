[A,B] =linearize_quadsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
S = H(9,3)

analytical_dr2yaw = P.k_Tp*P.k_omega*P.k_omega*8*P.delta_t0/P.Jz

yaw_kp =0.01/deg2rad(5);
yaw_ki = 0.01;
yaw_kd = 0.09;
GthetaCmd2theta =PI_rateFeedback_TF(S, yaw_kp, yaw_ki, yaw_kd); 
t = linspace(0,2,200);
s1 = tf('s');
figure
hold on
plot(t, step(S,t), 'b')
plot(t, step(analytical_dr2yaw/(s1*s1),t), 'r--')
legend('numerical dr2yaw', 'analytical dr2yaw')

figure
hold on 
plot(t, step(GthetaCmd2theta, t), 'b')
plot(out.time_s(1:200), out.yaw_deg(1:200), 'r--')
xlabel('time (s)')
ylabel('yaw (deg)')
legend('linear step', 'small step')