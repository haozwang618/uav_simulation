[A,B] =linearize_uavsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
Gplant = H(8,1)

P.pitch_kp = -2.2; % kp<0  
P.pitch_ki = -0.8; % ki<=0 
P.pitch_kd = -0.7; % kd<0

t= 0:0.01:8;
Gcl = PI_rateFeedback_TF(Gplant, P.pitch_kp, P.pitch_ki, P.pitch_kd)
figure
plot(t,20*step(Gcl,t))