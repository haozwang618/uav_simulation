[A,B] =linearize_uavsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
ktheta = 8; 
kde = 1;
high_de2theta =  H(ktheta, kde);

G_thetac2theta = PI_rateFeedback_TF(high_de2theta,P.pitch_kp,P.pitch_ki,P.pitch_kd)
G_altc2alt = PI_rateFeedback_TF(G_thetac2theta*models.G_theta2h, ... 
                         P.altitude_kp,P.altitude_ki,P.altitude_kd)

t = linspace(0,10, 1000);
figure
hold on
plot(t, step(G_altc2alt,t), 'b'); % linear step